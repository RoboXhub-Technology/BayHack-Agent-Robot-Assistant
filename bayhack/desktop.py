"""Jetson desktop application. Run with --simulate for hardware-free development."""
import argparse
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import queue
import re
import signal
import subprocess
import sys
import threading

from .motion_runtime import FEATURES, MotionStopped, RunSettings, check_stop, run_feature
from .rs import LIMITS, State, feedback_pose, require
from .rs_connection import connect_or_start


CONFIG = Path.home() / ".config/bayhack/desktop.json"
ROOT = Path(__file__).resolve().parents[1]
TASKS = {feature.title: feature.key for feature in FEATURES}
TASKS["自主康复训练"] = "rehab"


def desktop_entry(binary):
    """Quote an Exec argument, then escape the Desktop Entry string value."""
    value = str(binary)
    for char in ("\\", '"', "`", "$"):
        value = value.replace(char, "\\"+char)
    value = value.replace("\\", "\\\\").replace("%", "%%")
    return ('[Desktop Entry]\nType=Application\nName=BayHack Arm\n'
            'Comment=Seeed B601-RS autonomous motion\n'
            f'Exec="{value}"\nIcon=applications-engineering\nTerminal=false\n'
            'Categories=Education;Science;Robotics;\n')


def load_settings(path=None):
    path = CONFIG if path is None else path
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def start_controller(channel, *, update=lambda state: None, log=lambda message: None):
    result = connect_or_start(channel, log=log)
    report = result["status"]
    state = State(**{name: report[name] for name in State.__dataclass_fields__})
    update(state)
    message = "已启动并连接官方控制器" if result["started"] else "已连接现有官方控制器，无需重复启动"
    detail = f"{message}，{channel}，{state.mode}/{state.state}，enabled={state.enabled}，状态码={state.codes}"
    if result.get("logfile"):
        detail += f"。PID {result['pid']}，日志：{result['logfile']}"
    return detail


def start_rehab(channel, *, stop, update, log):
    """Run the camera UI in its hand environment and let it cancel its own Action."""
    require(sys.platform == "linux", "自主康复训练需要 Jetson/Linux")
    require(re.fullmatch(r"can[0-9]+", channel), "CAN 通道格式应为 can2 等")
    require(os.access(ROOT/".runtime/hand-venv/bin/python", os.X_OK),
            "缺少手部环境。请先运行 bash scripts/jetson.sh hand-setup")
    models = ROOT/".runtime/hand-models"
    require((models/"hand_landmarker.task").is_file(),
            "缺少手部模型。请先运行 bash scripts/jetson.sh hand-setup")
    require((models/"pose_landmarker_lite.task").is_file(),
            "缺少人体姿态模型。请先运行 bash scripts/jetson.sh hand-setup --pose-only")
    check_stop(stop)
    log(start_controller(channel, update=update, log=log))
    check_stop(stop)
    with subprocess.Popen(["bash", str(ROOT/"scripts/rehab.sh"), "--autonomous", "--channel", channel],
                          cwd=ROOT, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, encoding="utf-8", errors="replace",
                          start_new_session=True) as game:
        def copy_output():
            for line in game.stdout:
                log(line.rstrip("\r\n"))

        reader = threading.Thread(target=copy_output, name="rehab-log")
        reader.start()
        while game.poll() is None:
            if stop.wait(.1):
                game.send_signal(signal.SIGINT)
                break
        result = game.wait()
        reader.join()
    if result in (130, -signal.SIGINT) or (result == 0 and stop.is_set()):
        raise MotionStopped("自主康复训练已退出")
    require(result == 0, f"自主康复训练退出，状态 {result}。请查看上方日志")


def window_size(screen_width, screen_height):
    """Leave room for the desktop panels and window-manager decorations."""
    return min(960, max(320, screen_width-64)), min(640, max(300, screen_height-120))


def angle_text(value):
    try:
        number = float(value)
        if math.isfinite(number):
            return f"{number:.4f}".rstrip("0").rstrip(".") or "0"
    except (ValueError, TypeError, OverflowError):
        pass
    return str(value)


class Desktop:
    def __init__(self, root, *, simulate=False):
        import tkinter as tk
        from tkinter import ttk
        self.root, self.tk, self.ttk = root, tk, ttk
        self.events = queue.Queue()
        self.stop = threading.Event()
        self.worker = None
        self.closing = False
        self.last_state = None
        data = load_settings()
        self.simulate = tk.BooleanVar(value=simulate)
        self.channel = tk.StringVar(value=data.get("channel", "can2"))
        self.seconds = tk.StringVar(value=str(data.get("seconds", 4)))
        self.cycles = tk.StringVar(value=str(data.get("cycles", 3)))
        self.amplitude = tk.StringVar(value=str(data.get("amplitude_deg", 7)))
        targets = data.get("target_deg", [0]*6)
        if not isinstance(targets, list) or len(targets) != 6:
            targets = [0]*6
        self.target = [tk.StringVar(value=angle_text(x)) for x in targets]
        self.feature = tk.StringVar(value=FEATURES[1].title)
        self.status = tk.StringVar(value="模拟模式" if simulate else "等待任务 · 使用已有 Seeed ROS 2 控制器")
        self.positions = tk.StringVar(value="J1 … J6：尚未读取")
        self.feedback = tk.StringVar(value="尚未连接；可先连接控制器或读取状态")
        self.joints = [tk.StringVar(value=f"J{i+1} —") for i in range(6)]
        root.title("BayHack · B601-RS")
        width, height = window_size(root.winfo_screenwidth(), root.winfo_screenheight())
        root.geometry(f"{width}x{height}+{max(0, (root.winfo_screenwidth()-width)//2)}+"
                      f"{max(0, (root.winfo_screenheight()-height)//2-20)}")
        root.minsize(min(520, width), min(400, height))
        frame = self.frame = ttk.Frame(root, padding=10)
        frame.pack(fill="both", expand=True)
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(5, weight=1)
        ttk.Label(frame, text="机械臂自主运动", font=("sans-serif", 17, "bold")).grid(row=0, column=0, sticky="w")
        connection = ttk.Frame(frame)
        connection.grid(row=1, column=0, sticky="ew", pady=6)
        ttk.Label(connection, text="CAN 通道").pack(side="left")
        ttk.Entry(connection, textvariable=self.channel, width=7).pack(side="left", padx=6)
        ttk.Checkbutton(connection, text="模拟", variable=self.simulate).pack(side="left", padx=4)
        self.controller_button = ttk.Button(connection, text="连接 / 启动控制器", command=self.launch_controller)
        self.controller_button.pack(side="right")
        controls = ttk.Frame(frame)
        controls.grid(row=2, column=0, sticky="ew", pady=(0, 5))
        self.run_button = ttk.Button(controls, text="开始任务", command=self.run)
        self.run_button.pack(side="left", ipadx=10, ipady=3)
        self.stop_button = ttk.Button(controls, text="停止任务", command=self.request_stop, state="disabled")
        self.stop_button.pack(side="left", padx=7, ipady=3)
        self.read_button = ttk.Button(controls, text="读取状态", command=self.read_status)
        self.read_button.pack(side="left", ipady=3)
        self.status_label = ttk.Label(frame, textvariable=self.status, wraplength=600)
        self.status_label.grid(row=3, column=0, sticky="ew")
        readings = ttk.Frame(frame)
        readings.grid(row=4, column=0, sticky="ew", pady=5)
        for i, var in enumerate(self.joints):
            readings.columnconfigure(i % 3, weight=1, uniform="joints")
            ttk.Label(readings, textvariable=var).grid(row=i//3, column=i%3, sticky="w")

        panes = self.panes = ttk.Panedwindow(frame, orient="vertical")
        panes.grid(row=5, column=0, sticky="nsew")
        task = ttk.LabelFrame(panes, text="任务参数", padding=6)
        task.columnconfigure(0, weight=1)
        task.rowconfigure(1, weight=1)
        panes.add(task, weight=1)
        self.selector = ttk.Combobox(task, textvariable=self.feature, values=list(TASKS), state="readonly")
        self.selector.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 5))
        self.selector.bind("<<ComboboxSelected>>", self.feature_changed)
        canvas = self.canvas = tk.Canvas(task, width=1, height=1, highlightthickness=0)
        canvas.grid(row=1, column=0, sticky="nsew")
        self.form_scroll = ttk.Scrollbar(task, orient="vertical", command=canvas.yview)
        self.form_scroll.grid(row=1, column=1, sticky="ns")
        canvas.configure(yscrollcommand=self.form_scroll.set)
        self.form = ttk.Frame(canvas, padding=2)
        self.form.columnconfigure(0, weight=1)
        self.form_window = canvas.create_window((0, 0), window=self.form, anchor="nw")
        self.form.bind("<Configure>", lambda _: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", self.resize_form)
        self.options = ttk.Frame(self.form)
        self.options.grid(row=0, column=0, sticky="ew")
        self.option_frames = []
        for label, variable in (("每段（秒）", self.seconds), ("往返次数", self.cycles), ("J6 幅度（度）", self.amplitude)):
            group = ttk.Frame(self.options)
            ttk.Label(group, text=label).pack(side="left")
            ttk.Entry(group, textvariable=variable, width=7).pack(side="left", padx=(4, 8))
            self.option_frames.append(group)
        self.target_panel = ttk.Frame(self.form)
        self.target_panel.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        self.target_cells = []
        for i, variable in enumerate(self.target):
            cell = ttk.Frame(self.target_panel, padding=(0, 0, 6, 4))
            ttk.Label(cell, text=f"J{i+1} 绝对角度（度）").pack(anchor="w")
            ttk.Entry(cell, textvariable=variable, width=10).pack(fill="x")
            self.target_cells.append(cell)
        self.copy_button = ttk.Button(self.form, text="用实测姿态填入六轴目标", command=self.copy_pose)
        self.copy_button.grid(row=2, column=0, sticky="w", pady=(4, 0))
        self.feedback_label = ttk.Label(self.form, textvariable=self.feedback, wraplength=600)
        self.feedback_label.grid(row=3, column=0, sticky="ew", pady=(5, 0))
        self.rehab_hint = ttk.Label(self.form, text="打开康复小游戏。折叠归零后随机换姿，得分并撤手后继续。",
                                    wraplength=600)
        self.rehab_hint.grid(row=4, column=0, sticky="ew", pady=(5, 0))
        logs = ttk.LabelFrame(panes, text="运行日志", padding=4)
        logs.columnconfigure(0, weight=1)
        logs.rowconfigure(0, weight=1)
        self.output = tk.Text(logs, width=1, height=3, wrap="word", state="disabled", font=("monospace", 10))
        self.output.grid(row=0, column=0, sticky="nsew")
        self.log_scroll = ttk.Scrollbar(logs, orient="vertical", command=self.output.yview)
        self.log_scroll.grid(row=0, column=1, sticky="ns")
        self.output.configure(yscrollcommand=self.log_scroll.set)
        panes.add(logs, weight=1)
        self.footer = ttk.Label(frame, text="停止请求取消本任务；物理急停由硬件提供。关闭窗口保留官方控制器。", wraplength=600)
        self.footer.grid(row=6, column=0, sticky="ew", pady=(5, 0))
        frame.bind("<Configure>", self.resize_labels)
        root.bind("<MouseWheel>", self.scroll_form, add="+")
        root.bind("<Button-4>", self.scroll_form, add="+")
        root.bind("<Button-5>", self.scroll_form, add="+")
        self.feature_changed()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self.drain)

    def resize_labels(self, event):
        for label in (self.status_label, self.footer):
            label.configure(wraplength=max(200, event.width-22))

    def feature_changed(self, *_):
        task = TASKS.get(self.feature.get())
        if task == "move":
            self.target_panel.grid()
            self.copy_button.grid()
        else:
            self.target_panel.grid_remove()
            self.copy_button.grid_remove()
        if task == "rehab":
            self.rehab_hint.grid()
        else:
            self.rehab_hint.grid_remove()
        self.resize_form()
        self.canvas.yview_moveto(0)

    def resize_form(self, event=None):
        width = max(1, event.width if event is not None else self.canvas.winfo_width())
        self.canvas.itemconfigure(self.form_window, width=width)
        for label in (self.feedback_label, self.rehab_hint):
            label.configure(wraplength=max(100, width-12))
        feature = TASKS.get(self.feature.get())
        visible = self.option_frames if feature == "round-trip" else self.option_frames[:1] if feature == "move" else []
        for group in self.option_frames:
            group.grid_remove()
        desired = max((group.winfo_reqwidth() for group in visible), default=160)
        cols = max(1, min(3, width//max(1, desired)))
        for i, group in enumerate(visible):
            group.grid(row=i//cols, column=i%cols, sticky="w", pady=3)
        cell_width = max(cell.winfo_reqwidth() for cell in self.target_cells)
        cols = max(1, min(3, width//max(1, cell_width)))
        for col in range(3):
            self.target_panel.columnconfigure(col, weight=1 if col < cols else 0)
        for i, cell in enumerate(self.target_cells):
            cell.grid(row=i//cols, column=i%cols, sticky="ew")

    def scroll_form(self, event):
        x, y = event.x_root, event.y_root
        if (self.canvas.winfo_rootx() <= x < self.canvas.winfo_rootx()+self.canvas.winfo_width()
                and self.canvas.winfo_rooty() <= y < self.canvas.winfo_rooty()+self.canvas.winfo_height()):
            steps = -1 if getattr(event, "num", None) == 4 or getattr(event, "delta", 0) > 0 else 1
            self.canvas.yview_scroll(steps, "units")
            return "break"

    def copy_pose(self):
        if self.last_state is None:
            self.log("请先读取机械臂状态。")
            return
        try:
            target = feedback_pose(self.last_state.positions)[:6]
        except ValueError as exc:
            self.log(f"实测姿态无法填入目标：{exc}")
            return
        for variable, value, (low, high) in zip(self.target, target, LIMITS):
            # Round towards the interior when a four-decimal display would
            # produce a command just outside an official radian limit.
            lower = math.ceil(math.degrees(low)*10_000)/10_000
            upper = math.floor(math.degrees(high)*10_000)/10_000
            variable.set(angle_text(min(upper, max(lower, math.degrees(value)))))
        if target != self.last_state.positions[:6]:
            self.log("J2/J3 零位附近的微小负反馈已按 0° 填入目标。")

    def log(self, message):
        self.events.put(("log", str(message)))

    def settings(self, feature=None):
        channel = self.channel.get().strip()
        require(re.fullmatch(r"can[0-9]+", channel), "CAN 通道格式应为 can2 等")
        if feature in ("status", "rehab"):
            return RunSettings(channel=channel)
        return RunSettings(channel=channel, seconds=float(self.seconds.get()),
                           cycles=int(self.cycles.get()) if feature in (None, "round-trip") else 1,
                           amplitude_rad=math.radians(float(self.amplitude.get())) if feature in (None, "round-trip") else .12,
                           target_rad=tuple(math.radians(float(v.get())) for v in self.target) if feature in (None, "move") else None)

    def busy(self, active):
        self.run_button.configure(state="disabled" if active else "normal")
        self.controller_button.configure(state="disabled" if active else "normal")
        self.stop_button.configure(state="normal" if active else "disabled")
        self.read_button.configure(state="disabled" if active else "normal")

    def submit(self, job):
        if self.worker is not None and self.worker.is_alive():
            return
        self.stop.clear()
        self.busy(True)
        self.status.set("任务运行中")
        def work():
            try:
                job()
            except MotionStopped as exc:
                self.log(exc)
                self.events.put(("status", "任务已停止；请读取状态核对机械臂"))
            except BaseException as exc:
                self.log(f"任务失败：{exc}")
                self.events.put(("status", "任务失败，详情见日志"))
            else:
                self.events.put(("status", "任务完成"))
            finally:
                self.events.put(("done", None))
        self.worker = threading.Thread(target=work, daemon=False)
        self.worker.start()

    def run(self, key=None):
        try:
            feature = key if key is not None else TASKS.get(self.feature.get())
            require(feature in TASKS.values(), "请选择任务")
            settings = self.settings(feature)
            simulate = self.simulate.get()
        except ValueError as exc:
            self.log(f"参数错误：{exc}")
            return
        def update(state):
            self.events.put(("state", state))

        if feature == "rehab":
            if simulate:
                self.log("自主康复训练需要真机及腕部相机。仅用相机计分可运行 bash scripts/rehab.sh。")
                return
            self.submit(lambda: start_rehab(settings.channel, stop=self.stop, update=update, log=self.log))
            return
        self.log("模拟模式，无硬件指令" if simulate else f"真机模式，CAN {settings.channel}")
        self.submit(lambda: run_feature(feature, settings, simulate=simulate, stop=self.stop,
                                       log=self.log, update=update))

    def read_status(self):
        self.run("status")

    def launch_controller(self):
        if self.simulate.get():
            self.log("当前为模拟模式，切换到真机模式后可启动控制器。")
            return
        channel = self.channel.get().strip()
        self.submit(lambda: self.log(start_controller(channel, update=lambda s: self.events.put(("state", s)), log=self.log)))

    def request_stop(self):
        self.stop.set()
        self.status.set("正在请求停止…")

    def drain(self):
        while True:
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "log":
                self.output.configure(state="normal")
                self.output.insert("end", value+"\n")
                self.output.see("end")
                self.output.configure(state="disabled")
            elif kind == "state":
                self.last_state = value
                self.positions.set("  ".join(f"J{i} {math.degrees(q):+.2f}°" for i, q in enumerate(value.positions[:6], 1)))
                for i, q in enumerate(value.positions[:6]):
                    self.joints[i].set(f"J{i+1}  {math.degrees(q):+.3f}°")
                self.feedback.set(f"{value.mode}/{value.state} · enabled={value.enabled} · "
                                  f"循环={value.active} · 状态码={value.codes} · 错误={value.errors}")
            elif kind == "status":
                self.status.set(value)
            elif kind == "done":
                self.busy(False)
        if self.closing and (self.worker is None or not self.worker.is_alive()):
            self.root.destroy()
        else:
            self.root.after(50, self.drain)

    def close(self):
        try:
            settings = self.settings()
            data = {**asdict(settings), "amplitude_deg": math.degrees(settings.amplitude_rad),
                    "target_deg": [math.degrees(q) for q in settings.target_rad]}
            CONFIG.parent.mkdir(parents=True, exist_ok=True)
            CONFIG.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        except (OSError, ValueError):
            pass
        self.closing = True
        self.request_stop()
        self.run_button.configure(state="disabled")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulate", action="store_true", help="不导入 ROS，不连接机械臂")
    parser.add_argument("--self-test", action="store_true", help="离线验证运动学与功能注册，不打开窗口")
    args = parser.parse_args(argv)
    if args.self_test:
        messages = []
        run_feature("round-trip", RunSettings(seconds=1, cycles=1, amplitude_rad=.03),
                    simulate=True, log=messages.append)
        print(json.dumps({"ok": True, "mode": "simulation", "features": [f.key for f in FEATURES],
                          "messages": messages}, ensure_ascii=False))
        return 0
    import tkinter as tk
    root = tk.Tk()
    Desktop(root, simulate=args.simulate)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
