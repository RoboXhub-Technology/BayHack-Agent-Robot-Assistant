"""Jetson desktop application. Run with --simulate for hardware-free development."""
import argparse
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import queue
import re
import subprocess
import sys
import threading
import time

from .motion_runtime import FEATURES, MotionStopped, RunSettings, run_feature
from .rs import require


CONFIG = Path.home() / ".config/bayhack/desktop.json"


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


def load_settings(path=CONFIG):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def start_controller(channel):
    """Start a detached official controller; closing the UI leaves it running."""
    from .rs_start import check_controller_start
    require(re.fullmatch(r"can[0-9]+", channel), "CAN 通道格式应为 can2 等")
    check_controller_start(channel)
    folder = Path.home() / ".local/state/bayhack"
    folder.mkdir(parents=True, exist_ok=True)
    logfile = folder / "controller.log"
    slot = Path.home() / ".config/bayhack/controller.lock"
    slot.parent.mkdir(parents=True, exist_ok=True)
    with logfile.open("a", encoding="utf-8") as output:
        process = subprocess.Popen(
            ["flock", "--nonblock", str(slot), "ros2", "launch", "rebotarm_bringup", "bringup.launch.py",
             "model:=rs", f"channel:={channel}"],
            stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
            start_new_session=True)
    time.sleep(.5)
    require(process.poll() is None, f"控制器启动失败，请查看 {logfile}")
    return f"官方控制器已启动（PID {process.pid}），就绪后可执行任务。日志：{logfile}"


class Desktop:
    def __init__(self, root, *, simulate=False):
        import tkinter as tk
        from tkinter import ttk
        self.root, self.tk, self.ttk = root, tk, ttk
        self.events = queue.Queue()
        self.stop = threading.Event()
        self.worker = None
        self.closing = False
        data = load_settings()
        self.simulate = tk.BooleanVar(value=simulate)
        self.channel = tk.StringVar(value=data.get("channel", "can2"))
        self.seconds = tk.StringVar(value=str(data.get("seconds", 4)))
        self.cycles = tk.StringVar(value=str(data.get("cycles", 3)))
        self.amplitude = tk.StringVar(value=str(data.get("amplitude_deg", 7)))
        targets = data.get("target_deg", [0]*6)
        if not isinstance(targets, list) or len(targets) != 6:
            targets = [0]*6
        self.target = [tk.StringVar(value=str(x)) for x in targets]
        self.feature = tk.StringVar(value=FEATURES[1].title)
        self.status = tk.StringVar(value="模拟模式" if simulate else "等待任务 · 使用已有 Seeed ROS 2 控制器")
        self.positions = tk.StringVar(value="J1 … J6：尚未读取")
        root.title("BayHack · B601-RS")
        root.geometry("900x660")
        root.minsize(720, 580)
        frame = ttk.Frame(root, padding=22)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="机械臂自主运动", font=("sans-serif", 22, "bold")).pack(anchor="w")
        ttk.Label(frame, text="Seeed B601-RS · MIT 控制 · 官方限位与运动学检查").pack(anchor="w", pady=(4, 18))
        connection = ttk.Frame(frame)
        connection.pack(fill="x")
        ttk.Label(connection, text="CAN 通道").pack(side="left")
        ttk.Entry(connection, textvariable=self.channel, width=9).pack(side="left", padx=8)
        ttk.Checkbutton(connection, text="模拟模式", variable=self.simulate).pack(side="left", padx=10)
        self.controller_button = ttk.Button(connection, text="启动官方控制器", command=self.launch_controller)
        self.controller_button.pack(side="right")
        form = ttk.LabelFrame(frame, text="任务", padding=12)
        form.pack(fill="x", pady=18)
        self.selector = ttk.Combobox(form, textvariable=self.feature, values=[f.title for f in FEATURES], state="readonly")
        self.selector.grid(row=0, column=0, columnspan=6, sticky="ew", pady=(0, 12))
        for col, (title, var) in enumerate((("每段秒数", self.seconds), ("往返次数", self.cycles), ("J6 幅度（度）", self.amplitude))):
            ttk.Label(form, text=title).grid(row=1, column=col*2, sticky="w")
            ttk.Entry(form, textvariable=var, width=9).grid(row=1, column=col*2+1, padx=8)
        for col, var in enumerate(self.target):
            ttk.Label(form, text=f"J{col+1} 绝对角度（度）").grid(row=2, column=col, pady=(16, 5), sticky="w")
            ttk.Entry(form, textvariable=var, width=12).grid(row=3, column=col, padx=(0, 8), sticky="ew")
            form.columnconfigure(col, weight=1)
        ttk.Label(frame, textvariable=self.positions).pack(anchor="w")
        controls = ttk.Frame(frame)
        controls.pack(fill="x", pady=14)
        self.run_button = ttk.Button(controls, text="开始任务", command=self.run)
        self.run_button.pack(side="left", ipadx=24, ipady=7)
        self.stop_button = ttk.Button(controls, text="停止任务 / 取消当前轨迹", command=self.request_stop, state="disabled")
        self.stop_button.pack(side="left", padx=12, ipady=7)
        ttk.Label(frame, textvariable=self.status).pack(anchor="w", pady=(0, 8))
        self.output = tk.Text(frame, height=10, wrap="word", state="disabled", font=("monospace", 10))
        self.output.pack(fill="both", expand=True)
        ttk.Label(frame, text="停止按钮请求取消当前任务；物理急停由硬件提供。关闭窗口保持官方控制器运行。", wraplength=800).pack(anchor="w", pady=(8, 0))
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self.drain)

    def log(self, message):
        self.events.put(("log", str(message)))

    def settings(self):
        channel = self.channel.get().strip()
        require(re.fullmatch(r"can[0-9]+", channel), "CAN 通道格式应为 can2 等")
        return RunSettings(channel=channel, seconds=float(self.seconds.get()), cycles=int(self.cycles.get()),
                           amplitude_rad=math.radians(float(self.amplitude.get())),
                           target_rad=tuple(math.radians(float(v.get())) for v in self.target))

    def busy(self, active):
        self.run_button.configure(state="disabled" if active else "normal")
        self.controller_button.configure(state="disabled" if active else "normal")
        self.stop_button.configure(state="normal" if active else "disabled")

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

    def run(self):
        try:
            settings = self.settings()
            feature = next(f for f in FEATURES if f.title == self.feature.get())
            simulate = self.simulate.get()
        except (ValueError, StopIteration) as exc:
            self.log(f"参数错误：{exc}")
            return
        self.log("模拟模式，无硬件指令" if simulate else f"真机模式，CAN {settings.channel}")
        self.submit(lambda: run_feature(feature.key, settings, simulate=simulate, stop=self.stop,
                                       log=self.log, update=lambda s: self.events.put(("state", s))))

    def launch_controller(self):
        if self.simulate.get():
            self.log("当前为模拟模式，切换到真机模式后可启动控制器。")
            return
        channel = self.channel.get().strip()
        self.submit(lambda: self.log(start_controller(channel)))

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
                self.positions.set("  ".join(f"J{i} {math.degrees(q):+.2f}°" for i, q in enumerate(value.positions[:6], 1)))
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
