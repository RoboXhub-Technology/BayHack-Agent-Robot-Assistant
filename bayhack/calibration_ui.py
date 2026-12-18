"""Desktop viewer for calibration. Tk runs on the main thread, no HTTP server."""
from contextlib import ExitStack
from pathlib import Path
import signal
import time
import tkinter as tk
from tkinter import filedialog, font, messagebox

import cv2
import numpy as np

from .calibration_session import Session


BG, LINE, INK, MUTED = "#f3f6f8", "#dce4e8", "#182d3b", "#586e7f"
TEAL, LIGHT, BLUE, ERROR = "#00796e", "#dff4ef", "#3566b1", "#ae422d"
STATUS = {"select": "等待选点", "ready": "已就绪", "running": "跟踪中", "paused": "已暂停",
          "passed": "验证通过", "failed": "未通过", "error": "已中止"}


def window_size(screen_width, screen_height):
    # Leave space for the Ubuntu dock, panel and the window manager's title bar.
    return (max(640, min(1170, screen_width - 112)),
            max(360, min(754, screen_height - 120)))


class CalibrationWindow:
    def __init__(self, root, session, args):
        self.root, self.session, self.args = root, session, args
        self.live = args.camera
        self.replay = args.replay is not None
        self.seeds = []
        self.mapping = self.image_rect = None
        self.hint = ""
        self.last_frame = self.photo = None
        self.timer = self.signal_timer = None
        self.closing = self.pause_requested = False
        self.exit_signal = None
        families = set(font.families(root))
        self.face = next((name for name in ("Microsoft YaHei UI", "Noto Sans CJK SC", "WenQuanYi Zen Hei")
                          if name in families), "sans-serif")
        self.mono = "Consolas" if "Consolas" in families else "DejaVu Sans Mono"
        root.title("BayHack   ·   B601-RS 自动手眼标定")
        width, height = window_size(root.winfo_screenwidth(), root.winfo_screenheight())
        root.geometry(f"{width}x{height}")
        root.minsize(640, 360)
        if root.tk.call("tk", "windowingsystem") == "x11" and height < 590:
            # Let the WM use the actual work area, including on Jetson's small displays.
            root.attributes("-zoomed", True)
        self.canvas = tk.Canvas(root, bg=BG, highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", self.layout)
        self.canvas.bind("<Button-1>", self.click)
        self.buttons = {}
        self.button("exit", "退出 Esc", self.close)
        self.buttons["exit"].configure(fg=ERROR, bg="#fff0eb", activebackground="#f9ddd5")
        self.button("help", "使用说明", self.help)
        if not self.live:
            self.button("restart", "重新开始", self.restart)
            self.button("folder", "结果目录", self.results)
            self.button("action", "开始", self.action, primary=True)
            if self.replay:
                self.button("next", "下一帧", self.next_frame)
            else:
                self.button("open", "导入点位", self.open_file)
        self.button("reset", "重新选点", self.reselect)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        for key in ("<Escape>", "<Control-q>", "<Control-w>", "<Control-c>"):
            root.bind(key, self.close)
        self.timer = root.after(100, self.tick)

    def button(self, key, label, fn, primary=False):
        self.buttons[key] = tk.Button(
            self.root, text=label, command=fn, cursor="hand2", relief="flat", borderwidth=0,
            font=(self.face, -14, "bold" if primary else "normal"),
            bg=TEAL if primary else "#e9eff3", fg="white" if primary else INK,
            activebackground="#02685e" if primary else "#d7e5ea",
            activeforeground="white" if primary else INK, disabledforeground="#99adba")

    def text(self, x, y, value, size=14, color=INK, bold=False, anchor="w", mono=False, **kw):
        self.canvas.create_text(x, y, text=value, anchor=anchor, fill=color, tags=self.layer,
                                font=(self.mono if mono else self.face, -size, "bold" if bold else "normal"), **kw)

    def box(self, x, y, w, h, fill, border="", radius=8):
        r = min(radius, w/2, h/2)
        self.canvas.create_polygon(x+r,y,x+w-r,y,x+w,y,x+w,y+r,x+w,y+h-r,x+w,y+h,x+w-r,y+h,
                                   x+r,y+h,x,y+h,x,y+h-r,x,y+r,x,y, smooth=True, splinesteps=12,
                                   fill=fill, outline=border, tags=self.layer)

    def layout(self, event=None):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if self.closing or w < 100 or h < 100:
            return
        self.canvas.delete("all")
        self.last_frame = None
        self.layer = "static"
        self.w, self.h = w, h
        self.compact = small = h < 590 or w < 890
        edge, top, bar = (12, 62, 52) if small else (20, 84, 66)
        self.edge, self.top = edge, top
        side = min(376, max(264 if small else 320, int(w*.32)))
        x = w-edge-side
        self.left = left = x-edge-(10 if small else 16)
        self.bottom = bottom = h-(58 if small else 85)
        self.panel_left, self.panel_right = x+edge, w-2*edge
        self.readings_top = bottom-(108 if small else 136)
        self.canvas.create_rectangle(0, 0, w, bar, outline=LINE, fill="white")
        # Keep Exit at the left even when the WM places the right edge off-screen.
        self.buttons["exit"].place(x=edge, y=bar//2-18, width=96, height=36)
        title = "双指尖跟踪" if self.live else "自动手眼标定"
        if w >= 760:
            title = "BayHack  ·  " + title
        if w >= 980:
            title += "  ·  B601-RS"
        self.text(edge+112, bar//2, title, 16 if small else 19, bold=True)
        mode = "只读相机" if self.live else ("录制回放" if self.replay else "离线仿真")
        bx = w-edge
        for key in ("help", "open"):
            if key in self.buttons:
                self.buttons[key].place(x=bx-98, y=bar//2-18, width=98, height=36)
                bx -= 108
        self.box(bx-98, bar//2-15, 88, 30, LIGHT, radius=15)
        self.text(bx-54, bar//2, mode, 13, TEAL, True, "center")
        self.box(edge, top, left, bottom-top, "white", LINE, 13)
        self.box(x, top, side, bottom-top, "white", LINE, 13)
        source = "Orbbec 彩深预览" if self.live else ("同步录制回放" if self.replay else "虚拟相机")
        image_top = top + (38 if small else 51)
        self.caption = 46 if small else 58
        self.text(edge*2, (top+image_top)//2, source, 16, bold=True)
        self.text(left, (top+image_top)//2, "RGB-D    /    双指尖", 13, MUTED, anchor="e")
        self.image_rect = (edge+1, image_top, left-2, bottom-image_top-self.caption)
        self.canvas.create_rectangle(edge+1, image_top, edge+left-1, bottom-self.caption, fill="#f0f4f6", outline="")
        bx, by = w-edge, (bottom+h)//2
        bh = 36 if small else 42
        for key, width in (("action", 122), ("reset", 104), ("restart", 104), ("folder", 104), ("next", 88)):
            if key in self.buttons:
                self.buttons[key].place(x=bx-width, y=by-bh//2, width=width, height=bh)
                bx -= width + (8 if small else 12)
        if bx-edge >= 160:
            note = "仅处理图像和位姿，不控制真机" if bx-edge >= 260 else "不控制真机"
            self.text(edge, by, "仅跟踪图像，不采集外参" if self.live else note, 13, MUTED)
        self.draw()

    def draw_image(self):
        f = self.session.frame
        x, y, w, h = self.image_rect
        if f is None:
            self.canvas.delete("photo")
            self.mapping = self.last_frame = None
            self.text(x+w/2, y+h/2, "等待彩色图和对齐深度", 16, MUTED, anchor="center")
            return
        if f is not self.last_frame:
            ih, iw = f.bgr.shape[:2]
            scale = min(w/iw, h/ih)
            sw, sh = round(iw*scale), round(ih*scale)
            ox, oy = x+(w-sw)//2, y+(h-sh)//2
            image = cv2.resize(f.bgr, (sw, sh), interpolation=cv2.INTER_LINEAR)
            rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            data = f"P6\n{sw} {sh}\n255\n".encode() + rgb.tobytes()
            self.photo = tk.PhotoImage(data=data, format="PPM")
            self.canvas.delete("photo")
            self.canvas.create_image(ox, oy, image=self.photo, anchor="nw", tags="photo")
            self.mapping = (ox, oy, sw, sh, iw, ih)
            self.last_frame = f
        ox, oy, sw, sh, iw, ih = self.mapping
        # Display saved observations, not the commanded/gripper model positions.
        if not self.live:
            for sample in self.session.samples:
                (u1, v1), (u2, v2) = sample["tips_uv"]
                px, py = ox+(u1+u2+1)*sw/(2*iw), oy+(v1+v2+1)*sh/(2*ih)
                color = TEAL if sample["split"] == "fit" else BLUE
                self.canvas.create_oval(px-4, py-4, px+4, py+4, fill=color, outline="white",
                                        width=2, tags=self.layer)
        tips = self.session.result.tips if self.session.result else self.seeds
        centers = getattr(f, "centers", ())
        if self.session.state == "select" and centers:
            tips = centers
        coords = [(ox+(u+.5)*sw/iw, oy+(v+.5)*sh/ih) for u, v in tips]
        radius = 15
        if len(coords) == 2:
            a, b = coords
            radius = min(15, max(5, round(.38*np.hypot(a[0]-b[0], a[1]-b[1]))))
            self.canvas.create_line(*a, *b, fill=TEAL, dash=(3, 3), width=2, tags=self.layer)
            mx, my = (a[0]+b[0])/2, (a[1]+b[1])/2
            self.canvas.create_oval(mx-4, my-4, mx+4, my+4, fill=TEAL, outline="white", width=2, tags=self.layer)
        for i, (px, py) in enumerate(coords):
            waiting = self.session.state == "select" and tips[i] not in self.seeds
            color = "#bc600c" if waiting else TEAL
            for line, width in (("white", 4), (color, 2)):
                self.canvas.create_oval(px-radius, py-radius, px+radius, py+radius,
                                        outline=line, width=width, tags=self.layer)
            sign = -1 if len(coords)==1 or px <= coords[1-i][0] else 1
            label = px + sign * 29
            self.box(label-10, py-11, 20, 22, color, radius=6)
            self.text(label, py, str(i+1), 13, "white", True, "center")

    def progress(self):
        s = self.session
        x, right = self.panel_left, self.panel_right
        w = right-x
        done, total = len(s.samples), len(s.plan)
        heading, bar, split, grid = (20, 38, 60, 78) if self.compact else (27, 56, 85, 107)
        self.text(x, self.top+heading, "采样进度", 17, bold=True)
        self.text(right, self.top+heading, f"{done:02} / {total:02}", 19, TEAL, True, "e", True)
        self.box(x, self.top+bar, w, 7, "#e5ebef", radius=4)
        if done:
            self.box(x, self.top+bar, w*done/total, 7, TEAL, radius=4)
        self.text(x, self.top+split, f"拟合  {min(s.fit_count, done)} / {s.fit_count}", 13, TEAL, True)
        self.text(right, self.top+split, f"独立验证  {max(0, done-s.fit_count)} / {total-s.fit_count}",
                  13, BLUE, True, "e")
        cols = 6 if total <= 30 else 10
        rows = (total+cols-1)//cols
        cell = (w+5)/cols
        grid_top = self.top+grid
        space = self.readings_top-grid_top-32
        # On short screens show the rows containing the current point at legible size.
        visible = min(rows, max(1, int(space//22)))
        first_row = max(0, s.index//cols-visible+1)
        ch = min(42, space/visible)
        for i in range(first_row*cols, min(total, (first_row+visible)*cols)):
            px, py = x+cell*(i%cols), grid_top+(i//cols-first_row)*ch
            accent = TEAL if i < s.fit_count else BLUE
            active = i == done
            shade = accent if i < done else ("#e5f6f1" if active else "#f0f4f6")
            self.box(px, py, cell-5, ch-5, shade, accent if active else "", 6)
            self.text(px+(cell-5)/2, py+(ch-5)/2, f"{i+1:02}", min(14, int(cell*.47)),
                      "white" if i < done else accent, True, "center", True)
        title = s.plan[s.index].name
        grid_end = grid_top+visible*ch
        limit = 10 if self.compact else 13
        self.text(x, grid_end+13, f"{s.index+1:02}   {title[:limit]}{'…' if len(title)>limit else ''}",
                  14, INK, True)
        if self.readings_top-grid_end > 65:
            self.text(x, grid_end+41, self.args.plan.name[:30], 12, MUTED)
        if self.readings_top-grid_end > 124:
            y = self.readings_top-55
            if s.report:
                rejected = len(s.report["rejected_fit_rows"])
                self.text(x, y, f"拟合剔除   {rejected} 点", 13, MUTED)
                worst = int(np.argmax(s.report["validation"]["errors_mm"])) + 1 + s.fit_count
                self.text(right, y, f"最大误差点   {worst:02}", 13, BLUE, anchor="e")
            else:
                window = s.stable.window
                span = window[-1].timestamp-window[0].timestamp if window else 0
                self.text(x, y, f"稳定观测   {len(window)} 帧", 13, MUTED)
                self.text(right, y, f"{span:.2f} / 0.35 s", 13, MUTED, anchor="e")
                self.box(x, y+18, w, 5, "#e5ebef", radius=2)
                if span:
                    self.box(x, y+18, w*min(1, span/.35, len(window)/6), 5, TEAL, radius=2)

    def readings(self):
        s = self.session
        if not self.live and s.report:
            m = s.report["validation"]
            return [("验证 P95", f"{m['p95_mm']:.2f} mm"),
                    ("验证最大误差", f"{m['max_mm']:.2f} mm"),
                    ("空间分布与朝向", "通过" if s.report["geometry_ok"] else "需调整")]
        r = s.result
        depth = spacing = score = "—"
        if r and r.ok:
            depth = f"{1000*r.points[:, 2].mean():.1f} mm"
            spacing = f"{1000*np.linalg.norm(r.points[0]-r.points[1]):.1f} mm"
            score = f"{r.confidence:.3f}"
        return [("中点深度", depth), ("指间距离", spacing), ("模板相似度", score)]

    def draw(self):
        if self.closing or self.image_rect is None:
            return
        self.layer = "dynamic"
        self.canvas.delete(self.layer)
        s, b = self.session, self.buttons
        self.draw_image()
        x, right = self.panel_left, self.panel_right
        color = ERROR if s.state in ("error", "failed") else TEAL
        label = self.hint or s.message
        if s.state == "select" and len(self.seeds) == 1:
            label = "已选第一个指尖，请点击另一个指尖"
        self.text(2*self.edge, self.bottom-self.caption//2, label, 13, ERROR if self.hint else color,
                  width=self.left-2*self.edge, justify="left")
        start = self.readings_top
        if not self.live:
            self.progress()
            text = {"paused": "继续", "running": "暂停", "passed": "查看报告", "failed": "查看报告"}.get(s.state, "开始")
            enabled = s.state in ("paused", "running", "ready", "passed", "failed")
            b["action"].configure(text=text, state="normal" if enabled else "disabled")
            b["folder"].configure(state="normal" if s.folder else "disabled")
            if self.replay:
                b["next"].configure(state="normal" if s.state=="select" else "disabled")
            self.box(x, start, right-x, 1, LINE, radius=0)
        else:
            self.text(x, self.top+22, "只读相机", 17, bold=True)
            self.text(x, self.top+44, "选择两个有纹理、深度有效的指尖位置。跟踪丢失时请重新选择。"
                      "此模式不保存样本。", 13, MUTED,
                      anchor="nw", width=right-x)
        line = 23 if self.compact else 29
        self.text(x, start+line-6, "跟踪状态" if self.live or not s.report else "验证结果", 15, bold=True)
        self.text(right, start+line-6, STATUS[s.state], 14, color, True, "e")
        for i, (key, value) in enumerate(self.readings()):
            self.text(x, start+(i+2)*line-4, key, 13, MUTED)
            self.text(right, start+(i+2)*line-4, value, 14, INK, True, "e")
        b["reset"].configure(state="disabled" if s.finished else "normal")

    def click(self, event):
        s = self.session
        if not self.mapping or s.state != "select":
            return
        x, y, sw, sh, iw, ih = self.mapping
        if not (x <= event.x < x+sw and y <= event.y < y+sh):
            return
        p = ((event.x-x)*iw/sw, (event.y-y)*ih/sh)
        if hasattr(s.frame, "centers"):
            # Only synthetic targets have click guides. Subsequent frames use
            # optical flow, without access to ground truth coordinates.
            nearest = min(s.frame.centers, key=lambda a: np.linalg.norm(np.subtract(a, p)))
            if nearest in self.seeds or np.linalg.norm(np.subtract(nearest, p)) > 16:
                self.hint = "请点击两个不同的橙色圆圈中心"
                self.draw()
                return
            p = nearest
        self.hint = ""
        self.seeds.append(p)
        if len(self.seeds) == 2:
            s.select(self.seeds)
            self.seeds = []
        self.draw()

    def action(self):
        try:
            if self.session.state in ("passed", "failed"):
                return self.results()
            if self.session.state == "running":
                self.session.pause()
            else:
                self.session.start()
        except (OSError, ValueError) as error:
            messagebox.showerror("无法开始", str(error), parent=self.root)
        self.draw()

    def reselect(self):
        self.seeds, self.hint = [], ""
        self.session.reselect()
        self.draw()

    def next_frame(self):
        self.seeds, self.hint = [], ""
        self.session.next_frame()
        self.draw()

    def restart(self, path=None):
        s = self.session
        if s.state == "running":
            s.pause()
        self.draw()
        if s.folder and not s.finished and not messagebox.askokcancel(
                "结束本轮采样？", "已保存的样本会保留。新一轮从第一个点位重新开始。", parent=self.root):
            return
        if self.closing:
            return
        path = path or self.args.plan
        try:
            self.session = Session(path, self.args.fit_count, self.args.replay)
        except (OSError, ValueError, cv2.error) as error:
            messagebox.showerror("未能载入点位", str(error), parent=self.root)
            return
        self.args.plan = path
        self.seeds, self.hint = [], ""
        self.layout()

    def open_file(self):
        self.session.pause()
        self.draw()
        name = filedialog.askopenfilename(title="选择虚拟示教器点位", filetypes=[("JSON", "*.json")],
                                          parent=self.root)
        if name and not self.closing:
            self.restart(Path(name))

    def results(self):
        s = self.session
        s.pause()
        self.draw()
        path = s.folder.resolve()
        win = tk.Toplevel(self.root, bg="white")
        win.title("BayHack   ·   标定记录")
        win.transient(self.root)
        win.bind("<Escape>", lambda event: win.destroy())
        win.bind("<Control-q>", self.close)
        win.grab_set()
        win.focus_set()
        actions = tk.Frame(win, bg=BG, padx=12, pady=6)
        actions.pack(fill="x")
        tk.Button(actions, text="关闭报告 Esc", command=win.destroy, fg=INK, bg="white",
                  font=(self.face, -14), relief="flat", padx=12, pady=4).pack(side="left")
        body = tk.Frame(win, bg="white", padx=22, pady=8)
        body.pack(fill="both", expand=True)
        def line(value, bold=False):
            tk.Label(body, text=value, anchor="w", bg="white", fg=INK, wraplength=480, justify="left",
                     font=(self.face, -16 if bold else -13, "bold" if bold else "normal")).pack(fill="x", pady=4)
        line("仿真报告 · 仅供演练" if s.synthetic else "录制回放报告", True)
        line(s.message)
        if s.report:
            rows = s.report["rejected_fit_rows"]
            line("拟合剔除点号   " + ("、".join(map(str, rows)) if rows else "无"))
            m = s.report["validation"]
            line(f"独立验证   P95 {m['p95_mm']:.2f} mm    最大 {m['max_mm']:.2f} mm", True)
            line("通过门槛为 P95 ≤ 6 mm，最大 ≤ 10 mm，空间分布和朝向合格。")
            table = tk.Frame(body)
            table.pack(fill="both", expand=True, pady=10)
            scroll = tk.Scrollbar(table)
            scroll.pack(side="right", fill="y")
            errors = tk.Listbox(table, width=52, height=min(3 if self.compact else 8, m["count"]), font=(self.face, -14),
                                fg=INK, relief="flat", bg=BG, yscrollcommand=scroll.set)
            errors.pack(fill="both", expand=True)
            scroll.config(command=errors.yview)
            for i, err in enumerate(m["errors_mm"], start=s.fit_count):
                errors.insert("end", f"  {i+1:02}     {err:6.2f} mm      {s.plan[i].name}")
        line("结果目录", True)
        line(str(path))
        line("   ".join(sorted(p.name for p in path.iterdir())) if path.is_dir() else "目录已移动")
        def copy():
            self.root.clipboard_clear()
            self.root.clipboard_append(str(path))
            button.configure(text="已复制")
        button = tk.Button(actions, text="复制目录路径", command=copy, bg=TEAL, fg="white",
                           font=(self.face, -14), relief="flat", padx=16, pady=4)
        button.pack(side="right")

    def help(self):
        if not self.live:
            self.session.pause()
            self.draw()
        intro = ("依次点击两个不同的橙色圆圈中心，按「开始」。" if not self.replay and not self.live
                 else "依次点击左右指尖固定纹理处，避开边缘、反光和背景。")
        if self.live:
            details = "仅查看跟踪和深度。画面丢失或选错时请重新选择两点。"
        else:
            details = (f"按文件顺序记录，前 {self.session.fit_count} 个拟合，其余独立验证。"
                       "每个姿态至少获得 6 组稳定读数，跨度达到 0.35 秒。"
                       "跟踪中断后，重新选点再按「开始」。已存点位保留。\n\n"
                       "仿真报告不适用于真机。验证 P95 须不超过 6 mm，最大误差不超过 10 mm，"
                       "并满足空间覆盖和朝向要求。")
            if self.replay:
                details += "\n\n录制暂停选点时可以按「下一帧」查看后续图像。"
        messagebox.showinfo("使用说明", intro+"\n\n"+details+"\n\n主窗口按 Esc 退出，已保存的样本会保留。",
                            parent=self.root)

    def tick(self):
        self.timer = None
        if self.closing or self.exit_signal:
            return
        s = self.session
        delay = 45
        if not s.finished and (self.live or s.state == "running"):
            start = time.monotonic()
            previous = s.frame
            s.step()
            if s.frame is None:
                self.seeds = []
            if not self.live and s.finished:
                print(s.message, s.folder, flush=True)
            self.draw()
            interval = .015 if self.live else min(.12, s.frame.timestamp-previous.timestamp)
            delay = max(1, round(1000 * (interval-(time.monotonic()-start))))
        if not self.closing:
            self.timer = self.root.after(delay, self.tick)

    def request_signal(self, signum, frame):
        # Never call Tk or interrupt a frame/sample write from a signal handler.
        if signum == getattr(signal, "SIGTSTP", None):
            self.pause_requested = True
        else:
            self.exit_signal = signum

    def poll_signals(self):
        # Independent of the frame callback, including while paused or showing a report.
        self.signal_timer = None
        if self.exit_signal:
            self.close()
            return
        self.signal_timer = self.root.after(60, self.poll_signals)
        if self.pause_requested:
            self.pause_requested = False
            if not self.live:
                self.session.pause()
                self.draw()
            print("Ctrl+Z 不挂起标定窗口。要退出请按终端 Ctrl+C 或窗口 Esc。", flush=True)

    def close(self, event=None):
        if self.closing:
            return
        self.closing = True
        for timer in (self.timer, self.signal_timer):
            if timer is not None:
                self.root.after_cancel(timer)
        self.timer = self.signal_timer = None
        self.root.destroy()

    def run(self):
        with ExitStack() as cleanup:
            signals = [signal.SIGINT, signal.SIGTERM]
            if hasattr(signal, "SIGTSTP"):
                signals.append(signal.SIGTSTP)
            for sig in signals:
                previous = signal.signal(sig, self.request_signal)
                cleanup.callback(signal.signal, sig, previous)
            cleanup.callback(self.close)
            print("点击左上角「退出」、在主窗口按 Esc 或在终端按 Ctrl+C 退出标定。", flush=True)
            self.signal_timer = self.root.after(60, self.poll_signals)
            self.root.mainloop()
        return 128 + self.exit_signal if self.exit_signal else 0


def show(session, args):
    try:
        root = tk.Tk()
    except tk.TclError as error:
        raise RuntimeError("图形界面需要桌面显示。无桌面时可用 --check 运行离线仿真") from error
    return CalibrationWindow(root, session, args).run()
