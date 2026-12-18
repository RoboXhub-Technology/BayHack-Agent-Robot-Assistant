"""Local-only palm interaction with a simulated arm. No robot transport."""
import argparse
from contextlib import ExitStack, closing, contextmanager
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import sys
import threading
import time
import webbrowser

from .orbbec import add_orbbec_selection, capture_slot

PACKAGE = Path(__file__).resolve().parent
UI = PACKAGE / "stage_ui"
PLAN = PACKAGE.parent / "examples/b601-virtual-teach-24.json"
MODEL = PACKAGE.parent / ".runtime/hand-models/hand_landmarker.task"


def render(camera=False, *, color_only=False, desk=None):
    """Build the same local UI for file:// and the loopback camera preview."""
    plan = json.loads(PLAN.read_bytes())["points"]
    replay = json.loads((UI / "simulation.json").read_bytes())
    digest = sha256(json.dumps(plan, sort_keys=True).encode()).hexdigest()
    if (replay["synthetic"] is not True or replay["plan_sha256"] != digest or
            len(plan) != len(replay["samples"]) or len(plan) != 24):
        raise ValueError("仿真回放与 24 点示教文件不匹配")
    data = json.dumps(dict(plan=plan, replay=replay, camera=camera, colorOnly=color_only, desk=desk), allow_nan=False)
    scripts = [PACKAGE / "teach_ui" / name for name in ("kinematics.js", "mesh.js", "scene.js")]
    scripts.extend(UI / name for name in ("palm.js", "replay.js", "game.js", "live.js", "desk.js", "app.js"))
    content = (UI / "index.html").read_text(encoding="utf-8")
    return (content.replace("@CONNECT@", "'self'" if camera else "'none'")
            .replace("/*STYLE*/", (UI / "style.css").read_text(encoding="utf-8"))
            .replace("<!--DATA-->", data.replace("<", r"\u003c"))
            .replace("<!--SCRIPTS-->", "\n".join(
                f"<script>\n{p.read_text(encoding='utf-8')}\n</script>" for p in scripts))).encode("utf-8")


class Frames:
    """One latest packet, never a backlog or an image file."""

    def __init__(self):
        self.latest = None
        self.error = None
        self.stop = threading.Event()
        self.desk = None
        self.window = None

    def viewing(self, active):
        # Permit camera-only logging while the visible page is requesting new images.
        now = int(time.monotonic() * 1000)
        previous = self.window
        start = previous[0] if previous and now <= previous[1] else now
        self.window = (start, now + 350) if active else None

    def recording(self, stamp):
        window = self.window
        return bool(window and window[0] <= stamp <= window[1] and not self.stop.is_set())

    def collect(self, source):
        try:
            with closing(source) as stream:
                for packet in stream:
                    if self.stop.is_set():
                        return
                    self.latest = (packet["ms"], packet["id"],
                                   json.dumps(packet, allow_nan=False).encode())
            if not self.stop.is_set():
                self.error = "相机流已结束"
        except Exception as exc:
            self.error = f"{type(exc).__name__} {exc}"

    def read(self, previous):
        latest = self.latest
        if self.error:
            return 503, json.dumps({"error": self.error}).encode()
        if latest is None:
            return 204, b""
        stamp, frame_id, data = latest
        if not 0 <= time.monotonic() * 1000 - stamp <= 400:
            return 204, b""
        if str(frame_id) == previous:
            return 204, b""
        return 200, data


@contextmanager
def preview(frames, *, color_only=False):
    page = render(camera=True, color_only=color_only, desk=frames.desk)
    root = "/" + secrets.token_urlsafe(24) + "/"

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"  # Reuse the local connection between frames.
        disable_nagle_algorithm = True  # Do not delay the JPEG after sending the headers.
        timeout = 3

        def log_message(self, *_):
            pass  # Keep the temporary path out of access logs.

        def do_GET(self):
            if self.headers.get("Host") != f"127.0.0.1:{self.server.server_port}":
                self.send_error(403)
                return
            if self.path == root:
                status, mime, body = 200, "text/html", page
            elif self.path == root + "frame":
                if frames.desk:
                    frames.viewing(self.headers.get("X-Desk-Sample") == "1")
                status, body = frames.read(self.headers.get("X-Last-Frame"))
                mime = "application/json"
            else:
                self.send_error(404)
                return
            self.send_response(status)
            self.send_header("Content-Type", mime + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            if self.path == root + "frame" and status == 200:
                # Same monotonic clock as ms and hand_ms, including time spent waiting for a poll.
                self.send_header("X-Preview-Ms", str(int(time.monotonic() * 1000)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Referrer-Policy", "no-referrer")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (ConnectionError, TimeoutError):
                pass

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        server.timeout = .25
        yield server, f"http://127.0.0.1:{server.server_port}{root}"


def show(url, no_open):
    print(url, flush=True)
    if not no_open:
        try:
            if webbrowser.open(url):
                return
        except (OSError, webbrowser.Error):
            pass
        print("请在本机浏览器打开上面的地址。", flush=True)


def live(args):
    from .stage_camera import camera_packets

    if not args.model.is_file():
        raise ValueError(f"缺少 {args.model}，请先运行 bash scripts/jetson.sh hand-setup")
    frames = Frames()
    with capture_slot(), ExitStack() as stack:
        desk = None
        if args.desk:
            from .desk import DeskSession
            from .desk_log import DeskLog
            settings = dict(count=args.count, lift_mm=args.lift_mm, tolerance_mm=args.tolerance_mm)
            log = stack.enter_context(DeskLog(args.out, **settings))
            desk = DeskSession(log, **settings)
            frames.desk = {**desk.snapshot(), "file": log.path.name}
            print(f"只采集相机数据，不连接机械臂。记录文件 {log.path}")
            print("在隔离区外固定相机，清空画面中央桌面，点击网页「采空桌」或按 S。完成后在终端按 Ctrl+C。")
        else:
            print("相机仅在本机预览，机械臂为仿真。结束后在此终端按 Ctrl+C 释放相机。")
        server, url = stack.enter_context(preview(frames, color_only=args.color_only))
        packets = camera_packets(args.model, frames.stop, serial=args.orbbec_serial, ip=args.orbbec_ip,
                                 color_only=args.color_only, desk=desk, recording=frames.recording)
        worker = threading.Thread(target=frames.collect, args=(packets,), daemon=True)
        if args.color_only:
            print("仅开启彩色流，使用二维命中判定，无深度数据。")
        worker.start()
        try:
            show(url, args.no_open)
            started = time.monotonic()
            while not frames.error:
                server.handle_request()
                last = started if frames.latest is None else frames.latest[0] / 1000
                if time.monotonic() - last > (20 if frames.latest is None else 10):
                    hint = ("请检查相机占用和 USB 连接。" if args.color_only or args.desk else
                            "可用 python3 -m bayhack.stage --camera --color-only 排查彩深同步问题。")
                    raise ValueError("持续缺少新鲜画面。" + hint)
            raise ValueError(frames.error)
        finally:
            frames.stop.set()
            worker.join(timeout=4)
            if worker.is_alive():
                print("相机线程尚未退出，请确认设备已释放。", file=sys.stderr)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m bayhack.stage", allow_abbrev=False,
                                     description="比赛演示，机械臂仅仿真。默认生成离线单文件。")
    parser.add_argument("--camera", action="store_true", help="用本机 Orbbec 和 MediaPipe 识别手掌")
    parser.add_argument("--desk", action="store_true", help="只用 RGB-D 采集真实掌心和自主抬腕样本，无需机械臂")
    parser.add_argument("--out", type=Path, help="桌面采样新 JSON 文件，默认 runs/desk-时间.json")
    parser.add_argument("--count", type=int, help="桌面采样掌心点数 1 到 9，默认 5")
    parser.add_argument("--lift-mm", type=float, help="自主抬腕目标增量，默认 50 mm")
    parser.add_argument("--tolerance-mm", type=float, help="掌心深度与抬腕高度容差，默认 10 mm")
    parser.add_argument("--color-only", action="store_true", help="只开彩色流，避免等待深度帧，仅用于二维演示")
    parser.add_argument("--model", type=Path, default=MODEL, help="Hand Landmarker 模型")
    parser.add_argument("--no-open", action="store_true", help="打印地址，不启动浏览器")
    add_orbbec_selection(parser.add_mutually_exclusive_group())
    args = parser.parse_args(argv)
    if args.desk:
        args.camera = True
        if args.color_only:
            parser.error("--desk 需要深度图，不能配合 --color-only")
        args.count = 5 if args.count is None else args.count
        args.lift_mm = 50 if args.lift_mm is None else args.lift_mm
        args.tolerance_mm = 10 if args.tolerance_mm is None else args.tolerance_mm
        if not (1 <= args.count <= 9 and 20 <= args.lift_mm <= 200 and
                1 <= args.tolerance_mm <= min(40, args.lift_mm/2)):
            parser.error("需要 1–9 个点，抬腕 20–200 mm，容差 1–40 mm 且不超过抬升量的一半")
    elif any(x is not None for x in (args.out, args.count, args.lift_mm, args.tolerance_mm)):
        parser.error("采样设置需要 --desk")
    if not args.camera and (args.color_only or args.orbbec_ip or args.orbbec_serial or args.model != MODEL):
        parser.error("实拍选项需要 --camera")
    try:
        if args.camera:
            live(args)
        else:
            path = PACKAGE.parent / "runs/bayhack-demo.html"
            path.parent.mkdir(exist_ok=True)
            data = render()
            if path.exists() and path.read_bytes() != data:
                # Preserve modified or older pages when regenerating the demo.
                path = path.with_name("bayhack-demo-" + sha256(data).hexdigest()[:10] + ".html")
            if path.exists():
                if path.read_bytes() != data:
                    raise ValueError(f"文件已存在且内容不同，请移开 {path}")
            else:
                with path.open("xb") as page:
                    page.write(data)
            show(path.as_uri(), args.no_open)
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError) as error:
        print(f"演示未启动或已中断，{error}", file=sys.stderr)
        if args.camera:
            print("可用 python3 -m bayhack.stage 直接打开离线仿真。", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
