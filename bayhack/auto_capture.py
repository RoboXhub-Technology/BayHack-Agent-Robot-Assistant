"""Attended B601-RS RGB-D sampling, separate from read-only handeye capture."""
import argparse
from contextlib import ExitStack, contextmanager
import json
from pathlib import Path
import signal
import sys
import time

import cv2
import numpy as np

from .calibration_plan import fk
from .calibration_session import load_plan, matches
from .calibration_sim import Simulator
from .handeye import save_json, solve
from .rgbd import MAX_FRAME_AGE_S, Frame, LatestRgbdFrames, RgbdCamera
from .robot_tf import RobotTF
from .rs import operator_lock, require
from .rs_guard import require_unlocked
from .rs_ros import Driver
from .sequence_arm import ActionPort, SequenceArm
from .sequence_capture import CaptureSequence
from .sequence_draft import build_draft, summarize
from .sequence_plan import SITE_PLAN, draft_digest, load_site, read_route_file, validate_route


class Window:
    def __init__(self, seq):
        self.seq = seq
        self.title = "BayHack | " + ("SIMULATION" if seq.data["synthetic"] else "REAL ARM - EMPTY GRIPPER ONLY")
        self.image = None

    def __enter__(self):
        cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.title, 720, 420)
        cv2.setMouseCallback(self.title, self.click)
        splash = np.zeros((420, 720, 3), dtype=np.uint8)
        cv2.putText(splash, "Waiting for RGB-D and robot feedback  |  Q / Esc to exit",
                    (30, 200), cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(self.title, splash)
        return self

    def __exit__(self, *_):
        try:
            cv2.destroyWindow(self.title)
        except cv2.error:
            pass  # The window manager may already have destroyed it.

    def click(self, event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and self.image is not None:
            self.seq.click((x, y))

    def key(self):
        key = cv2.waitKey(1) & 255
        if key in (27, ord("q")) or cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE) < 1:
            raise KeyboardInterrupt
        if key == ord("r"):
            self.seq.reset()
        return key

    def display(self, frame, now, guides=()):
        if frame is not None:
            self.image = frame.bgr
        if self.image is None:
            return
        view = self.image.copy()
        s = self.seq
        if s.state != "fold":
            for xy in guides if s.state == "select" else ():
                cv2.circle(view, xy, 11, (0, 170, 255), 2)
            for x, y in (s.result.tips if s.result else s.tips):
                cv2.circle(view, (round(x), round(y)), 5, (120, 255, 40), 2)
        countdown = f"  {max(0., s.deadline-now):.1f}s" if s.deadline is not None else ""
        heading = (f"{s.state.upper()}  samples {len(s.samples)}/{len(s.route.points)}"
                   f"  segment {s.index}/{len(s.path)-1}{countdown}")
        controls = "S: run + CLOSE + FOLD   R: reset   Q: exit" if s.deadline is None else "Q/Esc: cancel | NOT E-STOP"
        for y, line in enumerate((heading, s.notice, controls), 1):
            for color, thickness in (((0, 0, 0), 4), ((30, 230, 255), 1)):
                cv2.putText(view, line, (12, y*24), cv2.FONT_HERSHEY_SIMPLEX, .58, color, thickness, cv2.LINE_AA)
        cv2.imshow(self.title, view)


def check_dispatch(now, tick, old_deadline, frame, folding):
    """Recheck the original deadline and image age after I/O and UI work."""
    require(old_deadline is not None and now < old_deadline, "落盘或发令前已超过本阶段 10 秒")
    require(0 <= now-tick <= MAX_FRAME_AGE_S, "发令前状态已过期")
    if not folding:
        require(frame is not None and 0 <= now-frame.received_at <= MAX_FRAME_AGE_S,
                "发令前彩深图像已过期")


def simulated_route(points, fit_count):
    draft = build_draft(points, fit_count, "can0", "VIRTUAL-B601", official_fold=True)
    return validate_route(draft, "can0")


def register(draft_path, channel):
    """Record the operator's acceptance of an exact local route. Never touch ROS."""
    data = read_route_file(draft_path)
    require(data["commissioned"] is False, "仅接受未登记的完整工位草案")
    route = validate_route(data, channel)
    require(sys.stdin.isatty() and sys.stderr.isatty(), "验收登记需要现场交互终端")
    require(not SITE_PLAN.exists(), f"已有工位文件 {SITE_PLAN}，不会覆盖")
    digest = draft_digest(data)
    print(f"工位 {channel} / {route.camera_serial}，首点 {route.points[0].name} {route.points[0].q}，"
          f"{len(route.points)} 个采样点，含闭爪和折叠共 {len(route.all_points)-1} 段。")
    token = f"ACCEPT-{digest[:12]}"
    print("仅限负责现场验收的人员。确认已逐段验收本文件中的实际路径、分段时长、空载闭爪与折叠，"
          f"且已验收独立防坠、急停、人员隔离联锁后输入 {token}。否则直接回车放弃。", file=sys.stderr)
    require(input() == token, "未登记工位路径")
    with operator_lock():
        save_json(SITE_PLAN, {**data, "commissioned": True, "accepted_sha256": digest})
    print(f"已登记 {SITE_PLAN}。没有发出运动指令，也没有解除任何动作锁。")


def simulate(args):
    route = simulated_route(load_plan(args.plan, args.fit_count), args.fit_count)
    sim = Simulator(route.all_points, tracking_count=route.fold_start)
    seq = CaptureSequence(route, sim.camera, sim.profile, args.out, synthetic=True)
    with ExitStack() as stack:
        window = None if args.check else stack.enter_context(Window(seq))
        if args.check:
            stack.callback(cv2.setNumThreads, cv2.getNumThreads())
            cv2.setNumThreads(1)
        first = True
        while seq.state != "done":
            f = sim.read()
            now = f.timestamp
            frame = Frame(f.bgr, f.depth_m, round(now*1e6), now, now)
            if args.check and first:
                for xy in f.centers:
                    seq.click(xy)
            next_index = seq.step(now, frame, (f.stamp_ns, f.transform), not f.moving)
            if window:
                window.display(frame, now, f.centers)
                start = window.key() == ord("s")
            else:
                start = first
            if start and seq.state == "ready":
                seq.start(now)
            elif args.check and first:
                raise ValueError("合成指尖无法锁定")
            if next_index is not None:
                sim.advance(next_index)
            first = False
        seq.finish(route.all_points[-1].q)
    return seq


@contextmanager
def interrupts():
    # A suspended operator process cannot monitor an outstanding goal.
    def interrupt(*_):
        raise KeyboardInterrupt
    with ExitStack() as cleanup:
        for name in ("SIGTERM", "SIGTSTP"):
            if hasattr(signal, name):
                sig = getattr(signal, name)
                previous = signal.signal(sig, interrupt)
                cleanup.callback(signal.signal, sig, previous)
        yield


def live(args):
    route = load_site(SITE_PLAN, args.channel)
    execute = args.command == "run"
    if execute:
        require(args.execute and sys.stdin.isatty() and sys.stderr.isatty(), "真实运动须在工位交互终端显式确认")
    with interrupts(), operator_lock(), ExitStack() as stack:
        require_unlocked()
        camera = stack.enter_context(RgbdCamera(serial=route.camera_serial))
        require(camera.profile["serial"] == route.camera_serial, "实际相机与工位序列号不匹配")
        frames = stack.enter_context(LatestRgbdFrames(camera.read))
        driver = stack.enter_context(Driver())
        tf = stack.enter_context(RobotTF("base_link", "gripper_end", node=driver.node))
        # On abort, request cancellation before destroying the window, stopping
        # ROS, waiting for the frame reader or shutting down the camera SDK.
        if execute:
            seq = CaptureSequence(route, camera.camera, camera.profile, args.out)
            window = stack.enter_context(Window(seq))
        arm = stack.enter_context(SequenceArm(driver, route))
        if not execute:
            deadline = time.monotonic()+10
            while time.monotonic() < deadline:
                frame = frames.read()
                ready = arm.poll()
                transform = tf.lookup(frame.host_epoch_s if frame else None)
                if (ready and frame and frame.host_epoch_s is not None and transform
                        and matches(transform[1], fk(route.points[0].q))):
                    print(f"只读预检通过，{route.channel}，{route.camera_serial}，首点 {route.points[0].name}。"
                          "未测试轨迹、遮挡或硬件防护。")
                    return
            raise ValueError("首点未停稳或彩深与实测 TF 未同步")
        arm.port = ActionPort(driver)
        print(f"真机 {route.channel} / {route.camera_serial}，首点 {route.points[0].name}，"
              f"{len(route.points)} 个采样点，含收尾共 {len(seq.path)-1} 段。"
              "确认工位隔离、空载、路径和急停后，点击两指尖，在画面按 s 授权本轮全程运动、闭爪和折叠。"
              "q/Esc 请求取消，不能替代急停。", flush=True)
        first_frame_deadline = time.monotonic()+10
        while seq.state != "done":
            frame = frames.read()
            ready = arm.poll()
            transform = tf.lookup(frame.host_epoch_s if frame else None)
            previous, deadline = seq.state, seq.deadline
            key = window.key()
            now = time.monotonic()
            require(window.image is not None or frame is not None or now < first_frame_deadline,
                    "10 秒内未收到首帧")
            next_index = seq.step(now, frame, transform, arm.holding, send_ready=ready)
            if key == ord("s") and previous == "ready" and seq.state == "ready":
                if seq.can_start:
                    arm.arm()
                    seq.start(now)
                else:
                    print("尚未确认首点停稳和同步彩深，请核对反馈。未启动。", flush=True)
            window.display(frame, now)
            if next_index is not None:
                # Process a close/cancel event queued during tracking or disk I/O.
                window.key()
                check_dispatch(time.monotonic(), now, deadline, frame, previous == "fold")
                arm.send_next(next_index)
        seq.finish(arm.finish())
    return seq


def report(seq):
    print(f"已完成 {len(seq.samples)} 个样本及折叠复核，{seq.out}", flush=True)
    solution = solve(seq.data)
    simulated = seq.data["synthetic"]
    target = report_path(seq.out, simulated)
    if simulated:
        save_json(target, {"format": "bayhack.virtual-calibration", "synthetic": True, "report": solution})
    else:
        save_json(target, solution)
    print(f"{'仿真' if simulated else '现场'}独立验证通过={solution['validation_passed']}，"
          f"P95 {solution['validation']['p95_mm']:.2f} mm，{target}")
    return 0 if solution["validation_passed"] else 3


def report_path(out, simulated):
    return out.with_name(out.stem + ("-simulation.json" if simulated else "-calibration.json"))


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    commands = cli.add_subparsers(dest="command", required=True)
    for name in ("draft", "simulate", "register", "preflight", "run"):
        op = commands.add_parser(name, allow_abbrev=False)
        if name in ("draft", "simulate"):
            op.add_argument("--plan", type=Path, required=True)
            op.add_argument("--fit-count", type=int, default=18)
        if name in ("draft", "simulate", "run"):
            op.add_argument("--out", type=Path, required=True)
        if name == "register":
            op.add_argument("--draft", type=Path, required=True)
        if name != "simulate":
            op.add_argument("--channel", required=True)
        if name == "draft":
            op.add_argument("--camera-serial", required=True)
            op.add_argument("--official-fold", action="store_true")
        if name == "simulate":
            op.add_argument("--check", action="store_true")
        if name == "run":
            op.add_argument("--execute", action="store_true", required=True)
    args = cli.parse_args(argv)
    try:
        if args.command == "draft":
            points = load_plan(args.plan, args.fit_count)
            draft = build_draft(points, args.fit_count, args.channel, args.camera_serial,
                                official_fold=args.official_fold)
            save_json(args.out, draft)
            print("仅供验收，不能直接执行。", args.out)
            print(json.dumps(summarize(draft), indent=2))
            return 0
        if args.command == "register":
            register(args.draft, args.channel)
            return 0
        if args.command == "preflight":
            live(args)
            return 0
        for path in (args.out, report_path(args.out, args.command == "simulate")):
            require(not path.exists(), f"文件已存在，请另取文件名 {path}")
        seq = simulate(args) if args.command == "simulate" else live(args)
        return report(seq)
    except KeyboardInterrupt:
        print("已请求中止。真机请现场确认控制器、机械臂和夹爪状态。", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"无法继续，{type(error).__name__} {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
