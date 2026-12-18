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
from .fold_observation import format_observation, observe_fold
from .handeye import save_json, solve
from .rgbd import MAX_FRAME_AGE_S, Frame, LatestRgbdFrames, RgbdCamera
from .robot_tf import RobotTF
from .rs import operator_lock, require
from .rs_guard import require_unlocked
from .rs_ros import Driver
from .sequence_arm import ActionPort, SequenceArm
from .sequence_capture import CaptureSequence
from .sequence_draft import build_draft, summarize, with_approach
from .sequence_plan import SITE_PLAN, draft_digest, load_site, read_route_file, validate_route, validate_site


class Window:
    GUIDE_RADIUS = 11

    def __init__(self, seq):
        self.seq = seq
        self.title = "BayHack | " + ("SIMULATION" if seq.data["synthetic"] else "REAL ARM - EMPTY GRIPPER ONLY")
        self.image = None
        self.guides = ()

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
        s = self.seq
        if event != cv2.EVENT_LBUTTONDOWN or self.image is None or s.state != "select":
            return
        if not s.data["synthetic"]:
            s.click((x, y))
            return
        # Only the initial synthetic selection has a known marker. Do not feed
        # any simulated locations to tracking once the pair has been selected.
        hits = [(u, v) for u, v in self.guides if (x-u)**2 + (y-v)**2 <= self.GUIDE_RADIUS**2]
        if len(hits) != 1 or hits[0] in s.tips:
            s.notice = "Click inside the other orange ring" if s.tips else "Click inside an orange ring"
            return
        s.click(hits[0])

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
        self.guides = guides if s.data["synthetic"] and s.state == "select" else ()
        if s.state not in ("fold", "done"):
            for xy in self.guides:
                cv2.circle(view, xy, self.GUIDE_RADIUS, (0, 170, 255), 2)
            for x, y in (s.result.tips if s.result else s.tips):
                cv2.circle(view, (round(x), round(y)), 5, (120, 255, 40), 2)
        countdown = f"  {max(0., s.deadline-now):.1f}s" if s.deadline is not None else ""
        heading = (f"{s.state.upper()}  samples {len(s.samples)}/{len(s.route.points)}"
                   f"  segment {s.index}/{len(s.path)-1}{countdown}")
        if s.state == "parked":
            controls = "Q / Esc: exit"
        elif s.state in ("select", "ready"):
            controls = ("Includes closing + folding   " if s.can_start else "") + "R: reset   Q: exit"
        else:
            controls = "Q/Esc: cancel | NOT E-STOP"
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


def simulated_route(points, fit_count, *, from_fold=False):
    draft = build_draft(points, fit_count, "can0", "VIRTUAL-B601", official_fold=True, from_fold=from_fold)
    return validate_route(draft, "can0")


def existing_draft(channel):
    """Keep the original sampling and folding route intact when adding approach."""
    data = read_route_file(SITE_PLAN)
    route = validate_site(data, channel)
    require(not route.approach, "工位已经包含展开路径，不重复添加")
    data.pop("accepted_sha256")
    return {**data, "commissioned": False}


def register(draft_path, channel, *, upgrade=False):
    """Record the operator's acceptance of an exact local route. Never touch ROS."""
    data = read_route_file(draft_path)
    require(data["commissioned"] is False, "仅接受未登记的完整工位草案")
    route = validate_route(data, channel)
    require(sys.stdin.isatty() and sys.stderr.isatty(), "验收登记需要现场交互终端")
    if upgrade:
        require(route.approach, "升级只允许增加从闭爪折叠位到首个采样点的路径")
        base = {k: v for k, v in data.items() if k != "approach"}
        require(draft_digest(base) == draft_digest(existing_draft(channel)), "升级不能更改已登记的采样或收尾路径")
    else:
        require(not SITE_PLAN.exists(), f"已有工位文件 {SITE_PLAN}，不会覆盖")
    digest = draft_digest(data)
    print(f"工位 {channel} / {route.camera_serial}，起点 {route.all_points[0].name}，"
          f"展开 {route.sample_start} 段，第一采样点 {route.points[0].name} {route.points[0].q}，"
          f"{len(route.points)} 个采样点，含闭爪和折叠共 {len(route.all_points)-1} 段。", flush=True)
    token = f"ACCEPT-{digest[:12]}"
    print("仅限负责现场验收的人员。确认已逐段验收本文件中的实际路径、分段时长、展开、空载开合爪与折叠，"
          f"且已验收独立防坠、急停、人员隔离联锁后输入 {token}。否则直接回车放弃。", file=sys.stderr)
    require(input() == token, "未登记工位路径")
    with operator_lock():
        if upgrade:
            previous = read_route_file(SITE_PLAN)
            validate_site(previous, channel)
            require(draft_digest(previous) == draft_digest(base), "登记期间工位内容已改变，停止升级")
            backup = SITE_PLAN.with_suffix(".before-approach.json")
            if backup.exists():
                require(read_route_file(backup) == previous, f"已有不同的备份，不覆盖 {backup}")
            else:
                save_json(backup, previous)
            print(f"已保留原工位文件 {backup}")
        save_json(SITE_PLAN, {**data, "commissioned": True, "accepted_sha256": digest}, replace=upgrade)
    print(f"已登记 {SITE_PLAN}。没有发出运动指令，也没有解除任何动作锁。")


def simulate(args):
    route = simulated_route(load_plan(args.plan, args.fit_count), args.fit_count, from_fold=args.from_fold)
    sim = Simulator(route.all_points, tracking_count=route.fold_start, tracking_start=route.sample_start)
    seq = CaptureSequence(route, sim.camera, sim.profile, args.out, synthetic=True)
    with ExitStack() as stack:
        window = None if args.check else stack.enter_context(Window(seq))
        if args.check:
            stack.callback(cv2.setNumThreads, cv2.getNumThreads())
            cv2.setNumThreads(1)
        seeded = False
        while seq.state != "done":
            f = sim.read()
            now = f.timestamp
            frame = Frame(f.bgr, f.depth_m, round(now*1e6), now, now)
            if args.check and not seeded and seq.state == "select":
                for xy in f.centers:
                    seq.click(xy)
                seeded = True
            next_index = seq.step(now, frame, (f.stamp_ns, f.transform), not f.moving)
            if window:
                window.display(frame, now, f.centers)
                key = window.key()
            else:
                key = ord("a") if seq.state == "parked" else ord("s")
            if key == ord("a") and seq.can_unfold:
                next_index = seq.unfold(now)
            elif key == ord("s") and seq.state == "ready" and seq.can_start:
                seq.start(now)
            elif args.check and seeded and seq.state == "select":
                raise ValueError("合成指尖无法锁定")
            if next_index is not None:
                sim.advance(next_index)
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
    start = route.all_points[0]
    if route.sample_start:
        print(f"启动姿态为闭爪折叠位，展开 {route.sample_start} 段后到达首采点 {route.points[0].name}。", flush=True)
    else:
        print(f"当前登记路径从「{start.name}」开始，不含自动展开。可用 add-approach 生成待验收草案。", flush=True)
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
                        and matches(transform[1], fk(start.q))):
                    print(f"只读预检通过，{route.channel}，{route.camera_serial}，起点 {start.name}。"
                          "未测试轨迹、遮挡或硬件防护。")
                    return
            raise ValueError("首点未停稳或彩深与实测 TF 未同步")
        arm.port = ActionPort(driver)
        print(f"真机 {route.channel} / {route.camera_serial}，起点 {start.name}，"
              f"{len(route.points)} 个采样点，含收尾共 {len(seq.path)-1} 段。"
              "确认工位隔离、空载、路径和急停。"
              "q/Esc 请求取消，不能替代急停。", flush=True)
        if route.sample_start:
            print("画面提示就绪后按 a 授权自动展开和张爪，停稳前不采样。", flush=True)
        print("在首采点点击两指尖，按 s 授权整轮采样、闭爪和折叠。", flush=True)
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
            if key == ord("a") and previous == "parked":
                if seq.can_unfold:
                    next_index = seq.unfold(now)
                    deadline = seq.deadline
                    arm.arm()
                else:
                    print("尚未确认闭爪折叠位、停稳和同步彩深。未展开。", flush=True)
            elif key == ord("s") and previous == "ready" and seq.state == "ready":
                if seq.can_start:
                    if route.sample_start:
                        arm.begin_sampling()
                    else:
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


def observe(args):
    """Keep observation independent of camera, action clients and command locks."""
    if args.out is not None:
        require(not args.out.exists(), f"文件已存在，请另取文件名 {args.out}")
        require(not args.out.resolve().is_relative_to(SITE_PLAN.parent.resolve()), "不能将观测报告写入工位配置目录")
    route = load_site(SITE_PLAN, args.channel) if SITE_PLAN.exists() else None
    print(f"只读观察 {args.seconds} 秒，期间请勿触碰机械臂和夹爪或发送运动指令。", flush=True)
    with Driver() as driver:
        report = observe_fold(driver, args.channel, args.seconds, route)
    print(format_observation(report))
    if args.out is not None:
        save_json(args.out, report)
        print(f"观测报告已保存到 {args.out}")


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
    for name in ("draft", "simulate", "add-approach", "register", "observe-fold", "preflight", "run"):
        op = commands.add_parser(name, allow_abbrev=False)
        if name in ("draft", "simulate"):
            op.add_argument("--plan", type=Path, required=True)
            op.add_argument("--fit-count", type=int, default=18)
            op.add_argument("--from-fold", action="store_true", help="从闭爪折叠位分段展开，再张爪到采样开度")
        if name in ("draft", "simulate", "run", "add-approach"):
            op.add_argument("--out", type=Path, required=True)
        if name == "register":
            op.add_argument("--draft", type=Path, required=True)
            op.add_argument("--upgrade", action="store_true", help="仅允许为已有路径新增经过现场验收的展开段")
        if name == "observe-fold":
            op.add_argument("--seconds", type=int, choices=range(1, 31), default=5, metavar="1-30")
            op.add_argument("--out", type=Path, help="可选，只保存统计报告，不更新工位文件")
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
        if args.command in ("draft", "add-approach"):
            if args.command == "add-approach":
                draft = with_approach(existing_draft(args.channel))
                validate_route(draft, args.channel)
            else:
                points = load_plan(args.plan, args.fit_count)
                draft = build_draft(points, args.fit_count, args.channel, args.camera_serial,
                                    official_fold=args.official_fold, from_fold=args.from_fold)
            save_json(args.out, draft)
            print("仅供验收，不能直接执行。", args.out)
            print(json.dumps(summarize(draft), indent=2))
            return 0
        if args.command == "register":
            register(args.draft, args.channel, upgrade=args.upgrade)
            return 0
        if args.command == "observe-fold":
            observe(args)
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
        if args.command == "preflight" and "展开前折叠位复检未通过" in str(error):
            print(f"可单独只读观测，python -m bayhack.auto_capture observe-fold --channel {args.channel}",
                  file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
