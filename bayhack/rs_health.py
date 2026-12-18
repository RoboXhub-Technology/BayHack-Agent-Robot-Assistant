"""B601-RS 七路电机监测、故障记录与离线演示。只接收 CAN 反馈，不控制机械臂。"""
import argparse
import math
from pathlib import Path
import re
import sys
import time

from .motor_health import HealthGuard, POST_S, Recorder, STOP_C, new_directory, save_report
from .rs import MOTORS, SITE, operator_lock, require
from .rs_can_feedback import Feedback, POSITION_STEP_RAD, TORQUE_SCALE_NM


def demo(scenario):
    """Run the same analyser on deterministic, deliberately accelerated signals."""
    recorder = Recorder("DEMO", 0., synthetic=True)
    for step in range(1501):
        t = step/100.
        for i in range(1, 8):
            wave = math.sin(3*t+i)
            high = i == 3 and scenario == "heat"
            temp = 30+i/2 + (.06*t + .15*wave if not high else 2.5*t)
            v = .021*wave
            # Constant holding load with quantization jitter. Only the
            # vibration scenario adds a time-varying opposing load.
            torque = (1.9 if i == 3 else .2) + round(wave)*TORQUE_SCALE_NM[i-1]/32767
            faults = ()
            if i == 3 and t >= 7:
                if scenario == "vibration":
                    v = .19*math.sin(2*math.pi*4.2*t)
                    torque -= 2*v
                elif scenario == "fault":
                    faults = ("overcurrent",)
                elif scenario == "drop":
                    continue
            sample = Feedback(i, t, i/10+round(1.3*wave)*POSITION_STEP_RAD, v, torque,
                              round(temp, 1), 2, faults)
            recorder.feed(sample, t)
        recorder.tick(t)
        if recorder.fault and t >= recorder.fault["at_s"]+POST_S:
            break
    return recorder.report(t)


def show(frames, axes, elapsed):
    lines = [f"只收不发   {elapsed:.1f} s   项目阻断温度 {STOP_C:g} °C",
             "电机      温度°C    °C/min    转矩N·m   速度rad/s    位置rad   频繁换向窗口"]
    for name, f, a in zip(MOTORS, frames, axes):
        slope = a["slope_c_min"]
        trend = f"{slope:+8.2f}" if slope is not None else "       —"
        lines.append(f"{name:<8} {f.temperature:6.1f}  {trend}  {f.torque:+9.3f}  "
                     f"{f.velocity:+10.4f}  {f.position:+10.6f}    {a['vibration_windows']}"
                     if f else f"{name:<8} 等待反馈")
    print("\n".join(lines), flush=True)


def watch(channel, seconds, out):
    """Share the same operator lock as motion commands, including during report cleanup."""
    with operator_lock():
        guard = HealthGuard(channel)
        print(f"被动监听 {channel}。故障会锁定后续 BayHack 动作。不能停止或托住机械臂。", flush=True)
        guard.start()
        try:
            start = time.monotonic()
            while True:
                elapsed = time.monotonic()-start
                show(*guard.snapshot(), elapsed)
                if elapsed >= seconds:
                    guard.check()
                    break
                time.sleep(min(.5, seconds-elapsed))
        finally:
            guard.close(out=out)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("demo", help="离线演示，不打开总线或改变动作锁", allow_abbrev=False)
    sim.add_argument("--scenario", choices=("heat", "vibration", "fault", "drop", "normal"), default="heat")
    replay = sub.add_parser("review", help="只读复核 health.json 的逐帧窗口，不授权运动", allow_abbrev=False)
    replay.add_argument("report", type=Path, help="保存的 health.json 文件")
    live = sub.add_parser("watch", help="监听已运行工位，不启动控制器", allow_abbrev=False)
    live.add_argument("--channel", required=True)
    live.add_argument("--seconds", type=int, default=30, choices=range(3, 301), metavar="3-300")
    for command in (live, sim):
        command.add_argument("--out", type=Path, help="保存 JSON 与 HTML 的新目录")
    args = parser.parse_args(argv)
    try:
        if args.command == "review":
            from .health_replay import review
            print(review(args.report))
            return 0
        out = args.out or new_directory()
        require(not out.exists() and not out.is_symlink(), f"目录已存在，请另取名称 {out}")
        require(not out.resolve().is_relative_to(SITE.parent.resolve()), "不能将报告写入工位配置目录")
        if args.command == "demo":
            report = demo(args.scenario)
            save_report(report, out)
            print("离线演示，未连接设备或更改动作锁。")
            print(report["fault"]["reason"] if report["fault"] else "模拟数据中无告警。")
        else:
            require(re.fullmatch(r"can[0-9]+", args.channel), "需要实际 SocketCAN 通道")
            require(sys.platform == "linux", "实机监测需要 Jetson Linux，离线请用 demo")
            watch(args.channel, args.seconds, out)
            print("本次监测结束。未授权运动，不排除其他异常。")
        print(f"打开 {(out/'index.html').resolve()} 查看曲线。")
        return 0
    except KeyboardInterrupt:
        print("已退出监测。官方控制器可能仍在运行。", file=sys.stderr)
        return 130
    except Exception as exc:
        if args.command == "review":
            print(f"离线复核失败，{exc}。不授权运动，不改变动作锁。", file=sys.stderr)
        else:
            print(f"监测中止，{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
