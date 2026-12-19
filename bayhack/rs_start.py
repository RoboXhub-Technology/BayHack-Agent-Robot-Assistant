"""连接 Seeed RS 控制器，回零并验证保持后进入单次挥手交互。"""
import argparse
import json
import sys

from . import can_diag, rs_home
from .rs import operator_lock, require


class ControllerAlreadyRunning(ValueError):
    """The controller appeared during the start preflight."""


def _no_controller():
    if list(can_diag.controller_processes()):
        raise ControllerAlreadyRunning("已有 Seeed 控制器进程，请勿重复启动")
    nodes = can_diag.command("ros2", "node", "list", "--no-daemon", "--spin-time", "2", timeout=6)
    if any(n.strip().endswith("/reBotArmController") for n in nodes.splitlines()):
        raise ControllerAlreadyRunning("ROS 已发现 Seeed 控制器，请勿重复启动")


def check_controller_start(channel):
    """Check bus configuration and controller uniqueness without a terminal prompt."""
    with operator_lock():
        check_controller_start_in_session(channel)


def check_controller_start_in_session(channel):
    """Run the same preflight while the caller owns the workcell lock."""
    _no_controller()
    adapter, link = rs_home.can_sample(channel)
    _no_controller()
    current, latest = rs_home.can_sample(channel)
    require(current == adapter and (link.rx_errors, link.tx_errors) == (latest.rx_errors, latest.tx_errors),
            "PCAN 设备或收发错误计数发生变化")


def run(channel):
    # Keep launch in its own terminal. Losing the UI
    # must never signal the controller, whose shutdown itself requests home.
    from . import rs_wave  # OpenCV belongs to the hand environment in terminal B only.
    rs_wave.check_terminal(True)
    with operator_lock():
        print(f"[1/3] 复检 {channel} 控制器、PCAN 和七路电机。", flush=True)
        print("[2/3] 检查回零条件，通过后请求一次官方回零。", flush=True)
        home = rs_home.home_in_session(channel, execute=True)
        require(home["verified"] is True and home["mode"] == "executed" and home["channel"] == channel,
                "未确认本次官方回零结果，禁止进入交互")
        print("[3/3] 已确认六轴回零、夹爪闭合、IDLE、使能及控制循环运行。进入挥手交互。", flush=True)
        wave = rs_wave.wave_in_session(channel, execute=True, from_home=True)
        require(wave["verified"] is True, "未确认腕轴动作结果")
        return {"channel": channel, "verified": True, "home": home, "wave": wave}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--channel", required=True)
    parser.add_argument("--check-controller-start", action="store_true", help="仅供启动脚本检查总线和确认使能")
    args = parser.parse_args(argv)
    try:
        if args.check_controller_start:
            check_controller_start(args.channel)
            return 0
        from .rs_wave import present
        report = run(args.channel)
        report["wave"] = present(report["wave"])
        print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        reason = exc or type(exc).__name__
        if args.check_controller_start:
            print(f"未启动控制器，{reason}", file=sys.stderr)
        else:
            print(f"启动流程中止，{reason}。未关闭官方控制器，"
                  "已提交的回零不能由客户端取消。", file=sys.stderr)
        return 130 if isinstance(exc, KeyboardInterrupt) else 1


if __name__ == "__main__":
    sys.exit(main())
