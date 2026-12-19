"""连接已启动的 Seeed RS 控制器。现场确认回零、验证保持后进入单次挥手交互。"""
import argparse
import json
import secrets
import sys
import time

from . import can_diag, rs_guard, rs_home
from .rs import operator_lock, require


def _no_controller():
    require(not list(can_diag.controller_processes()), "已有 Seeed 控制器进程，请勿重复启动")
    nodes = can_diag.command("ros2", "node", "list", "--no-daemon", "--spin-time", "2", timeout=6)
    require(not any(n.strip().endswith("/reBotArmController") for n in nodes.splitlines()),
            "ROS 已发现 Seeed 控制器，请勿重复启动")


def check_controller_start(channel):
    """Only check the bus and ask for attended startup. The foreground shell owns launch."""
    with operator_lock():
        require(sys.stdin.isatty() and sys.stderr.isatty(), "需要现场交互终端")
        _no_controller()
        adapter, link = rs_home.can_sample(channel)
        locked = rs_guard.inhibited()
        if locked:
            print("已有动作锁。仅限故障排除并检修验收后的现场复检。启动不会解锁。", file=sys.stderr)
        token = f"ENABLE-{secrets.token_hex(3)}"
        print("即将使能并保持当前姿态。仅在空载、人员已隔离、防坠和急停可用时，"
              f"15 秒内手输 {token}。退出驱动可能闭爪、回零并默认失能。", file=sys.stderr, flush=True)
        start = time.monotonic()
        require(input() == token and time.monotonic()-start <= 15, "启动未确认或已超时")
        _no_controller()
        current, latest = rs_home.can_sample(channel)
        require(current == adapter and (link.rx_errors, link.tx_errors) == (latest.rx_errors, latest.tx_errors),
                "PCAN 设备或收发错误计数发生变化")
        require(rs_guard.inhibited() == locked, "确认期间动作锁发生变化")


def run(channel):
    # Keep launch in its own terminal. Losing the UI or refusing a prompt
    # must never signal the controller, whose shutdown itself requests home.
    from . import rs_wave  # OpenCV belongs to the hand environment in terminal B only.
    rs_wave.check_terminal(True)
    with operator_lock():
        print(f"[1/3] 复检 {channel} 控制器、PCAN 和七路电机。", flush=True)
        if rs_guard.inhibited():
            rs_guard.unlock_in_session(channel)
        rs_guard.require_unlocked()
        print("[2/3] 检查回零条件。仅在手输 HOME 码并再次通过复检后请求一次回零。", flush=True)
        home = rs_home.home_in_session(channel, execute=True)
        require(home["verified"] is True and home["mode"] == "executed" and home["channel"] == channel,
                "未确认本次官方回零结果，禁止进入交互")
        rs_guard.require_unlocked()
        print("[3/3] 已确认六轴回零、夹爪闭合、IDLE、使能及控制循环运行。进入挥手交互。", flush=True)
        wave = rs_wave.wave_in_session(channel, execute=True, from_home=True)
        require(wave["verified"] is True, "未确认腕轴动作结果")
        return {"channel": channel, "verified": True, "home": home, "wave": wave}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--channel", required=True, choices=["can2"])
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
