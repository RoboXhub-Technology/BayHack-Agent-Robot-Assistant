"""B601-RS 六轴单段调试。默认只读预览，指定 --execute 并现场确认后才发送一次轨迹。"""
import argparse
from contextlib import nullcontext
import math
import sys
import time

from . import rs_guard as guard
from .rehab_arm import RehabArm
from .rs import LIMITS, MOTORS, TOLERANCE, confirm, operator_lock, require
from .rs_home import can_sample
from .rs_move_plan import plan_move
from .rs_ros import Driver, status_stamp_ns
from .sequence_arm import ActionPort


class _SingleMoveArm(RehabArm):
    """Reuse the monitored Action lifecycle, with one frozen target and no gripper client."""

    def __init__(self, driver, channel, motion, adapter, deadline):
        super().__init__(driver, channel, lambda: None)
        self.confirmed = motion
        self.adapter = adapter
        self.deadline = deadline
        self.departure = None

    def _open_port(self):
        self.driver.check_actions(trajectory_only=True)
        return ActionPort(self.driver, trajectory_only=True)

    def _prepare_start(self, motion):
        # The common dispatch path has just observed a complete ROS stationary
        # window. It also checks the high-rate CAN hold before and during commit.
        require(self.departure is None and motion == self.confirmed, "只允许执行一次本次确认的目标")
        state = self._watch()
        for name, q, ref, span in zip(MOTORS, state.positions, motion.start, guard.STILL_SPAN_RAD):
            require(abs(q-ref) <= span, f"{name} 确认期间偏移 {q-ref:+.6f} rad，请重新预览")
        plan_move(state.positions, motion.end[:6], motion.seconds)
        self.departure = state.positions

    def _check_start(self, state, motion):
        # No ROS spin between the final FK check and dispatch. A different
        # snapshot would invalidate the checked path, even if close to it.
        guard.check_idle(state)
        require(self.bus[0] == self.adapter, "确认期间 PCAN-USB 发生变化")
        require(state.positions == self.departure and motion == self.confirmed, "发令前起点或目标发生变化")
        require(time.monotonic() <= self.deadline, "本次确认已过期，未发送动作")

    def _arrival(self, motion):
        d = self.driver
        old_stamp = status_stamp_ns(self.before_action)
        baseline = d.feedback_stamps()

        def new_idle():
            state = self._watch()
            event = d.status
            if event is None or event is self.before_action or state.state != "IDLE":
                return False
            stamp = status_stamp_ns(event)
            if old_stamp is not None and (stamp is None or stamp <= old_stamp):
                return False
            stamps = d.feedback_stamps()
            return (all(a > b for a, b in zip(stamps, baseline))
                    and (stamp is None or min(stamps) > stamp)
                    and all(abs(q-b) <= tol for q, b, tol in zip(state.positions, motion.end, TOLERANCE)))

        d.wait(new_idle, 2, "未收到本次动作后的新 IDLE 及七路到位反馈")
        final = guard.stationary(d, reference=motion.end, monitor=self._watch)
        require(new_idle(), "到位复核未确认新 IDLE 之后的七路反馈")
        return final  # The common path also verifies the final CAN hold and bus.


def _angle(token):
    if token == "=":
        return token
    try:
        value = float(token)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"无效角度 {token!r}，请输入数字或 =") from exc
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError("角度必须是有限数值")
    return value


def _target(values, start, *, radians):
    require(len(values) == 6, "请按 J1 到 J6 输入六项，空格分隔，不含夹爪")
    return tuple(start[i] if value == "=" else (value if radians else math.radians(value))
                 for i, value in enumerate(values))


def _degrees(row):
    return "  ".join(f"J{i} {math.degrees(q):+.3f}°" for i, q in enumerate(row[:6], 1))


def _ranges(start, seconds):
    # Round inwards for display. Only the exact radian values authorize a plan.
    span = min(.30, .10 * seconds)
    ranges = []
    for i, (q, (lo, hi)) in enumerate(zip(start[:6], LIMITS), 1):
        low = math.ceil(math.degrees(max(lo, q-span))*10) / 10
        high = math.floor(math.degrees(min(hi, q+span))*10) / 10
        ranges.append(f"J{i} [{low:.1f}, {high:.1f}]")
    return "  ".join(ranges)


def _xyz(row):
    return "(" + ", ".join(f"{n:.1f}" for n in row) + ")"


def _preview(motion, geometry):
    print(f"目标  {_degrees(motion.end)}")
    print("变化  " + _degrees(tuple(b-a for a, b in zip(motion.start, motion.end))))
    print(f"单段 {motion.seconds} 秒，夹爪仅监测。关节插值检查 {geometry['samples']} 个姿态。")
    print(f"预计 gripper_end 原点相对 base_link 从 {_xyz(geometry['start_xyz_mm'])} "
          f"到 {_xyz(geometry['end_xyz_mm'])} mm，路径长约 {geometry['path_mm']:.1f} mm，"
          f"姿态夹角 {geometry['rotation_deg']:.2f}°。")
    print(f"各连杆与末端原点最低 z 为 {geometry['min_height_mm']:.1f} mm。"
          "未检查自碰撞、相机、线缆和工位净空，请现场核对整段路径。", flush=True)


def run(args):
    with operator_lock() if args.execute else nullcontext():
        if args.execute:
            guard.require_unlocked()
        with Driver() as driver:
            guard.check_channel(driver, args.channel)
            start = guard.stationary(driver).positions
            if args.execute:
                adapter, _ = can_sample(args.channel)
        print(f"{args.channel} 实测  {_degrees(start)}", flush=True)
        values = args.rad if args.rad is not None else args.deg
        if values is None:
            print(f"按关节限位和 {args.seconds} 秒单段幅度估算的角度区间（°），尚未检查路径")
            print(_ranges(start, args.seconds))
            row = input("输入 J1 到 J6 六个绝对角度（度），空格分隔，= 保持该轴实测角度\n")
            values = [_angle(token) for token in row.split()]
        target = _target(values, start, radians=args.rad is not None)
        motion, geometry = plan_move(start, target, args.seconds)
        _preview(motion, geometry)
        if not args.execute:
            print("只读预览结束，未发令。")
            return

        guard.require_unlocked()
        confirm(motion, args.channel)
        deadline = time.monotonic() + 15
        print("已确认，正在复核实测起点和电机状态。通过后只发送一段六轴轨迹。", flush=True)
        with Driver() as driver:
            with _SingleMoveArm(driver, args.channel, motion, adapter, deadline) as arm:
                final = arm.move(motion)
        print(f"已核验到位并返回 IDLE。实测  {_degrees(final.positions)}")
        print("实测变化  " + _degrees(tuple(b-a for a, b in zip(arm.departure, final.positions))))
        print("调试结束。未请求回零或失能，请保持官方控制器运行。")


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    cli.add_argument("--channel", default="can2", help="官方控制器通道，默认 can2")
    cli.add_argument("--seconds", default=4, type=int, help="轨迹时长 2 至 30 整秒，默认 4")
    unit = cli.add_mutually_exclusive_group()
    for flag, label in (("--deg", "度"), ("--rad", "弧度")):
        unit.add_argument(flag, nargs=6, type=_angle, metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
                          help=f"六轴绝对角度，单位为{label}。= 保持实测值。缺省在终端按度输入")
    cli.add_argument("--execute", action="store_true", help="预览后现场确认一次，执行一段")
    args = cli.parse_args(argv)
    try:
        require(2 <= args.seconds <= 30, "轨迹时长须为 2 至 30 整秒")
        run(args)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print(f"单段调试中止，{exc or type(exc).__name__}", file=sys.stderr)
        if args.execute:
            print("请核实现场状态，结果不明时按工位急停流程处理。不会自动回位或重试。", file=sys.stderr)
        return 130 if isinstance(exc, KeyboardInterrupt) else 1


if __name__ == "__main__":
    sys.exit(main())
