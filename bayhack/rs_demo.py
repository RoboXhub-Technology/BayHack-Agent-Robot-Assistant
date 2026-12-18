"""Attended B601-RS demos, relative to feedback from the official controller."""
from contextlib import nullcontext
import re

from .rs import ENABLED_CODES as RUN_CODES
from .rs import LIMITS, MOTORS, Motion, check_gripper_feedback, confirm, operator_lock, pose, require
from .rs_ros import Driver

def plan_demo(name, positions):
    start = pose(list(positions), gripper_feedback_only=True)
    end = list(start)
    if name == "wrist":
        index, step, seconds = 5, 0.12, 4
    elif name == "gripper":
        check_gripper_feedback(start[6])
        index, step, seconds = 6, 0.30, None
    else:
        raise ValueError(f"未知演示 {name}")

    lower, upper = LIMITS[index]
    margin = 0.10
    # Prefer the positive direction. Near the upper limit move inward.
    direction = 1 if start[index] + step <= upper - margin else -1
    end[index] += direction * step
    require(lower + margin <= end[index] <= upper - margin, "演示目标未能保留限位余量")
    skill = "wrist_demo"
    if name == "gripper":
        skill = "open_gripper" if direction > 0 else "close_gripper"
    return Motion(skill, start, tuple(end), seconds)


def run_demo(name, channel, *, execute=False):
    require(re.fullmatch(r"can[0-9]+", channel), "请用 --channel 指定 SocketCAN 名称")
    with operator_lock() if execute else nullcontext():
        if execute:
            from .rs_guard import require_unlocked
            require_unlocked()
        with Driver() as driver:
            actual_channel = driver.identity()
            require(actual_channel == channel,
                    f"官方控制器使用 {actual_channel}，请核对 --channel {channel}")
            state = driver.state()
            state.check(RUN_CODES)
            if execute:
                if name == "gripper":
                    check_gripper_feedback(state.positions[6])
                state = driver.fresh_settled(RUN_CODES, state.positions, 1)
            motion = plan_demo(name, state.positions)

        if not execute:
            return {"demo": name, "mode": "preview", "channel": channel, "motor_order": MOTORS,
                    "codes": state.codes, "stationary_now": state.settled(state.positions),
                    "velocities_rad_s": state.velocities, **motion.summary()}

        confirm(motion, channel)
        # Collect fresh samples after the operator has had time to confirm.
        with Driver() as driver:
            result = driver.execute(channel, RUN_CODES, motion, verify_motion=True)
        return {"demo": name, "mode": "executed", "channel": channel, **result}
