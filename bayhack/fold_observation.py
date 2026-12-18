"""Passive folded-pose measurements. No calibration offsets or motion permission."""
from math import degrees, isfinite
from statistics import median
import time

from .rs import ENABLED_CODES, LIMITS, MOTORS, TOLERANCE, require
from .rs_guard import STILL_SPAN_RAD, StationaryPositions, check_channel
from .rs_ros import MAX_AGE
from .sequence_arm import ZERO_TOLERANCE

# Seeed ROS hardware_manager.py at 4a2b31b. This is a goal-error comparison
# only. It never replaces a position limit or the check before unfolding.
SEEED_GRIPPER_GOAL_RAD = .12


def _check_feedback(state):
    require(state.enabled and state.active and not state.errors and state.codes == ENABLED_CODES,
            f"驱动或电机反馈异常，状态码 {state.codes}，错误 {state.errors}")
    require(state.mode == "mit" and state.state == "IDLE",
            f"只观察处于 MIT / IDLE 的机械臂，当前为 {state.mode} / {state.state}")
    # Do not clip or discard negative measurements. Driver.state() has also
    # checked the ROS clock, freshness, message identities and numeric values.
    require(len(state.positions) == len(state.velocities) == len(MOTORS)
            and all(isfinite(x) for x in (*state.positions, *state.velocities)), "七路位置或速度反馈无效")


def _axis(index, values, peak_speed, duration, target):
    low, high = LIMITS[index]
    is_gripper = MOTORS[index] == "gripper"
    limit = STILL_SPAN_RAD[index]
    span = max(values)-min(values)
    if is_gripper:
        outside = sum(not 0 <= x <= TOLERANCE[6] for x in values)
    else:
        outside = sum(not low <= x <= high or abs(x) >= ZERO_TOLERANCE for x in values)
    stats = {
        "count": len(values), "duration_s": duration,
        "min_rad": min(values), "median_rad": median(values), "max_rad": max(values),
        "span_rad": span, "span_limit_rad": limit, "span_exceeded": span > limit,
        "peak_abs_velocity_rad_s": peak_speed, "outside_fold_count": outside,
        "outside_joint_limits_count": sum(not low <= x <= high for x in values),
    }
    if is_gripper:
        stats["within_seeed_zero_goal_count"] = sum(abs(x) < SEEED_GRIPPER_GOAL_RAD for x in values)
    if target is not None:
        # The approved approach starts at zero. Compare signs, never command
        # the correction or infer an encoder offset from a stationary reading.
        stats["first_target_rad"] = target
        stats["reverse_count"] = sum((target-x)*target < 0 for x in values)
    return stats


def observe_fold(driver, channel, seconds, route):
    """Count each new motor stamp once, including updates between full groups."""
    require(type(seconds) is int and 1 <= seconds <= 30, "观测时长为 1 至 30 整秒")
    require(route is None or route.channel == channel, "观测通道和工位不一致")
    check_channel(driver, channel)
    target = route.all_points[1].q if route and route.sample_start else None
    samples = [[] for _ in MOTORS]
    speeds = [0.] * len(MOTORS)
    window = StationaryPositions()
    first = previous = None
    still = False
    start = time.monotonic()
    next_check = start + 1.

    def enough():
        nonlocal first, previous, still, next_check
        now = time.monotonic()
        if now >= next_check:
            driver.check_sources()
            next_check = now + 1.
        state = driver.state()
        _check_feedback(state)
        stamps = driver.feedback_stamps()
        require(len(stamps) == len(MOTORS) and all(t > 0 for t in stamps), "电机反馈时间戳无效")
        if first is None:
            first = stamps
        for i, t in enumerate(stamps):
            if previous is not None:
                gap = t-previous[i]
                require(gap >= 0, f"{MOTORS[i]} 反馈时间戳倒退")
                require(gap <= MAX_AGE*1e9, f"{MOTORS[i]} 反馈中断，无法统计连续观测")
                if gap == 0:
                    continue
            samples[i].append(state.positions[i])
            speeds[i] = max(speeds[i], abs(state.velocities[i]))
        still = window.update(state.positions, stamps)
        previous = stamps
        return now-start >= seconds and all(t-a >= seconds*10**9 for t, a in zip(stamps, first))

    driver.wait(enough, seconds+2, "七路反馈未持续更新，无法完成观测")
    driver.check_sources()
    axes = {name: _axis(i, samples[i], speeds[i], (previous[i]-first[i])*1e-9,
                         None if target is None else target[i]) for i, name in enumerate(MOTORS)}
    return {"mode": "observe-fold", "motion_authorized": False, "channel": channel,
            "requested_seconds": seconds, "position_window_still_at_end": still, "axes": axes}


def format_observation(report):
    axes = report["axes"]
    lines = [f"只读观测 {report['channel']}，{report['requested_seconds']} 秒。未做运动授权或零位校正。",
             "位置单位 rad，速度单位 rad/s。极差为最大值减最小值。",
             "电机      样本数   最小值     中位数     最大值       极差    速度绝对峰值   折叠位超差次数"]
    for name, a in axes.items():
        lines.append(f"{name:<8} {a['count']:5d} {a['min_rad']:+10.6f} {a['median_rad']:+10.6f} "
                     f"{a['max_rad']:+10.6f} {a['span_rad']:10.6f} {a['peak_abs_velocity_rad_s']:12.6f}"
                     f"   {a['outside_fold_count']}/{a['count']}")
    lines.append("采集结束时" + ("满足" if report["position_window_still_at_end"] else "未满足")
                 + "连续 0.35 秒的位置静止条件。")
    for field, issue in (("span_exceeded", "全程极差超过静止窗口的幅度阈值"),
                         ("outside_fold_count", "超出折叠位容差"),
                         ("outside_joint_limits_count", "超出项目关节范围")):
        names = "、".join(name for name, axis in axes.items() if axis[field])
        lines.append(f"{names} {issue}。" if names else f"没有电机{issue}。")
    g = axes["gripper"]
    lines.append(f"夹爪对照 Seeed 零目标误差 |q| < {SEEED_GRIPPER_GOAL_RAD} rad 的读数有 "
                 f"{g['within_seeed_zero_goal_count']}/{g['count']}。展开前仍要求 [0, {TOLERANCE[6]}] rad。")
    if "first_target_rad" not in g:
        lines.append("没有已登记的展开段，未比较首段方向。")
    for name, axis in axes.items():
        if axis.get("reverse_count"):
            lines.append(f"{name} 有 {axis['reverse_count']}/{axis['count']} 次读数越过首段目标 "
                         f"{axis['first_target_rad']:+.6f} rad，直接起步会与规划反向。"
                         f"中位数 {degrees(axis['median_rad']):+.3f}°。")
    lines.append("静止不代表已回零。本报告不能代替 preflight。")
    return "\n".join(lines)
