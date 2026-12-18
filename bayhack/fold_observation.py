"""Passive folded-pose measurements. No calibration offsets or motion permission."""
from math import degrees, isfinite
from statistics import median
import time

from .rs import ENABLED_CODES, LIMITS, MOTORS, SETTLED_SPEED_RAD_S, TOLERANCE, require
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


class _HomeFeedback:
    """Compare the two read-only signals on groups of seven newly updated motors.

    Check partial updates for position excursions too. These counters do not
    implement preflight, select a frame for motion, or call a service.
    """
    def __init__(self):
        self.previous_group = None
        self.in_bounds = None
        self.stats = {
            "speed_limit_rad_s": SETTLED_SPEED_RAD_S,
            "fresh_groups": 0, "position_still_groups": 0,
            "gripper_only": 0, "speed_only": 0, "both": 0, "neither": 0,
            "in_bounds_still_groups": 0, "speed_over_in_bounds_groups": 0,
            "speed_over_in_bounds_by_motor": dict.fromkeys(MOTORS, 0),
        }

    def update(self, state, stamps, still):
        if self.previous_group is None:
            self.previous_group = stamps
            self.in_bounds = StationaryPositions(stamps)
            return
        positions = state.positions
        grip_ok = 0 <= positions[6] <= TOLERANCE[6]
        limits_ok = all(lo <= q <= hi for q, (lo, hi) in zip(positions[:6], LIMITS[:6]))
        window_ok = self.in_bounds.update(positions if limits_ok and grip_ok else None, stamps)
        if not all(t > prev for t, prev in zip(stamps, self.previous_group)):
            return
        self.previous_group = stamps
        counts = self.stats
        counts["fresh_groups"] += 1
        if not still:
            return
        counts["position_still_groups"] += 1
        fast = [name for name, v in zip(MOTORS, state.velocities) if abs(v) > SETTLED_SPEED_RAD_S]
        if grip_ok:
            counts["speed_only" if fast else "neither"] += 1
        else:
            counts["both" if fast else "gripper_only"] += 1
        if window_ok:
            counts["in_bounds_still_groups"] += 1
            if fast:
                counts["speed_over_in_bounds_groups"] += 1
                for name in fast:
                    counts["speed_over_in_bounds_by_motor"][name] += 1


def _axis(index, values, peak_speed, speed_count, duration, target):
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
        "peak_abs_velocity_rad_s": peak_speed,
        "velocity_over_limit_count": speed_count,
        "outside_fold_count": outside,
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
    peak_speeds = [0.] * len(MOTORS)
    speed_counts = [0] * len(MOTORS)
    window = StationaryPositions()
    home = _HomeFeedback()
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
            speed = abs(state.velocities[i])
            peak_speeds[i] = max(peak_speeds[i], speed)
            if speed > SETTLED_SPEED_RAD_S:
                speed_counts[i] += 1
        still = window.update(state.positions, stamps)
        home.update(state, stamps, still)
        previous = stamps
        return now-start >= seconds and all(t-a >= seconds*10**9 for t, a in zip(stamps, first))

    driver.wait(enough, seconds+2, "七路反馈未持续更新，无法完成观测")
    driver.check_sources()
    axes = {name: _axis(i, samples[i], peak_speeds[i], speed_counts[i],
                        (previous[i]-first[i])*1e-9, None if target is None else target[i])
            for i, name in enumerate(MOTORS)}
    return {"mode": "observe-fold", "motion_authorized": False, "channel": channel,
            "requested_seconds": seconds, "position_window_still_at_end": still,
            "home_feedback": home.stats, "axes": axes}


def format_observation(report):
    axes = report["axes"]
    lines = [f"只读观测 {report['channel']}，{report['requested_seconds']} 秒。未做运动授权或零位校正。",
             "位置单位 rad，速度单位 rad/s。极差为最大值减最小值。",
             "电机      样本数   最小值     中位数     最大值       极差    速度绝对峰值   速度超限次数  折叠位超差次数"]
    for name, a in axes.items():
        lines.append(f"{name:<8} {a['count']:5d} {a['min_rad']:+10.6f} {a['median_rad']:+10.6f} "
                     f"{a['max_rad']:+10.6f} {a['span_rad']:10.6f} {a['peak_abs_velocity_rad_s']:12.6f}"
                     f"  {a['velocity_over_limit_count']:8d}      {a['outside_fold_count']}/{a['count']}")
    h = report["home_feedback"]
    lines.append(f"回位前反馈对照，夹爪范围 [0, {TOLERANCE[6]}] rad，速度绝对值上限 "
                 f"{h['speed_limit_rad_s']} rad/s。")
    lines.append(f"七路均更新 {h['fresh_groups']} 组，其中位置稳定 {h['position_still_groups']} 组。")
    if h["position_still_groups"]:
        lines.append(f"位置稳定组中，仅夹爪超差 {h['gripper_only']} 组，仅速度超限 {h['speed_only']} 组，"
                     f"两者同组出现 {h['both']} 组，两者均未出现 {h['neither']} 组。")
        if h["in_bounds_still_groups"]:
            lines.append(f"连续静止且整个窗口内六轴及夹爪均在回位前允许范围内的有 {h['in_bounds_still_groups']} 组，"
                         f"其中速度超限 {h['speed_over_in_bounds_groups']} 组。")
        else:
            lines.append("没有连续静止且六轴及夹爪全程在回位前允许范围内的窗口，无法单独评估此时的速度。")
        if h["speed_over_in_bounds_groups"]:
            over = h["speed_over_in_bounds_by_motor"]
            lines.append("这些组中各轴速度超限次数为 " + "，".join(f"{m} {n}" for m, n in over.items() if n))
    lines.append("以下比较展开前的折叠零位。回位前不要求六轴已经归零。")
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
    lines.append("静止不代表已回零。本报告不能代替 preflight 或 safe-home 预检。")
    return "\n".join(lines)
