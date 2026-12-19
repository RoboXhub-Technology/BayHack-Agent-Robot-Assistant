"""Distinguish hold, drift, oscillation and load change on one CAN time series.

The classification cannot authorize an action. Raw device faults and
the ROS speed checks are independent of this analysis.
"""
from math import expm1, isfinite
from statistics import median

from .health_stats import FAST_DENOMINATOR, MIN_REVERSALS
from .rs import MOTORS, SETTLED_SPEED_RAD_S
from .rs_can_feedback import POSITION_STEP_RAD, TORQUE_SCALE_NM
from .rs_guard import STILL_DURATION_NS

_NS = 1_000_000_000
FILTER_NS = 100_000_000
MIN_SPAN_NS = STILL_DURATION_NS
MAX_SAMPLE_GAP_NS = FILTER_NS // 4
MAX_SAMPLES = 2048
# Seeed reBotArm_control_py@8e185f1, example/10_gravity_compensation_lock.py
# and config/rebotarm_rs.yaml. Use the estimator, not the example's controls.
ENCODER_FILTER_S = .03


def _encoder_peak(times, positions):
    """Peak of low-pass filtered dq/dt, with actual CAN arrival intervals."""
    filtered = peak = 0.
    for i in range(1, len(times)):
        dt = (times[i]-times[i-1])/_NS
        alpha = -expm1(-dt/ENCODER_FILTER_S)
        filtered += alpha*((positions[i]-positions[i-1])/dt-filtered)
        peak = max(peak, abs(filtered))
    return peak


def _means(times, values):
    """Time-weighted trailing means at sample times, with exact partial intervals."""
    area = [0.]
    left = 0
    for i in range(1, len(times)):
        dt = times[i]-times[i-1]
        area.append(area[-1] + dt*(values[i]+values[i-1])*.5)
        edge = times[i]-FILTER_NS
        if edge < times[0]:
            continue
        while times[left+1] <= edge:
            left += 1
        length = edge-times[left]
        alpha = length/(times[left+1]-times[left])
        partial = length*(values[left]+.5*alpha*(values[left+1]-values[left]))
        yield (area[i]-area[left]-partial)/FILTER_NS


def _span(values):
    return max(values)-min(values)


def _changes(values):
    return sum(a != b for a, b in zip(values, values[1:]))


def _regular(signs, changes):
    """Excessive alternation or clustering versus randomly ordered signs.

    Runs test is descriptive. It cannot identify a mechanical frequency.
    """
    n = len(signs)
    positive = sum(signs)
    if n < 16 or min(positive, n-positive) < 4:
        return False
    expected = 2*positive*(n-positive)/n
    variance = expected*(expected-1)/(n-1)
    return (changes-expected)**2 > 9*variance


def _ordered_bins(bins, transitions):
    states = [x == bins[0] for x in bins]
    if _regular(states, transitions):
        return True
    # A,A,B,B repeated has a deceptively ordinary total switch count.
    # Both interleaved sequences must corroborate this second-lag pattern.
    return all(_regular(part, _changes(part)) for part in (states[::2], states[1::2]))


def insufficient(reason):
    return dict(status="insufficient", reason=reason, filtered_peak_rad_s=None,
                encoder_peak_rad_s=None, span_rad=None, torque_span_nm=None, torque_shift_nm=None)


def analyze_window(samples, name):
    """Analyze (time in seconds, position, velocity, torque) from a single motor."""
    motor = MOTORS.index(name)
    if not 2 <= len(samples) <= MAX_SAMPLES:
        return insufficient("原频样本不足或窗口已截断")
    if any(len(row) != 4 or any(type(x) not in (float, int) or not isfinite(x) for x in row)
           for row in samples):
        return insufficient("原频数据无效")
    stamps, q, v, tau = zip(*samples)
    times = [round(t*_NS) for t in stamps]
    if times[0] < 0 or times[-1]-times[0] < MIN_SPAN_NS:
        return insufficient("连续反馈不足 350 ms")
    if any(not 0 < b-a <= MAX_SAMPLE_GAP_NS for a, b in zip(times, times[1:])):
        return insufficient("反馈时间不递增或间隔大于 25 ms")

    filtered_peak = max(abs(x) for x in _means(times, v))
    encoder_peak = _encoder_peak(times, q)
    tau_shift = _span(tuple(_means(times, tau)))
    tau_min, tau_max = min(tau), max(tau)
    tau_span = tau_max-tau_min
    # Estimate typical frame-to-frame scatter without learning a new zero
    # or subtracting gravity torque. A sustained step or a single shock
    # must remain visible even if a signed moving average would hide it.
    scale = TORQUE_SCALE_NM[motor]
    floor = 4*scale/32767
    noise = max(floor, median(abs(b-a) for a, b in zip(tau, tau[1:])))
    # Periodic opposing torques can inflate the first-difference estimate
    # while cancelling in every moving average. Check runs around the load.
    center = sum(tau)/len(tau)
    sides = [x > center for x in tau if abs(x-center) > floor]
    load_switches = _changes(sides)
    unusual_load_runs = tau_span > 8*floor and _regular(sides, load_switches)
    filtered_load = tau_shift > 2*noise
    raw_limit = min(8*noise, .05*scale)
    raw_load = tau_span > raw_limit
    load_change = unusual_load_runs or filtered_load or raw_load
    span = _span(q)
    # Convert the decoded f32 angles back to integer bins before counting
    # transitions. Differences of adjacent f32 readings vary slightly.
    bins = [round(x/POSITION_STEP_RAD) for x in q]
    transitions = _changes(bins)
    fast = [x > 0 for x in v if abs(x) > SETTLED_SPEED_RAD_S]
    flips = _changes(fast)
    reversing = flips >= MIN_REVERSALS
    steps = _span(bins)
    wide = steps > 2
    sustained = filtered_peak > SETTLED_SPEED_RAD_S + 1e-12
    encoder_motion = encoder_peak > SETTLED_SPEED_RAD_S
    regular = reversing and _ordered_bins(fast, flips)
    # A stationary encoder close to one bin edge can toggle randomly on
    # half the samples. Count alone says nothing about oscillation. Check
    # the order against the observed occupancy of those two adjacent bins.
    frequent_steps = reversing and transitions*4 >= len(samples)
    ordered = frequent_steps and steps == 1 and _ordered_bins(bins, transitions)
    motion = []
    if wide:
        motion.append("位置跨度超过两档")
    if sustained:
        motion.append("状态帧滤波速度超限")
    if encoder_motion:
        motion.append("位置差分滤波速度超限")
    if regular:
        motion.append("超限速度正负排列异常")
    if ordered:
        motion.append("相邻编码档位切换顺序异常")
    elif frequent_steps and steps == 2:
        motion.append("跨多个编码区间频繁跳档")
    loads = []
    if raw_load:
        loads.append("原始转矩极差偏大")
    if filtered_load:
        loads.append("滤波转矩变化")
    if unusual_load_runs:
        loads.append("转矩读数排列异常")
    if reversing and motion:
        status, reason = "oscillation", "频繁换向，" + "、".join(motion+loads)
    elif load_change:
        status, reason = "torque_change", "、".join(loads+motion)
    elif motion:
        status, reason = "moving", "、".join(motion)
    elif frequent_steps:
        status, reason = "micro_motion", f"频繁跳档但只跨 {steps} 档，无法确认持续振荡，微振待核实"
    elif len(fast)*FAST_DENOMINATOR >= len(samples):
        status, reason = "micro_motion", "位置变化小，原始速度波动，微振或估速噪声待核实"
    else:
        status, reason = "stable", "窗口内未见持续运动或明显转矩变化"
    return dict(status=status, reason=reason, filtered_peak_rad_s=filtered_peak,
                encoder_peak_rad_s=encoder_peak, span_rad=span, position_steps=steps,
                position_changes=transitions, adjacent_runs_abnormal=ordered,
                torque_span_nm=tau_span, torque_shift_nm=tau_shift, torque_noise_nm=noise,
                torque_min_nm=tau_min, torque_max_nm=tau_max, torque_span_limit_nm=raw_limit,
                torque_switches=load_switches, torque_signs=len(sides),
                torque_change=load_change, torque_runs_abnormal=unusual_load_runs,
                torque_raw_excursion=raw_load, torque_filtered_change=filtered_load,
                speed_reversals=flips)


def describe_issue(result):
    """Distinguish a range across the window from a step or a drive trip."""
    reason = result["reason"]
    if result.get("torque_raw_excursion"):
        excess = result["torque_span_nm"]/result["torque_span_limit_nm"]-1
        reason += (f"（{result['torque_min_nm']:+.6f} 至 {result['torque_max_nm']:+.6f} N·m，"
                   f"极差 {result['torque_span_nm']:.6f}，项目阈值 {result['torque_span_limit_nm']:.6f} N·m，"
                   f"超出 {excess:.2%}）")
    if result.get("torque_raw_excursion") or result.get("torque_filtered_change"):
        reason += (f"，100 ms 均值极差 {result['torque_shift_nm']:.6f} N·m"
                   f"（项目阈值 {2*result['torque_noise_nm']:.6f} N·m）")
    if result.get("torque_runs_abnormal"):
        reason += f"（{result['torque_signs']} 个有效读数中跨均值切换 {result['torque_switches']} 次）"
    return reason


def reversal_issue(name, rows, split):
    """Use exactly the same adjacent windows and boundary for live and saved samples."""
    for label, chunk in (("前窗", rows[:split]), ("末窗", rows[split:]), ("两窗合并", rows)):
        result = analyze_window(chunk, name)
        if result["status"] not in ("stable", "micro_motion"):
            return f"{label}联合检查未通过，{describe_issue(result)}"
    return None
