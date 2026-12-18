"""Distinguish hold, drift, oscillation and load change on one CAN time series.

The classification cannot authorize an action. Raw device faults, speed
checks and the independent reversal interlock remain in effect.
"""
from math import isfinite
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


def insufficient(reason):
    return dict(status="insufficient", reason=reason, filtered_peak_rad_s=None,
                span_rad=None, torque_span_nm=None, torque_shift_nm=None)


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
    tau_shift = _span(tuple(_means(times, tau)))
    tau_span = _span(tau)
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
    periodic_load = tau_span > 8*floor and _regular(sides, _changes(sides))
    load_change = periodic_load or tau_shift > 2*noise or tau_span > min(8*noise, .05*scale)
    span = _span(q)
    # Convert the decoded f32 angles back to integer bins before counting
    # transitions. Differences of adjacent f32 readings vary slightly.
    bins = [round(x/POSITION_STEP_RAD) for x in q]
    transitions = _changes(bins)
    fast = [x > 0 for x in v if abs(x) > SETTLED_SPEED_RAD_S]
    flips = _changes(fast)
    reversing = flips >= MIN_REVERSALS
    wide = _span(bins) > 2
    sustained = filtered_peak > SETTLED_SPEED_RAD_S + 1e-12
    regular = reversing and _regular(fast, flips)
    if reversing and (wide or sustained or regular or transitions*4 >= len(samples)):
        status, reason = "oscillation", "持续换向伴随位移、滤波速度或节律异常"
        if load_change:
            reason += "，同时有转矩变化"
    elif load_change:
        status, reason = "torque_change", "转矩突变或持续变化"
    elif wide or sustained:
        status, reason = "moving", "位置变化超过两档或滤波速度超限"
    elif len(fast)*FAST_DENOMINATOR >= len(samples):
        status, reason = "micro_motion", "位置变化小，原始速度波动，微振或估速噪声待核实"
    else:
        status, reason = "stable", "窗口内未见持续运动或明显转矩变化"
    return dict(status=status, reason=reason, filtered_peak_rad_s=filtered_peak,
                span_rad=span, position_steps=_span(bins), position_changes=transitions,
                torque_span_nm=tau_span, torque_shift_nm=tau_shift, torque_noise_nm=noise,
                torque_change=load_change, torque_runs_abnormal=periodic_load, speed_reversals=flips)
