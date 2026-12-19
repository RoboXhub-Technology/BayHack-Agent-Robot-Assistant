"""Recheck complete full-rate windows in a saved motor-health report."""
from bisect import bisect_left, bisect_right
import json
import math
from pathlib import Path

from .health_stats import FAST_DENOMINATOR, MAX_GAP_NS, MIN_REVERSALS, window_criteria
from .rs import MOTORS, SETTLED_SPEED_RAD_S, require
from .rs_guard import STILL_SPAN_RAD
from .stillness import MIN_SPAN_NS, analyze_window, reversal_issue


_NS = 1_000_000_000
_COLUMNS = ["t_s", "q_rad", "v_rad_s", "tau_nm", "temp_c"]
_LABELS = {"stable": "窗口稳定", "micro_motion": "疑似微动", "moving": "疑似移动",
           "torque_change": "转矩变化", "oscillation": "疑似振荡", "insufficient": "数据不足"}


def _unique(pairs):
    obj = dict(pairs)
    require(len(obj) == len(pairs), "报告含重复字段")
    return obj


def _number(value):
    return type(value) in (float, int) and math.isfinite(value)


def _ns(seconds):
    # Trace times are float differences. Window times were rounded to ns.
    require(_number(seconds) and seconds >= 0, "记录时间无效")
    return round(seconds * _NS)


def _verify(rows, stamps, window, name):
    """Recompute the original raw counters before running today's analysis."""
    require(len(rows) >= 2 and stamps[-2]-stamps[0] < _NS <= stamps[-1]-stamps[0]
            and all(b-a <= MAX_GAP_NS for a, b in zip(stamps, stamps[1:])),
            f"{name} 窗口时长异常或逐帧数据中断")
    _, q, v, tau, temp = zip(*rows)
    fast = [value for value in v if abs(value) > SETTLED_SPEED_RAD_S]
    positive = sum(value > 0 for value in fast)
    counts = dict(samples=len(rows), fast_positive=positive, fast_negative=len(fast)-positive,
                  reversals=sum((a > 0) != (b > 0) for a, b in zip(fast, fast[1:])))
    for key, expected in counts.items():
        require(type(window.get(key)) is int and window[key] == expected, f"{name} 窗口统计不符 {key}")
    values = dict(fast_fraction=len(fast)/len(rows), span_rad=max(q)-min(q),
                  peak_rad_s=max(map(abs, v)), peak_nm=max(map(abs, tau)),
                  min_c=min(temp), max_c=max(temp))
    for key, expected in values.items():
        require(_number(window.get(key)) and math.isclose(window[key], expected, rel_tol=0., abs_tol=1e-12),
                f"{name} 窗口统计不符 {key}")


def analyze_recorded_windows(name, trace, windows):
    """Yield each fully covered window and its analysis, in time order."""
    require(isinstance(trace, dict) and trace.get("name") == name and trace.get("columns") == _COLUMNS,
            f"{name} 逐帧电机名或列定义错误")
    rows = trace.get("samples")
    require(isinstance(rows, list) and isinstance(windows, list), f"{name} 缺少逐帧数据或窗口统计")
    stamps = []
    for row in rows:
        require(isinstance(row, list) and len(row) == len(_COLUMNS) and all(map(_number, row)),
                f"{name} 逐帧数据无效")
        stamp = _ns(row[0])
        require(not stamps or stamp > stamps[-1], f"{name} 逐帧时间重复或倒退")
        stamps.append(stamp)
    previous = -1
    for window in windows:
        require(isinstance(window, dict), f"{name} 窗口格式错误")
        start, end = _ns(window.get("start_s")), _ns(window.get("end_s"))
        require(previous < start < end and end-start == _ns(window.get("duration_s")),
                f"{name} 窗口重叠或时长不符")
        previous = end
        # A ring buffer can start mid-window. Legacy traces stop at the trip
        # even though the summary continues for two more seconds.
        if not stamps or start < stamps[0] or end > stamps[-1]:
            continue
        lo, hi = bisect_left(stamps, start), bisect_right(stamps, end)
        require(lo < hi and stamps[lo] == start and stamps[hi-1] == end, f"{name} 窗口缺少首帧或末帧")
        chunk = rows[lo:hi]
        _verify(chunk, stamps[lo:hi], window, name)
        yield window, analyze_window([tuple(row[:4]) for row in chunk], name)


def _metric(value):
    return f"{value:.5f}" if _number(value) else "—"


def reversal_window(report):
    """Only the frozen trigger frame identifies a reversal trip, not report order."""
    trace = report.get("reversal_trace")
    if report.get("fault") is None or not isinstance(trace, dict):
        return None
    name = trace.get("name")
    rows = trace.get("samples")
    if name not in MOTORS or not isinstance(rows, list) or not rows or not isinstance(rows[-1], list) or not rows[-1]:
        return None
    end = _ns(rows[-1][0])
    for window in report["windows"].get(name, []):
        if window.get("suspect") and _ns(window.get("end_s")) == end:
            return window
    return None


def describe_trigger(data, window, result):
    name = data["reversal_trace"]["name"]
    kind = "原始速度换向保护" if data.get("strict_reversals", True) else "换向联合检查"
    return (f"首次阻断为 {name} 的{kind}，窗口结束于 {window['end_s']:.6f} 秒。"
            f"末窗位置差分滤波峰速 {_metric(result['encoder_peak_rad_s'])} rad/s，{result['reason']}。")


def independent_issues(data, covered, *, include_primary=True):
    """Recheck complete pairs only, after recording. Never replace the first fault."""
    if data.get("strict_reversals") is not False or data.get("window_criteria") != window_criteria():
        return []
    primary = (data.get("reversal_trace") or {}).get("name")
    issues = []
    for name, windows in covered.items():
        if len(windows) < 2 or (not include_primary and name == primary):
            continue
        trace = data["motor_traces"][name]["samples"]
        stamps = [_ns(row[0]) for row in trace]
        limit = STILL_SPAN_RAD[MOTORS.index(name)]
        for first, last in zip(windows, windows[1:]):
            # Use the verified raw counts, not a stored suspect or stillness label.
            if not all(w["span_rad"] <= limit and w["reversals"] >= MIN_REVERSALS
                       and (w["fast_positive"] + w["fast_negative"]) * FAST_DENOMINATOR >= w["samples"]
                       for w in (first, last)):
                continue
            start = bisect_left(stamps, _ns(first["start_s"]))
            end = bisect_right(stamps, _ns(last["end_s"]))
            if (end-start != first["samples"] + last["samples"]
                    or _ns(last["start_s"])-_ns(first["end_s"]) > MAX_GAP_NS):
                continue
            rows = [row[:4] for row in trace[start:end]]
            issue = reversal_issue(name, rows, first["samples"])
            if issue:
                issues.append((last["end_s"], f"逐轴复算 {name}，窗口结束于 {last['end_s']:.6f} 秒，{issue}。"))
                break
    return [line for _, line in sorted(issues)]


def _hold_overview(traces):
    """Sample the last four common seconds at 10 ms intervals, without fabricating ROS messages."""
    if any(not traces.get(name, {}).get("samples") for name in MOTORS):
        return []
    stamps = {name: [_ns(row[0]) for row in traces[name]["samples"]] for name in MOTORS}
    end = min(times[-1] for times in stamps.values())
    start = max(max(times[0] for times in stamps.values()), end-4*_NS)
    ticks = range(start+MIN_SPAN_NS, end+1, 10_000_000)
    if not ticks:
        return []
    stable = {name: 0 for name in MOTORS}
    complete = together = 0
    for tick in ticks:
        results = {}
        for name, times in stamps.items():
            hi = bisect_right(times, tick)
            if not hi or tick-times[hi-1] > MAX_GAP_NS:
                break
            lo = bisect_right(times, times[hi-1]-MIN_SPAN_NS)-1
            if lo < 0:
                break
            rows = [row[:4] for row in traces[name]["samples"][lo:hi]]
            status = analyze_window(rows, name)["status"]
            if status == "insufficient":
                break
            results[name] = status == "stable"
        if len(results) == len(MOTORS):
            complete += 1
            together += all(results.values())
            for name in results:
                stable[name] += results[name]
    if not complete:
        return ["没有可复算的完整七路静止窗口。"]
    counts = "，".join(f"{name} {n}" for name, n in stable.items())
    return [f"历史 CAN 抽查（350 ms 窗口，每 10 ms 取一次，非 ROS 复检）。七路同时判稳 {together}/{complete} 组，"
            f"数据不足跳过 {len(ticks)-complete} 组。", f"各轴判稳组数　{counts}。"]


def review(path: Path):
    """Return a read-only diagnostic. No replay into live monitors or commands."""
    require(path.is_file(), "请指定本地 health.json 文件")
    data = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=_unique)
    require(isinstance(data, dict) and data.get("format") == "bayhack.motor-health.v1"
            and data.get("motion_authorized") is False and type(data.get("synthetic")) is bool,
            "需要有效的 BayHack v1 电机健康报告")
    traces = data.get("motor_traces")
    if not traces and data.get("reversal_trace") is not None:
        trace = data["reversal_trace"]
        require(isinstance(trace, dict) and trace.get("name") in MOTORS, "换向记录的电机名无效")
        traces = {trace["name"]: trace}
    require(isinstance(traces, dict) and traces and traces.keys() <= set(MOTORS),
            "缺少有效的逐帧记录，不能用抽样曲线判断静止")
    rules = data.get("window_criteria")
    require(isinstance(rules, dict) and rules.get("speed_abs_gt_rad_s") == SETTLED_SPEED_RAD_S
            and _ns(rules.get("min_duration_s")) == _NS and _ns(rules.get("max_gap_s")) == MAX_GAP_NS,
            "窗口统计规则与当前版本不符")
    windows = data.get("windows")
    require(isinstance(windows, dict), "缺少原始窗口统计")
    source = "模拟数据" if data["synthetic"] else "实机记录"
    lines = [f"离线复核（{source}）。不授权运动，不改变动作锁。"]
    if data.get("fault") is not None:
        lines.append("原报告有告警。本次复核不能排除故障。")
        if data.get("strict_reversals") is False and isinstance(data["fault"], dict):
            lines.append(str(data["fault"].get("reason", "")))
    trigger = reversal_window(data)
    table = ["超限正/负为原始速度超限的正负帧数。峰速按状态帧原始值/100 ms 均值/位置差分低通值显示。",
             "电机      时段(s)         帧数  超限正/负  换向  位置极差(rad)  峰速(rad/s)               转矩极差原始/滤后(N·m)  判断"]
    missing, skipped, covered = [], 0, {}
    for name in MOTORS:
        if name not in traces:
            missing.append(name)
            continue
        results = list(analyze_recorded_windows(name, traces[name], windows.get(name)))
        covered[name] = [w for w, _ in results]
        skipped += len(windows[name])-len(results)
        if not results:
            missing.append(name)
        for w, result in results:
            label = _LABELS[result["status"]]
            if w is trigger:
                lines.insert(2, describe_trigger(data, w, result))
            period = f"{w['start_s']:.3f}–{w['end_s']:.3f}"
            speed = (f"{_metric(w['peak_rad_s'])}/{_metric(result['filtered_peak_rad_s'])}/"
                     f"{_metric(result['encoder_peak_rad_s'])}")
            torque = f"{_metric(result['torque_span_nm'])}/{_metric(result['torque_shift_nm'])}"
            table.append(f"{name:<7} {period:>15}  {w['samples']:4d}  "
                         f"{w['fast_positive']:4d}/{w['fast_negative']:<4d}  {w['reversals']:4d}  "
                         f"{w['span_rad']:12.6f}  {speed:>25}  {torque:>17}  {label}  {result['reason']}")
    require(len(missing) < len(MOTORS), "没有完整逐帧窗口，证据不足，不能判断静止")
    if trigger and data.get("motor_traces"):
        lines.extend(independent_issues(data, covered))
        lines.extend(_hold_overview(traces))
    lines.extend(table)
    if skipped:
        lines.append(f"逐帧记录未完整覆盖的 {skipped} 个窗口未判定。")
    if missing:
        lines.append(f"{'、'.join(missing)} 缺少完整逐帧窗口，未判定。")
    return "\n".join(lines)
