"""Script-free J6 result card for the verified, attended wave CLI only."""
from datetime import datetime, timezone
from math import degrees, isclose
from pathlib import Path

from .rs import LIMITS, TOLERANCE, check_gripper_feedback, pose, require
from .rs_demo import plan_demo


def _checked(wave):
    require(isinstance(wave, dict) and wave.get("mode") == "executed"
            and wave.get("verified") is True and wave.get("wave") is True
            and wave.get("skill") == "wrist_demo" and wave.get("channel") == "can2"
            and all(wave.get(k, False) is False for k in ("synthetic", "simulated", "simulation", "preview"))
            and wave.get("motion_requested", True) is True,
            "仅接受已验证完成的 can2 真机挥手结果")
    positions = []
    for key in ("start_rad", "end_rad", "final_rad"):
        row = wave.get(key)
        require(isinstance(row, (tuple, list)) and len(row) == 7, f"{key} 需要七个角度")
        positions.append(pose(list(row), gripper_feedback_only=True))
        check_gripper_feedback(row[6], (-.5, 5))
    start, target, final = positions
    expected = plan_demo("wrist", start)
    require(all(isclose(x, y, abs_tol=1e-10) for x, y in zip(expected.end, target))
            and wave.get("action", "follow_joint_trajectory") == "follow_joint_trajectory"
            and wave.get("arm_seconds", expected.seconds) == expected.seconds, "目标与腕轴动作不符")
    require(all(abs(q - t) <= tol for q, t, tol in zip(final, target, TOLERANCE)), "最终反馈未到位")
    trace = wave.get("j6_trace")
    require(isinstance(trace, (tuple, list)) and len(trace) >= 2, "缺少 J6 实测轨迹")
    previous = -1
    for sample in trace:
        require(isinstance(sample, (tuple, list)) and len(sample) == 2, "J6 样本格式错误")
        ms, angle = sample
        require(type(ms) is int and ms > previous and type(angle) in (float, int)
                and LIMITS[5][0] <= angle <= LIMITS[5][1], "J6 样本时间或角度无效")
        previous = ms
    require(trace[0][0] == 0 and abs(trace[0][1] - start[5]) <= TOLERANCE[5]
            and trace[-1][1] == final[5], "J6 实测轨迹与首末反馈不一致")
    return trace, target[5]


def _render(trace, target):
    origin, duration = trace[0][1], trace[-1][0]
    measured = [degrees(q - origin) for _, q in trace]
    goal = degrees(target - origin)
    low, high = min(*measured, goal) - 1, max(*measured, goal) + 1

    def y(angle):
        return 600 - 264 * (angle - low) / (high - low)

    segments = [[]]
    previous = 0
    for (t, _), angle in zip(trace, measured):
        if t-previous > 250:
            segments.append([])
        segments[-1].append((120 + 1060*t/duration, y(angle)))
        previous = t
    caption = "虚线为目标转角"
    if len(segments) > 1:
        caption += "　·　超过 250 ms 的反馈间隔已断开"
    rows = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 720" '
            'font-family="system-ui, Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="#123d38">',
            '<title>BayHack · J6 挥手交互实测</title>',
            '<rect width="1280" height="720" fill="#edf6f1"/>',
            '<rect x="44" y="126" width="1192" height="524" rx="25" fill="white"/>',
            '<text x="64" y="76" font-size="38" font-weight="700">BayHack　/　挥手后的腕轴响应</text>',
            '<text x="1212" y="74" text-anchor="end" font-size="23" fill="#067459">B601-RS　·　J6 到位复检通过</text>']
    for i, (name, value) in enumerate((
            ("实测转角", f"{measured[-1]:+.2f}°"), ("目标转角", f"{goal:+.2f}°"),
            ("到位偏差", f"{measured[-1] - goal:+.2f}°"), ("完成用时（含复检）", f"{duration / 1000:.3f} s"))):
        x = 86 + 295*i
        rows.append(f'<text x="{x}" y="178" font-size="22" fill="#466a63">{name}</text>'
                    f'<text x="{x}" y="235" font-size="45" font-weight="700" fill="#076c58">{value}</text>')
    for i in range(5):
        angle, x = low + (high - low) * i/4, 120 + 265*i
        rows.append(f'<path d="M120 {y(angle)}H1180" stroke="#d8e6e3"/>'
                    f'<text x="109" y="{y(angle)+6}" text-anchor="end" font-size="18">{angle:.1f}°</text>'
                    f'<text x="{x}" y="632" text-anchor="middle" font-size="18">{duration*i/4000:.2f} s</text>')
    rows.extend(['<text x="85" y="300" font-size="21">相对发令前实测位置的转角</text>',
                 f'<text x="1180" y="300" text-anchor="end" font-size="20" fill="#975011">{caption}</text>',
                 f'<path d="M120 {y(goal)}H1180" stroke="#b65c15" stroke-width="3" stroke-dasharray="9 7"/>'])
    for segment in segments:
        if len(segment) == 1:
            x, h = segment[0]
            rows.append(f'<circle cx="{x:.2f}" cy="{h:.2f}" r="3" fill="#007961"/>')
        else:
            points = " ".join(f"{x:.2f},{h:.2f}" for x, h in segment)
            rows.append(f'<polyline points="{points}" fill="none" stroke="#007961" stroke-width="4" stroke-linejoin="round"/>')
    rows.extend([f'<circle cx="1180" cy="{y(measured[-1])}" r="7" fill="#007961"/>',
                 f'<text x="64" y="693" font-size="19">本次动作共 {len(trace)} 个反馈点　·　起点 {origin:+.5f} rad'
                 f'　·　目标 {target:+.5f} rad　·　终点 {trace[-1][1]:+.5f} rad　·　偏差 = 终点 − 目标</text>',
                 '</svg>'])
    return "\n".join(rows)


def save_wave_result(wave, directory=Path("runs")) -> Path:
    """Write only after the caller has confirmed hardware execution and teardown."""
    svg = _render(*_checked(wave))
    path = Path(directory) / datetime.now(timezone.utc).strftime("wave-%Y%m%dT%H%M%S-%fZ.svg")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as file:
        file.write(svg)
    return path
