"""离线细分标定草案。起始展开与收尾折叠须分别显式选择。"""
from copy import deepcopy
from itertools import chain, count
import math
import re
from typing import Sequence

from .calibration_plan import Waypoint, validate_calibration
from .sequence_plan import _waypoints, validate_route


def _checked(points):
    if not isinstance(points, Sequence) or any(not isinstance(p, Waypoint) for p in points):
        raise ValueError("采样路径须为 Waypoint 序列")
    try:
        parsed = _waypoints([vars(p) for p in points], "采样路径")
    except TypeError as error:
        raise ValueError("采样路径点位字段无效") from error
    if any(p.name != raw.name for p, raw in zip(parsed, points)):
        raise ValueError("采样点位名称首尾不能包含空白")
    return parsed


def _distance(a, b):
    return max(abs(x - y) for x, y in zip(a[:6], b[:6]))


def _split(start, end):
    """每段等角度插值，原换姿时间均摊后向上取整，避免加快原计划。"""
    a, b = start.q, end.q
    distance = _distance(a, b)
    n = max(math.ceil(distance / .24), math.ceil(start.seconds / 8))
    while True:
        # 在原始端点之间逐点计算。浮点差值可能略超阈值，按实际结果复核。
        path = [a]
        for i in range(1, n):
            q = tuple(x + (y - x) * (i / n) for x, y in zip(a[:6], b[:6]))
            path.append((*q, a[6]))
        path.append(b)
        steps = [_distance(x, y) for x, y in zip(path, path[1:])]
        if min(steps) == 0:
            raise ValueError(f"{start.name} 到 {end.name} 出现六轴位移为零的子段")
        peak = max(steps)
        if peak <= .24:
            break
        n += 1
    seconds = max(2, math.ceil(start.seconds / n))
    while peak / seconds > .08 or (peak + .025) / seconds > .10:
        seconds += 1
    return seconds, path[1:-1]


def _labels(prefix, reserved):
    for i in count(1):
        name = f"{prefix}-{i:04d}"
        if name not in reserved:
            yield name


def _official_fold(last, reserved):
    if "folded" in reserved:
        raise ValueError("采样点不能与收尾末点 folded 重名")
    if not any(last.q):
        raise ValueError("最后一个采样点已在全零姿态，无法再添加独立的折叠段")
    # 先保持末次采样的六轴角度。闭爪步骤的 3 秒只供估时，实际到位看反馈。
    opening = last.q[6]
    steps = math.ceil(opening / .35)
    labels = _labels("close", reserved)
    for i in range(1, steps + 1):
        if i == steps and not any(last.q[:6]):
            break
        yield Waypoint(next(labels), (*last.q[:6], opening * (steps-i) / steps), 3.)
    yield Waypoint("folded", (0.,) * 7, 2.)


def _approach(first, reserved):
    """生成到首个采样点的出发点列表，末个目标由 points[0] 提供。"""
    if "start-folded" in reserved:
        raise ValueError("展开起点 start-folded 与已有点位重名")
    if not any(first.q):
        raise ValueError("首个采样点已在全零姿态，无需添加展开路径")
    rows = []
    start = Waypoint("start-folded", (0.,)*7, 2.)
    labels = chain((start.name,), _labels("approach", reserved))
    if any(first.q[:6]):
        closed = Waypoint(first.name, (*first.q[:6], 0.), 2.)
        seconds, middle = _split(start, closed)
        for q in [start.q, *middle]:
            rows.append({"name": next(labels), "q": list(q), "seconds": seconds})
    # 规划每步至多 0.31 rad，为实测起点的 ±0.08 rad 偏差留出余量。
    opening = first.q[6]
    steps = math.ceil(opening / .31)
    for i in range(steps):
        q = [*first.q[:6], opening * i / steps]
        rows.append({"name": next(labels), "q": q, "seconds": 3})
    return rows


def with_approach(draft):
    """给完整的未验收旧草案增加展开段，保留其余全部字段和原始数值。"""
    if not isinstance(draft, dict) or draft.get("commissioned") is not False:
        raise ValueError("只接受未验收的完整工位草案")
    if "approach" in draft:
        raise ValueError("已有 approach 字段，不能重复添加展开路径")
    route = validate_route(draft, draft.get("channel"))
    result = deepcopy(draft)
    result["approach"] = _approach(route.points[0], {p.name for p in route.all_points})
    validate_route(result, route.channel)
    return result


def build_draft(points, fit_count, channel, camera_serial, *, official_fold=False, from_fold=False):
    """仅输出 commissioned=False 的评审草案。每点 seconds 计入出发段。"""
    if not isinstance(channel, str) or not re.fullmatch(r"can[0-9]+", channel):
        raise ValueError("请指定 SocketCAN 通道")
    if (not isinstance(camera_serial, str) or not camera_serial or not camera_serial.isprintable()
            or re.search(r"\s", camera_serial)):
        raise ValueError("需要无空白字符的相机序列号 camera_serial")
    if type(official_fold) is not bool:
        raise ValueError("official_fold 必须是布尔值")
    if type(from_fold) is not bool:
        raise ValueError("from_fold 必须是布尔值")
    points = _checked(points)
    validate_calibration(points, fit_count)
    if any(p.q[6] != points[0].q[6] for p in points):
        raise ValueError("采样和过渡点的夹爪开度须保持不变")
    names = {p.name for p in points}
    route = points + tuple(_official_fold(points[-1], names)) if official_fold else points
    generated = _labels("via", names)
    rows = [{"name": p.name, "q": list(p.q), "seconds": max(2, min(8, math.ceil(p.seconds)))}
            for p in route]
    via, tail = [], []
    for i, (start, end) in enumerate(zip(route, route[1:])):
        if start.q[6] != end.q[6]:
            rows[i]["seconds"] = 3
            tail.append(rows[i+1])
            continue
        seconds, middle = _split(start, end)
        rows[i]["seconds"] = seconds
        group = [{"name": next(generated), "q": list(q), "seconds": seconds} for q in middle]
        if i < len(points) - 1:
            via.append(group)
        else:
            tail.extend(group)
            tail.append(rows[i+1])
    draft = {"format": "bayhack.rs.calibration-route", "version": 1, "model": "B601-RS",
             "units": "rad", "channel": channel, "camera_serial": camera_serial,
             "commissioned": False, "fit_count": fit_count, "points": rows[:len(points)],
             "via": via, "return_to_fold": tail}
    if from_fold:
        draft["approach"] = _approach(points[0], names)
    total = len(draft.get("approach", [])) + len(points) + sum(map(len, via)) + len(tail)
    if len(tail) > 60 or total > 512:
        raise ValueError("细分后收尾路径超过 60 点或整条路径超过 512 点")
    return draft


def summarize(draft):
    """六轴轨迹时长与夹爪估时分列。停稳和采样时间不计入。"""
    points, tail = draft["points"], draft["return_to_fold"]
    approach = draft.get("approach", [])
    groups = draft.get("via", [[] for _ in points[1:]])
    legs = [[start, *group] for start, group in zip(points[:-1], groups, strict=True)]
    pair_seconds = [sum(row["seconds"] for row in leg) for leg in legs]
    finish = [points[-1], *tail]
    path = approach + [row for leg in legs for row in leg] + finish
    steps = [_distance(a["q"], b["q"]) for a, b in zip(path, path[1:])]
    closing = [a for a, b in zip(finish, tail) if a["q"][6] != b["q"][6]]
    gripper_estimate = sum(row["seconds"] for row in closing)
    report = {"segments": len(steps), "sampling_segments": sum(map(len, legs)),
              "fold_segments": len(tail), "pair_seconds": pair_seconds,
              "gripper_segments": len(closing), "gripper_estimate_seconds": gripper_estimate,
              "fold_arm_segments": len(tail) - len(closing),
              "over_10s": sum(s > 10 for s in pair_seconds), "sampling_seconds": sum(pair_seconds),
              "fold_seconds": sum(row["seconds"] for row in finish[:-1]) - gripper_estimate,
              "fold_missing": not tail,
              "max_step_rad": max(steps),
              "max_avg_rad_s": max(d / row["seconds"] for d, row in zip(steps, path))}
    if approach:
        opening = [a for a, b in zip(approach, path[1:]) if a["q"][6] != b["q"][6]]
        estimate = sum(row["seconds"] for row in opening)
        report.update(approach_segments=len(approach), approach_arm_segments=len(approach)-len(opening),
                      approach_seconds=sum(row["seconds"] for row in approach) - estimate,
                      approach_gripper_segments=len(opening), approach_gripper_estimate_seconds=estimate)
    return report
