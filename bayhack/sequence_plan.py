"""离线检查已独立验收的 B601-RS 标定工位路径。

points[0] 是须在现场匹配的起始姿态。可选的 via[i] 是从 points[i]
到 points[i+1] 之间独立验收的过渡点，不采样。每段使用起点 seconds，
每个子段的 10 秒窗口还要留出停稳时间。夹爪命令不通过 seconds 控速。
return_to_fold 是单独验收的非采样路径，须明确写出先分段闭爪再折臂
的全部目标，最后以 folded 的七轴全零结束。程序不会补入任何回位动作。
文件检查不验证碰撞、防坠或现场验收结果，也不向设备发送指令。
"""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import re
from typing import Sequence

from .calibration_plan import Waypoint, _angles, _unique_fields, parse_plan, validate_calibration


SITE_PLAN = Path.home() / ".config" / "bayhack" / "b601-rs-calibration.json"
_FIELDS = {"format", "version", "model", "units", "channel", "camera_serial", "commissioned",
           "fit_count", "points", "return_to_fold"}


@dataclass(frozen=True)
class Route:
    points: tuple[Waypoint, ...]
    return_to_fold: tuple[Waypoint, ...]
    fit_count: int
    channel: str
    camera_serial: str
    via: tuple[tuple[Waypoint, ...], ...] = ()

    def __post_init__(self):
        if not self.via:
            object.__setattr__(self, "via", ((),) * (len(self.points) - 1))

    @property
    def fold_start(self) -> int:
        """首个收尾目标在 all_points 中的下标，从 0 开始。"""
        return len(self.points) + sum(map(len, self.via))

    @property
    def all_points(self) -> tuple[Waypoint, ...]:
        """按实际顺序排列采样、过渡和收尾点。"""
        ordered = [self.points[0]]
        for group, target in zip(self.via, self.points[1:], strict=True):
            ordered.extend(group)
            ordered.append(target)
        return tuple(ordered) + self.return_to_fold


def audit(points: Sequence[Waypoint], *, fold_start: int | None = None) -> dict:
    """默认全程固定开度。仅从 fold_start 指定的目标起允许分步闭爪。

    over_distance 和 over_speed_in_10s 仅统计六轴，闭爪问题列入 violations。
    """
    violations = []
    over_distance = over_speed_in_10s = 0
    angles = []
    for i, point in enumerate(points, 1):
        try:
            angles.append(_angles(point.q))
        except ValueError as error:
            violations.append(f"第 {i} 个点位 {point.name} 的{error}")
            angles.append(None)

    if fold_start is not None:
        if type(fold_start) is not int or not 1 <= fold_start < len(points):
            violations.append("fold_start 必须指向最后一个采样点之后的首个收尾目标")
            fold_start = None
        elif points[-1].name != "folded" or angles[-1] != (0.,) * 7:
            violations.append("收尾末点必须命名为 folded，六轴和夹爪目标必须全零")

    for i, (start, end) in enumerate(zip(points, points[1:]), 1):
        a, b = angles[i - 1], angles[i]
        issues = []
        seconds = start.seconds
        valid_time = (type(seconds) in (float, int) and 2 <= seconds <= 8
                      and int(seconds) == seconds)
        if not valid_time:
            issues.append("起点 seconds 须为 2 至 8 整秒，10 秒内还须停稳")
        if a is not None and b is not None:
            changes = [abs(x - y) for x, y in zip(a[:6], b[:6])]
            delta = max(changes)
            joint = f"joint{changes.index(delta) + 1}"
            # i 也是当前段目标的零基下标，首段收尾从末个采样点出发。
            folding = fold_start is not None and i >= fold_start
            if folding and a[6] > 0:
                if delta != 0:
                    issues.append("夹爪目标归零前六轴须保持不动，禁止同时闭爪和折臂")
                if not 0 < a[6] - b[6] <= .40:
                    issues.append("闭爪时目标须逐段递减，每段不超过 0.40 rad")
            else:
                if a[6] != b[6]:
                    issues.append("折臂期间夹爪必须保持零位" if folding else "夹爪开度须保持不变")
                if delta == 0:
                    issues.append("六轴位移为零")
            if delta > .30:
                over_distance += 1
                issues.append(f"{joint} 位移 {delta!r} rad 超过 0.30 rad")
            if delta / 10 > .10:
                over_speed_in_10s += 1
                issues.append(f"{joint} 即使用满 10 秒平均速度仍超过 0.10 rad/s")
            elif valid_time and delta / seconds > .10:
                issues.append(f"{joint} 在 {seconds:g} 秒内平均速度超过 0.10 rad/s")
        if issues:
            violations.append(f"第 {i} 段 {start.name} → {end.name}，" + "，".join(issues))
    return {"segments": max(0, len(points) - 1), "over_distance": over_distance,
            "over_speed_in_10s": over_speed_in_10s, "violations": violations}


def _waypoints(rows, section):
    # 只有完整工位协议通过后，才复用示教点字段及关节限位的校验。
    body = {"format": "bayhack.rs.virtual-teach", "version": 1, "model": "B601-RS",
            "units": "rad", "points": rows}
    try:
        return tuple(parse_plan(json.dumps(body)))
    except ValueError as error:
        raise ValueError(f"{section} 无效，{error}") from error


def read_route_file(path):
    with Path(path).open("rb") as file:
        raw = file.read(256 * 1024 + 1)
    if len(raw) > 256 * 1024:
        raise ValueError("工位路径文件超过 256 KiB")
    try:
        data = json.loads(raw.decode("utf-8-sig"), object_pairs_hook=_unique_fields)
    except (UnicodeDecodeError, json.JSONDecodeError, RecursionError) as error:
        raise ValueError("工位路径须为 UTF-8 JSON 文件") from error
    if not isinstance(data, dict) or data.get("format") != "bayhack.rs.calibration-route":
        raise ValueError("需要已验收的标定工位路径，不能直接使用虚拟示教文件")
    fields = _FIELDS | {"accepted_sha256"} if data.get("commissioned") is True else _FIELDS
    if (data.keys() - {"via"} != fields or type(data["version"]) is not int or data["version"] != 1
            or data["model"] != "B601-RS" or data["units"] != "rad"):
        raise ValueError("工位路径须严格符合 B601-RS calibration-route v1 弧度格式")
    return data


def draft_digest(data):
    """Detect accidental edits after acceptance. This is not a signature."""
    draft = {**data, "commissioned": False}
    draft.pop("accepted_sha256", None)
    return hashlib.sha256(json.dumps(draft, sort_keys=True, allow_nan=False).encode()).hexdigest()


def load_site(path, channel) -> Route:
    """只接受绑定 CAN 通道和相机序列号的工位文件，拒绝离线示教文件。"""
    data = read_route_file(path)
    if data["commissioned"] is not True:
        raise ValueError("采样、过渡及收尾路径均须现场独立验收")
    route = validate_route(data, channel)
    if data["accepted_sha256"] != draft_digest(data):
        raise ValueError("工位文件内容与现场登记不符，请重新核对验收记录")
    return route


def validate_route(data, channel) -> Route:
    """Check all segments offline. This does not grant permission to move."""
    if not isinstance(channel, str) or not re.fullmatch(r"can[0-9]+", channel) or data["channel"] != channel:
        raise ValueError("工位路径与指定的 SocketCAN 通道不符")
    serial = data["camera_serial"]
    if not isinstance(serial, str) or not serial or not serial.isprintable() or re.search(r"\s", serial):
        raise ValueError("需要无空白字符的相机序列号 camera_serial")

    points = _waypoints(data["points"], "采样路径")
    fold = _waypoints(data["return_to_fold"], "收尾路径")
    validate_calibration(points, data["fit_count"])
    if not fold or fold[-1].name != "folded":
        raise ValueError("return_to_fold 须包含至少一个收尾点，末点须命名为 folded")
    groups = data.get("via", [[] for _ in points[1:]])
    if (not isinstance(groups, list) or len(groups) != len(points) - 1
            or any(not isinstance(group, list) for group in groups)):
        raise ValueError(f"via 须为 {len(points) - 1} 组过渡点列表，无过渡点的组请用 []")
    if len(points) + len(fold) + sum(map(len, groups)) > 512:
        raise ValueError("采样、过渡及收尾点合计不得超过 512 个")
    via = tuple(_waypoints(group, f"过渡路径 via[{i}]") for i, group in enumerate(groups))
    route = Route(points, fold, data["fit_count"], channel, serial, via)
    ordered = route.all_points
    if len({point.name for point in ordered}) != len(ordered):
        raise ValueError("采样、过渡和收尾路径的点位名称不能重复")
    problems = audit(ordered, fold_start=route.fold_start)["violations"]
    if problems:
        raise ValueError("工位路径检查失败，" + "\n".join(problems))
    return route
