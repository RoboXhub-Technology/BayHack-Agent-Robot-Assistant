"""离线检查已独立验收的 B601-RS 标定工位路径。

可选的 approach 从七轴全零开始，到达首个采样点之前结束。省略时仍须
在现场匹配 points[0]。可选的 via[i] 是从 points[i]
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
from .rs_limits import check_duration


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
    approach: tuple[Waypoint, ...] = ()

    def __post_init__(self):
        if not self.via:
            object.__setattr__(self, "via", ((),) * (len(self.points) - 1))

    @property
    def sample_start(self) -> int:
        """首个采样点在 all_points 中的下标，从 0 开始。"""
        return len(self.approach)

    @property
    def fold_start(self) -> int:
        """首个收尾目标在 all_points 中的下标，从 0 开始。"""
        return self.sample_start + len(self.points) + sum(map(len, self.via))

    @property
    def all_points(self) -> tuple[Waypoint, ...]:
        """按实际顺序排列展开、采样、过渡和收尾点。"""
        ordered = [*self.approach, self.points[0]]
        for group, target in zip(self.via, self.points[1:], strict=True):
            ordered.extend(group)
            ordered.append(target)
        return tuple(ordered) + self.return_to_fold


def _approach_issue(a, b, first):
    """包括进入首个采样点的最后一段。"""
    if a[:6] == first[:6]:
        if a[:6] != b[:6]:
            return "到达首点六轴姿态后只能分步张爪，六轴须保持不动"
        if not b[6] > a[6]:
            return "张爪时目标须递增"
        return None
    if a[6] != 0 or b[6] != 0:
        return "展开六轴期间夹爪必须保持零位，禁止同时展开和张爪"
    # 以位移最大的轴表示进度。每轴均不得反向或越过终点。
    target = first[:6]
    pivot = max(range(6), key=lambda i: abs(target[i]))
    if not target[pivot] or a[pivot] == b[pivot]:
        return "六轴展开进度须严格递增"
    fraction = b[pivot] / target[pivot]
    for x, y, z in zip(a[:6], b[:6], target):
        if not min(x, z) <= y <= max(x, z) or abs(y - fraction*z) > 1e-12:
            return "六轴须沿全零到首个采样点的关节直线展开，禁止绕路或反向"
    return None


def audit(points: Sequence[Waypoint], *, sample_start: int = 0, fold_start: int | None = None) -> dict:
    """仅在展开段允许分步张爪，仅在收尾段允许分步闭爪。

    over_distance 和 over_speed_in_10s 仅统计六轴，夹爪问题列入 violations。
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

    if (type(sample_start) is not int or sample_start < 0
            or sample_start and sample_start >= (fold_start or len(points))):
        violations.append("sample_start 必须指向收尾之前的首个采样点")
        sample_start = 0
    if sample_start and angles[0] != (0.,) * 7:
        violations.append("展开路径须从六轴和夹爪全零开始")

    for i, (start, end) in enumerate(zip(points, points[1:]), 1):
        a, b = angles[i - 1], angles[i]
        issues = []
        seconds = start.seconds
        valid_time = type(seconds) in (float, int) and 0 < seconds <= 30
        if not valid_time:
            issues.append("起点 seconds 须为 0 至 30 秒内的正数")
        if a is not None and b is not None:
            changes = [abs(x - y) for x, y in zip(a[:6], b[:6])]
            delta = max(changes)
            joint = f"joint{changes.index(delta) + 1}"
            # i 也是当前段目标的零基下标，首段收尾从末个采样点出发。
            folding = fold_start is not None and i >= fold_start
            if i <= sample_start and angles[sample_start] is not None:
                problem = _approach_issue(a, b, angles[sample_start])
                if problem:
                    issues.append(problem)
            elif folding and a[6] > 0:
                if delta != 0:
                    issues.append("夹爪目标归零前六轴须保持不动，禁止同时闭爪和折臂")
                if not a[6] > b[6]:
                    issues.append("闭爪时目标须递减")
            else:
                if a[6] != b[6]:
                    issues.append("折臂期间夹爪必须保持零位" if folding else "夹爪开度须保持不变")
                if delta == 0:
                    issues.append("六轴位移为零")
            if valid_time:
                try:
                    check_duration(a, b, seconds)
                except ValueError as exc:
                    issues.append(str(exc))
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
    _check_header(data)
    return data


def _check_header(data):
    if not isinstance(data, dict) or data.get("format") != "bayhack.rs.calibration-route":
        raise ValueError("需要已验收的标定工位路径，不能直接使用虚拟示教文件")
    if (data.keys() - {"via", "approach", "accepted_sha256"} != _FIELDS or type(data["commissioned"]) is not bool
            or type(data["version"]) is not int or data["version"] != 1
            or data["model"] != "B601-RS" or data["units"] != "rad"):
        raise ValueError("工位路径须严格符合 B601-RS calibration-route v1 弧度格式")


def draft_digest(data):
    """Detect accidental edits after acceptance. This is not a signature."""
    draft = {**data, "commissioned": False}
    draft.pop("accepted_sha256", None)
    return hashlib.sha256(json.dumps(draft, sort_keys=True, allow_nan=False).encode()).hexdigest()


def load_site(path, channel) -> Route:
    """只接受绑定 CAN 通道和相机序列号的工位文件，拒绝离线示教文件。"""
    return validate_site(read_route_file(path), channel)


def validate_site(data, channel) -> Route:
    """Validate route data; legacy acceptance metadata no longer gates execution."""
    return validate_route(data, channel)


def validate_route(data, channel) -> Route:
    """Check all segments offline. This does not grant permission to move."""
    _check_header(data)
    if not isinstance(channel, str) or not re.fullmatch(r"can[0-9]+", channel) or data["channel"] != channel:
        raise ValueError("工位路径与指定的 SocketCAN 通道不符")
    serial = data["camera_serial"]
    if not isinstance(serial, str) or not serial or not serial.isprintable() or re.search(r"\s", serial):
        raise ValueError("需要无空白字符的相机序列号 camera_serial")

    points = _waypoints(data["points"], "采样路径")
    approach = _waypoints(data.get("approach", []), "展开路径 approach")
    if "approach" in data and not approach:
        raise ValueError("approach 须包含全零起点，沿用旧起点请省略该字段")
    fold = _waypoints(data["return_to_fold"], "收尾路径")
    validate_calibration(points, data["fit_count"])
    if not fold or fold[-1].name != "folded":
        raise ValueError("return_to_fold 须包含至少一个收尾点，末点须命名为 folded")
    groups = data.get("via", [[] for _ in points[1:]])
    if (not isinstance(groups, list) or len(groups) != len(points) - 1
            or any(not isinstance(group, list) for group in groups)):
        raise ValueError(f"via 须为 {len(points) - 1} 组过渡点列表，无过渡点的组请用 []")
    if len(approach) + len(points) + len(fold) + sum(map(len, groups)) > 512:
        raise ValueError("展开、采样、过渡及收尾点合计不得超过 512 个")
    via = tuple(_waypoints(group, f"过渡路径 via[{i}]") for i, group in enumerate(groups))
    route = Route(points, fold, data["fit_count"], channel, serial, via, approach)
    ordered = route.all_points
    if len({point.name for point in ordered}) != len(ordered):
        raise ValueError("展开、采样、过渡和收尾路径的点位名称不能重复")
    problems = audit(ordered, sample_start=route.sample_start, fold_start=route.fold_start)["violations"]
    if problems:
        raise ValueError("工位路径检查失败，" + "\n".join(problems))
    return route
