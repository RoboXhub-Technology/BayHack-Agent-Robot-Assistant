"""Offline geometry and waypoint validation for B601-RS virtual calibration."""
from dataclasses import dataclass
import json
from math import cos, sin
from numbers import Real
from pathlib import Path
import re

import numpy as np

from .handeye_samples import similar_pose
from .rs_limits import LIMITS

EXAMPLE = Path(__file__).resolve().parents[1] / "examples/b601-virtual-calibration.json"
_HEADER = {"format": "bayhack.rs.virtual-teach", "version": 1, "model": "B601-RS", "units": "rad"}


@dataclass(frozen=True)
class Waypoint:
    name: str
    q: tuple[float, ...]
    seconds: float


def _within(value, low, high):
    return isinstance(value, Real) and not isinstance(value, bool) and low <= value <= high


def _angles(q):
    if isinstance(q, np.ndarray):
        q = q.tolist()
    if not isinstance(q, (list, tuple)) or len(q) != 7:
        raise ValueError("需要六轴和夹爪共 7 个弧度值")
    for i, (value, (low, high)) in enumerate(zip(q, LIMITS)):
        if not _within(value, low, high):
            motor = "gripper" if i == 6 else f"joint{i + 1}"
            raise ValueError(f"{motor} 角度须在 [{low}, {high}] rad 内")
    return tuple(map(float, q))


def _unique_fields(pairs):
    fields = dict(pairs)
    if len(fields) != len(pairs):
        raise ValueError("JSON 字段重复")
    return fields


def parse_plan(text: str) -> list[Waypoint]:
    """Read the offline teach_ui/poses.js format, preserving playback order."""
    if not isinstance(text, str):
        raise ValueError("需要 JSON 文本")
    try:
        data = json.loads(text, object_pairs_hook=_unique_fields, parse_int=float)
    except (json.JSONDecodeError, RecursionError) as exc:
        raise ValueError("JSON 格式错误") from exc
    if (not isinstance(data, dict) or data.keys() != _HEADER.keys() | {"points"}
            or isinstance(data["version"], bool) or any(data[k] != v for k, v in _HEADER.items())):
        raise ValueError("请选择 B601-RS 虚拟示教 v1 弧度文件")
    rows = data["points"]
    if not isinstance(rows, list) or len(rows) > 60:
        raise ValueError("点位列表最多 60 个点")

    points, names = [], set()
    for i, row in enumerate(rows, 1):
        if not isinstance(row, dict) or row.keys() != {"name", "q", "seconds"}:
            raise ValueError(f"第 {i} 个点位字段不符合格式")
        name, seconds = row["name"], row["seconds"]
        if not isinstance(name, str) or re.search(r"[\x00-\x1f\x7f-\x9f\ud800-\udfff]", name):
            raise ValueError(f"第 {i} 个点位名称必须是无控制字符的文本")
        name = re.sub(r"^[\s\ufeff]+|[\s\ufeff]+$", "", name)
        if not 1 <= len(name) <= 24:
            raise ValueError(f"第 {i} 个点位名称须为 1 至 24 个字符")
        if name in names:
            raise ValueError(f"第 {i} 个点位名称重复")
        if not _within(seconds, .5, 30):
            raise ValueError(f"第 {i} 个点位时长须在 0.5 至 30 秒内")
        try:
            q = _angles(row["q"])
        except ValueError as exc:
            raise ValueError(f"第 {i} 个点位的 {exc}") from exc
        names.add(name)
        points.append(Waypoint(name, q, float(seconds)))
    return points


def _origin(x, y, z, roll=0., pitch=0.):
    # All fixed joint origins have zero yaw, so R = Ry(pitch) Rx(roll).
    cr, sr, cp, sp = cos(roll), sin(roll), cos(pitch), sin(pitch)
    return np.array([[cp, sp * sr, sp * cr, x],
                     [0., cr, -sr, y],
                     [-sp, cp * sr, cp * cr, z],
                     [0., 0., 0., 1.]])


# Seeed RS URDF. Keep the published RPY rounding and the signed local Z axes.
# https://github.com/Seeed-Projects/reBot-DevArm/blob/2ee1ab7526ef9ca1efc143666f9bc5298108d0e0/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf
_JOINTS = (
    (_origin(-.00034283, -.00098683, .075), -1),
    (_origin(.020343, .027237, .07, -1.5708), 1),
    (_origin(-.236, 0, 0), -1),
    (_origin(.228, -.072746, .0045), -1),
    (_origin(.087, -.048, -.03075, -1.5708), -1),
    (_origin(.0365, 0, .048, 0, 1.5708), -1),
)
_TOOL = _origin(0, 0, .16621, 3.1416, -1.5708)


def frames(q) -> list[np.ndarray]:
    """Return base_from_link for base_link, link1..6 and gripper_end in metres."""
    return _link_frames(_angles(q))


def _link_frames(angles) -> list[np.ndarray]:
    result = [np.eye(4)]
    for angle, (origin, sign) in zip(angles, _JOINTS):
        c, s = cos(angle), sign * sin(angle)
        rotation = np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        result.append(result[-1] @ origin @ rotation)
    result.append(result[-1] @ _TOOL)
    return result


def fk(q) -> np.ndarray:
    """Map a column vector in gripper_end into base_link, in metres."""
    return frames(q)[-1]


def interpolate(a, b, t) -> tuple[float, ...]:
    """Use the teach UI's quintic blend, evaluated from the nearer endpoint."""
    if not _within(t, 0, 1):
        raise ValueError("播放进度须在 0 到 1 之间")
    start, end = _angles(a), _angles(b)
    if t > .5:
        start, end = end, start
    u = min(float(t), 1 - float(t))
    blend = u**3 * (10 + u * (6 * u - 15))
    return tuple(x + blend * (y - x) for x, y in zip(start, end))


def validate_calibration(points, fit_count=18):
    """Check sampling requirements across the fit/validation split in file order."""
    if type(fit_count) is not int or fit_count < 10:
        raise ValueError("拟合点数必须为整数，至少 10 个")
    if len(points) < fit_count + 4:
        raise ValueError(f"共 {len(points)} 个点位，前 {fit_count} 个用于拟合，之后至少需要 4 个验证点")
    previous = []
    for i, point in enumerate(points, 1):
        try:
            matrix = fk(point.q)
        except ValueError as exc:
            raise ValueError(f"第 {i} 个点位的 {exc}") from exc
        if abs(point.q[6] - points[0].q[6]) > 1e-8:
            raise ValueError(f"第 {i} 个点位的夹爪开度与第 1 个点位不一致")
        for j, earlier in enumerate(previous, 1):
            if similar_pose(matrix, earlier):
                raise ValueError(f"第 {i} 个点位与第 {j} 个点位姿态过近或重复")
        previous.append(matrix)
