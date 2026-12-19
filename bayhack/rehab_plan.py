"""B601-RS 互动路线。只在已登记的有向边中选一段，不打开相机或电机。

点位依次记录 joint1 到 joint6 及夹爪反馈，单位 rad。夹爪仅用于核对。
每条边单独登记方向和时长。文件校验无法验证现场净空、碰撞或验收记录。
"""
import argparse
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import combinations
import json
import math
from pathlib import Path
import re
import sys
from types import MappingProxyType
from typing import Mapping

from .planning import unique_object
from .rs import ENABLED_CODES, LIMITS, MOTORS, TOLERANCE, Motion, check_gripper_feedback, pose, require


_FIELDS = {"version", "model", "units", "channel", "camera_serial", "commissioned",
           "start", "poses", "edges"}
_STATUS_FIELDS = {"model", "channel", "units", "motor_order", "positions", "velocities",
                  "enabled", "active", "mode", "state", "codes", "errors"}
_MAX_BYTES = 256 * 1024


def _positions(row):
    require(isinstance(row, (tuple, list)), "需要六轴及夹爪共七个 rad 值")
    try:
        q = pose(list(row), gripper_feedback_only=True)
    except OverflowError as exc:
        raise ValueError("角度超出数值范围") from exc
    check_gripper_feedback(q[-1], (-.5, LIMITS[-1][1]))
    return q


def _check_segment(a, b, seconds):
    require(type(seconds) is int and 2 <= seconds <= 30, "每段 seconds 须为 2 至 30 整秒")
    distances = [abs(x - y) for x, y in zip(a[:6], b[:6])]
    require(any(d > tol for d, tol in zip(distances, TOLERANCE[:6])),
            "起点已在目标到位容差内，无法观测运动")
    peak = max(distances)
    axis = MOTORS[distances.index(peak)]
    require(peak <= .30, f"{axis} 单段位移超过 0.30 rad")
    require(peak / seconds <= .10, f"{axis} 单段平均速度超过 0.10 rad/s")


@dataclass(frozen=True)
class Edge:
    source: str
    target: str
    seconds: int


@dataclass(frozen=True)
class Plan:
    channel: str
    camera_serial: str
    commissioned: bool
    start: str
    poses: Mapping[str, tuple]
    edges: tuple[Edge, ...]

    def check_pose(self, name, positions):
        """核对七轴实测及到位偏差，返回与检查相同的不可变快照。"""
        require(isinstance(name, str) and name in self.poses, "未登记点位")
        q = _positions(positions)
        for axis, value, expected, tol in zip(MOTORS, q, self.poses[name], TOLERANCE):
            require(abs(value - expected) <= tol,
                    f"{name} 的 {axis} 实测 {value:.6f} rad 偏离登记值 {expected:.6f} rad")
        return q

    def _origin(self, name, positions):
        require(self.commissioned is True, "未验收的互动路线不能生成真机动作")
        return self.check_pose(name, positions)

    def _segment(self, name, actual, edge):
        require(edge in self.edges and edge.source == name, "不能跨越未登记的路段")
        end = (*self.poses[edge.target][:6], actual[6])
        _check_segment(actual, end, edge.seconds)
        return edge.target, Motion("rehab", actual, end, edge.seconds)

    def choose(self, name, positions, rng) -> tuple[str, Motion]:
        """只选一次。所选段实测超限即报错，不重抽、不补段。"""
        actual = self._origin(name, positions)
        outgoing = tuple(edge for edge in self.edges if edge.source == name)
        require(outgoing, f"{name} 没有登记出边")
        return self._segment(name, actual, rng.choice(outgoing))

    def towards_start(self, name, positions) -> tuple[str, Motion] | None:
        """按登记总时长最短的路线回到起点，每次只选一段供现场确认。"""
        actual = self._origin(name, positions)
        if name == self.start:
            return None

        # 从起点反向计算耗时，保存的动作仍沿文件中登记的方向。
        incoming = {point: [] for point in self.poses}
        for edge in self.edges:
            incoming[edge.target].append(edge)
        seconds = {self.start: 0}
        next_edge = {}
        pending = [(0, self.start)]
        while pending:
            duration, point = heappop(pending)
            if duration != seconds[point]:
                continue
            if point == name:
                return self._segment(name, actual, next_edge[name])
            for edge in incoming[point]:
                total = duration + edge.seconds
                if total < seconds.get(edge.source, math.inf):
                    seconds[edge.source] = total
                    next_edge[edge.source] = edge
                    heappush(pending, (total, edge.source))
        raise ValueError(f"{name} 没有返回起点的登记路径")


def _reaches_all(start, graph):
    pending = [start]
    seen = {start}
    while pending:
        for target in graph[pending.pop()]:
            if target not in seen:
                pending.append(target)
                seen.add(target)
    return len(seen) == len(graph)


def _parse(data, require_commissioned):
    require(isinstance(data, dict) and data.keys() == _FIELDS
            and type(data["version"]) is int and data["version"] == 1
            and data["model"] == "B601-RS" and data["units"] == "rad"
            and type(data["commissioned"]) is bool, "需要 B601-RS 互动路线 v1，单位 rad")
    require(type(require_commissioned) is bool, "require_commissioned 须为布尔值")
    require(not require_commissioned or data["commissioned"], "互动路线尚未现场验收")
    channel, serial = data["channel"], data["camera_serial"]
    require(isinstance(channel, str) and re.fullmatch(r"can[0-9]+", channel), "需要实际 SocketCAN 名称")
    require(isinstance(serial, str) and serial.isprintable() and 1 <= len(serial) <= 128
            and not re.search(r"\s", serial), "需要无空白字符的相机序列号 camera_serial")
    raw, start = data["poses"], data["start"]
    require(isinstance(raw, dict) and 2 <= len(raw) <= 128, "需要 2 至 128 个登记点位")
    require(isinstance(start, str) and start in raw, "起点 start 未登记")
    poses = {}
    for name, row in raw.items():
        require(isinstance(name, str) and 1 <= len(name) <= 64
                and name.isprintable() and name.strip() == name, "点位名称无效")
        poses[name] = _positions(row)
    require(all(q[6] == poses[start][6] for q in poses.values()), "所有点位的夹爪登记值须相同")
    # 重叠的到位区间会让同一帧反馈同时符合两个不同的出发点。
    for a, b in combinations(poses, 2):
        require(any(abs(x - y) > 2 * tol for x, y, tol in zip(poses[a][:6], poses[b][:6], TOLERANCE[:6])),
                f"点位 {a} 与 {b} 的到位容差区间重叠")

    rows = data["edges"]
    require(isinstance(rows, list) and 2 <= len(rows) <= 512, "需要 2 至 512 条有向边")
    forward = {name: set() for name in poses}
    reverse = {name: set() for name in poses}
    edges = []
    for row in rows:
        require(isinstance(row, dict) and row.keys() == {"from", "to", "seconds"}, "路段字段无效")
        a, b, seconds = row["from"], row["to"], row["seconds"]
        require(all(isinstance(n, str) and n in poses for n in (a, b)), "路段使用了未登记的点位")
        require(a != b and b not in forward[a], f"{a} → {b} 自环或重复路段")
        try:
            _check_segment(poses[a], poses[b], seconds)
        except ValueError as exc:
            raise ValueError(f"{a} → {b}，{exc}") from exc
        forward[a].add(b)
        reverse[b].add(a)
        edges.append(Edge(a, b, seconds))
    require(_reaches_all(start, forward) and _reaches_all(start, reverse),
            "每个点都须从起点可达，且有登记的有向路径返回起点")
    return Plan(channel, serial, data["commissioned"], start, MappingProxyType(poses), tuple(edges))


def _read_json(path, label):
    with Path(path).open("rb") as stream:
        raw = stream.read(_MAX_BYTES + 1)
    require(len(raw) <= _MAX_BYTES, f"{label}文件超过 256 KiB")
    try:
        return json.loads(raw.decode("utf-8-sig"), object_pairs_hook=unique_object)
    except (UnicodeDecodeError, json.JSONDecodeError, RecursionError) as exc:
        raise ValueError(f"{label}须为 UTF-8 JSON 文件") from exc


def load_plan(path, *, require_commissioned=True) -> Plan:
    return _parse(_read_json(path, "互动路线"), require_commissioned)


def _status_positions(path, channel):
    """单帧只供起草，无法证明连续静止、反馈新鲜或通过健康复检。"""
    data = _read_json(path, "RS 状态")
    require(isinstance(data, dict) and data.keys() - {"actions", "bayhack_inhibited"} == _STATUS_FIELDS,
            "需要 bayhack.rs status 的完整 JSON 输出")
    require(data["model"] == "rs" and data["channel"] == channel, "RS 型号或 CAN 通道不符")
    require(data["units"] == "rad, rad/s" and data["motor_order"] == list(MOTORS),
            "RS 状态单位或七轴顺序不符")
    require(data["state"] == "IDLE" and data["mode"] == "mit"
            and data["active"] is True and data["enabled"] is True and data["errors"] == [],
            "控制器须处于已使能、无错误的 mit / IDLE 状态")
    require(data["codes"] == list(ENABLED_CODES) and all(type(c) is int for c in data["codes"]),
            "七路电机状态码与已使能状态不符")
    speeds = data["velocities"]
    require(isinstance(speeds, list) and len(speeds) == len(MOTORS)
            and all(type(v) in (float, int) and math.isfinite(v) for v in speeds),
            "七路速度反馈无效")
    require("bayhack_inhibited" not in data or type(data["bayhack_inhibited"]) is bool, "动作锁标记无效")
    return _positions(data["positions"]), data.get("bayhack_inhibited")


def _draft_poses(args):
    names = [name for name, *_ in args.pose + args.status]
    require(2 <= len(names) <= 128, "请用 --pose 或 --status 提供 2 至 128 个点位")
    require(len(set(names)) == len(names), "点位名称重复")
    require(args.start in names, "起点 start 未登记")
    poses = {name: _positions(list(map(float, q))) for name, *q in args.pose}
    if not args.status:
        return poses
    for name, path in args.status:
        try:
            poses[name], locked = _status_positions(path, args.channel)
        except (ValueError, OverflowError) as exc:
            raise ValueError(f"点位 {name} 的状态导入失败，{exc}") from exc
        if locked:
            print(f"{name} 的快照记录了动作锁，仅供离线起草，未解锁。", file=sys.stderr)
    opening = poses[args.start][6]
    for name, q in poses.items():
        require(abs(q[6] - opening) <= TOLERANCE[6],
                f"{name} 夹爪反馈 {q[6]:.6f} rad 偏离起点 {opening:.6f} rad 超过 {TOLERANCE[6]} rad")
        poses[name] = (*q[:6], opening)
    print(f"保留各点六轴角度，夹爪偏差均在 ±{TOLERANCE[6]} rad 内，"
          f"统一登记为起点 {args.start} 的 {opening:.6f} rad。快照不能证明连续静止或通过健康复检。")
    return poses


def build_draft(*, channel, camera_serial, start, poses, edges):
    """只使用给定的角度与方向，不推断反向路段或现场验收状态。"""
    data = dict(version=1, model="B601-RS", units="rad", channel=channel,
                camera_serial=camera_serial, commissioned=False, start=start,
                poses=poses, edges=edges)
    _parse(data, False)
    return data


def main(argv=None):
    cli = argparse.ArgumentParser(prog="python -m bayhack.rehab_plan", allow_abbrev=False)
    sub = cli.add_subparsers(dest="command", required=True)
    check = sub.add_parser("validate", help="只读核对互动路线或草案", allow_abbrev=False)
    check.add_argument("--plan", type=Path, required=True)
    draft = sub.add_parser("draft", help="按已知角度生成未验收草案", allow_abbrev=False)
    draft.add_argument("--channel", required=True)
    draft.add_argument("--camera-serial", required=True)
    draft.add_argument("--start", required=True)
    draft.add_argument("--pose", nargs=8, action="append", default=[], metavar=("NAME", *MOTORS))
    draft.add_argument("--status", nargs=2, action="append", default=[], metavar=("NAME", "FILE"),
                       help="可重复导入 bayhack.rs status 的 JSON，可与 --pose 混用。夹爪登记值统一取起点")
    draft.add_argument("--edge", nargs=3, action="append", required=True, metavar=("FROM", "TO", "SECONDS"))
    draft.add_argument("--out", type=Path, required=True)
    args = cli.parse_args(argv)
    try:
        if args.command == "validate":
            plan = load_plan(args.plan, require_commissioned=False)
            status = "文件标为已验收" if plan.commissioned else "未验收草案，不可执行"
            print(f"离线检查通过，{status}。{plan.channel} / {plan.camera_serial}，起点 {plan.start}，"
                  f"{len(plan.poses)} 个点，{len(plan.edges)} 条有向边。未连接设备。")
        else:
            poses = _draft_poses(args)
            edges = [{"from": a, "to": b, "seconds": int(s)} for a, b, s in args.edge]
            data = build_draft(channel=args.channel, camera_serial=args.camera_serial,
                               start=args.start, poses=poses, edges=edges)
            raw = (json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n").encode()
            require(len(raw) <= _MAX_BYTES, "互动路线文件超过 256 KiB，请缩短点位名称或减少路段")
            args.out.parent.mkdir(parents=True, exist_ok=True)
            with args.out.open("xb") as file:
                file.write(raw)
            print(f"已保存未验收草案 {args.out}，不可执行。请逐段核对起点、方向、时长和现场防护。")
        return 0
    except (ValueError, OSError) as exc:
        print(f"互动路线检查失败，{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
