"""Constrained offline RL for postoperative upper-limb rehabilitation.

This module trains a policy for *difficulty and assistance selection*. It never
produces raw motor commands and never imports ROS or CAN. A clinician-provided
protocol envelope remains the hard boundary around every candidate action.

The supported surgery labels are intentionally separate because a six-week
rotator-cuff repair, shoulder arthroplasty, and elbow operation do not share the
same motion restrictions. The built-in demo data is synthetic and is not a
clinical protocol.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from typing import Iterable, Mapping, Sequence


SURGERIES = ("rotator_cuff_repair", "total_shoulder_arthroplasty", "elbow_surgery")
STATE_FIELDS = (
    "pain",
    "fatigue",
    "tracking_error_mm",
    "smoothness",
    "active_effort",
    "compensation",
    "rom_margin",
)
AXES = (
    "shoulder_flexion",
    "shoulder_abduction",
    "shoulder_external_rotation",
    "elbow_flexion",
    "forearm_pronation",
    "forearm_supination",
)
BASE_SPEED_DEG_S = 10.0


def _finite(value, name):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} 必须是有限数值")
    return value


def _bounded(value, low, high, name):
    value = _finite(value, name)
    if not low <= value <= high:
        raise ValueError(f"{name} 必须在 [{low}, {high}] 内")
    return value


@dataclass(frozen=True)
class ClinicalProtocol:
    """A patient-specific safety envelope supplied by a clinician."""

    surgery: str
    postoperative_day: int
    phase: str
    safe_ranges_deg: Mapping[str, tuple[float, float]]
    max_speed_deg_s: float
    max_assist: float
    max_rom_scale: float = 1.0
    max_pain: float = 3.0
    max_fatigue: float = 7.0
    allow_active: bool = True
    allow_assisted: bool = True
    clinician_approved: bool = False

    def __post_init__(self):
        if self.surgery not in SURGERIES:
            raise ValueError(f"未知术式 {self.surgery}")
        if type(self.postoperative_day) is not int or self.postoperative_day < 0:
            raise ValueError("postoperative_day 必须是非负整数")
        if not self.phase:
            raise ValueError("phase 不能为空")
        if set(self.safe_ranges_deg) != set(AXES):
            raise ValueError(f"safe_ranges_deg 必须包含 {AXES}")
        for axis, bounds in self.safe_ranges_deg.items():
            if len(bounds) != 2:
                raise ValueError(f"{axis} 必须有最小和最大角度")
            low, high = (_finite(v, f"{axis} 范围") for v in bounds)
            if low >= high:
                raise ValueError(f"{axis} 的最小角度必须小于最大角度")
        _bounded(self.max_speed_deg_s, 0.01, 180., "max_speed_deg_s")
        _bounded(self.max_assist, 0., 1., "max_assist")
        _bounded(self.max_rom_scale, 0.05, 1., "max_rom_scale")
        _bounded(self.max_pain, 0., 10., "max_pain")
        _bounded(self.max_fatigue, 0., 10., "max_fatigue")
        if not (self.allow_active or self.allow_assisted):
            raise ValueError("至少允许一种训练模式")

    @classmethod
    def from_json(cls, path: str | Path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        ranges = {axis: tuple(data["safe_ranges_deg"][axis]) for axis in AXES}
        data = {**data, "safe_ranges_deg": ranges}
        return cls(**data)

    def to_json(self):
        data = asdict(self)
        data["safe_ranges_deg"] = {axis: list(bounds) for axis, bounds in self.safe_ranges_deg.items()}
        return data

    def validate_action(self, action: "PolicyAction", state: "RehabState") -> tuple[bool, str]:
        if state.pain > self.max_pain:
            return False, "pain_above_limit"
        if state.fatigue > self.max_fatigue:
            return False, "fatigue_above_limit"
        if action.assist_level > self.max_assist + 1e-9:
            return False, "assistance_above_protocol_limit"
        if action.rom_scale > self.max_rom_scale + 1e-9:
            return False, "rom_above_protocol_limit"
        if action.speed_scale * BASE_SPEED_DEG_S > self.max_speed_deg_s + 1e-9:
            return False, "speed_above_protocol_limit"
        if action.assist_level == 0.0 and not self.allow_active:
            return False, "active_mode_not_allowed"
        if action.assist_level > 0.0 and not self.allow_assisted:
            return False, "assisted_mode_not_allowed"
        if state.rom_margin < action.rom_scale - 1e-9:
            return False, "insufficient_rom_margin"
        return True, "accepted"


@dataclass(frozen=True)
class RehabState:
    """Normalized observation for policy training and inference."""

    pain: float
    fatigue: float
    tracking_error_mm: float
    smoothness: float
    active_effort: float
    compensation: float
    rom_margin: float

    def __post_init__(self):
        _bounded(self.pain, 0., 10., "pain")
        _bounded(self.fatigue, 0., 10., "fatigue")
        _bounded(self.tracking_error_mm, 0., 1000., "tracking_error_mm")
        _bounded(self.smoothness, 0., 1., "smoothness")
        _bounded(self.active_effort, 0., 1., "active_effort")
        _bounded(self.compensation, 0., 1., "compensation")
        _bounded(self.rom_margin, 0., 1., "rom_margin")

    @classmethod
    def from_json(cls, data):
        return cls(**{name: data[name] for name in STATE_FIELDS})

    def vector(self):
        return tuple(getattr(self, name) for name in STATE_FIELDS)


@dataclass(frozen=True)
class PolicyAction:
    """High-level action. It is not a robot joint command."""

    assist_level: float
    speed_scale: float
    rom_scale: float
    repetitions: int
    rest_s: float

    def __post_init__(self):
        _bounded(self.assist_level, 0., 1., "assist_level")
        _bounded(self.speed_scale, 0.1, 1., "speed_scale")
        _bounded(self.rom_scale, 0.05, 1., "rom_scale")
        if type(self.repetitions) is not int or not 1 <= self.repetitions <= 20:
            raise ValueError("repetitions 必须在 1 至 20 之间")
        _bounded(self.rest_s, 0., 300., "rest_s")

    def key(self):
        return (round(self.assist_level, 3), round(self.speed_scale, 3),
                round(self.rom_scale, 3), self.repetitions, round(self.rest_s, 3))

    def to_json(self):
        return asdict(self)


@dataclass(frozen=True)
class TrajectoryCandidate:
    """A safe anatomical-space candidate awaiting robot-specific mapping."""

    start_deg: Mapping[str, float]
    target_deg: Mapping[str, float]
    duration_s: float
    assist_level: float
    repetitions: int

    def to_json(self):
        return asdict(self)


def generate_candidate(protocol: ClinicalProtocol, action: PolicyAction,
                       current_deg: Mapping[str, float], direction: Mapping[str, float],
                       *, step_fraction=.1) -> TrajectoryCandidate:
    """Generate one bounded anatomical-space trajectory candidate.

    ``direction`` is supplied by a task planner and contains values in [-1, 1]
    for the six anatomical axes. This function only scales and clips that
    direction to the clinician envelope. It does not map axes to B601-RS joints.
    """
    ok, reason = protocol.validate_action(action, RehabState(
        pain=0., fatigue=0., tracking_error_mm=0., smoothness=1., active_effort=1.,
        compensation=0., rom_margin=1.))
    if not ok:
        raise ValueError(f"动作未通过协议约束: {reason}")
    step_fraction = _bounded(step_fraction, .001, .5, "step_fraction")
    if set(current_deg) != set(AXES) or set(direction) != set(AXES):
        raise ValueError(f"current_deg 和 direction 必须包含 {AXES}")
    target = {}
    start = {}
    max_delta = 0.
    for axis in AXES:
        low, high = protocol.safe_ranges_deg[axis]
        current = _finite(current_deg[axis], f"{axis} 当前角度")
        if not low <= current <= high:
            raise ValueError(f"{axis} 当前角度超出临床范围 [{low}, {high}]")
        delta_direction = _bounded(direction[axis], -1., 1., f"{axis} direction")
        value = min(high, max(low, current + delta_direction * (high-low)
                              * step_fraction * action.rom_scale))
        start[axis] = current
        target[axis] = value
        max_delta = max(max_delta, abs(value-current))
    duration = max(1., max_delta / max(.1, protocol.max_speed_deg_s * action.speed_scale))
    return TrajectoryCandidate(start, target, duration, action.assist_level, action.repetitions)


@dataclass(frozen=True)
class Transition:
    state: RehabState
    action: PolicyAction
    reward: float
    next_state: RehabState
    done: bool
    safety_violation: bool = False

    @classmethod
    def from_json(cls, data):
        return cls(
            state=RehabState.from_json(data["state"]),
            action=PolicyAction(**data["action"]),
            reward=_finite(data["reward"], "reward"),
            next_state=RehabState.from_json(data["next_state"]),
            done=bool(data["done"]),
            safety_violation=bool(data.get("safety_violation", False)),
        )


ACTION_GRID = tuple(
    PolicyAction(assist, speed, rom, repetitions, rest)
    for assist in (0.0, 0.25, 0.5, 0.75, 1.0)
    for speed in (0.4, 0.6, 0.8)
    for rom in (0.4, 0.6, 0.8)
    for repetitions in (3, 5, 8)
    for rest in (30., 60.)
)


class SafetyShield:
    """Filter policy actions through hard clinical and runtime constraints."""

    def __init__(self, protocol: ClinicalProtocol):
        self.protocol = protocol

    def allowed(self, state: RehabState, actions: Iterable[PolicyAction] = ACTION_GRID):
        result = []
        rejected = {}
        for action in actions:
            ok, reason = self.protocol.validate_action(action, state)
            if ok:
                result.append(action)
            else:
                rejected[reason] = rejected.get(reason, 0) + 1
        return tuple(result), rejected


class OfflineQLearner:
    """Conservative fitted Q iteration over a bounded discrete action set.

    The learner only updates from recorded transitions. Unseen state-action
    pairs receive a conservative penalty, so the exported policy prefers actions
    supported by the dataset instead of exploring on a patient.
    """

    def __init__(self, protocol: ClinicalProtocol, *, gamma=.92, alpha=.25,
                 conservative_penalty=.25, bins=(5, 5, 8, 5, 5, 5, 5)):
        self.protocol = protocol
        self.gamma = _bounded(gamma, 0., .999, "gamma")
        self.alpha = _bounded(alpha, .001, 1., "alpha")
        self.conservative_penalty = _bounded(conservative_penalty, 0., 100., "conservative_penalty")
        self.bins = tuple(int(value) for value in bins)
        if len(self.bins) != len(STATE_FIELDS) or any(value < 2 for value in self.bins):
            raise ValueError("bins 必须为七个不小于 2 的整数")
        self.q = {}
        self.counts = {}

    def state_key(self, state: RehabState):
        values = state.vector()
        scales = (10., 10., 100., 1., 1., 1., 1.)
        result = []
        for value, scale, size in zip(values, scales, self.bins):
            normalized = min(1., max(0., value / scale))
            result.append(min(size - 1, int(normalized * size)))
        return tuple(result)

    @staticmethod
    def action_key(action: PolicyAction):
        return action.key()

    def _value(self, state_key, action_key):
        return self.q.get(state_key, {}).get(action_key, -self.conservative_penalty)

    def fit(self, transitions: Sequence[Transition], epochs=30):
        if not transitions:
            raise ValueError("数据集不能为空")
        if type(epochs) is not int or not 1 <= epochs <= 10_000:
            raise ValueError("epochs 必须在 1 至 10000 之间")
        for transition in transitions:
            if transition.safety_violation:
                self._update(transition, -abs(transition.reward) - self.conservative_penalty)
        for _ in range(epochs):
            for transition in transitions:
                current = self.state_key(transition.state)
                action = self.action_key(transition.action)
                if transition.done:
                    target = transition.reward
                else:
                    next_key = self.state_key(transition.next_state)
                    next_values = [self._value(next_key, self.action_key(candidate))
                                   for candidate in ACTION_GRID]
                    target = transition.reward + self.gamma * max(next_values)
                target -= self.conservative_penalty / math.sqrt(1 + self.counts.get((current, action), 0))
                self._update(transition, target)
        return self

    def _update(self, transition, target):
        state_key = self.state_key(transition.state)
        action_key = self.action_key(transition.action)
        values = self.q.setdefault(state_key, {})
        previous = values.get(action_key, -self.conservative_penalty)
        values[action_key] = previous + self.alpha * (target - previous)
        key = (state_key, action_key)
        self.counts[key] = self.counts.get(key, 0) + 1

    def select(self, state: RehabState):
        shield = SafetyShield(self.protocol)
        candidates, rejected = shield.allowed(state)
        if not candidates:
            raise ValueError(f"当前状态没有通过临床约束的动作: {rejected}")
        state_key = self.state_key(state)
        values = [(self._value(state_key, self.action_key(action)), action) for action in candidates]
        score, action = max(values, key=lambda item: (item[0], -item[1].assist_level,
                                                       -item[1].rom_scale, -item[1].speed_scale))
        return {"action": action, "score": score, "state_key": state_key,
                "candidate_count": len(candidates), "rejected": rejected}

    def save(self, path: str | Path):
        data = {
            "format": "bayhack.rehab-constrained-offline-rl",
            "version": 1,
            "policy_type": "conservative_tabular_q",
            "protocol": self.protocol.to_json(),
            "gamma": self.gamma,
            "alpha": self.alpha,
            "conservative_penalty": self.conservative_penalty,
            "bins": list(self.bins),
            "q": [{"state": list(state), "action": list(action), "value": value}
                  for state, actions in self.q.items() for action, value in actions.items()],
            "counts": [{"state": list(state), "action": list(action), "count": count}
                       for (state, action), count in self.counts.items()],
        }
        Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if data.get("format") != "bayhack.rehab-constrained-offline-rl" or data.get("version") != 1:
            raise ValueError("策略文件格式不受支持")
        learner = cls(ClinicalProtocol(**{
            **data["protocol"],
            "safe_ranges_deg": {axis: tuple(bounds)
                                for axis, bounds in data["protocol"]["safe_ranges_deg"].items()},
        }), gamma=data["gamma"], alpha=data["alpha"],
                       conservative_penalty=data["conservative_penalty"], bins=data["bins"])
        for item in data["q"]:
            learner.q.setdefault(tuple(item["state"]), {})[tuple(item["action"])] = item["value"]
        for item in data["counts"]:
            learner.counts[(tuple(item["state"]), tuple(item["action"]))] = item["count"]
        return learner


def load_transitions(path: str | Path):
    rows = []
    for line_number, line in enumerate(Path(path).read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            rows.append(Transition.from_json(json.loads(line)))
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            raise ValueError(f"第 {line_number} 行训练数据无效: {exc}") from exc
    return rows


def demo_protocol(surgery="rotator_cuff_repair"):
    """Return a synthetic envelope for offline demos only."""
    return ClinicalProtocol(
        surgery=surgery,
        postoperative_day=42,
        phase="active_assisted",
        safe_ranges_deg={axis: (0., 45.) for axis in AXES},
        max_speed_deg_s=5.,
        max_assist=.75,
        max_rom_scale=.6,
        clinician_approved=False,
    )


def demo_transitions(protocol, count=240):
    """Generate deterministic synthetic data to validate the trainer offline."""
    rows = []
    for index in range(count):
        difficulty = (index % 8) / 10
        state = RehabState(
            pain=1.0 + difficulty,
            fatigue=1.5 + difficulty * 2,
            tracking_error_mm=4. + difficulty * 8,
            smoothness=max(.2, 1. - difficulty),
            active_effort=max(.2, 1. - difficulty / 2),
            compensation=difficulty / 2,
            rom_margin=.75 - difficulty / 4,
        )
        action = ACTION_GRID[index % len(ACTION_GRID)]
        violation = action.rom_scale > protocol.max_rom_scale or action.assist_level > protocol.max_assist
        reward = (1.2 * state.active_effort + .8 * state.smoothness
                  - .5 * state.tracking_error_mm / 10 - 1.5 * state.compensation
                  - (5. if violation else 0.))
        next_state = RehabState(
            pain=min(10., state.pain + (.4 if violation else -.05)),
            fatigue=min(10., state.fatigue + .15),
            tracking_error_mm=max(0., state.tracking_error_mm - .1),
            smoothness=state.smoothness,
            active_effort=state.active_effort,
            compensation=state.compensation,
            rom_margin=state.rom_margin,
        )
        rows.append(Transition(state, action, reward, next_state, index == count - 1, violation))
    return rows


def _write_demo_dataset(path, transitions):
    lines = []
    for row in transitions:
        lines.append(json.dumps({
            "state": asdict(row.state), "action": row.action.to_json(), "reward": row.reward,
            "next_state": asdict(row.next_state), "done": row.done,
            "safety_violation": row.safety_violation,
        }, ensure_ascii=False))
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    sub = parser.add_subparsers(dest="command", required=True)
    demo = sub.add_parser("demo", help="生成合成数据并训练离线策略，不连接真机")
    demo.add_argument("--surgery", choices=SURGERIES, default=SURGERIES[0])
    demo.add_argument("--dataset", type=Path, default=Path("runs/rehab_rl_demo.jsonl"))
    demo.add_argument("--out", type=Path, default=Path("runs/rehab_rl_demo_policy.json"))
    demo.add_argument("--epochs", type=int, default=30)
    train = sub.add_parser("train", help="从 JSONL 离线数据训练策略，不连接真机")
    train.add_argument("--dataset", type=Path, required=True)
    train.add_argument("--protocol", type=Path, required=True)
    train.add_argument("--out", type=Path, required=True)
    train.add_argument("--epochs", type=int, default=30)
    select = sub.add_parser("select", help="用已训练策略选择一个安全的高层动作")
    select.add_argument("--policy", type=Path, required=True)
    select.add_argument("--state", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.command == "demo":
        protocol = demo_protocol(args.surgery)
        transitions = demo_transitions(protocol)
        args.dataset.parent.mkdir(parents=True, exist_ok=True)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        _write_demo_dataset(args.dataset, transitions)
    else:
        protocol = None
        transitions = None
    if args.command in ("demo", "train"):
        if args.command == "train":
            protocol = ClinicalProtocol.from_json(args.protocol)
            transitions = load_transitions(args.dataset)
        learner = OfflineQLearner(protocol).fit(transitions, epochs=args.epochs)
        learner.save(args.out)
        print(json.dumps({"policy": str(args.out), "transitions": len(transitions),
                          "states": len(learner.q), "action_count": len(ACTION_GRID),
                          "clinical_approval_required": not protocol.clinician_approved},
                         ensure_ascii=False, indent=2))
        return 0
    learner = OfflineQLearner.load(args.policy)
    state = RehabState.from_json(json.loads(args.state.read_text(encoding="utf-8")))
    decision = learner.select(state)
    print(json.dumps({"action": decision["action"].to_json(),
                      "score": decision["score"], "state_key": decision["state_key"],
                      "candidate_count": decision["candidate_count"],
                      "rejected": decision["rejected"],
                      "clinical_approval_required": not learner.protocol.clinician_approved},
                     ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
