"""B601-RS operator CLI. Model replies and image coordinates never enter the driver."""
import argparse
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import sys

from .planning import STEPS, unique_object
from .rs_limits import LIMITS, check_duration

JOINTS = tuple(f"joint{i}" for i in range(1, 7))
MOTORS = JOINTS + ("gripper",)
# Six RS URDF joints followed by the independent gripper MOTOR (not finger travel).
SITE = Path.home() / ".config" / "bayhack" / "b601-rs.json"
EXAMPLE = Path(__file__).resolve().parents[1] / "skills/rebot-b601-rs/references/example.json"
TOLERANCE = (0.025,) * 6 + (0.08,)
SETTLED_SPEED_RAD_S = 0.05
# The pinned Seeed RS SDK recognizes home within .01 rad. Apply that
# tolerance only to measured J2/J3 below zero; commanded limits stay exact.
ZERO_FEEDBACK_RAD = .01
# MotorBridge maps RobStride mode_state 2 to ENABLED.
ENABLED_CODES = (2,) * len(MOTORS)
AVAILABLE = STEPS + ("inspect_pose", "retreat")


def require(ok, message):
    if not ok:
        raise ValueError(message)


class PositionLimitError(ValueError):
    """Identify out-of-range axes without parsing diagnostic text."""
    def __init__(self, violations):
        self.axes = tuple(name for name, *_ in violations)
        super().__init__("，".join(f"{name} = {value:.6f} rad 超出范围 [{low}, {high}]"
                                 for name, value, low, high in violations))


def pose(values, *, gripper_feedback_only=False):
    require(isinstance(values, list) and len(values) == 7, "需要六轴和夹爪电机共七个 rad 值")
    violations = []
    for name, value, (low, high) in zip(MOTORS, values, LIMITS):
        require(type(value) in (float, int) and math.isfinite(value), f"{name} 数值非法")
        if name == "gripper" and gripper_feedback_only:
            continue
        if not low <= value <= high:
            violations.append((name, value, low, high))
    if violations:
        raise PositionLimitError(violations)
    return tuple(float(x) for x in values)


def feedback_pose(values):
    """Get a legal six-axis command origin without changing the state report."""
    projected = list(values)
    if len(projected) == 7:
        for i in (1, 2):
            angle = projected[i]
            if type(angle) in (float, int) and -ZERO_FEEDBACK_RAD < angle < 0:
                projected[i] = 0.
    return pose(projected, gripper_feedback_only=True)


def check_gripper_feedback(position, limits=LIMITS[-1]):
    low, high = limits
    require(low <= position <= high,
            f"夹爪反馈 {position:.6f} rad 超出配置范围 [{low}, {high}]。请核对夹爪零位与控制器限位")


@dataclass(frozen=True)
class Motion:
    name: str
    start: tuple
    end: tuple
    seconds: float | None

    @property
    def gripper(self):
        return self.seconds is None

    def summary(self):
        return {"skill": self.name, "action": "gripper/command" if self.gripper else "follow_joint_trajectory",
                "start_rad": self.start, "end_rad": self.end, "arm_seconds": self.seconds}


def parse_site(raw, *, example=False):
    data = json.loads(raw, object_pairs_hook=unique_object)
    required = {"model", "channel", "commissioned", "healthy_codes", "poses", "skills"}
    require(isinstance(data, dict) and data.keys() == required, "工位字段不符合规范")
    require(data["model"] == "B601-RS" and type(data["commissioned"]) is bool,
            "需要 B601-RS 工位配置")
    channel, codes = data["channel"], data["healthy_codes"]
    require(isinstance(channel, str) and re.fullmatch(r"can[0-9]+", channel), "需要实际 SocketCAN 名称")
    require(isinstance(codes, list) and len(codes) == 7 and all(
        type(c) is int and 0 <= c <= 255 for c in codes), "需要七个经现场确认的健康状态码")
    require(isinstance(data["poses"], dict) and isinstance(data["skills"], dict)
            and data["skills"], "需要 poses 和非空 skills")
    poses = {name: pose(q) for name, q in data["poses"].items()}
    motions = {}
    for name, spec in data["skills"].items():
        grip = name in ("open_gripper", "close_gripper")
        keys = {"from", "to"} if grip else {"from", "to", "seconds"}
        require(name in AVAILABLE and isinstance(spec, dict) and spec.keys() == keys,
                f"动作未许可或字段错误 {name}")
        require(all(isinstance(spec[k], str) and spec[k] in poses for k in ("from", "to")),
                f"{name} 引用了未知点位")
        a, b = poses[spec["from"]], poses[spec["to"]]
        seconds = spec.get("seconds")
        if grip:
            distance = (b[6] - a[6]) * (1 if name == "open_gripper" else -1)
            require(a[:6] == b[:6] and distance > 0,
                    "夹爪方向、幅度或六轴姿态不符合约束")
        else:
            check_duration(a, b, seconds)
            delta = max(abs(x - y) for x, y in zip(a[:6], b[:6]))
            require(a[6] == b[6] and delta > 0, "六轴目标须有变化且夹爪保持不动")
        motions[name] = Motion(name, a, b, seconds)
    # Keep the legacy field readable, but use the official ENABLED mapping.
    return channel, ENABLED_CODES, motions


@dataclass(frozen=True)
class State:
    positions: tuple
    velocities: tuple
    codes: tuple
    enabled: bool
    active: bool
    mode: str
    state: str
    errors: tuple

    def check_controller(self, *, moving=False, expected_state="IDLE"):
        require(self.enabled and self.active and not self.errors, "驱动未就绪或报告故障")
        require(self.state == expected_state or (moving and self.state == "TRAJ_RUNNING"),
                f"控制器状态不允许执行 {self.state}")
        require(self.mode == "mit", "需要处于 MIT 控制模式")
        require(len(self.velocities) == 7 and all(math.isfinite(v) for v in self.velocities),
                "速度反馈异常")
        # A six-axis trajectory uses the gripper only as observed feedback.
        feedback_pose(self.positions)

    def check(self, codes, *, moving=False, expected_state="IDLE"):
        self.check_controller(moving=moving, expected_state=expected_state)
        require(self.codes == codes,
                f"实时电机状态码尚未确认运行模式 {self.codes}（RobStride 运行码为 2；0 也可能是驱动占位值）")

    def at_target(self, target, *, tolerances=TOLERANCE):
        return all(abs(x - y) <= margin for x, y, margin in zip(self.positions, target, tolerances))

    def settled(self, target):
        return self.at_target(target) and all(abs(v) <= SETTLED_SPEED_RAD_S for v in self.velocities)

    def check_start(self, motion, codes):
        self.check(codes)
        require(self.settled(motion.start), "机械臂未静止或偏离示教起点")
        if motion.gripper:
            check_gripper_feedback(self.positions[6])
            d = motion.end[6] - self.positions[6]
            require((d if motion.name == "open_gripper" else -d) > 0,
                    "实测夹爪位移方向或幅度异常")
        else:
            check_duration(self.positions, motion.end, motion.seconds)


@contextmanager
def operator_lock():
    """Prevent concurrent command streams; the OS releases this mutex on exit."""
    lock_path = SITE.with_suffix(".lock")
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open("a", encoding="utf-8") as lock:
        try:
            if sys.platform == "win32":
                import msvcrt
                lock.seek(0)
                msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (BlockingIOError, PermissionError) as exc:
            raise ValueError("BayHack 工位锁不可用，请检查是否已有命令在运行") from exc
        yield


def dispatch(args):
    if args.command == "safe-home":
        from .rs_home import run_home
        return run_home(args.channel, execute=args.execute)
    if args.command == "status":
        from .rs_ros import Driver
        with Driver() as driver:
            return driver.describe(check_actions=args.check_actions)
    if args.command == "demo":
        from .rs_demo import run_demo
        return run_demo(args.demo, args.channel, execute=args.execute)

    example = getattr(args, "example", False)
    path = EXAMPLE if example else SITE
    with operator_lock() if args.command == "execute" else nullcontext():
        channel, codes, motions = parse_site(path.read_text(encoding="utf-8"), example=example)
        if args.command == "preview":
            selected = motions.values()
            if args.skill:
                require(args.skill in motions, f"未登记动作 {args.skill}")
                selected = (motions[args.skill],)
            return {"mode": "offline", "example": example, "channel": channel,
                    "motions": [m.summary() for m in selected]}
        require(not example and args.skill in motions, "动作未在本机工位登记")
        motion = motions[args.skill]
        from .rs_ros import Driver
        with Driver() as driver:
            return driver.execute(channel, codes, motion, verify_motion=args.verify_motion)


def main(argv=None):
    cli = argparse.ArgumentParser(prog="python3 -m bayhack.rs", allow_abbrev=False)
    sub = cli.add_subparsers(dest="command", required=True)
    status = sub.add_parser("status", help="只读已有 ROS 驱动的状态")
    status.add_argument("--check-actions", action="store_true", help="核对官方节点公布的两个动作接口")
    home = sub.add_parser("safe-home", allow_abbrev=False, help="只读预检 Seeed 闭爪及六轴回零")
    home.add_argument("--channel", required=True)
    home.add_argument("--execute", action="store_true", help="直接请求一次官方回零")
    preview = sub.add_parser("preview", help="离线检查示教动作")
    preview.add_argument("--example", action="store_true", help="仅检查内置示例")
    preview.add_argument("--skill", choices=AVAILABLE, help="仅显示指定动作")
    run = sub.add_parser("execute", help="执行单个本地示教动作，无验证码")
    run.add_argument("skill", choices=AVAILABLE)
    run.add_argument("--verify-motion", action="store_true", help="测试时要求至少一个目标轴的起点在到位容差外")
    demo = sub.add_parser("demo", help="预览或执行一个内置空载演示")
    demo.add_argument("demo", choices=("wrist", "gripper"))
    demo.add_argument("--channel", default="can2", help="官方驱动使用的 SocketCAN 通道，默认 can2")
    demo.add_argument("--execute", action="store_true", help="直接执行，默认只读预览")
    args = cli.parse_args(argv)
    try:
        print(json.dumps(dispatch(args), ensure_ascii=False, indent=2, allow_nan=False))
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print(f"操作中止，{type(exc).__name__} {exc}", file=sys.stderr)
        if args.command == "execute" or (args.command in ("demo", "safe-home") and args.execute):
            print("请现场确认运动与夹爪状态。结果不明时按现场急停流程处理，勿自动重试。", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
