"""Fold, move and hold through Seeed's cancellable six-joint Action."""
import math
import random

from . import rs_guard as guard
from .rehab_arm import RehabArm
from .rs import LIMITS, MOTORS, SETTLED_SPEED_RAD_S, TOLERANCE, feedback_pose, require
from .rs_limits import check_duration
from .rs_move_plan import plan_move
from .sequence_arm import ActionPort, ZERO_TOLERANCE
from .stillness import ENCODER_FILTER_S


FOLDED = (0.,) * 6  # Seeed RS MoveIt SRDF named state "home".
FOLDED_START_RAD = math.radians(8)
FOLD_SECONDS = 3.
MOVE_SECONDS = 4.
# Compact training envelope in degrees, intersected with the official limits.
# Independently sampling the entire URDF joint box can swing past the workcell.
TRAINING_DEGREES = ((-25, 25), (12, 32), (18, 45), (-25, 25), (-20, 20), (-35, 35))
TRAINING_RANGES = tuple((max(low, math.radians(a)), min(high, math.radians(b)))
                        for (a, b), (low, high) in zip(TRAINING_DEGREES, LIMITS))
MAX_CANDIDATES = 32
MAX_HOLD_GAP_NS = 100_000_000


def folded_motion(positions):
    feedback_pose(positions)
    require(all(abs(angle) <= FOLDED_START_RAD for angle in positions[:6]),
            "启动姿态离官方折叠位过远；请按工位流程从折叠位启动（六轴各 ±8° 内）")
    require(abs(positions[6]) <= TOLERANCE[6], "启动时夹爪须已空载闭合，接近官方 0 rad")
    return plan_move(positions, FOLDED, FOLD_SECONDS, measured=True, allow_stationary=True)


def random_motion(positions, rng, poll):
    """Reject unsuitable candidates before opening a new Action goal."""
    feedback_pose(positions)
    last_error = None
    for _ in range(MAX_CANDIDATES):
        poll()
        target = tuple(rng.uniform(low, high) for low, high in TRAINING_RANGES)
        try:
            return plan_move(positions, target, MOVE_SECONDS, measured=True)
        except ValueError as exc:
            last_error = exc
    raise ValueError(f"本轮未找到通过运动学检查的姿态，保持当前位置。{last_error}") from last_error


class EncoderHold:
    """Use measured encoder motion to establish a continuous RS hold window."""

    def __init__(self):
        self.window = guard.StationaryPositions()
        self.last_positions = None
        self.speed = [0.] * len(MOTORS)
        self.ready = False

    def update(self, positions, stamps):
        previous = self.window.latest
        if previous is not None:
            elapsed = tuple(b-a for a, b in zip(previous, stamps))
            require(all(dt >= 0 for dt in elapsed), "停稳复检时电机反馈时间戳倒退")
            if any(dt > MAX_HOLD_GAP_NS for dt in elapsed):
                self.window.update(None, stamps)
                self.speed = [0.] * len(MOTORS)
                self.last_positions = positions
                self.ready = False
                return
            # Seeed RS gravity-compensation example derives velocity from
            # encoder positions because RobStride mechVel is not reliable in rad/s.
            for i, dt_ns in enumerate(elapsed):
                if dt_ns:
                    dt = dt_ns / 1e9
                    alpha = -math.expm1(-dt / ENCODER_FILTER_S)
                    velocity = (positions[i] - self.last_positions[i]) / dt
                    self.speed[i] += alpha * (velocity - self.speed[i])
                else:
                    require(positions[i] == self.last_positions[i], f"{MOTORS[i]} 位置改变但反馈时间戳未更新")
        self.last_positions = positions
        quiet = all(abs(v) <= SETTLED_SPEED_RAD_S for v in self.speed)
        self.ready = self.window.update(positions if quiet else None, stamps)

    def detail(self):
        return "，".join(f"{name} {v:+.4f}" for name, v in zip(MOTORS, self.speed))


class AutonomousArm(RehabArm):
    """Keep the verified pose while the game waits for a new round."""

    def __init__(self, driver, channel, poll, check_scene):
        super().__init__(driver, channel, poll)
        self.check_scene = check_scene
        self.rng = random.SystemRandom()
        self.fold_verified = False
        self.hold_window = EncoderHold()

    def _open_port(self):
        self.driver.check_actions(trajectory_only=True)
        return ActionPort(self.driver, trajectory_only=True)

    def _watch(self):
        state = super()._watch()
        if state.state == "IDLE":
            self.hold_window.update(state.positions, self.driver.feedback_stamps())
        elif self.hold_window.last_positions is not None:
            self.hold_window = EncoderHold()
        return state

    def _check_hold(self):
        if self.driver.health is not None:
            super()._check_hold()
        state = self._watch()
        guard.check_idle(state)
        require(self.hold_window.ready, "未确认连续 0.35 秒停稳，编码器估速（rad/s）：" + self.hold_window.detail())

    def _stationary(self, reference, *, at_zero=False):
        self.hold_window = EncoderHold()
        state = None

        def ready():
            nonlocal state
            state = self._watch()
            guard.check_idle(state)
            require(state.at_target(reference), "停稳复检时位置偏离预期："
                    + "，".join(guard.position_errors(state.positions, reference, "复检目标")))
            if at_zero and any(abs(q) >= ZERO_TOLERANCE for q in state.positions[:6]):
                self.hold_window = EncoderHold()
                return False
            return self.hold_window.ready

        failure = "未确认七路编码器连续停稳 0.35 秒"
        if at_zero:
            failure += "并到达官方折叠零位"
        try:
            self.driver.wait(ready, 3., failure)
        except ValueError as exc:
            if str(exc) != failure:
                raise
            raise ValueError(f"{failure}，编码器估速（rad/s，上限 {SETTLED_SPEED_RAD_S:g}）："
                             f"{self.hold_window.detail()}") from exc
        return state

    def _prepare_start(self, motion):
        self._check_hold()

    def _check_start(self, state, motion):
        guard.check_idle(state)
        require(state.at_target(motion.start), "发令前实测位置偏离已检查的轨迹起点")
        check_duration(state.positions, motion.end, motion.seconds)

    def _arrival(self, motion):
        # A successful Action alone confirms the final target was sent. Wait
        # for the new IDLE event, fresh encoder positions and actual settling.
        self.driver.fresh_settled(ENABLED_CODES, motion.end, 2, self._watch,
                                  after_status=self.before_action, position_only=True)
        return self._stationary(motion.end, at_zero=motion.end[:6] == FOLDED)

    def fold(self):
        with self._operation():
            require(not self.fold_verified and not self.has_moved, "折叠轨迹只在训练开始时执行一次")
            motion, _ = folded_motion(self._watch().positions)
            print("正在前往 Seeed 折叠零位，六轴目标 rad [0, 0, 0, 0, 0, 0]。", flush=True)
            final = self._move(motion, verify_travel=False, refresh=lambda positions: folded_motion(positions)[0],
                               before_send=self.check_scene)
            self.fold_verified = True
            return final

    def move_random(self):
        with self._operation():
            require(self.fold_verified, "须先核验官方折叠零位")
            motion, _ = random_motion(self._watch().positions, self.rng, self.poll)

            def refresh(positions):
                checked, geometry = plan_move(positions, motion.end[:6], motion.seconds, measured=True)
                angles = [round(math.degrees(angle), 2) for angle in checked.end[:6]]
                print(f"随机目标 J1–J6（度）{angles}，检查 {geometry['samples']} 个轨迹姿态，"
                      f"最低连杆原点 {geometry['min_height_mm']:.1f} mm。", flush=True)
                return checked

            return self._move(motion, refresh=refresh, before_send=self.check_scene)
