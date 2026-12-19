"""Fold, move and hold through Seeed's cancellable six-joint Action."""
import math
import random

from . import rs_guard as guard
from .rehab_arm import RehabArm
from .rs import ENABLED_CODES, LIMITS, TOLERANCE, feedback_pose, require
from .rs_limits import check_duration
from .rs_move_plan import plan_move
from .sequence_arm import ActionPort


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


class AutonomousArm(RehabArm):
    """Keep the verified pose while the game waits for a new round."""

    hold_tolerance = TOLERANCE

    def __init__(self, driver, channel, poll, check_scene, *, action_finished=None):
        super().__init__(driver, channel, poll)
        self.check_scene = check_scene
        self.action_finished = action_finished
        self.rng = random.SystemRandom()
        self.fold_verified = False

    def _open_port(self):
        self.driver.check_actions(trajectory_only=True)
        return ActionPort(self.driver, trajectory_only=True)

    def _check_hold(self):
        guard.check_idle(self._watch())

    def _confirm_pose(self, reference):
        # A fresh encoder group also lets the initial CAN check measure traffic.
        self.driver.await_fresh_feedback(after=self.driver.feedback_stamps())
        state = self._watch()
        guard.check_idle(state)
        require(state.at_target(reference), "实测位置偏离轨迹参考起点："
                + "，".join(guard.position_errors(state.positions, reference, "参考起点")))
        return state

    def _prepare_start(self, motion):
        self._check_hold()

    def _check_start(self, state, motion):
        guard.check_idle(state)
        require(state.at_target(motion.start), "发令前实测位置偏离已检查的轨迹起点")
        check_duration(state.positions, motion.end, motion.seconds)

    def _arrival(self, motion):
        # A successful Action confirms the target was sent. Require the new
        # IDLE event and fresh encoder feedback at that target before scoring.
        folding = motion.end[:6] == FOLDED
        if folding:
            print(f"折叠轨迹已执行，正在核验六轴位置（训练容差 ±{TOLERANCE[0]:g} rad）。", flush=True)
        # Allow the same endpoint correction time as the Seeed RS homing SDK.
        return self.driver.fresh_settled(ENABLED_CODES, motion.end, 3. if folding else 2., self._watch,
                                         after_status=self.before_action, position_only=True)

    def fold(self):
        with self._operation():
            require(not self.fold_verified and not self.has_moved, "折叠轨迹只在训练开始时执行一次")
            motion, _ = folded_motion(self._watch().positions)
            print("已规划 Seeed 折叠零位，六轴目标 rad [0, 0, 0, 0, 0, 0]。", flush=True)
            final = self._move(motion, verify_travel=False, refresh=lambda positions: folded_motion(positions)[0],
                               before_send=self.check_scene, after_action=self.action_finished)
            self.fold_verified = True
            measured = [round(math.degrees(angle), 3) for angle in final.positions[:6]]
            print(f"折叠到位已核验，J1–J6 实测（度）{measured}。", flush=True)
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

            return self._move(motion, refresh=refresh, before_send=self.check_scene,
                              after_action=self.action_finished)
