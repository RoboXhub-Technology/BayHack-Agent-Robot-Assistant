"""Reusable motion service for the CLI, desktop and future autonomous features."""
from dataclasses import dataclass
import math
import sys
import threading
import time

from .rs import ENABLED_CODES, Motion, State, feedback_pose, operator_lock, require
from .rs_move_plan import plan_move


class MotionStopped(KeyboardInterrupt):
    """Cooperative cancellation; never shuts down the Seeed controller."""


@dataclass(frozen=True)
class RunSettings:
    channel: str = "can2"
    seconds: float = 4.
    cycles: int = 3
    amplitude_rad: float = .12
    target_rad: tuple | None = None


class SimulatedBackend:
    """Explicit, deterministic development backend, with no ROS/CAN imports."""
    def __init__(self, stop, update=lambda state: None):
        self.stop, self.update = stop, update
        self.positions = (0.,) * 7

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def state(self):
        return State(self.positions, (0.,)*7, ENABLED_CODES, True, True, "mit", "IDLE", ())

    def move(self, channel, motion):
        began = time.monotonic()
        while True:
            check_stop(self.stop)
            u = min(1., (time.monotonic()-began) / motion.seconds)
            s = 10*u**3-15*u**4+6*u**5
            self.positions = tuple(a+(b-a)*s for a, b in zip(motion.start, motion.end))
            state = self.state()
            self.update(state)
            if u >= 1:
                return state
            self.stop.wait(.02)


class RosBackend:
    def __init__(self, stop, update=lambda state: None):
        self.stop, self.update = stop, update
        self.log = print

    def __enter__(self):
        from .rs_connection import align_controller_environment
        align_controller_environment(log=self.log)
        from .rs_ros import Driver
        self.driver = Driver(wait_for_feedback=False).__enter__()
        self.next_update = 0.
        self.driver.on_spin = self.pump
        try:
            self.driver.await_feedback()
        except BaseException:
            self.driver.__exit__(*sys.exc_info())
            raise
        return self

    def __exit__(self, *exc):
        self.driver.on_spin = None
        self.driver.__exit__(*exc)

    def pump(self):
        check_stop(self.stop)
        if (time.monotonic() >= self.next_update and self.driver.status is not None
                and len(self.driver.motors) == 7):
            self.update(self.state())
            self.next_update = time.monotonic()+.1

    def state(self):
        return self.driver.state()

    def prepare_motion(self, channel, *, log):
        return self.driver.prepare_motion(channel, log=log)

    def move(self, channel, motion):
        check_stop(self.stop)
        self.driver.execute(channel, ENABLED_CODES, motion, verify_motion=True)
        state = self.state()
        self.update(state)
        return state


def check_stop(stop):
    if stop.is_set():
        raise MotionStopped("已请求停止，不再发送新目标")


class MotionContext:
    """Feature API: read state, validate a target and execute one segment."""
    def __init__(self, backend, settings, stop, log):
        self.backend, self.settings, self.stop, self.log = backend, settings, stop, log

    def snapshot(self):
        check_stop(self.stop)
        return self.backend.state()

    def state(self):
        state = self.snapshot()
        state.check(ENABLED_CODES)
        return state

    def move_to(self, target):
        state = self.state()
        motion, geometry = plan_move(state.positions, target, self.settings.seconds, measured=True)
        check_stop(self.stop)
        self.log(f"六轴目标（度）：{[round(math.degrees(q), 2) for q in motion.end[:6]]}，"
                 f"{motion.seconds:g} 秒，运动学采样 {geometry['samples']} 点")
        return self.backend.move(self.settings.channel, motion)


def round_trip(context):
    """Move J6 from its measured origin and back; preserve all other axes."""
    settings = context.settings
    require(type(settings.cycles) is int and 1 <= settings.cycles <= 1000, "往返次数须为 1 至 1000")
    require(type(settings.amplitude_rad) in (float, int)
            and math.isfinite(settings.amplitude_rad) and settings.amplitude_rad > 0,
            "往返幅度须为正有限数值")
    measured = context.state().positions
    origin = feedback_pose(measured)
    target = list(origin[:6])
    from .rs import LIMITS
    delta = settings.amplitude_rad
    target[5] += delta if origin[5] + delta <= LIMITS[5][1] else -delta
    # Validate both directions before the first command.
    outward, _ = plan_move(measured, target, settings.seconds, measured=True)
    plan_move(outward.end, origin[:6], settings.seconds)
    for cycle in range(settings.cycles):
        context.log(f"往返 {cycle+1}/{settings.cycles}")
        context.move_to(target)
        context.move_to(origin[:6])


def move_target(context):
    require(context.settings.target_rad is not None, "请填写六轴绝对角度")
    context.move_to(context.settings.target_rad)


def read_status(context):
    state = context.snapshot()
    context.log(f"控制器 {state.mode} / {state.state}，enabled={state.enabled}，"
                f"control_loop_active={state.active}，状态码={state.codes}，错误={state.errors}")
    context.log(f"实测六轴（度）：{[round(math.degrees(q), 3) for q in state.positions[:6]]}，"
                f"夹爪 {state.positions[6]:.6f} rad")


@dataclass(frozen=True)
class Feature:
    key: str
    title: str
    run: object


# Add another Feature here to expose it in the desktop task selector. Its
# implementation receives MotionContext, so all targets use the same checks.
FEATURES = (
    Feature("status", "读取机械臂状态", read_status),
    Feature("round-trip", "自主往返验证（J6）", round_trip),
    Feature("move", "执行六轴目标", move_target),
)


def run_feature(key, settings, *, simulate=False, stop=None, log=print,
                update=lambda state: None, backend_factory=None):
    stop = stop if stop is not None else threading.Event()
    feature = next((f for f in FEATURES if f.key == key), None)
    require(feature is not None, f"未知功能 {key}")
    factory = backend_factory or (SimulatedBackend if simulate else RosBackend)
    from contextlib import nullcontext
    with nullcontext() if simulate or key == "status" else operator_lock():
        check_stop(stop)
        session = factory(stop, update)
        if hasattr(session, "log"):
            session.log = log
        with session as backend:
            if not simulate and hasattr(backend, "driver"):
                require(backend.driver.identity() == settings.channel, "控制器 CAN 通道不符")
            context = MotionContext(backend, settings, stop, log)
            update(context.snapshot())
            if key != "status":
                prepare = getattr(backend, "prepare_motion", None)
                if prepare is not None:
                    prepare(settings.channel, log=log)
                context.state()
            feature.run(context)
            check_stop(stop)
            update(context.snapshot() if key == "status" else context.state())
    log("状态读取完成" if key == "status" else "模拟任务完成" if simulate else "真机任务完成，已核验反馈")
