"""Feedback and MIT-mode checks. No persistent inhibition or operator challenges."""
from contextlib import contextmanager
import re
import time

from .rs import ENABLED_CODES, MOTORS, TOLERANCE, check_gripper_feedback, operator_lock, require
from .rs_ros import Driver

STILL_SPAN_RAD = (0.008,) * 6 + (0.01,)
STILL_DURATION_NS = 350_000_000


def check_channel(driver, channel):
    require(re.fullmatch(r"can[0-9]+", channel), "请指定实际 CAN 接口")
    require(driver.identity() == channel, f"控制器 CAN 通道与 {channel} 不符")
    driver.prepare_motion(channel)


def check_idle(state, *, home=False):
    state.check(ENABLED_CODES)
    require(state.mode == "mit", "需要处于 MIT 控制模式")
    check_gripper_feedback(state.positions[6], (-.5, 5))


class StationaryPositions:
    """Check actual encoder travel over three or more fresh sets of joint samples."""
    def __init__(self, baseline=None):
        self.started = None
        self.latest = self.last_group = baseline

    def reset(self):
        self.started = None
        self.last_group = self.latest

    def update(self, positions, stamps):
        if self.latest is not None:
            require(all(current >= last for current, last in zip(stamps, self.latest)), "反馈时间戳倒退")
        self.latest = stamps
        if positions is None:
            self.reset()
            return False
        fresh = self.last_group is None or all(current > last for current, last in zip(stamps, self.last_group))
        if self.started is None:
            if not fresh:
                return False
            self.started = self.last_group = stamps
            self.low = self.high = positions
            self.groups = 1
            return False
        low = tuple(map(min, self.low, positions))
        high = tuple(map(max, self.high, positions))
        if any(b - a > limit for a, b, limit in zip(low, high, STILL_SPAN_RAD)):
            self.reset()
            return False
        self.low, self.high = low, high
        if fresh:
            self.last_group = stamps
            self.groups += 1
        return self.groups >= 3 and all(current - first >= STILL_DURATION_NS
                                        for current, first in zip(stamps, self.started))


def position_errors(positions, target, label):
    """Describe deviations from a named reference using already checked readings."""
    for name, actual, expected, tolerance in zip(MOTORS, positions, target, TOLERANCE):
        delta = actual - expected
        if abs(delta) > tolerance:
            yield f"{name} 位置偏差（实测 - {label}）{delta:+.6f} rad，容差 ±{tolerance:g} rad"


def stationary(driver, *, home=False, reference=None, at_zero=False, monitor=None):
    """Require a full window of fresh, valid readings. Never wait out a fault."""
    window = StationaryPositions(driver.feedback_stamps())
    first = driver.state()
    check_idle(first, home=home)
    initial = first.positions if reference is None else reference
    state = None

    def ready():
        nonlocal state
        if monitor is not None:
            monitor()
        state = driver.state()
        check_idle(state, home=home)
        if not all(abs(a - b) <= tol for a, b, tol in zip(state.positions, initial, TOLERANCE)):
            details = position_errors(state.positions, initial, "复检起点")
            raise ValueError("关节位置偏离复检起点，按未舍入的反馈值判定。\n" + "\n".join(details))
        if at_zero:
            require(all(abs(q) < .01 for q in state.positions[:6]), "六轴尚未实际回到零位")
        return window.update(state.positions, driver.feedback_stamps())

    driver.wait(ready, 3, "未确认七路电机连续静止 0.35 秒")
    return state


class CaptureMonitor:
    """Observe the controller without requesting any change in control mode."""
    def __init__(self, driver, channel):
        self.driver, self.channel = driver, channel
        check_channel(driver, channel)
        driver.start_health(channel)
        initial = driver.state()
        check_idle(initial)
        self.opening = initial.positions[6]
        self.reference = initial.positions
        self.window = StationaryPositions(driver.feedback_stamps())
        self.paused = False
        self.next_check = 0.

    def toggle_pause(self):
        # Pausing only changes which incoming samples can be recorded.
        state = self.driver.state()
        check_idle(state)
        if self.paused:
            check_channel(self.driver, self.channel)
            state = self.driver.state()
            check_idle(state)
            self.reference = state.positions
        self.paused = not self.paused
        self.window.reset()

    def poll(self):
        if time.monotonic() >= self.next_check:
            self.driver.check_sources()
            self.next_check = time.monotonic() + 1.
        state = self.driver.state()
        if self.paused:
            state.check(ENABLED_CODES, moving=True)
            require(state.mode == "mit", "控制模式发生变化")
            check_gripper_feedback(state.positions[6], (-.5, 5))
        else:
            check_idle(state)
            require(all(abs(a - b) <= tol for a, b, tol in zip(state.positions, self.reference, TOLERANCE)),
                    "保持期间关节位置意外偏移")
        require(abs(state.positions[6] - self.opening) <= TOLERANCE[6], "夹爪开度发生变化")
        return self.window.update(None if self.paused else state.positions, self.driver.feedback_stamps())

    def verify_exit(self):
        require(not self.paused, "暂停期间退出，未重新确认保持状态")
        check_channel(self.driver, self.channel)
        stationary(self.driver, reference=self.reference)
        self.poll()


@contextmanager
def monitored_capture(channel):
    """Observe feedback without changing the controller or writing lock files."""
    with operator_lock():
        with Driver() as driver:
            monitor = CaptureMonitor(driver, channel)
            yield monitor
            monitor.verify_exit()
