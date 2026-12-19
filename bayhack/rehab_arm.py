"""Attended six-axis moves between commissioned targets. No lifecycle or gripper commands."""
from contextlib import contextmanager
import sys
import time

from . import rs_guard as guard
from .rs import ENABLED_CODES, MOTORS, TOLERANCE, Motion, check_gripper_feedback, pose, require
from .rs_home import can_sample, check_traffic
from .sequence_arm import ActionPort


def _checked_motion(motion):
    require(isinstance(motion, Motion) and motion.name == "rehab" and not motion.gripper,
            "互动仅允许登记的六轴轨迹")
    require(type(motion.seconds) is int and 2 <= motion.seconds <= 30, "轨迹时长须为 2 至 30 整秒")
    start, end = (pose(list(q), gripper_feedback_only=True) for q in (motion.start, motion.end))
    check_gripper_feedback(start[6], (-.5, 5))
    require(start[6] == end[6], "互动中禁止改变夹爪开度")
    delta = max(abs(a-b) for a, b in zip(start[:6], end[:6]))
    require(0 < delta <= .30 and delta / motion.seconds <= .10, "轨迹位移或速度超限")
    return Motion(motion.name, start, end, motion.seconds)


def _marker():
    stat = guard.LATCH.lstat()
    return stat.st_dev, stat.st_ino, stat.st_mtime_ns, stat.st_size


class RehabArm:
    """Caller owns operator_lock and the open Driver, and validates the route and consent."""

    def __init__(self, driver, channel, poll, *, check_origin=None, on_state=None):
        self.driver, self.channel, self.poll = driver, channel, poll
        self.check_origin = check_origin
        self.on_state = on_state
        self.port = self.marker = self.motion = None
        self.closed = self.busy = False

    def _open_port(self):
        self.driver.check_actions()
        return ActionPort(self.driver)

    def __enter__(self):
        require(not self.closed and self.port is None, "互动会话已开始或结束")
        guard.require_unlocked()
        d = self.driver
        d.on_spin = self.poll
        try:
            self.poll()
            guard.check_channel(d, self.channel)
            d.start_health(self.channel)
            self.port = self._open_port()
            initial_bus = self.bus = can_sample(self.channel, timeout=.1)
            self.next_check = time.monotonic() + .5
            self.last = d.feedback_stamps()
            self.reference = d.state().positions
            self.opening = self.reference[6]
            start = guard.stationary(d, reference=self.reference, monitor=self._watch)
            d.check_hold()
            self.next_hold = time.monotonic() + .35
            self.reference = start.positions
            self._traffic(initial_bus)
            self.poll()
            self._watch()
            return self
        except BaseException:
            self.__exit__(*sys.exc_info())
            raise

    def _traffic(self, previous):
        self.driver.check_sources()
        current = can_sample(self.channel, timeout=.1)
        check_traffic(previous, current)
        self.bus = current
        self.next_check = time.monotonic() + .5

    def _watch(self):
        if time.monotonic() >= self.next_check:
            self._traffic(self.bus)
        if self.marker is None:
            guard.require_unlocked()
        else:
            require(_marker() == self.marker, "互动动作锁发生变化")
        require(self.port.available(), "轨迹或取消接口离线")
        state = self.driver.state()
        moving = self.motion is not None
        state.check(ENABLED_CODES, moving=moving)
        require(state.mode == "mit", "控制模式发生变化")
        check_gripper_feedback(state.positions[6], (-.5, 5))
        require(abs(state.positions[6]-self.opening) <= TOLERANCE[6], "夹爪开度发生变化")
        stamps = self.driver.feedback_stamps()
        require(all(a >= b for a, b in zip(stamps, self.last)), "电机反馈时间戳倒退")
        self.last = stamps
        start, end = (self.motion.start, self.motion.end) if moving else (self.reference, self.reference)
        if not moving and self.check_origin is not None:
            self.check_origin(state.positions)
        limits = TOLERANCE if moving else guard.STILL_SPAN_RAD
        for name, q, a, b, tol in zip(MOTORS, state.positions, start, end, limits):
            require(min(a, b)-tol <= q <= max(a, b)+tol, f"{name} 偏离本次确认范围")
        if self.on_state is not None:
            self.on_state(state.positions, state.state == "TRAJ_RUNNING")
        return state

    @contextmanager
    def _operation(self):
        require(self.port is not None and not self.closed and not self.busy, "互动会话未就绪或正在执行")
        self.busy = True
        try:
            self.poll()
            yield
        except BaseException:
            # A caller catching the stop inside the with block cannot keep driving.
            self.__exit__(*sys.exc_info())
            raise
        finally:
            self.busy = False

    def hold(self):
        """Drain a bounded batch without waiting for messages or starting a target."""
        with self._operation():
            end = time.monotonic() + .004
            for _ in range(24):
                self.driver.ros.spin_once(self.driver.node, timeout_sec=0.)
                self.poll()
                state = self._watch()
                if time.monotonic() >= end:
                    break
            if time.monotonic() >= self.next_hold:
                self.driver.check_hold()
                self.next_hold = time.monotonic() + .35
            return state

    def move(self, motion):
        with self._operation():
            return self._move(_checked_motion(motion))

    def _prepare_start(self, motion):
        self.driver.fresh_settled(ENABLED_CODES, motion.start, 1, self._watch)

    def _check_start(self, state, motion):
        state.check_start(motion, ENABLED_CODES)

    def _arrival(self, motion):
        d = self.driver
        d.fresh_settled(ENABLED_CODES, motion.end, 2, self._watch, after_status=self.before_action)
        final = guard.stationary(d, reference=motion.end, monitor=self._watch)
        require(final.settled(motion.end), "互动动作末次反馈尚未停稳或到位")
        return final

    def _move(self, motion):
        d = self.driver
        guard.stationary(d, reference=motion.start, monitor=self._watch)
        self._prepare_start(motion)
        d.check_sources()
        d.check_hold()
        self._check_start(self._watch(), motion)
        self.poll()
        if self.marker is None:
            require(guard.latch(f"{self.channel} 互动动作未确认，请核查工位"), "已有动作锁")
            self.marker = _marker()
        bus_before = self.bus

        def commit():
            # Called after durable inhibition, source checks and CAN queue drain.
            d.check_hold()
            self.poll()
            state = self._watch()
            self._check_start(state, motion)
            require(any(abs(q-b) > tol for q, b, tol in zip(state.positions[:6], motion.end, TOLERANCE)),
                    "目标与实测起点过近，无法验证运动")
            self.before_action = d.status
            self.poll()
            d.check_health()
            self._check_start(self._watch(), motion)
            self.poll()  # A stop may arrive during the bounded CAN drain.
            self.motion = motion

        self.port.send(motion, before_send=commit)
        self.poll()
        self._watch()
        d.wait(self.port.succeeded, motion.seconds+2, "互动动作结果超时", self._watch)
        self.poll()
        self._watch()
        final = self._arrival(motion)
        d.check_hold()
        self._traffic(bus_before)
        self.poll()
        self._watch()
        self.reference = final.positions
        self.motion = None
        self.next_hold = time.monotonic() + .35
        return final

    def __exit__(self, kind, error, tb):
        if self.closed:
            return
        self.closed = True
        self.driver.on_spin = None  # A stop must not interrupt its own cancellation.
        pending = self.port is not None and self.port.current is not None
        fault = pending or self.motion is not None or (kind is not None and not issubclass(kind, KeyboardInterrupt))
        try:
            if pending:
                self.port.cancel()  # ActionPort addresses only our outstanding UUID.
            elif not fault and self.marker is not None:
                # Do not let a simultaneous stop and fault clear a marker.
                self._watch()
                self.driver.check_hold()
        except BaseException:
            fault = True
            raise
        finally:
            try:
                self.driver.finish_health()
            except BaseException:
                guard.latch(f"{self.channel} 互动监测结束异常，请核查工位")
                raise
            if fault:
                guard.latch(f"{self.channel} 互动中断或状态异常，请核查工位")
            elif self.marker is not None:
                try:
                    require(_marker() == self.marker, "互动动作锁发生变化")
                    guard.LATCH.unlink()
                except BaseException:
                    guard.latch(f"{self.channel} 互动动作锁异常，请核查工位")
                    raise
