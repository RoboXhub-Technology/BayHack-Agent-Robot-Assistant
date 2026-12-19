"""Attended six-axis moves between commissioned targets. No lifecycle or gripper commands."""
from contextlib import contextmanager
import sys
import time

from . import rs_guard as guard
from .rs import ENABLED_CODES, MOTORS, TOLERANCE, Motion, check_gripper_feedback, pose, require
from .rs_limits import check_duration
from .rs_home import can_sample, check_traffic
from .sequence_arm import ActionPort


class SceneNotReady(ValueError):
    """The autonomous scene changed before a trajectory was submitted."""


def _checked_motion(motion):
    require(isinstance(motion, Motion) and motion.name == "rehab" and not motion.gripper,
            "互动仅允许登记的六轴轨迹")
    start, end = (pose(list(q), gripper_feedback_only=True) for q in (motion.start, motion.end))
    check_gripper_feedback(start[6], (-.5, 5))
    require(start[6] == end[6], "互动中禁止改变夹爪开度")
    delta = max(abs(a-b) for a, b in zip(start[:6], end[:6]))
    require(delta > 0, "六轴目标须有变化")
    check_duration(start, end, motion.seconds)
    return Motion(motion.name, start, end, motion.seconds)


class RehabArm:
    """Caller owns operator_lock and the open Driver, and validates the route and consent."""

    hold_tolerance = guard.STILL_SPAN_RAD

    def __init__(self, driver, channel, poll, *, check_origin=None, on_state=None):
        self.driver, self.channel, self.poll = driver, channel, poll
        self.check_origin = check_origin
        self.on_state = on_state
        self.port = self.motion = None
        self.closed = self.busy = False
        self.has_moved = False

    def _open_port(self):
        self.driver.check_actions()
        return ActionPort(self.driver)

    def _confirm_pose(self, reference):
        return guard.stationary(self.driver, reference=reference, monitor=self._watch)

    def _check_hold(self):
        self.driver.check_hold()

    def __enter__(self):
        require(not self.closed and self.port is None, "互动会话已开始或结束")
        d = self.driver
        d.on_spin = self.poll
        try:
            self.poll()
            guard.check_channel(d, self.channel)
            d.start_health(self.channel)
            self.port = self._open_port()
            initial_bus = self.bus = can_sample(self.channel, timeout=.1)
            self.next_check = time.monotonic() + .5
            self._refresh_after_io()
            self.last = d.feedback_stamps()
            self.reference = d.state().positions
            self.opening = self.reference[6]
            start = self._confirm_pose(self.reference)
            self._check_hold()
            self.next_hold = time.monotonic() + .35
            self.reference = start.positions
            self._traffic(initial_bus)
            self.poll()
            self._refresh_after_io()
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

    def _refresh_after_io(self):
        if self.driver.batch_feedback:
            self.driver.poll_feedback()

    def _watch(self):
        if time.monotonic() >= self.next_check:
            self._traffic(self.bus)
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
        limits = TOLERANCE if moving else self.hold_tolerance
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
            self._refresh_after_io()
            yield
        except BaseException as exc:
            # A caller catching the stop inside the with block cannot keep driving.
            if not (isinstance(exc, SceneNotReady) and self.motion is None and self.port.current is None):
                self.__exit__(*sys.exc_info())
            raise
        finally:
            self.busy = False

    def hold(self):
        """Drain a bounded batch without waiting for messages or starting a target."""
        with self._operation():
            if self.driver.batch_feedback:
                # _operation has drained a whole ready batch after UI polling.
                state = self._watch()
            else:
                end = time.monotonic() + .004
                for _ in range(24):
                    self.driver.ros.spin_once(self.driver.node, timeout_sec=0.)
                    self.poll()
                    state = self._watch()
                    if time.monotonic() >= end:
                        break
            if time.monotonic() >= self.next_hold:
                self._check_hold()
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
        final = self._confirm_pose(motion.end)
        require(final.settled(motion.end), "互动动作末次反馈尚未停稳或到位")
        return final

    def _wait_action(self, motion, after_action):
        d = self.driver
        succeeded = False

        def ready():
            nonlocal succeeded
            if not succeeded and self.port.succeeded():
                succeeded = True
                if after_action is not None:
                    after_action()
            return succeeded

        def poll_action():
            # ROS may deliver the final result during spin_once, before the
            # camera poll. Consume it before treating a frame as in-flight.
            if after_action is not None:
                ready()
            self.poll()

        previous_poll = d.on_spin
        if after_action is not None:
            d.on_spin = poll_action
        try:
            poll_action()
            self._watch()
            d.wait(ready, motion.seconds+2, "互动动作结果超时", self._watch)
        finally:
            d.on_spin = previous_poll

    def _move(self, motion, *, verify_travel=True, refresh=None, before_send=None, after_action=None,
              on_target=None):
        d = self.driver
        self._confirm_pose(motion.start)
        self._prepare_start(motion)
        checked_origin = None
        if refresh is not None:
            checked_origin = self._watch().positions
            motion = refresh(checked_origin)
        d.check_sources()
        self._check_hold()
        self._check_start(self._watch(), motion)
        self.poll()
        bus_before = self.bus

        def commit():
            # Called immediately before sending the goal.
            self._check_hold()
            self.poll()
            state = self._watch()
            self._check_start(state, motion)
            if verify_travel:
                require(any(abs(q-b) > tol for q, b, tol in zip(state.positions[:6], motion.end, TOLERANCE)),
                        "目标与实测起点过近，无法验证运动")
            self.before_action = d.status
            self.poll()
            d.check_health()
            state = self._watch()
            self._check_start(state, motion)
            if checked_origin is not None:
                require(state.positions == checked_origin, "发令前实测起点变化，需重新检查路径")
            self.poll()  # A stop may arrive during the bounded CAN drain.
            if before_send is not None:
                before_send()
            self.motion = motion
            if on_target is not None:
                on_target(motion)

        self.port.send(motion, before_send=commit)
        self._wait_action(motion, after_action)
        self.poll()
        self._watch()
        final = self._arrival(motion)
        self._check_hold()
        self._traffic(bus_before)
        self.poll()
        self._refresh_after_io()
        self._watch()
        self.reference = final.positions
        self.motion = None
        self.has_moved = True
        self.next_hold = time.monotonic() + .35
        return final

    def __exit__(self, kind, error, tb):
        if self.closed:
            return
        self.closed = True
        self.driver.on_spin = None  # A stop must not interrupt its own cancellation.
        pending = self.port is not None and self.port.current is not None
        try:
            if pending:
                self.port.cancel()  # ActionPort addresses only our outstanding UUID.
            elif self.has_moved and self.motion is None:
                self._watch()
                self._check_hold()
        finally:
            self.driver.finish_health()
