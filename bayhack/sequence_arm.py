"""Attended sequence of individual Seeed Actions, advanced by the camera loop.

The only accepted target is the next waypoint of the local commissioned route.
Never invoke a ROS lifecycle, gravity or home service, or send a goal on cleanup.
"""
from math import degrees, isfinite
import sys
import time
import uuid

from . import rs_guard as guard
from .rs import ENABLED_CODES, LIMITS, MOTORS, Motion, TOLERANCE, check_gripper_feedback, require
from .rs_home import can_sample, check_traffic
from .rs_ros import GRIPPER_ACTION, TRAJECTORY_ACTION, build_goal, verify_result

MOVE_TIMEOUT = 10.0
ZERO_TOLERANCE = .01


class ActionPort:
    """One outstanding UUID. Keep it even if the acknowledgement is lost."""

    def __init__(self, driver, *, trajectory_only=False):
        from action_msgs.srv import CancelGoal
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient

        require(type(trajectory_only) is bool, "trajectory_only 需为布尔值")
        self.driver = driver
        self.trajectory_only = trajectory_only
        self.clients = {}
        self.current = None
        actions = [(False, FollowJointTrajectory, TRAJECTORY_ACTION)]
        if not trajectory_only:
            from control_msgs.action import GripperCommand
            actions.append((True, GripperCommand, GRIPPER_ACTION))
        for gripper, kind, endpoint in actions:
            client = ActionClient(driver.node, kind, endpoint)
            cancel = driver.node.create_client(CancelGoal, endpoint + "/_action/cancel_goal")
            self.clients[gripper] = client, cancel
        driver.wait(self.available, 3, "六轴轨迹或取消接口未就绪" if trajectory_only else "轨迹、夹爪或取消接口未就绪")

    def available(self):
        return all(client.server_is_ready() and cancel.service_is_ready()
                   for client, cancel in self.clients.values())

    def send(self, motion, *, before_send=None):
        from unique_identifier_msgs.msg import UUID

        if self.trajectory_only:
            require(not motion.gripper and len(motion.start) == len(motion.end) == 7
                    and motion.start[6] == motion.end[6], "六轴轨迹端口禁止夹爪动作")
        require(self.current is None and self.available(), "已有在途动作或接口离线")
        _, endpoint, goal = build_goal(motion)
        self.driver.single_source(endpoint + "/_action/status")
        client, cancel = self.clients[motion.gripper]
        uid = UUID(uuid=list(uuid.uuid4().bytes))
        self.driver.check_health()
        if before_send is not None:
            before_send()
        self.current = uid, cancel, motion
        self.sent = time.monotonic()
        self.result = None
        self.pending = client.send_goal_async(goal, goal_uuid=uid)

    def succeeded(self):
        if self.result is None:
            require(time.monotonic()-self.sent < 2, "接收目标超时，执行状态未知")
            if not self.pending.done():
                return False
            handle = self.pending.result()
            if not handle.accepted:
                self.current = None
                raise ValueError("控制器拒绝动作")
            self.result = handle.get_result_async()
        if not self.result.done():
            return False
        _, _, motion = self.current
        reply = self.result.result()
        self.current = None
        verify_result(motion, reply)
        return True

    def cancel(self):
        if self.current is None:
            return
        from action_msgs.srv import CancelGoal
        uid, client, _ = self.current
        request = CancelGoal.Request()
        request.goal_info.goal_id = uid
        future = client.call_async(request)
        self.driver.wait(future.done, 1, "取消请求未获响应，运动状态未知")
        require(future.result().return_code == 0, "无法确认取消请求，运动状态未知")


def at_target(state, point):
    return all(abs(a-b) <= tol for a, b, tol in zip(state.positions, point.q, TOLERANCE))


def _require_zero(state):
    require(all(abs(q) < ZERO_TOLERANCE for q in state.positions[:6]),
            f"展开前六轴须在官方零位，绝对值均小于 {ZERO_TOLERANCE} rad")
    check_gripper_feedback(state.positions[6], (0, TOLERANCE[6]))


def _first_pose_error(state, point, *, folded=False):
    """Report the feedback at the failed start check, without pumping ROS."""
    lines = ["展开前折叠位复检未通过。" if folded else "实测姿态或开度与首点不符，不自动靠近首点。",
             f"首点「{point.name}」，偏差 = 实测 - 目标，按未舍入的弧度值判定。",
             "电机     单位        实测        目标        偏差        允许范围  判定"]
    for name, actual, target, tol, limits in zip(MOTORS, state.positions, point.q, TOLERANCE, LIMITS):
        delta = actual - target
        if folded and name == "gripper":
            valid = 0 <= actual <= tol
            rad_range = f"[0,{tol:.6f}]"
        elif folded:
            valid = limits[0] <= actual <= limits[1] and abs(actual) < ZERO_TOLERANCE
            # joint2 and joint3 cannot go below zero even inside the home tolerance.
            rad, deg = f"{ZERO_TOLERANCE:.6f}", f"{degrees(ZERO_TOLERANCE):.3f}"
            rad_range = f"[0,{rad})" if limits[0] == 0 else f"(-{rad},{rad})"
            deg_range = f"[0,{deg})" if limits[0] == 0 else f"(-{deg},{deg})"
        else:
            valid = abs(delta) <= tol
            rad_range, deg_range = f"±{tol:.6f}", f"±{degrees(tol):.3f}"
        status = "范围内" if valid else "超出容差"
        lines.append(f"{name:<8} rad {actual:11.6f} {target:11.6f} {delta:+11.6f}   {rad_range}  {status}")
        if name != "gripper":
            lines.append(f"         °   {degrees(actual):11.3f} {degrees(target):11.3f} "
                         f"{degrees(delta):+11.3f}   {deg_range}")
    return "\n".join(lines)


def _folded_start(driver, point):
    try:
        before = guard.stationary(driver, home=True, at_zero=True)
        _require_zero(before)
        return before
    except ValueError as error:
        # Driver.state() only inspects the cached motor messages. A missing or
        # expired reading must never obscure the original safety failure.
        try:
            state = driver.state()
            complete = len(state.positions) == 7 and all(isfinite(q) for q in state.positions)
        except Exception:
            complete = False
        if not complete:
            raise
        raise ValueError(f"{error}\n{_first_pose_error(state, point, folded=True)}") from error


class SequenceArm:
    """Requires the caller to hold operator_lock for the entire context."""

    def __init__(self, driver, route):
        self.driver, self.route = driver, route
        self.path = route.all_points
        self.sample_start = route.sample_start
        self.first_fold = route.fold_start
        self.index = 0
        self.active = self.complete = self.ready = self.holding = False
        self.moving = self.result_ok = False
        self.sampling = False
        self.port = None

    def __enter__(self):
        guard.require_unlocked()
        d = self.driver
        guard.check_channel(d, self.route.channel)
        d.start_health(self.route.channel)
        d.check_actions()
        self.bus = can_sample(self.route.channel)
        if self.sample_start:
            require(self.path[0].q == (0.,)*7, "展开路径须从官方零位出发")
            before = _folded_start(d, self.path[0])
        else:
            before = guard.stationary(d)
        if not at_target(before, self.path[0]):
            raise ValueError(_first_pose_error(before, self.path[0]))
        check_gripper_feedback(before.positions[6])
        self.opening = None if self.sample_start else before.positions[6]
        self.last = d.feedback_stamps()
        self.window = guard.StationaryPositions(self.last)
        self._traffic()
        return self

    def _traffic(self):
        self.driver.check_sources()
        after = can_sample(self.route.channel)
        check_traffic(self.bus, after)
        self.bus = after
        self.next_check = time.monotonic()+.5

    def arm(self):
        require(not self.active and self.ready and self.index == 0, "首点未停稳或本轮已启动")
        require(self.port is not None and self.port.available(), "动作和取消接口未就绪")
        guard.require_unlocked()
        self.driver.check_health()
        if self.sample_start:
            state = self.driver.state()
            guard.check_idle(state)
            _require_zero(state)
            require(state.settled(self.path[0].q), "展开前零位尚未停稳")
        # The exclusive operator lock protects this particular session. The marker
        # inhibits future commands after an interrupt, crash or unconfirmed motion.
        guard.latch(f"{self.route.channel} 自动采样或折叠未确认，请核查工位")
        self.active = True
        self.sampling = not self.sample_start

    def begin_sampling(self):
        """Accept the second operator confirmation only after the approach has stopped."""
        require(self.active and not self.sampling and not self.complete and self.sample_start
                and self.index == self.sample_start and not self.moving and self.result_ok
                and self.ready and self.holding and self.port.current is None,
                "展开未确认到达首采点、尚未停稳或本轮已开始采样")
        require(guard.inhibited(), "采样锁丢失")
        self.driver.check_health()
        require(self.port.available(), "动作或取消接口已离线")
        state = self.driver.state()
        guard.check_idle(state)
        check_gripper_feedback(state.positions[6])
        require(state.settled(self.path[self.index].q), "首采点实测姿态、开度或速度不符合要求")
        self._check_opening(state)
        self.sampling = True

    def _check_opening(self, state):
        require(self.opening is not None and abs(state.positions[6]-self.opening) <= TOLERANCE[6],
                "采样中夹爪开度发生变化")

    def poll(self):
        """Pump the shared TF, motor and Action node without blocking the GUI."""
        d = self.driver
        if time.monotonic() >= self.next_check:
            self._traffic()
        if self.active:
            require(guard.inhibited(), "采样锁丢失")
            require(self.port.available(), "动作或取消接口已离线")
        # A camera tick can contain more than seven motor callbacks, plus TF,
        # feedback and goal/result updates. Check each update before the next.
        end = time.monotonic() + .004
        for _ in range(24):
            d.ros.spin_once(d.node, timeout_sec=0.)
            self._check_update()
            if time.monotonic() >= end:
                break
        if self.moving and not self.result_ok:
            if self.port.succeeded():
                self.result_ok = True
                self.window = guard.StationaryPositions(self.last)
            return False
        if self.ready:
            self.moving = False
        return self.ready

    def _check_update(self):
        d = self.driver
        state = d.state()
        point = self.path[self.index]
        grip = self.moving and self.motion.gripper
        state.check(ENABLED_CODES, moving=self.moving and not grip)
        require(state.mode == "mit", "控制模式发生变化")
        check_gripper_feedback(state.positions[6])
        if self.sample_start and self.index == 0:
            _require_zero(state)
        if self.opening is not None and self.index < self.first_fold:
            self._check_opening(state)
        stamps = d.feedback_stamps()
        require(all(a >= b for a, b in zip(stamps, self.last)), "电机反馈时间戳倒退")
        self.last = stamps
        if self.moving:
            require(time.monotonic() < self.deadline, "展开、换姿或折叠子段超过 10 秒")
            for actual, a, b, tol in zip(state.positions, self.motion.start, point.q, TOLERANCE):
                require(min(a, b)-tol <= actual <= max(a, b)+tol, "电机反馈偏离验收区间")
            if not self.result_ok:
                return
        else:
            require(at_target(state, point), "保持期间实测位置偏离计划")
        # The arm Action publishes a new IDLE event on completion. Gripper
        # commands do not change the controller's arm state machine.
        new_status = not self.moving or grip or d.status is not self.before_action
        within = new_status and state.state == "IDLE" and at_target(state, point)
        self.holding = self.window.update(state.positions if within else None, stamps)
        self.ready = self.holding and state.settled(point.q)
        if self.ready and self.index == self.sample_start and self.opening is None:
            # Anchor the full sampling session to the first settled open
            # reading, before waiting for the second operator confirmation.
            self.opening = state.positions[6]

    def send_next(self, index):
        require(self.active and not self.complete and not self.moving
                and self.ready and self.index+1 == index < len(self.path), "不允许跳点、重发或未停稳发令")
        require(index <= self.sample_start or self.sampling, "首采点须重新确认开始采样，禁止继续发令")
        require(guard.inhibited(), "采样锁丢失")
        a, b = self.path[self.index:index+1]
        grip = a.q[6] != b.q[6]
        opening = b.q[6] > a.q[6]
        if opening:
            require(index <= self.sample_start and a.q[:6] == b.q[:6] == self.route.points[0].q[:6]
                    and b.q[6]-a.q[6] <= .40, "仅允许展开至首采点六轴姿态后分步空载张爪")
        elif grip:
            require(index >= self.first_fold and a.q[:6] == b.q[:6] and 0 < a.q[6]-b.q[6] <= .40,
                    "仅允许收尾时分步空载闭爪")
        elif index <= self.sample_start:
            require(a.q[6] == 0, "展开六轴期间夹爪目标必须保持零位")
        state = self.driver.state()
        guard.check_idle(state)
        if self.sample_start and self.index == 0:
            _require_zero(state)
        if self.sample_start and self.sampling and self.index < self.first_fold:
            self._check_opening(state)
        name = "open_gripper" if opening else "close_gripper" if grip else "calibration"
        motion = Motion(name, a.q, b.q, None if grip else int(a.seconds))
        state.check_start(motion, ENABLED_CODES)
        require(not at_target(state, b), "目标与当前实测姿态过近，无法验证运动")
        if opening:
            require(0 < b.q[6]-state.positions[6] <= .40, "实测张爪位移须为正且不超过 0.40 rad")
        elif grip:
            require(0 < state.positions[6]-b.q[6] <= .40, "实测闭爪位移须为正且不超过 0.40 rad")
        else:
            delta = max(abs(q-target) for q, target in zip(state.positions[:6], b.q[:6]))
            require(2 <= motion.seconds <= 8 and delta <= .30 and delta/motion.seconds <= .10,
                    "从实测起点到目标的位移或速度超限")
        self.motion = motion
        self.ready = self.holding = self.result_ok = False
        self.index, self.moving = index, True
        self.before_action = self.driver.status
        self.deadline = time.monotonic()+MOVE_TIMEOUT
        self.port.send(motion)

    def finish(self):
        require(self.active and self.index == len(self.path)-1 and not self.moving and self.ready,
                "尚未确认折叠完成")
        guard.check_channel(self.driver, self.route.channel)
        final = guard.stationary(self.driver, home=True, at_zero=True)
        require(final.settled((0.,)*7), "折叠末次反馈尚未停稳")
        self._traffic()
        self.driver.finish_health()
        self.complete = True
        return final.positions

    def __exit__(self, kind, error, tb):
        if self.active and (kind is not None or not self.complete):
            try:
                self.port.cancel()
            except Exception as cancel_error:
                print(f"另有取消故障，{cancel_error}。运动状态未知。", file=sys.stderr, flush=True)
                if kind is None:
                    raise
            finally:
                guard.latch("自动采集异常，需现场复检")
                print("中止，后续动作已锁定。控制器仍可能在运动，取消请求不能保证停止或松爪。"
                      "请按现场安全流程处理，勿自动重试。", file=sys.stderr, flush=True)
        elif self.complete:
            guard.LATCH.unlink()
