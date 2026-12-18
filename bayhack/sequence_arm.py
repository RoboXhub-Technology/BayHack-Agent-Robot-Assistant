"""Attended sequence of individual Seeed Actions, advanced by the camera loop.

The only accepted target is the next waypoint of the local commissioned route.
Never invoke a ROS lifecycle, gravity or home service, or send a goal on cleanup.
"""
import sys
import time
import uuid

from . import rs_guard as guard
from .rs import ENABLED_CODES, Motion, TOLERANCE, check_gripper_feedback, require
from .rs_home import can_sample, check_traffic
from .rs_ros import GRIPPER_ACTION, TRAJECTORY_ACTION, build_goal, verify_result

MOVE_TIMEOUT = 10.0


class ActionPort:
    """One outstanding UUID. Keep it even if the acknowledgement is lost."""

    def __init__(self, driver):
        from action_msgs.srv import CancelGoal
        from control_msgs.action import FollowJointTrajectory, GripperCommand
        from rclpy.action import ActionClient

        self.driver = driver
        self.clients = {}
        self.current = None
        for gripper, kind, endpoint in ((False, FollowJointTrajectory, TRAJECTORY_ACTION),
                                        (True, GripperCommand, GRIPPER_ACTION)):
            client = ActionClient(driver.node, kind, endpoint)
            cancel = driver.node.create_client(CancelGoal, endpoint + "/_action/cancel_goal")
            self.clients[gripper] = client, cancel
        driver.wait(self.available, 3, "轨迹、夹爪或取消接口未就绪")

    def available(self):
        return all(client.server_is_ready() and cancel.service_is_ready()
                   for client, cancel in self.clients.values())

    def send(self, motion):
        from unique_identifier_msgs.msg import UUID

        require(self.current is None and self.available(), "已有在途动作或接口离线")
        _, endpoint, goal = build_goal(motion)
        self.driver.single_source(endpoint + "/_action/status")
        client, cancel = self.clients[motion.gripper]
        uid = UUID(uuid=list(uuid.uuid4().bytes))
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


class SequenceArm:
    """Requires the caller to hold operator_lock for the entire context."""

    def __init__(self, driver, route):
        self.driver, self.route = driver, route
        self.path = route.all_points
        self.first_fold = route.fold_start
        self.index = 0
        self.active = self.complete = self.ready = self.holding = False
        self.moving = self.result_ok = False
        self.port = None

    def __enter__(self):
        guard.require_unlocked()
        d = self.driver
        guard.check_channel(d, self.route.channel)
        d.check_actions()
        self.bus = can_sample(self.route.channel)
        before = guard.stationary(d)
        require(at_target(before, self.path[0]), "实测姿态或开度与首点不符，不自动靠近首点")
        check_gripper_feedback(before.positions[6])
        self.opening = before.positions[6]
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
        # The exclusive operator lock protects this particular session. The marker
        # inhibits future commands after an interrupt, crash or unconfirmed motion.
        guard.latch(f"{self.route.channel} 自动采样或折叠未确认，请核查工位")
        self.active = True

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
        if self.index < self.first_fold:
            require(abs(state.positions[6]-self.opening) <= TOLERANCE[6], "采样中夹爪开度发生变化")
        stamps = d.feedback_stamps()
        require(all(a >= b for a, b in zip(stamps, self.last)), "电机反馈时间戳倒退")
        self.last = stamps
        if self.moving:
            require(time.monotonic() < self.deadline, "换姿或折叠子段超过 10 秒")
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

    def send_next(self, index):
        require(self.active and not self.complete and not self.moving
                and self.ready and self.index+1 == index < len(self.path), "不允许跳点、重发或未停稳发令")
        require(guard.inhibited(), "采样锁丢失")
        a, b = self.path[self.index:index+1]
        grip = a.q[6] != b.q[6]
        if grip:
            require(index >= self.first_fold and a.q[:6] == b.q[:6] and 0 < a.q[6]-b.q[6] <= .40,
                    "仅允许收尾时分步空载闭爪")
        state = self.driver.state()
        guard.check_idle(state)
        motion = Motion("close_gripper" if grip else "calibration", a.q, b.q,
                        None if grip else int(a.seconds))
        state.check_start(motion, ENABLED_CODES)
        require(not at_target(state, b), "目标与当前实测姿态过近，无法验证运动")
        if grip:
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
