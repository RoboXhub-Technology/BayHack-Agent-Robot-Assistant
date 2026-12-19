"""ROS 2 transport for a B601-RS action. No SDK or CAN ownership."""
from dataclasses import asdict, replace
import math
import os
import sys
import time
import uuid

from .rs import (ENABLED_CODES, JOINTS, MOTORS, SETTLED_SPEED_RAD_S, TOLERANCE, State,
                 check_gripper_feedback, feedback_pose, pose, require)
from .rs_limits import check_duration

DRIVER = "reBotArmController"
CONTROLLER_MISSING = (f"当前 ROS 域未发现 /{DRIVER}。请用 ros2 node list --no-daemon --spin-time 3 "
                      "核对控制器和采样终端的 ROS 域设置")
PREFIX = "/rebotarm/"
TOPICS = {name: PREFIX + (f"joints/{name}" if name != "gripper" else name) + "/state"
          for name in MOTORS}
STATUS = PREFIX + "arm_status"
TRAJECTORY_ACTION = PREFIX + "follow_joint_trajectory"
GRIPPER_ACTION = PREFIX + "gripper/command"
ACTION_TYPES = {
    TRAJECTORY_ACTION: "control_msgs/action/FollowJointTrajectory",
    GRIPPER_ACTION: "control_msgs/action/GripperCommand",
}
MAX_AGE = 0.30
FUTURE_MARGIN = 0.02


def has_unique_controller(nodes):
    count = nodes.count((DRIVER, "/"))
    require(count <= 1, f"ROS 实时图中发现 {count} 个同名 /{DRIVER} 节点，请核对控制器启动实例")
    return count == 1


def status_stamp_ns(status):
    header = getattr(status, "header", None)
    if header is None:
        return None
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def _feedback_age(name, msg, now):
    require(msg.joint_name == name, f"{name} 反馈关节名不符，收到 {msg.joint_name!r}")
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    age = now - stamp
    require(age >= -FUTURE_MARGIN,
            f"{name} 反馈时间戳比客户端 ROS 时钟超前 {-age*1000:.1f} ms（允许 {FUTURE_MARGIN*1000:g} ms）")
    return age


def snapshot(status, motors, now):
    # ArmStatus is transient-local and event-driven in the pinned driver.
    # Require recent sensor samples independently, including the gripper.
    require(tuple(status.joint_names) == JOINTS, "ArmStatus 关节顺序不符")
    samples = [motors[name] for name in MOTORS]
    for name, msg in zip(MOTORS, samples):
        age = _feedback_age(name, msg, now)
        require(age <= MAX_AGE, f"{name} 反馈过期，源消息已 {age*1000:.1f} ms（上限 {MAX_AGE*1000:g} ms）")
        require(math.isfinite(msg.position) and math.isfinite(msg.velocity), "电机反馈不是有限数值")
    return State(tuple(m.position for m in samples), tuple(m.velocity for m in samples),
                 tuple(m.status_code for m in samples), status.enabled, status.control_loop_active,
                 status.mode, status.state_machine, tuple(status.error_codes))


def build_goal(motion):
    pose(list(motion.start), gripper_feedback_only=not motion.gripper)
    pose(list(motion.end), gripper_feedback_only=not motion.gripper)
    if motion.gripper:
        from control_msgs.action import GripperCommand
        goal = GripperCommand.Goal()
        goal.command.position = motion.end[6]
        # Upstream uses max_effort only for reporting stalls, not torque limiting.
        goal.command.max_effort = 1.0
        return GripperCommand, GRIPPER_ACTION, goal
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from .rs_move_plan import _geometry
    _geometry(motion.start, motion.end)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(JOINTS)
    check_duration(motion.start, motion.end, motion.seconds)
    # The pinned Seeed Action linearly interpolates position waypoints. Sample
    # a rest-to-rest quintic so the requested envelope follows its MoveIt limits.
    count = min(5000, max(2, math.ceil(motion.seconds * 50)))
    points = []
    for i in range(count + 1):
        u = i / count
        s = 10*u**3 - 15*u**4 + 6*u**5
        point = JointTrajectoryPoint()
        point.positions = [a + (b-a)*s for a, b in zip(motion.start[:6], motion.end[:6])]
        ns = round(motion.seconds * u * 1_000_000_000)
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(ns, 1_000_000_000)
        points.append(point)
    goal.trajectory.points = points
    return FollowJointTrajectory, TRAJECTORY_ACTION, goal


def verify_result(motion, reply):
    # ROS STATUS_SUCCEEDED = 4. A canceled upstream trajectory may also have error_code 0.
    require(reply.status == 4, f"Action 未成功结束，状态 {reply.status}")
    result = reply.result
    if motion.gripper:
        require(result.reached_goal and not result.stalled and abs(result.position - motion.end[6]) <= 0.08,
                "夹爪未到达目标或发生堵转")
    else:
        require(result.error_code == 0, f"轨迹错误 {result.error_code} {result.error_string}")


class Driver:
    batch_feedback = False

    def __init__(self, *, wait_for_feedback=True, raw_health=False):
        from .rs_connection import align_controller_environment
        align_controller_environment()
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        self.ros = rclpy
        self.signals = SignalHandlerOptions
        self.motors = {}
        self.status = None
        self.node = None
        self.health = None
        self.raw_health = raw_health
        self.mode_feedback = None
        self.wait_for_feedback = wait_for_feedback

    def __enter__(self):
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from rebotarm_msgs.msg import ArmStatus, JointMotorState
        self.ros.init(args=[], signal_handler_options=self.signals.NO)
        try:
            self.node = self.ros.create_node(f"bayhack_rs_{os.getpid()}", use_global_arguments=False)
            events = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
            sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.node.create_subscription(ArmStatus, STATUS, self._status, events)
            for name, topic in TOPICS.items():
                self.node.create_subscription(JointMotorState, topic,
                                              lambda msg, n=name: self.motors.update({n: msg}), sensor)
            if self.wait_for_feedback:
                self.await_feedback()
            return self
        except BaseException:
            self.__exit__()
            raise

    def __exit__(self, kind=None, *_):
        try:
            self.finish_health()
        except Exception as exc:
            if kind is None:
                raise
            print(f"电机监测结束时报告异常，{exc}", file=sys.stderr, flush=True)
        finally:
            try:
                observer, self.mode_feedback = getattr(self, "mode_feedback", None), None
                if observer is not None:
                    observer.__exit__()
            finally:
                if self.node is not None:
                    self.node.destroy_node()
                self.ros.try_shutdown()

    def prepare_motion(self, channel, *, log=None):
        state = self.state()
        state.check_controller()
        if state.codes == ENABLED_CODES:
            return state
        if not (len(state.codes) == 7 and all(code in (0, 2) for code in state.codes)):
            state.check(ENABLED_CODES)
        from .rs_mode_feedback import ModeFeedback
        note = log or (lambda message: print(message, file=sys.stderr, flush=True))
        note(f"ROS 电机状态码 {state.codes}，正在只读复核 {channel} 的实际运行模式。")
        observer = ModeFeedback(channel).__enter__()
        try:
            self.wait(observer.ready, 2., "七路实际电机运行模式尚未就绪")
            observer.check()
        except ValueError as exc:
            detail = observer.diagnostic()
            observer.__exit__(*sys.exc_info())
            message = str(exc) + (f"；{detail}" if detail else "")
            raise ValueError(f"无法确认实际电机运行模式：{message}。"
                             "不会重复启动控制器；可先读取状态核对使能及 CAN 反馈。") from exc
        except BaseException:
            observer.__exit__(*sys.exc_info())
            raise
        self.mode_feedback = observer
        note("已通过 CAN 类型 2 反馈确认七路运行模式为 2，继续使用当前官方控制器。")
        return self.state()

    def start_health(self, channel):
        if not getattr(self, "raw_health", False):
            self.prepare_motion(channel).check(ENABLED_CODES)
            return
        if self.health is not None:
            self.health.check()
            return
        from .motor_health import HealthGuard
        require(self.health is None, "电机监测已经启动")
        guard = HealthGuard(channel)
        guard.start()
        self.health = guard
        # Pump ROS throughout the observation interval so cached ROS feedback
        # does not go stale. Cancellation waits must remain usable after a trip.
        self.wait(guard.ready, 4., "七路电机健康数据不完整")

    def check_health(self):
        if self.health is None:
            self.state().check(ENABLED_CODES)
        else:
            self.health.before_send()

    def check_hold(self):
        if self.health is None:
            state = self.state()
            state.check(ENABLED_CODES)
            high = [f"{name} {v:+.4f} rad/s" for name, v in zip(MOTORS, state.velocities)
                    if abs(v) > SETTLED_SPEED_RAD_S]
            require(not high, f"机械臂尚未停稳，超出 {SETTLED_SPEED_RAD_S:g} rad/s：{', '.join(high)}")
        else:
            self.health.check_hold()

    def finish_health(self):
        if self.health is not None:
            guard, self.health = self.health, None
            guard.close()

    def _status(self, msg):
        self.status = msg

    def poll_feedback(self, timeout=0.):
        self.ros.spin_once(self.node, timeout_sec=timeout)
        if self.batch_feedback:
            # There are seven independent motor subscriptions. Give each ready
            # callback a turn before repainting or checking the whole snapshot.
            cutoff = time.monotonic() + .008
            for _ in range(15):
                self.ros.spin_once(self.node, timeout_sec=0.)
                if time.monotonic() >= cutoff:
                    break

    def wait(self, ready, seconds, failure, monitor=None):
        deadline = time.monotonic() + seconds
        if self.batch_feedback:
            self.poll_feedback()
        while not ready():
            require(time.monotonic() < deadline, failure)
            self.poll_feedback(.025)
            # Long service/Action waits must still honor a rehabilitation
            # session's stop request. Cancellation unhooks this callback.
            on_spin = getattr(self, "on_spin", None)
            if on_spin is not None:
                on_spin()
                if self.batch_feedback:
                    self.poll_feedback()
            if monitor is not None:
                monitor()

    def state(self):
        if self.health is not None:
            self.health.check()
        state = snapshot(self.status, self.motors, self.node.get_clock().now().nanoseconds / 1e9)
        observer = getattr(self, "mode_feedback", None)
        if observer is not None:
            modes = observer.check()
            # A nonzero ROS fault/mode never gets hidden by the compatibility path.
            if len(state.codes) == 7 and all(code in (0, 2) for code in state.codes):
                state = replace(state, codes=modes)
        return state

    def feedback_stamps(self):
        stamps = (self.motors[name].header.stamp for name in MOTORS)
        return tuple(stamp.sec * 1_000_000_000 + stamp.nanosec for stamp in stamps)

    def await_fresh_feedback(self, *, after, monitor=None):
        """Wait at idle for seven new samples that are fresh by source time."""
        failure = "运动预检未收到七路更新且新鲜的电机反馈"
        ages = {}

        def ready():
            if self.status is None or any(name not in self.motors for name in MOTORS):
                return False
            now = self.node.get_clock().now().nanoseconds / 1e9
            ages.update((name, _feedback_age(name, self.motors[name], now)) for name in MOTORS)
            return (max(ages.values()) <= MAX_AGE
                    and all(stamp > old for stamp, old in zip(self.feedback_stamps(), after)))

        try:
            self.wait(ready, 2., failure, monitor=monitor)
        except ValueError as exc:
            if str(exc) != failure or not ages:
                raise
            details = "，".join(f"{name} {age*1000:.1f} ms" for name, age in ages.items())
            raise ValueError(f"{failure}（上限 {MAX_AGE*1000:g} ms，源消息年龄：{details}）") from exc

    def await_feedback(self):
        try:
            self.wait(lambda: self.status is not None and len(self.motors) == 7, 5, "未收到 RS 七路电机及状态反馈")
        except ValueError as error:
            missing = [topic for name, topic in TOPICS.items() if name not in self.motors]
            if self.status is None:
                missing.insert(0, STATUS)
            from .rs_connection import failure_hint
            hint = failure_hint()
            environment = (f"ROS_DOMAIN_ID={os.getenv('ROS_DOMAIN_ID', '0')}，"
                           f"ROS_LOCALHOST_ONLY={os.getenv('ROS_LOCALHOST_ONLY', '0')}")
            raise ValueError(f"{error}。缺少 {'、'.join(missing)}。{environment}。{hint}") from error

    def controller_parameters(self):
        from rcl_interfaces.srv import GetParameters

        def discovered():
            return has_unique_controller(self.node.get_node_names_and_namespaces())

        # A fresh ROS node can receive feedback before it has the complete graph.
        self.wait(discovered, 3, CONTROLLER_MISSING)
        client = self.node.create_client(GetParameters, f"/{DRIVER}/get_parameters")
        try:
            self.wait(lambda: discovered() and client.service_is_ready(), 2, "控制器参数服务不可用")
            require(discovered(), CONTROLLER_MISSING)
            req = GetParameters.Request()
            req.names = ["model", "channel", "arm_namespace"]
            future = client.call_async(req)
            self.wait(future.done, 2, "读取控制器配置超时")
            require(discovered(), CONTROLLER_MISSING)
            return tuple(value.string_value for value in future.result().values)
        finally:
            self.node.destroy_client(client)

    def identity(self):
        model, channel, namespace = self.controller_parameters()
        require(model == "rs" and namespace == "rebotarm", "请现场核对 model:=rs 和 arm_namespace:=rebotarm")
        self.check_sources()
        return channel

    def check_sources(self):
        require(has_unique_controller(self.node.get_node_names_and_namespaces()), CONTROLLER_MISSING)
        for topic in [STATUS, *TOPICS.values()]:
            self.single_source(topic)

    def single_source(self, topic):
        sources = self.node.get_publishers_info_by_topic(topic)
        require(len(sources) == 1 and sources[0].node_name == DRIVER and sources[0].node_namespace == "/",
                f"反馈或 Action 来源不唯一或非官方节点 {topic}")

    def check_actions(self, *, trajectory_only=False):
        from rclpy.action.graph import get_action_server_names_and_types_by_node

        require(type(trajectory_only) is bool, "trajectory_only 需为布尔值")
        actions = {TRAJECTORY_ACTION: ACTION_TYPES[TRAJECTORY_ACTION]} if trajectory_only else ACTION_TYPES.copy()

        def advertised():
            action_types = dict(get_action_server_names_and_types_by_node(self.node, DRIVER, "/"))
            return all(action_types.get(name) == [kind] for name, kind in actions.items())

        expected = "六轴" if trajectory_only else "六轴或夹爪"
        self.wait(advertised, 3, f"官方 RS 节点没有公布{expected} Action，请核对驱动版本及 ROS 域")
        for endpoint in actions:
            self.single_source(endpoint + "/_action/status")
        return actions

    def describe(self, *, check_actions=False):
        report = {"model": "rs", "channel": self.identity(), "motor_order": MOTORS,
                  "units": "rad, rad/s"}
        if check_actions:
            report["actions"] = self.check_actions()
        return {**report, **asdict(self.state())}

    def fresh_settled(self, codes, target, timeout, monitor=None, *, expected_state="IDLE",
                      after_status=None, position_only=False, tolerances=TOLERANCE):
        consecutive = 0
        peaks = [0.] * len(MOTORS)
        last = self.feedback_stamps()
        previous = last
        last_complete = last
        complete_groups = best_run = 0
        latest_positions = None
        observed_status = after_status
        initial_stamp = status_stamp_ns(after_status)
        waiting_for_status = after_status is not None

        def ready():
            nonlocal consecutive, last, previous, observed_status, waiting_for_status
            nonlocal last_complete, complete_groups, best_run, latest_positions
            # Inspect every callback, including updates from just one motor.
            if monitor is not None:
                monitor()
            state = self.state()
            state.check(codes, moving=monitor is not None, expected_state=expected_state)
            current = self.feedback_stamps()
            if position_only:
                latest_positions = state.positions
            require(all(a >= b for a, b in zip(current, previous)), "反馈时间戳倒退")
            previous = current
            if after_status is not None:
                # The event and the seven motor messages use different DDS
                # topics. Never count an older, cached set as arrival.
                event_ns = status_stamp_ns(self.status)
                waiting_for_status = (self.status is after_status or state.state != expected_state
                                      or (initial_stamp is not None and
                                          (event_ns is None or event_ns <= initial_stamp)))
                if (self.status is not observed_status or waiting_for_status
                        or (event_ns is not None and min(current) <= event_ns)):
                    observed_status = self.status
                    consecutive = 0
                    last = current
                    last_complete = current
                    return False
            if position_only and state.state == expected_state and all(a > b for a, b in zip(current, last_complete)):
                last_complete = current
                complete_groups += 1
            arrived = state.at_target(target, tolerances=tolerances) if position_only else state.settled(target)
            if state.state != expected_state or not arrived:
                for i, velocity in enumerate(state.velocities):
                    peaks[i] = max(peaks[i], abs(velocity))
                consecutive = 0
                last = current
                return False
            if any(a <= b for a, b in zip(current, last)):
                return False
            last = current
            consecutive += 1
            if position_only:
                best_run = max(best_run, consecutive)
            return consecutive >= 3

        message = "未收到连续三组到位反馈" if position_only else "未收到连续三组静止且到位的反馈"
        try:
            self.wait(ready, timeout, message)
        except ValueError as exc:
            if str(exc) == message and waiting_for_status:
                raise ValueError(f"未收到本次动作后的新 {expected_state} 状态") from exc
            if str(exc) == message and position_only and latest_positions is not None:
                positions = "；".join(
                    f"{name} 实测 {q:+.4f}，目标 {goal:+.4f}，偏差 {q-goal:+.4f}，容差 ±{margin:g}"
                    for name, q, goal, margin in zip(MOTORS, latest_positions, target, tolerances))
                raise ValueError(f"{message}。本次 {expected_state} 后收到 {complete_groups} 组七路新反馈，"
                                 f"最长连续到位 {best_run}/3。末次位置（rad）：{positions}") from exc
            high = [f"{name} {v:.6f}" for name, v in zip(MOTORS, peaks) if v > SETTLED_SPEED_RAD_S]
            if str(exc) != message or not high or position_only:
                raise
            raise ValueError(f"{message}。等待期间速度绝对峰值超过 {SETTLED_SPEED_RAD_S:g} rad/s 的轴有 "
                             + "、".join(high)) from exc
        return self.state()

    def execute(self, channel, codes, motion, *, verify_motion=False):
        from rclpy.action import ActionClient
        from action_msgs.srv import CancelGoal
        from unique_identifier_msgs.msg import UUID
        require(self.identity() == channel, "控制器 CAN 通道与工位配置不符")
        self.start_health(channel)
        initial = self.state()
        initial.check_start(motion, codes)
        start = initial.positions if motion.gripper else feedback_pose(initial.positions)
        if not motion.gripper and start != initial.positions:
            from .rs_move_plan import _geometry
            _geometry(start, motion.end, measured_start=initial.positions)
        motion = replace(motion, start=start)
        kind, endpoint, goal = build_goal(motion)
        client = ActionClient(self.node, kind, endpoint)
        cancel = self.node.create_client(CancelGoal, endpoint + "/_action/cancel_goal")
        self.wait(lambda: client.server_is_ready() and cancel.service_is_ready(), 3, "动作服务器未就绪")
        self.single_source(endpoint + "/_action/status")
        initial.check_start(motion, codes)
        initial = self.fresh_settled(codes, motion.start, 1)
        initial.check_start(motion, codes)
        if verify_motion:
            require(any(a != b and abs(actual - b) > tol
                        for a, b, actual, tol in zip(motion.start, motion.end, initial.positions, TOLERANCE)),
                    "实测起点已在目标轴的到位容差内，无法验证动作。请核对示教点与当前姿态")
        goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        result = None

        def watch():
            state = self.state()
            state.check(codes, moving=not motion.gripper)
            if motion.gripper:
                check_gripper_feedback(state.positions[6])
            for q, a, b, tol in zip(state.positions, motion.start, motion.end,
                                    (0.05,) * 6 + (0.12,)):
                require(min(a, b) - tol <= q <= max(a, b) + tol, "反馈偏离示教区间")

        handle = None
        submitted = False
        self.check_health()
        try:
            on_spin = getattr(self, "on_spin", None)
            if on_spin is not None:
                on_spin()
            submitted = True
            pending = client.send_goal_async(goal, goal_uuid=goal_id)
            self.wait(pending.done, 2, "接收目标超时，执行状态未知", watch)
            handle = pending.result()
            require(handle.accepted, "驱动拒绝执行")
            result = handle.get_result_async()
            self.wait(result.done, (motion.seconds or 5) + 2, "动作结果超时", watch)
            verify_result(motion, result.result())
            final = self.fresh_settled(codes, motion.end, 2, watch)
            report = {"skill": motion.name, "verified": True, "final_rad": final.positions}
            if verify_motion:
                report["start_rad"] = initial.positions
            return report
        except BaseException:
            if submitted and (handle is None or handle.accepted) and (result is None or not result.done()):
                # Even if the goal acknowledgement was lost, never cancel other clients' goals.
                request = CancelGoal.Request()
                request.goal_info.goal_id = goal_id
                previous_callback = getattr(self, "on_spin", None)
                self.on_spin = None
                try:
                    stopping = cancel.call_async(request)
                    self.wait(stopping.done, 1, "取消请求未获响应，运动状态未知")
                    require(stopping.result().return_code == 0, "无法确认取消，需现场检查")
                finally:
                    self.on_spin = previous_callback
            raise
        finally:
            client.destroy()
            self.node.destroy_client(cancel)
