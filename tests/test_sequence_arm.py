"""Exercise the actual sequence and action state machines without ROS or hardware."""
from concurrent.futures import Future
from contextlib import contextmanager, redirect_stderr
from dataclasses import replace
from io import StringIO
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from bayhack import rs_guard, sequence_arm as arm
from bayhack.calibration_plan import Waypoint
from bayhack.can_diag import Adapter, Link
from bayhack.rs import ENABLED_CODES, JOINTS, State
from bayhack.sequence_plan import Route


ZERO = (0.,) * 7


def point(name, x, opening=.6):
    return Waypoint(name, (x, .1, .1, 0., 0., 0., opening), 2)


ROUTE = Route((point("first", 0.), point("second", .2)),
              (point("close1", .2, .3), point("close2", .2, 0.),
               point("fold1", .1, 0.), Waypoint("folded", ZERO, 2)),
              1, "can2", "fake", ((point("via", .1),),))
APPROACH = replace(ROUTE, approach=(Waypoint("zero", ZERO, 2), point("extended", 0., 0.),
                                   point("opening", 0., .3)))


def completed(value):
    future = Future()
    future.set_result(value)
    return future


class SequenceArmTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.use(patch.object(rs_guard, "LATCH", Path(temp.name) / "inhibit"))
        self.notice = StringIO()
        self.use(redirect_stderr(self.notice))
        self.now = 0
        self.use(patch.object(arm, "time", NS(monotonic=lambda: self.now * 1e-9)))
        self.bus = Link(True, True, "ERROR-ACTIVE", 1_000_000, 10, 10, 0, 0, 0, 0)
        self.adapter = Adapter("can2", "1-2.1", "8", 11)
        self.can_sample = self.use(patch.object(arm, "can_sample", side_effect=self.read_can))
        self.state = State(ROUTE.points[0].q, ZERO, ENABLED_CODES, True, True, "mit", "IDLE", ())
        self.driver = Mock()
        self.driver.identity.return_value = ROUTE.channel
        self.driver.state.side_effect = lambda: self.state
        self.driver.feedback_stamps.side_effect = lambda: (self.now,) * 7
        self.driver.wait.side_effect = self.wait
        self.sent, self.canceled = [], []
        self.cancel_code = 0
        self.clients = {}
        self.driver.node.create_client.side_effect = self.cancel_service
        self.use(patch.dict(sys.modules, {
            "action_msgs.srv": NS(CancelGoal=NS(Request=lambda: NS(goal_info=NS()))),
            "control_msgs.action": NS(
                FollowJointTrajectory=NS(Goal=lambda: NS(trajectory=NS())),
                GripperCommand=NS(Goal=lambda: NS(command=NS()))),
            "rclpy.action": NS(ActionClient=self.action_client),
            "trajectory_msgs.msg": NS(JointTrajectoryPoint=lambda: NS(time_from_start=NS())),
            "unique_identifier_msgs.msg": NS(UUID=NS),
        }))

    def use(self, context):
        result = context.__enter__()
        self.addCleanup(context.__exit__, None, None, None)
        return result

    def read_can(self, channel):
        self.assertEqual(channel, ROUTE.channel)
        self.bus = replace(self.bus, rx=self.bus.rx + 1, tx=self.bus.tx + 1)
        return self.adapter, self.bus

    def wait(self, ready, seconds, failure):
        deadline = self.now + int(seconds * 1e9)
        while not ready():
            if self.now >= deadline:
                raise ValueError(failure)
            self.now += 100_000_000

    def cancel_service(self, kind, name):
        self.assertIn(name, [e + "/_action/cancel_goal" for e in (arm.TRAJECTORY_ACTION, arm.GRIPPER_ACTION)])

        def cancel(request):
            self.canceled.append((name, request.goal_info.goal_id))
            return completed(NS(return_code=self.cancel_code, goals_canceling=[request.goal_info]))

        return NS(service_is_ready=lambda: True, call_async=cancel)

    def action_client(self, node, kind, endpoint):
        def send(goal, *, goal_uuid):
            self.assertTrue(rs_guard.inhibited())
            self.sent.append((endpoint, goal, goal_uuid))
            self.ack, self.result = Future(), Future()
            return self.ack

        self.assertIn(endpoint, (arm.TRAJECTORY_ACTION, arm.GRIPPER_ACTION))
        client = NS(server_is_ready=lambda: True, send_goal_async=send)
        self.clients[endpoint] = client
        return client

    def tick(self, milliseconds=200):
        self.now += milliseconds * 1_000_000
        return self.robot.poll()

    def stable(self):
        self.assertFalse(self.tick())
        self.assertFalse(self.tick())
        self.assertTrue(self.tick())

    @contextmanager
    def running(self, route=ROUTE):
        with arm.SequenceArm(self.driver, route) as robot:
            self.robot = robot
            robot.port = arm.ActionPort(self.driver)
            self.stable()
            robot.arm()
            self.assertTrue(rs_guard.inhibited())
            yield robot

    def reply(self, **overrides):
        self.ack.set_result(NS(accepted=True, get_result_async=lambda: self.result))
        self.assertFalse(self.tick())
        goal = self.sent[-1][1]
        if hasattr(goal, "trajectory"):
            self.driver.status = NS(state_machine="IDLE")
        result = NS(error_code=0, error_string="", stalled=False, reached_goal=True,
                    position=goal.command.position if hasattr(goal, "command") else 0.)
        reply = NS(status=4, result=result)
        vars(reply).update(overrides)
        self.result.set_result(reply)
        self.assertFalse(self.tick())

    def advance(self, index):
        self.robot.send_next(index)
        self.reply()
        self.state = replace(self.state, positions=self.robot.path[index].q)
        self.stable()

    def assert_canceled(self, endpoint=arm.TRAJECTORY_ACTION):
        self.assertEqual(self.canceled, [(endpoint + "/_action/cancel_goal", self.sent[-1][2])])
        self.assertTrue(rs_guard.inhibited())

    def test_preflight_has_no_side_effects_and_requires_actual_first_pose(self):
        with arm.SequenceArm(self.driver, ROUTE) as robot:
            with self.assertRaises(ValueError):
                robot.arm()
        for positions in (ROUTE.points[1].q, (*ROUTE.points[0].q[:6], .4)):
            self.state = replace(self.state, positions=positions)
            with self.assertRaisesRegex(ValueError, "首点"):
                with arm.SequenceArm(self.driver, ROUTE):
                    self.fail("unexpected start")
        self.assertFalse(rs_guard.inhibited())
        self.assertFalse(self.sent)
        self.driver.node.create_client.assert_not_called()

    def test_preflight_reports_all_seven_axes_from_the_same_stationary_reading(self):
        state = replace(self.state, positions=(.025, .04, .13, 0., -.01, 0., .48))
        with patch.object(rs_guard, "stationary", return_value=state) as stationary:
            with self.assertRaisesRegex(ValueError, "实测姿态或开度与首点不符，不自动靠近首点") as failure:
                with arm.SequenceArm(self.driver, ROUTE):
                    self.fail("unexpected start")
        stationary.assert_called_once_with(self.driver)
        self.driver.state.assert_not_called()
        self.driver.node.create_client.assert_not_called()
        self.assertFalse(rs_guard.inhibited())
        self.assertFalse(self.sent)
        message = str(failure.exception)
        self.assertIn("首点「first」", message)
        self.assertIn("偏差 = 实测 - 目标", message)
        rows = [line.split() for line in message.splitlines()[3:]]
        self.assertEqual([row[0] for row in rows[::2]], [*JOINTS, "gripper"])
        self.assertEqual([row[0] for row in rows[1::2]], ["°"] * 6)
        self.assertEqual(rows[0], ["joint1", "rad", "0.025000", "0.000000", "+0.025000", "±0.025000", "范围内"])
        self.assertEqual(rows[2], ["joint2", "rad", "0.040000", "0.100000", "-0.060000", "±0.025000", "超出容差"])
        self.assertEqual(rows[3], ["°", "2.292", "5.730", "-3.438", "±1.432"])
        self.assertEqual(rows[4][-3:], ["+0.030000", "±0.025000", "超出容差"])
        self.assertEqual(rows[-1], ["gripper", "rad", "0.480000", "0.600000", "-0.120000", "±0.080000", "超出容差"])

    def test_preflight_checks_unrounded_radians_at_the_boundary(self):
        self.state = replace(self.state, positions=(.025, *self.state.positions[1:]))
        with arm.SequenceArm(self.driver, ROUTE):
            pass
        self.state = replace(self.state, positions=(.025000001, *self.state.positions[1:]))
        with self.assertRaisesRegex(ValueError, r"joint1.*超出容差"), arm.SequenceArm(self.driver, ROUTE):
            self.fail("rounded display value must not relax the tolerance")
        self.assertFalse(self.sent)
        self.assertFalse(rs_guard.inhibited())

    def test_existing_latch_blocks_start(self):
        rs_guard.latch("test")
        with self.assertRaisesRegex(ValueError, "锁定"), self.running():
            self.fail("unexpected start")
        self.driver.identity.assert_not_called()

    def test_cannot_arm_a_read_only_session_even_after_settling(self):
        with arm.SequenceArm(self.driver, ROUTE) as self.robot:
            self.stable()
            with self.assertRaisesRegex(ValueError, "接口"):
                self.robot.arm()
        self.assertFalse(rs_guard.inhibited())
        self.assertFalse(self.sent)

    def test_health_failure_before_first_action_does_not_send_or_cancel(self):
        with self.assertRaisesRegex(ValueError, "过温"), self.running():
            self.driver.start_health.assert_called_once_with("can2")
            def trip(*_):
                self.driver.check_health.side_effect = ValueError("joint3 过温")
            self.driver.single_source.side_effect = trip
            self.robot.send_next(1)
        self.assertFalse(self.sent)
        self.assertFalse(self.canceled)
        self.assertTrue(rs_guard.inhibited())

    def test_health_failure_during_motion_cancels_only_existing_goal(self):
        with self.assertRaisesRegex(ValueError, "过温"), self.running():
            self.robot.send_next(1)
            self.driver.state.side_effect = ValueError("joint3 过温")
            self.tick()
        self.assert_canceled()
        self.assertEqual(len(self.sent), 1)

    def test_health_failure_during_final_drain_never_unlocks(self):
        with self.assertRaisesRegex(ValueError, "终检"), self.running():
            for index in range(1, len(ROUTE.all_points)):
                self.advance(index)
            self.driver.finish_health.side_effect = ValueError("终检")
            self.robot.finish()
        self.assertFalse(self.robot.complete)
        self.assertTrue(rs_guard.inhibited())

    def test_approach_requires_true_zero_and_retains_joint_limits(self):
        for positions in ((.01, *ZERO[1:]), (0., -.001, *ZERO[2:]),
                          (*ZERO[:6], -.003), (*ZERO[:6], .081)):
            self.state = replace(self.state, positions=positions)
            with self.subTest(positions=positions), self.assertRaises(ValueError):
                with arm.SequenceArm(self.driver, APPROACH):
                    self.fail("unsafe start")
        self.state = replace(self.state, positions=(-.009, *ZERO[1:6], .08))
        with arm.SequenceArm(self.driver, APPROACH):
            pass
        self.assertFalse(rs_guard.inhibited())
        self.assertFalse(self.sent)
        self.driver.node.create_client.assert_not_called()

    def test_folded_preflight_includes_all_axes_and_strict_zero_bounds(self):
        self.state = replace(self.state, positions=(-.01, 0., .009999999, 0., .01, 0., .08))
        with self.assertRaisesRegex(ValueError, "六轴尚未实际回到零位") as failure:
            with arm.SequenceArm(self.driver, APPROACH):
                self.fail("unsafe start")
        message = str(failure.exception)
        self.assertIn("首点「zero」", message)
        self.assertEqual(str(failure.exception.__cause__), "六轴尚未实际回到零位")
        rows = [line.split() for line in message.splitlines() if line.startswith(("joint", "gripper"))]
        self.assertEqual([row[0] for row in rows], [*JOINTS, "gripper"])
        self.assertEqual(rows[0][-2:], ["(-0.010000,0.010000)", "超出容差"])
        self.assertEqual(rows[1][-2:], ["[0,0.010000)", "范围内"])
        self.assertEqual(rows[2][-2:], ["[0,0.010000)", "范围内"])
        self.assertEqual(rows[4][-1], "超出容差")
        self.assertEqual(rows[6][-2:], ["[0,0.080000]", "范围内"])
        self.assertEqual(message.count("°"), 6)
        self.assertIn("(-0.573,0.573)", message)
        self.assertFalse(self.sent)
        self.driver.ros.spin_once.assert_not_called()

    def test_folded_preflight_marks_negative_joint_and_gripper_even_near_zero(self):
        for positions, cause, axis in (((0., -.001, *ZERO[2:]), "joint2.*超出范围", "joint2"),
                                       ((*ZERO[:6], -.003), "夹爪反馈", "gripper")):
            self.state = replace(self.state, positions=positions)
            with self.subTest(axis=axis), self.assertRaisesRegex(ValueError, cause) as failure:
                with arm.SequenceArm(self.driver, APPROACH):
                    self.fail("unsafe start")
            self.assertRegex(str(failure.exception), rf"(?m)^{axis}\s+rad.*超出容差$")
        self.assertFalse(rs_guard.inhibited())
        self.assertFalse(self.sent)

    def test_incomplete_or_expired_feedback_never_masks_folded_preflight_failure(self):
        for cached in (RuntimeError("disconnected"), replace(self.state, positions=ZERO[:6]),
                       replace(self.state, positions=(*ZERO[:6], float("nan")))):
            self.driver.state.side_effect = [ValueError("原始反馈故障"), cached]
            with self.subTest(cached=cached), self.assertRaisesRegex(ValueError, "^原始反馈故障$"):
                with arm.SequenceArm(self.driver, APPROACH):
                    self.fail("unsafe start")
        self.assertFalse(self.sent)
        self.driver.node.create_client.assert_not_called()

    def test_approach_rechecks_zero_before_first_goal(self):
        self.state = replace(self.state, positions=ZERO)
        with self.assertRaisesRegex(ValueError, "零位"), self.running(APPROACH) as robot:
            self.state = replace(self.state, positions=(.015, *ZERO[1:]))
            robot.send_next(1)
        self.assertFalse(self.sent)
        self.assertTrue(rs_guard.inhibited())

    def test_approach_requires_confirmed_arrival_then_second_authorization(self):
        self.state = replace(self.state, positions=ZERO)
        with self.running(APPROACH) as robot:
            self.assertFalse(self.sent)
            with self.assertRaises(ValueError):
                robot.begin_sampling()
            self.advance(1)
            self.advance(2)
            robot.send_next(APPROACH.sample_start)
            with self.assertRaises(ValueError):
                robot.begin_sampling()
            self.reply()
            self.state = replace(self.state, positions=ROUTE.points[0].q)
            with self.assertRaises(ValueError):
                robot.begin_sampling()
            self.stable()
            with self.assertRaisesRegex(ValueError, "重新确认"):
                robot.send_next(APPROACH.sample_start+1)
            self.assertEqual(len(self.sent), APPROACH.sample_start)
            robot.begin_sampling()
            with self.assertRaises(ValueError):
                robot.begin_sampling()
            self.assertEqual(len(self.sent), APPROACH.sample_start)
            for index in range(APPROACH.sample_start+1, len(robot.path)):
                self.advance(index)
            self.assertEqual(robot.finish(), ZERO)
        self.assertFalse(rs_guard.inhibited())
        self.assertFalse(self.canceled)
        a, g = arm.TRAJECTORY_ACTION, arm.GRIPPER_ACTION
        self.assertEqual([e for e, _, _ in self.sent], [a, g, g, a, a, g, g, a, a])
        self.assertEqual([goal.command.position for e, goal, _ in self.sent if e == g], [.3, .6, .3, 0.])

    def test_exit_while_waiting_for_second_confirmation_keeps_lock(self):
        self.state = replace(self.state, positions=ZERO)
        with self.running(APPROACH):
            for index in range(1, APPROACH.sample_start+1):
                self.advance(index)
        self.assertEqual(len(self.sent), APPROACH.sample_start)
        self.assertFalse(self.canceled)
        self.assertTrue(rs_guard.inhibited())

    def test_interrupted_opening_cancels_only_its_own_goal(self):
        self.state = replace(self.state, positions=ZERO)
        with self.assertRaises(KeyboardInterrupt), self.running(APPROACH) as robot:
            self.advance(1)
            robot.send_next(2)
            raise KeyboardInterrupt
        self.assert_canceled(arm.GRIPPER_ACTION)
        self.assertEqual(len(self.sent), 2)

    def test_first_sample_rechecks_fresh_state_before_confirming(self):
        self.state = replace(self.state, positions=ZERO)
        with self.assertRaisesRegex(ValueError, "首采点"), self.running(APPROACH) as robot:
            for index in range(1, APPROACH.sample_start+1):
                self.advance(index)
            self.state = replace(self.state, velocities=(.06, *ZERO[1:]))
            robot.begin_sampling()
        self.assertEqual(len(self.sent), APPROACH.sample_start)
        self.assertTrue(rs_guard.inhibited())

    def test_sampling_opening_is_measured_after_last_open_action(self):
        self.state = replace(self.state, positions=ZERO)
        with self.assertRaisesRegex(ValueError, "开度"), self.running(APPROACH) as robot:
            self.advance(1)
            self.advance(2)
            robot.send_next(3)
            self.reply()
            self.state = replace(self.state, positions=(*ROUTE.points[0].q[:6], .55))
            self.stable()
            self.assertEqual(robot.opening, .55)
            robot.begin_sampling()
            robot.send_next(4)
            # Both readings fit the planned .6 ± .08 but drift by .10.
            self.state = replace(self.state, positions=(*ROUTE.points[0].q[:6], .65))
            self.tick()
        self.assert_canceled()

    def test_opening_requires_fixed_six_axes_and_bounded_nominal_step(self):
        self.state = replace(self.state, positions=ZERO)
        for target in (point("over", 0., .41), point("mixed", .01, .3)):
            route = replace(APPROACH, approach=(*APPROACH.approach[:2], target))
            with self.subTest(target=target), self.running(route) as robot:
                self.advance(1)
                with self.assertRaisesRegex(ValueError, "张爪"):
                    robot.send_next(2)
                self.assertEqual(len(self.sent), 1)
            self.assertTrue(rs_guard.inhibited())
            rs_guard.LATCH.unlink()
            self.state = replace(self.state, positions=ZERO)
            self.sent.clear()

    def test_opening_checks_actual_step_even_with_matching_nominal_target(self):
        self.state = replace(self.state, positions=ZERO)
        route = replace(APPROACH, approach=(*APPROACH.approach[:2], point("opening", 0., .25)))
        with self.assertRaisesRegex(ValueError, "实测张爪位移"), self.running(route) as robot:
            self.advance(1)
            self.advance(2)
            self.state = replace(self.state, positions=(*ROUTE.points[0].q[:6], .18))
            robot.send_next(3)
        self.assertEqual(len(self.sent), 2)
        self.assertTrue(rs_guard.inhibited())

    def test_opening_not_allowed_in_sampling_even_on_legacy_route(self):
        route = replace(ROUTE, via=((point("open", 0., .9),),))
        with self.assertRaisesRegex(ValueError, "张爪"), self.running(route) as robot:
            robot.send_next(1)
        self.assertFalse(self.sent)
        self.assertTrue(rs_guard.inhibited())

    def test_sequential_goals_and_verified_fold_remove_latch_only_on_clean_exit(self):
        with self.running() as robot:
            with self.assertRaises(ValueError):
                robot.send_next(2)
            with self.assertRaises(ValueError):
                robot.finish()
            for index in range(1, len(ROUTE.all_points)):
                self.advance(index)
            self.assertEqual(robot.finish(), ZERO)
            self.assertTrue(rs_guard.inhibited())
        self.assertFalse(rs_guard.inhibited())
        self.assertFalse(self.canceled)
        a, g = arm.TRAJECTORY_ACTION, arm.GRIPPER_ACTION
        self.assertEqual([e for e, _, _ in self.sent], [a, a, g, g, a, a])
        self.assertEqual([goal.command.position for e, goal, _ in self.sent if e == g], [.3, 0.])
        self.assertEqual(len({tuple(uid.uuid) for _, _, uid in self.sent}), len(self.sent))
        for i, (endpoint, goal, _) in enumerate(self.sent, 1):
            if endpoint == a:
                self.assertEqual(goal.trajectory.joint_names, list(JOINTS))
                target, = goal.trajectory.points
                self.assertEqual(target.positions, list(ROUTE.all_points[i].q[:6]))
                self.assertEqual(target.time_from_start.sec, 2)

    def test_interrupted_tracking_cancels_only_outstanding_goal_even_without_ack(self):
        with self.assertRaisesRegex(RuntimeError, "跟踪"), self.running() as robot:
            robot.send_next(1)
            self.assertFalse(self.tick())
            with self.assertRaises(ValueError):
                robot.send_next(1)
            raise RuntimeError("指尖跟踪丢失")
        self.assert_canceled()
        self.assertEqual(len(self.sent), 1)

    def test_operator_cancel_during_gripper_never_reopens_or_folds(self):
        with self.assertRaises(KeyboardInterrupt), self.running() as robot:
            self.advance(1)
            self.advance(2)
            robot.send_next(3)
            raise KeyboardInterrupt
        self.assert_canceled(arm.GRIPPER_ACTION)
        self.assertIn("不能保证", self.notice.getvalue())
        self.assertEqual(len(self.sent), 3)

    def test_ack_timeout_and_failed_cancel_keep_latch(self):
        self.cancel_code = 1
        with self.assertRaisesRegex(ValueError, "接收目标超时"), self.running() as robot:
            robot.send_next(1)
            self.tick(2100)
        self.assert_canceled()
        self.assertIn("无法确认取消", self.notice.getvalue())
        self.assertEqual(len(self.sent), 1)

    def test_action_server_drop_during_trajectory_latches(self):
        with self.assertRaisesRegex(ValueError, "离线"), self.running() as robot:
            robot.send_next(1)
            self.clients[arm.TRAJECTORY_ACTION].server_is_ready = lambda: False
            self.tick()
        self.assert_canceled()

    def test_controller_fault_interrupts_trajectory(self):
        with self.assertRaisesRegex(ValueError, "故障"), self.running() as robot:
            robot.send_next(1)
            self.state = replace(self.state, state="TRAJ_RUNNING", errors=("motor fault",))
            self.tick()
        self.assert_canceled()

    def test_transient_fault_is_checked_before_the_next_ros_callback(self):
        with self.assertRaisesRegex(ValueError, "故障"), self.running() as robot:
            robot.send_next(1)
            normal = self.state
            spin = self.driver.ros.spin_once
            spin.reset_mock()
            def feedback(*args, **kwargs):
                self.state = replace(normal, errors=("motor fault",)) if spin.call_count == 2 else normal
            spin.side_effect = feedback
            self.tick()
        self.assertEqual(spin.call_count, 2)
        self.assert_canceled()

    def test_one_encoder_stamp_reversal_aborts_without_retry(self):
        with self.assertRaisesRegex(ValueError, "倒退"), self.running() as robot:
            robot.send_next(1)
            self.driver.feedback_stamps.side_effect = lambda: (self.now,) * 6 + (0,)
            self.tick()
        self.assert_canceled()

    def test_rejected_goal_does_not_cancel_unrelated_motion(self):
        with self.assertRaisesRegex(ValueError, "拒绝"), self.running() as robot:
            robot.send_next(1)
            self.ack.set_result(NS(accepted=False))
            self.tick()
        self.assertFalse(self.canceled)
        self.assertTrue(rs_guard.inhibited())

    def test_canceled_trajectory_with_success_error_code_still_fails(self):
        with self.assertRaisesRegex(ValueError, "未成功"), self.running() as robot:
            robot.send_next(1)
            self.reply(status=5)
        self.assertFalse(self.canceled)
        self.assertTrue(rs_guard.inhibited())
        self.assertEqual(len(self.sent), 1)

    def test_trajectory_error_code_overrides_success_status(self):
        with self.assertRaisesRegex(ValueError, "轨迹错误"), self.running() as robot:
            robot.send_next(1)
            self.reply(result=NS(error_code=-4, error_string="path tolerance"))
        self.assertTrue(rs_guard.inhibited())
        self.assertEqual(len(self.sent), 1)

    def test_succeeded_gripper_without_reached_goal_cannot_start_fold(self):
        with self.assertRaisesRegex(ValueError, "夹爪"), self.running() as robot:
            self.advance(1)
            self.advance(2)
            robot.send_next(3)
            self.reply(result=NS(reached_goal=False, stalled=False, position=.3))
        self.assertFalse(self.canceled)
        self.assertTrue(rs_guard.inhibited())
        self.assertEqual(len(self.sent), 3)

    def test_result_alone_cannot_confirm_pose_or_bypass_10s_timeout(self):
        with self.assertRaisesRegex(ValueError, "10 秒"), self.running() as robot:
            robot.send_next(1)
            self.reply()
            self.assertFalse(self.tick(9000))
            self.tick(600)
        self.assertTrue(rs_guard.inhibited())
        self.assertEqual(len(self.sent), 1)

    def test_old_idle_event_cannot_confirm_arm_arrival(self):
        with self.running() as robot:
            previous = self.driver.status
            robot.send_next(1)
            self.reply()
            self.driver.status = previous
            self.state = replace(self.state, positions=ROUTE.all_points[1].q)
            for _ in range(5):
                self.assertFalse(self.tick())
            self.assertFalse(robot.holding)

    def test_at_target_requires_idle_fresh_all_seven_and_low_velocity(self):
        with self.running() as robot:
            robot.send_next(1)
            self.reply()
            self.state = replace(self.state, positions=ROUTE.all_points[1].q, state="TRAJ_RUNNING")
            for _ in range(3):
                self.assertFalse(self.tick())
            self.state = replace(self.state, state="IDLE")
            frozen = self.now
            with patch.object(self.driver, "feedback_stamps", side_effect=lambda: (self.now,) * 6 + (frozen,)):
                for _ in range(4):
                    self.assertFalse(self.tick())
            self.state = replace(self.state, velocities=(.1,) + ZERO[1:])
            for _ in range(4):
                self.assertFalse(self.tick())
            with self.assertRaises(ValueError):
                robot.send_next(2)
        self.assertTrue(rs_guard.inhibited())

    def test_measured_start_can_invalidate_planned_speed(self):
        via = point("via", .19)
        with self.assertRaisesRegex(ValueError, "速度"), self.running(replace(ROUTE, via=((via,),))) as robot:
            self.state = replace(self.state, positions=(-.02, *self.state.positions[1:]))
            robot.send_next(1)
        self.assertFalse(self.sent)
        self.assertTrue(rs_guard.inhibited())

    def test_close_cannot_be_requested_at_a_sampling_waypoint(self):
        route = replace(ROUTE, via=((point("early-close", 0., .3),),))
        with self.assertRaisesRegex(ValueError, "闭爪"), self.running(route) as robot:
            robot.send_next(1)
        self.assertFalse(self.sent)
        self.assertTrue(rs_guard.inhibited())

    def test_measured_closure_cannot_exceed_point_four_even_within_start_tolerance(self):
        closing = point("close1", .2, .25)
        route = replace(ROUTE, return_to_fold=(closing, *ROUTE.return_to_fold[1:]))
        with self.assertRaisesRegex(ValueError, "实测闭爪位移"), self.running(route) as robot:
            self.advance(1)
            self.advance(2)
            self.state = replace(self.state, positions=(*self.state.positions[:6], .67))
            robot.send_next(3)
        self.assertEqual(len(self.sent), 2)
        self.assertTrue(rs_guard.inhibited())

    def test_out_of_corridor_feedback_cancels_trajectory(self):
        with self.assertRaisesRegex(ValueError, "区间"), self.running() as robot:
            robot.send_next(1)
            self.state = replace(self.state, positions=ROUTE.points[1].q)
            self.tick()
        self.assert_canceled()

    def test_adapter_change_aborts_without_retry(self):
        with self.assertRaisesRegex(ValueError, "PCAN"), self.running() as robot:
            robot.send_next(1)
            self.adapter = replace(self.adapter, ifindex=12)
            self.tick(600)
        self.assert_canceled()

    def test_gripper_drift_during_sampling_cancels(self):
        with self.assertRaisesRegex(ValueError, "开度"), self.running() as robot:
            robot.send_next(1)
            self.state = replace(self.state, positions=(*self.state.positions[:6], .7))
            self.tick()
        self.assert_canceled()

    def test_missing_latch_recreated_on_abort(self):
        with self.assertRaisesRegex(ValueError, "锁丢失"), self.running() as robot:
            robot.send_next(1)
            rs_guard.LATCH.unlink()
            self.tick()
        self.assert_canceled()

    def test_final_feedback_requires_tighter_zero_tolerance(self):
        with self.assertRaisesRegex(ValueError, "零位"), self.running() as robot:
            for index in range(1, len(ROUTE.all_points)):
                self.advance(index)
            self.state = replace(self.state, positions=(.015, *ZERO[1:]))
            robot.finish()
        self.assertTrue(rs_guard.inhibited())
        self.assertEqual(len(self.sent), len(ROUTE.all_points) - 1)

    def test_output_failure_after_verified_fold_keeps_latch_and_does_not_repeat_motion(self):
        with self.assertRaises(OSError), self.running() as robot:
            for index in range(1, len(ROUTE.all_points)):
                self.advance(index)
            robot.finish()
            raise OSError("写入采样文件失败")
        self.assertTrue(rs_guard.inhibited())
        self.assertFalse(self.canceled)
        self.assertEqual(len(self.sent), len(ROUTE.all_points) - 1)
