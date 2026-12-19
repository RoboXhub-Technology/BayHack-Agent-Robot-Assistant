import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from bayhack import rs
from bayhack.rs_demo import plan_demo
from bayhack.rs_move_plan import _geometry
from bayhack.rs_ros import ACTION_TYPES, Driver, build_goal, snapshot, verify_result


def fixture():
    data = json.loads(rs.EXAMPLE.read_text(encoding="utf-8"))
    data["commissioned"] = True
    return data


def state(q, **changes):
    values = dict(positions=q, velocities=(0.0,) * 7, codes=(2,) * 7,
                  enabled=True, active=True, mode="mit", state="IDLE", errors=())
    return rs.State(**{**values, **changes})


class ConfigTests(unittest.TestCase):
    def test_example_metadata_is_not_an_execution_gate(self):
        raw = rs.EXAMPLE.read_text(encoding="utf-8")
        self.assertEqual(rs.parse_site(raw)[0], "can0")
        legacy = json.loads(raw)
        legacy["healthy_codes"] = [0]*7
        self.assertEqual(rs.parse_site(json.dumps(legacy))[1], rs.ENABLED_CODES)
        with patch("bayhack.rs_ros.Driver", side_effect=AssertionError), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(rs.main(["preview", "--example"]), 0)

    def test_preview_selects_only_requested_action(self):
        output = io.StringIO()
        with patch("bayhack.rs_ros.Driver", side_effect=AssertionError), contextlib.redirect_stdout(output):
            self.assertEqual(rs.main(["preview", "--example", "--skill", "retreat"]), 0)
        report = json.loads(output.getvalue())
        self.assertTrue(report["example"])
        self.assertEqual([action["skill"] for action in report["motions"]], ["retreat"])

    def test_invalid_site(self):
        for key, value in [("model", "B601-DM"), ("commissioned", 1), ("channel", "ttyACM0"),
                           ("healthy_codes", [0] * 6), ("healthy_codes", [False] * 7),
                           ("pixel_box", [1, 2, 3, 4]), ("skills", {"enable": {}})]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                rs.parse_site(json.dumps({**fixture(), key: value}))
        with self.assertRaises(ValueError):
            rs.parse_site('{"model":"B601-RS",' + json.dumps(fixture())[1:])

    def test_limits_and_direction(self):
        for index, value in [(0, 2.81), (0, -2.81), (1, -0.5), (2, 3.2), (3, float("nan")),
                             (4, True), (5, float("inf")), (6, 2.2)]:
            data = fixture()
            data["skills"] = {"inspect_pose": {"from": "start", "to": "inspect", "seconds": 2}}
            data["poses"]["inspect"][index] = value
            with self.subTest(index=index, value=value), self.assertRaises(ValueError):
                rs.parse_site(json.dumps(data))
        for value in (2.1, 5.1):
            data = fixture()
            data["poses"]["wider"][6] = value
            with self.assertRaises(ValueError):
                rs.parse_site(json.dumps(data))



    def test_only_local_config(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(rs, "SITE", Path(tmp) / "missing.json"), \
                patch("bayhack.rs.operator_lock", return_value=contextlib.nullcontext()), \
                patch("bayhack.rs_ros.Driver") as driver, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(rs.main(["execute", "inspect_pose"]), 1)
            driver.assert_not_called()


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        _, self.codes, self.motions = rs.parse_site(json.dumps(fixture()))
        self.move = self.motions["inspect_pose"]

    def test_no_motion_on_fault(self):
        q = self.move.start
        state(q).check_start(self.move, self.codes)
        for changes in (dict(enabled=False), dict(active=False), dict(state="TRAJ_RUNNING"),
                        dict(state="GRAVITY_COMP"), dict(state="SAFE_HOMING"), dict(errors=("fault",)),
                        dict(codes=(0,) * 7), dict(velocities=(0.1,) * 7), dict(positions=self.move.end)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                state(q, **changes).check_start(self.move, self.codes)

    def test_freshness_names_and_missing_feedback(self):
        status = NS(joint_names=rs.JOINTS, enabled=True, control_loop_active=True, state_machine="IDLE",
                    mode="mit", error_codes=[])
        msgs = {n: NS(joint_name=n, header=NS(stamp=NS(sec=10, nanosec=0)),
                      position=q, velocity=0.0, status_code=0) for n, q in zip(rs.MOTORS, self.move.start)}
        self.assertEqual(snapshot(status, msgs, 10.1).positions, self.move.start)
        for now in (10.4, 9.0):
            with self.assertRaises(ValueError):
                snapshot(status, msgs, now)
        msgs["gripper"].joint_name = "joint6"
        with self.assertRaises(ValueError):
            snapshot(status, msgs, 10.1)
        status.joint_names = list(reversed(rs.JOINTS))
        with self.assertRaises(ValueError):
            snapshot(status, msgs, 10.1)

    def test_action_success_is_not_arrival(self):
        with self.assertRaises(ValueError):
            verify_result(self.move, NS(status=5, result=NS(error_code=0)))
        with self.assertRaises(ValueError):
            verify_result(self.move, NS(status=4, result=NS(error_code=1, error_string="bad")))
        for reached, stalled, pos in [(False, False, 2.3), (True, True, 2.3), (True, False, 2.1)]:
            with self.assertRaises(ValueError):
                verify_result(self.motions["open_gripper"], NS(status=4, result=NS(
                    reached_goal=reached, stalled=stalled, position=pos)))

    @staticmethod
    def samples(tick):
        return {k: NS(header=NS(stamp=NS(sec=10, nanosec=tick))) for k in rs.MOTORS}

    def test_repeated_frame_cannot_count_as_arrival(self):
        driver = Driver.__new__(Driver)
        driver.motors = self.samples(0)
        driver.state = lambda: state(self.move.end)
        def advance(ready, *_):
            for tick in (1, 2, 2, 2):
                driver.motors = self.samples(tick)
                self.assertFalse(ready())
            self.assertFalse(ready())
            driver.motors = self.samples(3)
            self.assertTrue(ready())
        driver.wait = advance
        driver.fresh_settled(self.codes, self.move.end, 1)

    def test_fault_before_next_complete_sample(self):
        driver = Driver.__new__(Driver)
        driver.motors = self.samples(10)
        def advance(ready, *_):
            driver.motors["joint1"] = self.samples(11)["joint1"]
            ready()
        driver.wait = advance
        for bad in [dict(errors=("transient",)), dict(codes=(1,) + (0,) * 6)]:
            driver.state = Mock(return_value=state(self.move.end, **bad))
            with self.assertRaises(ValueError):
                driver.fresh_settled(self.codes, self.move.end, 1)


def completed(value):
    return NS(done=lambda: True, result=lambda: value)


class ControllerDiscoveryTests(unittest.TestCase):
    def setUp(self):
        messages = {"rcl_interfaces.srv": NS(GetParameters=NS(Request=NS))}
        modules = patch.dict(sys.modules, messages)
        modules.start()
        self.addCleanup(modules.stop)
        self.driver = Driver.__new__(Driver)
        self.driver.ros = Mock()
        self.driver.node = Mock()
        self.controller = ("reBotArmController", "/")
        self.nodes = [self.controller]
        self.driver.node.get_node_names_and_namespaces.side_effect = lambda: self.nodes
        self.client = self.driver.node.create_client.return_value
        self.client.service_is_ready.return_value = True
        self.client.call_async.return_value = completed(NS(values=[
            NS(string_value="rs"), NS(string_value="can2"), NS(string_value="rebotarm"),
        ]))

    def test_waits_for_a_controller_that_is_not_immediately_discovered(self):
        self.nodes.clear()
        self.driver.ros.spin_once.side_effect = lambda *_, **__: self.nodes.append(self.controller)
        self.assertEqual(self.driver.controller_parameters(), ("rs", "can2", "rebotarm"))
        self.driver.ros.spin_once.assert_called_once()
        self.client.call_async.assert_called_once()
        self.driver.node.destroy_client.assert_called_once_with(self.client)

    def test_missing_controller_reports_live_discovery_timeout(self):
        self.nodes.clear()
        with patch("bayhack.rs_ros.time.monotonic", side_effect=[0, 4]), \
                self.assertRaisesRegex(ValueError, "未发现.*/reBotArmController"):
            self.driver.controller_parameters()
        self.driver.node.create_client.assert_not_called()

    def test_duplicate_controller_reports_count_and_refuses_parameter_lookup(self):
        self.nodes.append(self.controller)
        with self.assertRaisesRegex(ValueError, "2 个同名"):
            self.driver.controller_parameters()
        self.driver.node.create_client.assert_not_called()

    def test_controller_duplication_during_service_discovery_is_rejected(self):
        def duplicate():
            self.nodes.append(self.controller)
            return True

        self.client.service_is_ready.side_effect = duplicate
        with self.assertRaisesRegex(ValueError, "2 个同名"):
            self.driver.controller_parameters()
        self.client.call_async.assert_not_called()
        self.driver.node.destroy_client.assert_called_once_with(self.client)


class TransportTests(unittest.TestCase):
    """Run the actual ROS dispatch against in-memory action clients and messages."""
    def setUp(self):
        guard = patch("bayhack.rs_guard.inhibited", return_value=False, create=True)
        guard.start()
        self.addCleanup(guard.stop)
        self.channel, self.codes, self.moves = rs.parse_site(json.dumps(fixture()))
        self.action = Mock()
        self.cancel = Mock()
        self.cancel.call_async.return_value = completed(NS(return_code=0))
        self.handle = Mock(accepted=True)
        self.action.send_goal_async.return_value = completed(self.handle)
        msgs = {
            "control_msgs.action": NS(
                FollowJointTrajectory=NS(Goal=lambda: NS(trajectory=NS())),
                GripperCommand=NS(Goal=lambda: NS(command=NS()))),
            "trajectory_msgs.msg": NS(JointTrajectoryPoint=lambda: NS(time_from_start=NS())),
            "unique_identifier_msgs.msg": NS(UUID=NS),
            "action_msgs.srv": NS(CancelGoal=NS(Request=lambda: NS(goal_info=NS()))),
            "rclpy.action": NS(ActionClient=Mock(return_value=self.action)),
        }
        modules = patch.dict(sys.modules, msgs)
        modules.start()
        self.addCleanup(modules.stop)
        self.driver = Driver.__new__(Driver)
        self.driver.node = Mock()
        self.driver.health = None
        self.driver.raw_health = True
        health = patch("bayhack.motor_health.HealthGuard")
        self.health = health.start().return_value
        self.addCleanup(health.stop)
        self.health.ready.return_value = True
        self.driver.node.create_client.return_value = self.cancel
        self.driver.identity = Mock(return_value=self.channel)
        self.driver.single_source = Mock()
        self.driver.fresh_settled = Mock(side_effect=lambda _, q, *args: state(q))

    def test_trajectory(self):
        move = self.moves["inspect_pose"]
        self.driver.state = lambda: state(move.start)
        result = NS(status=4, result=NS(error_code=0, error_string=""))
        self.handle.get_result_async.return_value = completed(result)
        report = self.driver.execute(self.channel, self.codes, move, verify_motion=True)
        self.assertTrue(report["verified"])
        self.health.start.assert_called_once()
        self.health.before_send.assert_called_once()
        self.assertEqual(report["start_rad"], move.start)
        self.assertEqual(report["final_rad"], move.end)
        self.assertEqual(self.driver.fresh_settled.call_count, 2)
        traj = self.action.send_goal_async.call_args.args[0].trajectory
        self.assertEqual(traj.joint_names, list(rs.JOINTS))
        self.assertEqual(traj.points[-1].positions, list(move.end[:6]))
        self.assertEqual(traj.points[-1].time_from_start.sec, 4)
        self.cancel.call_async.assert_not_called()

    def test_health_failure_before_dispatch_neither_sends_nor_cancels(self):
        move = self.moves["inspect_pose"]
        self.driver.state = lambda: state(move.start)
        self.health.before_send.side_effect = ValueError("joint3 过温")
        with self.assertRaisesRegex(ValueError, "joint3 过温"):
            self.driver.execute(self.channel, self.codes, move)
        self.action.send_goal_async.assert_not_called()
        self.cancel.call_async.assert_not_called()

    def test_stop_before_submission_neither_sends_nor_cancels(self):
        move = self.moves["inspect_pose"]
        self.driver.state = lambda: state(move.start)
        self.driver.on_spin = Mock(side_effect=KeyboardInterrupt("stop"))
        with self.assertRaises(KeyboardInterrupt):
            self.driver.execute(self.channel, self.codes, move)
        self.action.send_goal_async.assert_not_called()
        self.cancel.call_async.assert_not_called()
        self.action.destroy.assert_called_once()

    def test_stop_does_not_interrupt_its_own_cancellation_wait(self):
        from concurrent.futures import Future
        move = self.moves["inspect_pose"]
        self.driver.state = lambda: state(move.start)
        self.handle.get_result_async.return_value = Future()
        cancelled = Future()
        self.cancel.call_async.return_value = cancelled
        def spin(*_, **kwargs):
            if self.cancel.call_async.called and not cancelled.done():
                cancelled.set_result(NS(return_code=0))
        self.driver.ros = NS(spin_once=spin)
        self.driver.on_spin = Mock(side_effect=KeyboardInterrupt("stop"))
        # Stop arrives after send, while waiting for the result.
        self.action.send_goal_async.side_effect = lambda *a, **k: (
            setattr(self.driver.on_spin, "side_effect", KeyboardInterrupt("stop")) or completed(self.handle))
        self.driver.on_spin.side_effect = None
        with self.assertRaises(KeyboardInterrupt):
            self.driver.execute(self.channel, self.codes, move)
        self.cancel.call_async.assert_called_once()
        self.assertTrue(cancelled.done())

    def test_motor_fault_during_action_still_allows_cancel(self):
        move = self.moves["inspect_pose"]
        self.driver.ros = Mock()
        self.driver.state = Mock(side_effect=[state(move.start), ValueError("joint3 过温")])
        self.handle.get_result_async.return_value = NS(done=lambda: False)
        with self.assertRaisesRegex(ValueError, "joint3 过温"):
            self.driver.execute(self.channel, self.codes, move)
        self.cancel.call_async.assert_called_once()
        self.assertIs(self.cancel.call_async.call_args.args[0].goal_info.goal_id,
                      self.action.send_goal_async.call_args.kwargs["goal_uuid"])

    def test_test_motion_refuses_when_target_already_within_tolerance(self):
        start = self.moves["inspect_pose"].start
        move = rs.Motion("inspect_pose", start, (start[0] + 0.01, *start[1:]), 4)
        self.driver.state = lambda: state(start)
        with self.assertRaisesRegex(ValueError, "无法验证动作"):
            self.driver.execute(self.channel, self.codes, move, verify_motion=True)
        self.action.send_goal_async.assert_not_called()

    def test_read_only_status_requires_both_official_actions(self):
        response = [(name, [kind]) for name, kind in ACTION_TYPES.items()]
        graph = Mock(return_value=response)
        with patch.dict(sys.modules, {"rclpy.action.graph": NS(get_action_server_names_and_types_by_node=graph)}):
            self.driver.wait = lambda ready, seconds, failure: rs.require(ready(), failure)
            self.driver.state = lambda: state(self.moves["inspect_pose"].start)
            self.assertEqual(self.driver.describe(check_actions=True)["actions"], ACTION_TYPES)
            graph.assert_called_once_with(self.driver.node, "reBotArmController", "/")
            self.assertEqual(self.driver.single_source.call_count, 2)
            graph.return_value = response[:1]
            with self.assertRaisesRegex(ValueError, "没有公布"):
                self.driver.describe(check_actions=True)
        self.action.send_goal_async.assert_not_called()

    def test_gripper_units(self):
        motion = self.moves["open_gripper"]
        _, endpoint, goal = build_goal(motion)
        self.assertEqual(endpoint, "/rebotarm/gripper/command")
        self.assertEqual(goal.command.position, 2.3)

    def test_wrist_action_payload_omits_out_of_range_gripper_feedback(self):
        start = (*self.moves["inspect_pose"].start[:6], -0.45)
        motion = plan_demo("wrist", start)
        self.driver.state = lambda: state(start)
        self.handle.get_result_async.return_value = completed(
            NS(status=4, result=NS(error_code=0, error_string="")))
        report = self.driver.execute(self.channel, self.codes, motion, verify_motion=True)
        self.assertTrue(report["verified"])
        self.assertEqual(report["final_rad"][6], start[6])
        target = self.action.send_goal_async.call_args.args[0].trajectory.points[-1]
        self.assertEqual(target.positions, list(motion.end[:6]))

    def test_gripper_motion_cancels_on_out_of_range_feedback(self):
        arm = self.moves["inspect_pose"].start[:6]
        motion = rs.Motion("close_gripper", (*arm, 0.3), (*arm, 0.0), None)
        self.driver.state = Mock(side_effect=[state(motion.start), state((*arm, -0.03))])
        self.driver.ros = Mock()
        self.handle.get_result_async.return_value = NS(done=lambda: False)
        with self.assertRaisesRegex(ValueError, "核对夹爪零位"):
            self.driver.execute(self.channel, self.codes, motion)
        self.cancel.call_async.assert_called_once()

    def test_wrong_channel_or_duplicate_source(self):
        with self.assertRaises(ValueError):
            self.driver.execute("can1", self.codes, self.moves["inspect_pose"])
        self.action.send_goal_async.assert_not_called()
        source = NS(node_name="reBotArmController", node_namespace="/")
        self.driver.node.get_publishers_info_by_topic.return_value = [source, copy.copy(source)]
        with self.assertRaises(ValueError):
            Driver.single_source(self.driver, "/rebotarm/arm_status")

    def test_interrupted_result_cancels_only_own_goal(self):
        move = self.moves["inspect_pose"]
        self.driver.state = lambda: state(move.start)
        self.handle.get_result_async.return_value = NS(done=lambda: False)
        self.driver.ros = Mock()
        self.driver.ros.spin_once.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.driver.execute(self.channel, self.codes, move)
        self.action.send_goal_async.assert_called_once()
        self.cancel.call_async.assert_called_once()
        self.assertIs(self.cancel.call_async.call_args.args[0].goal_info.goal_id,
                      self.action.send_goal_async.call_args.kwargs["goal_uuid"])

    def test_fault_during_acceptance_cancels_pending_goal(self):
        move = self.moves["inspect_pose"]
        self.driver.state = Mock(side_effect=[state(move.start), state(move.start, active=False)])
        self.driver.ros = Mock()
        self.action.send_goal_async.return_value = NS(done=lambda: False)
        with self.assertRaisesRegex(ValueError, "驱动未就绪"):
            self.driver.execute(self.channel, self.codes, move)
        self.cancel.call_async.assert_called_once()
