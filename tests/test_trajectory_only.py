"""Verify the six-axis-only ROS endpoint contract without opening ROS or CAN."""
from dataclasses import replace
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from bayhack import rs, rs_ros
from bayhack.sequence_arm import ActionPort


TRAJ = rs_ros.TRAJECTORY_ACTION
KIND = rs_ros.ACTION_TYPES[TRAJ]
START = (0., .12, .23, 0., 0., 0., -.001)
MOVE = rs.Motion("rehab", START, (*START[:5], .12, START[6]), 4)


class TrajectoryOnlyTests(unittest.TestCase):
    def setUp(self):
        self.driver = rs_ros.Driver.__new__(rs_ros.Driver)
        self.node = self.driver.node = Mock()
        self.driver.wait = lambda ready, seconds, failure: rs.require(ready(), failure)
        self.driver.check_health = Mock()
        self.source = NS(node_name=rs_ros.DRIVER, node_namespace="/")
        self.sources = self.node.get_publishers_info_by_topic
        self.sources.return_value = [self.source]
        self.graph = Mock(return_value=[(TRAJ, [KIND])])
        self.action = Mock()
        self.action.server_is_ready.return_value = True
        self.cancel = self.node.create_client.return_value
        self.cancel.service_is_ready.return_value = True
        self.client = Mock(return_value=self.action)
        self.follow = NS(Goal=lambda: NS(trajectory=NS()))
        self.cancel_type = NS(Request=lambda: NS(goal_info=NS()))
        ctx = patch.dict(sys.modules, {
            "action_msgs.srv": NS(CancelGoal=self.cancel_type),
            "rclpy.action": NS(ActionClient=self.client),
            "rclpy.action.graph": NS(get_action_server_names_and_types_by_node=self.graph),
            "control_msgs.action": NS(FollowJointTrajectory=self.follow, GripperCommand=NS()),
            "trajectory_msgs.msg": NS(JointTrajectoryPoint=lambda: NS(time_from_start=NS())),
            "unique_identifier_msgs.msg": NS(UUID=NS),
        })
        ctx.start()
        self.addCleanup(ctx.stop)

    def test_only_trajectory_required_but_default_still_requires_both(self):
        self.assertEqual(self.driver.check_actions(trajectory_only=True), {TRAJ: KIND})
        self.graph.assert_called_once_with(self.node, rs_ros.DRIVER, "/")
        self.sources.assert_called_once_with(TRAJ + "/_action/status")
        with self.assertRaisesRegex(ValueError, "夹爪"):
            self.driver.check_actions()
        self.assertEqual(set(ActionPort(self.driver).clients), {False, True})

    def test_wrong_type_or_ambiguous_source_blocks_startup(self):
        for kinds in ([], ["other"], [KIND, "other"]):
            self.graph.return_value = [(TRAJ, kinds)]
            with self.assertRaisesRegex(ValueError, "没有公布六轴"):
                self.driver.check_actions(trajectory_only=True)
        self.graph.return_value = [(TRAJ, [KIND])]
        for sources in ([], [self.source]*2, [NS(node_name="other", node_namespace="/")]):
            self.sources.return_value = sources
            with self.assertRaisesRegex(ValueError, "来源不唯一"):
                self.driver.check_actions(trajectory_only=True)

    def test_trajectory_has_its_own_cancel_service_and_goal_uuid(self):
        del sys.modules["control_msgs.action"].GripperCommand
        port = ActionPort(self.driver, trajectory_only=True)
        self.client.assert_called_once_with(self.node, self.follow, TRAJ)
        self.node.create_client.assert_called_once_with(self.cancel_type, TRAJ + "/_action/cancel_goal")
        port.send(MOVE)
        self.sources.assert_called_once_with(TRAJ + "/_action/status")
        self.driver.check_health.assert_called_once()
        goal = self.action.send_goal_async.call_args
        self.assertEqual(goal.args[0].trajectory.points[-1].positions, list(MOVE.end[:6]))
        self.cancel.call_async.return_value.result.return_value.return_code = 0
        port.cancel()
        self.assertIs(self.cancel.call_async.call_args.args[0].goal_info.goal_id, goal.kwargs["goal_uuid"])

    def test_action_and_cancel_must_both_be_ready_and_status_rechecked_on_send(self):
        port = ActionPort(self.driver, trajectory_only=True)
        for ready in (self.action.server_is_ready, self.cancel.service_is_ready):
            ready.return_value = False
            with self.assertRaisesRegex(ValueError, "未就绪"):
                ActionPort(self.driver, trajectory_only=True)
            with self.assertRaisesRegex(ValueError, "离线"):
                port.send(MOVE)
            ready.return_value = True
        self.sources.return_value = [self.source]*2
        with self.assertRaisesRegex(ValueError, "来源不唯一"):
            port.send(MOVE)
        self.action.send_goal_async.assert_not_called()

    def test_gripper_or_combined_move_denied_before_commit(self):
        port = ActionPort(self.driver, trajectory_only=True)
        commit = Mock()
        for move in (replace(MOVE, seconds=None), replace(MOVE, end=(*MOVE.end[:6], .3))):
            with self.assertRaisesRegex(ValueError, "禁止夹爪"):
                port.send(move, before_send=commit)
        commit.assert_not_called()
        self.action.send_goal_async.assert_not_called()
        self.assertIsNone(port.current)
