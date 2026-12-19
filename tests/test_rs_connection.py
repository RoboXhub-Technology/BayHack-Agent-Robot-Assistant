"""Controller reuse and startup ownership without creating a real ROS process."""
from contextlib import ExitStack
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from bayhack import rs_connection as connection


class ConnectionTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.use = stack.enter_context
        self.present = self.use(patch.object(connection, "controller_present"))
        self.report = {"channel": "can2", "codes": (0,)*7, "enabled": True}
        self.read = self.use(patch.object(connection, "read_controller", return_value=self.report))
        self.launch = self.use(patch.object(connection.subprocess, "Popen"))
        self.processes = self.use(patch.object(connection.can_diag, "controller_processes", return_value=[]))
        self.check = self.use(patch("bayhack.rs_start.check_controller_start"))
        self.transport = self.use(patch.object(connection, "check_transport"))
        self.profile = self.use(patch.object(connection, "write_profile", return_value=Path("hardware.json")))

    def test_existing_controller_is_reused_with_zero_status_codes(self):
        self.present.return_value = True
        report = connection.connect_or_start("can2")
        self.assertFalse(report["started"])
        self.assertEqual(report["status"], self.report)
        self.launch.assert_not_called()
        self.check.assert_not_called()
        self.transport.assert_not_called()
        self.profile.assert_not_called()
        self.read.assert_called_once_with("can2")

    def test_existing_process_in_another_ros_domain_is_explained(self):
        self.present.return_value = False
        self.processes.return_value = ["123"]
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "42"}), self.assertRaisesRegex(ValueError, "ROS_DOMAIN_ID=42 不可见"):
            connection.connect_or_start("can2")
        self.launch.assert_not_called()

    def test_new_controller_is_detached_and_waits_for_real_readiness(self):
        self.present.side_effect = [False, False, True]
        self.launch.return_value.poll.return_value = None
        self.launch.return_value.pid = 123
        with tempfile.TemporaryDirectory() as folder, patch.object(connection.Path, "home", return_value=Path(folder)), \
                patch.object(connection.time, "sleep"):
            report = connection.connect_or_start("can2")
        self.assertTrue(report["started"])
        self.assertEqual(report["pid"], 123)
        self.check.assert_called_once_with("can2")
        self.assertEqual(self.launch.call_args.args[0][:2], ["flock", "--nonblock"])
        self.assertEqual(self.launch.call_args.args[0][-4:],
                         ["model:=rs", "channel:=can2", "hardware_config:=hardware.json", "joint_state_rate:=30.0"])
        self.transport.assert_called_once_with("can2")
        self.assertTrue(self.launch.call_args.kwargs["start_new_session"])
        self.launch.return_value.terminate.assert_not_called()
        self.launch.return_value.kill.assert_not_called()

    def test_channel_mismatch_is_not_replaced_by_another_controller(self):
        self.present.return_value = True
        self.read.side_effect = ValueError("已有控制器使用 can1")
        with self.assertRaisesRegex(ValueError, "can1"):
            connection.connect_or_start("can2")
        self.launch.assert_not_called()

    def test_bad_transport_cannot_start_another_controller(self):
        self.present.return_value = False
        self.transport.side_effect = ValueError("can2 发送队列仅 10，易出现 ENOBUFS")
        with self.assertRaisesRegex(ValueError, "ENOBUFS"):
            connection.connect_or_start("can2")
        self.launch.assert_not_called()


class GraphTests(unittest.TestCase):
    def test_only_a_unique_root_controller_counts_as_reusable(self):
        for nodes, expected in (("/other", False), ("/other\n/reBotArmController", True)):
            with patch.object(connection.can_diag, "command", return_value=nodes):
                self.assertEqual(connection.controller_present(), expected)
        for nodes in ("/reBotArmController\n/reBotArmController", "/other/reBotArmController"):
            with patch.object(connection.can_diag, "command", return_value=nodes), self.assertRaises(ValueError):
                connection.controller_present()

    def test_read_only_connection_does_not_require_mit_or_nonzero_motor_codes(self):
        driver = Mock()
        driver.identity.return_value = "can2"
        driver.describe.return_value = {"channel": "can2", "codes": (0,)*7, "enabled": False}
        with patch.object(connection, "Driver") as factory:
            factory.return_value.__enter__.return_value = driver
            self.assertFalse(connection.read_controller("can2")["enabled"])
        driver.describe.assert_called_once_with(check_actions=True)
        driver.execute.assert_not_called()
        driver.prepare_motion.assert_not_called()


class EnvironmentTests(unittest.TestCase):
    def test_live_localhost_scope_is_applied_before_graph_query(self):
        process = {"pid": "57443", "environment": {"ROS_DOMAIN_ID": "42", "ROS_LOCALHOST_ONLY": "0"}}
        log = Mock()
        def graph():
            self.assertEqual(os.environ["ROS_LOCALHOST_ONLY"], "0")
            self.assertNotIn("RMW_IMPLEMENTATION", os.environ)
            return True
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "42", "ROS_LOCALHOST_ONLY": "1",
                                     "RMW_IMPLEMENTATION": "stale_override"}), \
                patch.object(connection, "process_environments", return_value=[process]), \
                patch.object(connection, "controller_present", side_effect=graph), \
                patch.object(connection, "read_controller", return_value={"channel": "can2"}):
            self.assertFalse(connection.connect_or_start("can2", log=log)["started"])
        self.assertIn("ROS_LOCALHOST_ONLY=0", log.call_args.args[0])

    def test_only_allowlisted_environment_values_are_read(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/"123").mkdir()
            (root/"123/environ").write_bytes(b"ROS_DOMAIN_ID=42\0ROS_LOCALHOST_ONLY=0\0"
                                             b"RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\0TOKEN=private\0")
            with patch.object(connection.can_diag, "PROC", root), \
                    patch.object(connection.can_diag, "controller_processes", return_value=["123", "124"]):
                data = connection.process_environments()
        self.assertEqual(data, [{"pid": "123", "environment": {
            "ROS_DOMAIN_ID": "42", "ROS_LOCALHOST_ONLY": "0", "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"}},
            {"pid": "124", "environment": None}])

    def test_multiple_or_unreadable_processes_are_not_guessed(self):
        for processes in ([], [{"pid": "1", "environment": None}],
                          [{"pid": "1", "environment": {}}, {"pid": "2", "environment": None}]):
            with self.subTest(processes=processes), patch.dict(os.environ, {"ROS_LOCALHOST_ONLY": "1"}), \
                    patch.object(connection, "process_environments", return_value=processes):
                self.assertEqual(connection.align_controller_environment(), {})
                self.assertEqual(os.environ["ROS_LOCALHOST_ONLY"], "1")

    def test_missing_values_match_ros_defaults_and_explicit_rmw_is_copied(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(connection, "process_environments", return_value=[
                {"pid": "1", "environment": {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}}]):
            self.assertEqual(connection.align_controller_environment(), {
                "ROS_DOMAIN_ID": "0", "ROS_LOCALHOST_ONLY": "0", "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"})


class DiagnosisTests(unittest.TestCase):
    def test_feedback_loss_is_not_reported_as_confirmed_overtemperature(self):
        with patch.object(connection, "log_tail", return_value="温度保护失能: 已使能电机缺少新鲜温度反馈"):
            self.assertIn("不是已确认温度超标", connection.failure_hint())
        with patch.object(connection, "log_tail", return_value="disable failed: No buffer space available (os error 105)"):
            self.assertIn("失能请求也可能发送失败", connection.failure_hint())

    def test_old_log_errors_do_not_diagnose_a_new_launch(self):
        with patch.object(connection, "log_tail", return_value="No buffer space available\n=== BayHack RS 启动：新会话\n"):
            self.assertEqual(connection.failure_hint(), "")

    def test_log_read_is_bounded_even_after_a_long_fault_loop(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"controller.log"
            path.write_bytes(b"x"*100_000+b"No buffer space available")
            self.assertEqual(len(connection.log_tail(path)), 32768)
            self.assertIn("ENOBUFS", connection.failure_hint(path))
