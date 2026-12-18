"""Offline checks for the passive monitor and persistent local command lock."""
from contextlib import ExitStack, nullcontext, redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from bayhack import handeye, rs, rs_guard
from bayhack.rs_guard import StationaryPositions


class CaptureGuardTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.directory = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        self.marker = self.directory / "test.inhibit"
        stack.enter_context(patch.object(rs_guard, "LATCH", self.marker))
        stack.enter_context(patch.object(rs, "SITE", self.directory / "test.json"))
        self.driver = Mock()
        self.driver.identity.return_value = "can2"
        self.state = rs.State((0., .016, .034, 0., 0., 0., -.473), (0.,) * 7,
                              rs.ENABLED_CODES, True, True, "mit", "IDLE", ())
        self.driver.state.side_effect = lambda: self.state
        self.stamp = 0

        def stamps():
            self.stamp += 100_000_000
            return (self.stamp,) * 7

        def wait(ready, *_):
            for _ in range(10):
                if ready():
                    return
            raise ValueError("timeout")

        self.driver.feedback_stamps.side_effect = stamps
        self.driver.wait.side_effect = wait
        self.open = stack.enter_context(patch.object(rs_guard, "Driver", return_value=nullcontext(self.driver)))
        stack.enter_context(redirect_stderr(StringIO()))
        stack.enter_context(redirect_stdout(StringIO()))

    def tearDown(self):
        self.driver.node.create_client.assert_not_called()
        self.driver.execute.assert_not_called()

    def test_retired_cli_parameter_is_rejected_even_without_ros(self):
        with patch("bayhack.handeye_capture.capture_session") as capture, self.assertRaises(SystemExit):
            handeye.main(["capture", "--out", "never.json", "--gravity-assist", "can2"])
        capture.assert_not_called()
        self.open.assert_not_called()

    def test_normal_exit_and_explicit_reselect_after_independent_motion(self):
        with rs_guard.monitored_capture("can2") as monitor:
            self.assertTrue(rs_guard.inhibited())
            self.assertFalse(monitor.poll())
            for _ in range(5):
                ready = monitor.poll()
            self.assertTrue(ready)
            monitor.toggle_pause()
            self.state = replace(self.state, state="TRAJ_RUNNING",
                                 positions=(.1, *self.state.positions[1:]))
            self.assertFalse(monitor.poll())
            self.state = replace(self.state, state="IDLE")
            monitor.toggle_pause()
            self.assertFalse(monitor.poll())
            self.assertGreaterEqual(self.driver.identity.call_count, 2)
        self.assertFalse(rs_guard.inhibited())

    def test_loss_of_feedback_and_interrupt_do_not_clear_marker(self):
        for error in (KeyboardInterrupt(), RuntimeError("SDK"), OSError("disk"), ValueError("TF")):
            with self.subTest(error=type(error)):
                with self.assertRaises(type(error)), rs_guard.monitored_capture("can2"):
                    raise error
                self.assertTrue(rs_guard.inhibited())
                self.marker.unlink()

    def test_controller_faults_persist_across_sessions(self):
        before = self.state
        for changes in (dict(enabled=False), dict(active=False), dict(errors=("fault",)), dict(mode="posvel"),
                        dict(codes=(2,) * 6 + (0,)), dict(state="GRAVITY_COMP"), dict(state="TRAJ_RUNNING"),
                        dict(positions=(0., -.001, *before.positions[2:])),
                        dict(positions=(.026, *before.positions[1:])),
                        dict(positions=(*before.positions[:6], -.3))):
            with self.subTest(changes=changes):
                self.state = before
                with self.assertRaises(ValueError), rs_guard.monitored_capture("can2") as monitor:
                    self.state = replace(before, **changes)
                    monitor.poll()
                self.assertTrue(rs_guard.inhibited())
                self.state = before
                with self.assertRaisesRegex(ValueError, "已锁定"), rs_guard.monitored_capture("can2"):
                    self.fail("unexpected second session")
                self.marker.unlink()

    def test_paused_capture_still_locks_on_motor_fault(self):
        with self.assertRaises(ValueError), rs_guard.monitored_capture("can2") as monitor:
            monitor.toggle_pause()
            self.state = replace(self.state, errors=("fault",))
            monitor.poll()
        self.assertTrue(rs_guard.inhibited())

    def test_quitting_during_pause_or_with_late_fault_keeps_lock(self):
        with self.assertRaisesRegex(ValueError, "暂停期间"), rs_guard.monitored_capture("can2") as monitor:
            monitor.toggle_pause()
        self.assertTrue(rs_guard.inhibited())
        self.marker.unlink()
        with self.assertRaises(ValueError), rs_guard.monitored_capture("can2") as monitor:
            monitor.poll()
            self.state = replace(self.state, active=False)
        self.assertTrue(rs_guard.inhibited())

    def test_wrong_channel_and_feedback_source(self):
        with self.assertRaises(ValueError), rs_guard.monitored_capture("can1"):
            self.fail("wrong channel")
        self.assertTrue(rs_guard.inhibited())
        self.marker.unlink()
        self.driver.check_sources.side_effect = ValueError("duplicate")
        with self.assertRaisesRegex(ValueError, "duplicate"), rs_guard.monitored_capture("can2") as monitor:
            monitor.poll()
        self.assertTrue(rs_guard.inhibited())

    def test_offline_lock_blocks_all_local_motion_paths_before_ros(self):
        self.assertEqual(rs.main(["lock"]), 0)
        first = self.marker.read_bytes()
        self.assertEqual(rs.main(["lock"]), 0)
        self.assertEqual(first, self.marker.read_bytes())
        self.open.assert_not_called()
        with patch("bayhack.rs_ros.Driver.__init__", side_effect=AssertionError) as driver:
            for args in (["demo", "wrist", "--execute"], ["demo", "gripper", "--execute"],
                         ["execute", "inspect_pose"], ["safe-home", "--channel", "can2", "--execute"]):
                with self.subTest(command=args):
                    self.assertEqual(rs.main(args), 1)
            driver.assert_not_called()
        self.assertTrue(rs_guard.inhibited())

    def test_operator_lock_prevents_competing_sessions(self):
        with rs.operator_lock():
            with self.assertRaisesRegex(ValueError, "工位锁"):
                rs_guard.lock_motion()
        self.assertFalse(rs_guard.inhibited())

    def test_cli_lock_survives_a_process_restart_without_site_packages(self):
        env = dict(os.environ, HOME=str(self.directory), USERPROFILE=str(self.directory),
                   PYTHONPATH="", PYTHONUTF8="1")
        command = [sys.executable, "-S", "-m", "bayhack.rs"]
        options = dict(cwd=Path(__file__).resolve().parents[1], env=env, capture_output=True,
                       text=True, encoding="utf-8", timeout=10)
        first = subprocess.run([*command, "lock"], **options)
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertTrue((self.directory / ".config/bayhack/b601-rs.inhibit").is_file())
        second = subprocess.run([*command, "safe-home", "--channel", "can2"], **options)
        self.assertEqual(second.returncode, 1)
        self.assertIn("动作已锁定", second.stderr)

    def test_unlock_needs_interactive_confirmation_and_live_checks(self):
        rs_guard.lock_motion()
        with patch.object(sys.stdin, "isatty", return_value=True), \
                patch.object(sys.stderr, "isatty", return_value=True), \
                patch.object(rs_guard.secrets, "token_hex", return_value="abc"), \
                patch("builtins.input", side_effect=["no", "CHECK-abc", "CHECK-abc"]):
            with self.assertRaisesRegex(ValueError, "未确认"):
                rs_guard.unlock_motion("can2")
            self.open.assert_not_called()
            self.state = replace(self.state, enabled=False)
            with self.assertRaises(ValueError):
                rs_guard.unlock_motion("can2")
            self.assertTrue(rs_guard.inhibited())
            self.state = replace(self.state, enabled=True)
            result = rs_guard.unlock_motion("can2")
            self.assertFalse(result["movement_requested"])
        self.driver.check_hold.assert_called_once_with()
        self.assertFalse(rs_guard.inhibited())

    def test_motor_health_failure_does_not_replace_or_release_inhibition(self):
        rs_guard.lock_motion()
        original = self.marker.read_bytes()
        self.driver.start_health.side_effect = ValueError("joint3 过温")
        with patch.object(sys.stdin, "isatty", return_value=True), \
                patch.object(sys.stderr, "isatty", return_value=True), \
                patch.object(rs_guard.secrets, "token_hex", return_value="abc"), \
                patch("builtins.input", return_value="CHECK-abc"):
            with self.assertRaisesRegex(ValueError, "joint3 过温"):
                rs_guard.unlock_motion("can2")
        self.driver.start_health.assert_called_once_with("can2")
        self.assertEqual(self.marker.read_bytes(), original)

    def test_confirmed_unlock_requires_can_hold_even_with_stable_ros_positions(self):
        rs_guard.latch("prior motor fault")
        original = self.marker.read_bytes()
        self.driver.check_hold.side_effect = ValueError("joint1 未确认静止")
        with patch.object(sys.stdin, "isatty", return_value=True), \
                patch.object(sys.stderr, "isatty", return_value=True), \
                patch.object(rs_guard.secrets, "token_hex", return_value="abc"), \
                patch("builtins.input", return_value="CHECK-abc"):
            with self.assertRaisesRegex(ValueError, "joint1 未确认静止"):
                rs_guard.unlock_motion("can2")
        self.driver.start_health.assert_called_once_with("can2")
        self.driver.check_sources.assert_called_once_with()
        self.assertEqual(self.marker.read_bytes(), original)


class StationaryPositionsTests(unittest.TestCase):
    def test_all_seven_must_refresh_after_transition_and_discard(self):
        positions = (0., .017, .035, 0., 0., 0., 0.)
        window = StationaryPositions((1,) * 7)
        self.assertFalse(window.update(positions, (2,) * 6 + (1,)))
        self.assertIsNone(window.started)
        self.assertFalse(window.update(positions, (2,) * 7))
        self.assertFalse(window.update(None, (3,) * 7))
        self.assertFalse(window.update(positions, (3,) * 6 + (4,)))
        self.assertIsNone(window.started)
        self.assertFalse(window.update(positions, (4,) * 7))
        self.assertEqual(window.started, (4,) * 7)
        with self.assertRaisesRegex(ValueError, "时间戳倒退"):
            window.update(None, (4,) * 6 + (2,))

    def test_every_encoder_must_produce_fresh_samples_across_the_window(self):
        window = StationaryPositions()
        positions = (0., 1., 1.2, 0., 0., 0., -.473)
        self.assertFalse(window.update(positions, (0,) * 7))
        self.assertFalse(window.update(positions, (200_000_000,) * 6 + (0,)))
        self.assertFalse(window.update(positions, (400_000_000,) * 6 + (0,)))
        self.assertFalse(window.update(positions, (410_000_000,) * 7))
        self.assertTrue(window.update(positions, (420_000_000,) * 7))

    def test_motion_of_one_encoder_invalidates_the_window(self):
        window = StationaryPositions()
        positions = (0., 1., 1.2, 0., 0., 0., -.473)
        self.assertFalse(window.update(positions, (0,) * 7))
        self.assertFalse(window.update(positions, (200_000_000,) * 7))
        self.assertFalse(window.update((.012, *positions[1:]), (400_000_000,) + (200_000_000,) * 6))
        self.assertFalse(window.update((.012, *positions[1:]), (410_000_000,) * 7))
