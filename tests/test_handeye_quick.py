"""Quick hand-eye capture with synthetic poses and an isolated RS latch."""
from contextlib import ExitStack, nullcontext, redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from bayhack import handeye, handeye_capture as capture, rs_guard


class QuickCaptureTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        root = Path(use(tempfile.TemporaryDirectory()))
        self.samples = root / "trial.json"
        self.report = root / "trial-calibration.json"
        self.marker = root / "trial.inhibit"
        self.args = ["capture", "--quick", "--out", str(self.samples), "--rs-monitor", "can2"]
        self.output = use(redirect_stdout(StringIO()))
        use(redirect_stderr(StringIO()))

        # Exercise the actual monitored_capture context and its abnormal-exit behavior.
        use(patch.object(rs_guard, "LATCH", self.marker))
        use(patch.object(rs_guard, "operator_lock", nullcontext))
        self.driver = use(patch.object(rs_guard, "Driver"))
        self.monitor = use(patch.object(rs_guard, "CaptureMonitor")).return_value
        self.monitor.paused = False
        self.monitor.poll.side_effect = lambda: not self.monitor.paused
        self.monitor.toggle_pause.side_effect = self.toggle
        self.tf = use(patch.object(capture, "RobotTF")).return_value.__enter__.return_value
        self.open_camera = use(patch.object(capture, "RgbdCamera"))
        camera = self.open_camera.return_value.__enter__.return_value
        camera.profile = {"synthetic": True}
        camera.camera.point.side_effect = lambda *_: np.asarray(self.row["point_camera_m"])
        self.frames = use(patch.object(capture, "LatestRgbdFrames")).return_value.__enter__.return_value
        self.frames.read.side_effect = self.read_frame
        tracker = use(patch.object(capture, "TipTracker")).return_value
        tracker.update.return_value = [(20, 40), (60, 40)]
        self.visible = Mock(return_value=1)
        self.key = Mock(side_effect=self.press)
        self.destroy = Mock()
        use(patch.multiple(capture.cv2, namedWindow=Mock(), setMouseCallback=Mock(), destroyWindow=self.destroy,
                           imshow=Mock(), getWindowProperty=self.visible, waitKey=self.key))
        self.original_solve = handeye.solve
        self.solve = use(patch.object(handeye, "solve", wraps=self.original_solve))
        rows = handeye.synthetic_data()["samples"]
        self.rows = rows[:10] + rows[25:29]
        self.index = -1

    def toggle(self):
        self.monitor.paused = not self.monitor.paused

    def read_frame(self):
        # Six observations spanning 400 ms and one pause frame per pose.
        self.index += 1
        self.row = self.rows[self.index // 7]
        self.tf.read.return_value = (self.index+1, np.asarray(self.row["base_from_tool"]))
        return SimpleNamespace(received_at=self.index*.08, device_us=self.index*80_000,
                               host_epoch_s=None, depth_m=None, bgr=np.zeros((100, 160, 3), np.uint8))

    def press(self, _):
        # T/V must neither change a split nor clear a partial observation window.
        return ord("vtVT.pp"[self.index % 7])

    def test_requires_monitor_and_rejects_gravity_before_connecting(self):
        for args in (self.args[:-2], self.args + ["--gravity-assist", "can2"], self.args[:-1] + ["invalid"]):
            with self.subTest(args=args), self.assertRaises(SystemExit):
                handeye.main(args)
        with self.assertRaisesRegex(ValueError, "--rs-monitor"):
            capture.capture_session(self.samples, "base_link", "gripper_end", quick=True)
        self.driver.assert_not_called()
        self.open_camera.assert_not_called()
        self.assertFalse(self.samples.exists())

    def test_existing_outputs_rejected_before_hardware(self):
        for path in (self.samples, self.report):
            path.write_bytes(b"keep")
            with self.subTest(path=path), self.assertRaises(FileExistsError):
                handeye.main(self.args)
            self.assertEqual(path.read_bytes(), b"keep")
            path.unlink()
        self.driver.assert_not_called()
        self.open_camera.assert_not_called()
        self.assertFalse(self.marker.exists())

    def test_running_preview_rejected_before_creating_rs_latch(self):
        with capture.capture_slot(), self.assertRaisesRegex(ValueError, "预览"):
            handeye.main(self.args)
        self.assertFalse(self.marker.exists())
        self.driver.assert_not_called()
        self.open_camera.assert_not_called()

    def test_automatic_split_and_one_real_solve_only_after_monitor_cleanup(self):
        def finish(data):
            self.monitor.verify_exit.assert_called_once()
            self.driver.return_value.__exit__.assert_called_once()
            self.assertFalse(self.marker.exists())
            self.assertEqual(data, handeye.read_json(self.samples))
            return self.original_solve(data)

        self.rows.insert(10, self.rows[0])  # A repeated fit pose must not count towards validation.
        self.solve.side_effect = finish
        self.assertEqual(handeye.main(self.args + ["--orbbec-serial", "Test-01"]), 0)
        self.open_camera.assert_called_once_with(ip=None, serial="Test-01")
        self.solve.assert_called_once()
        self.assertEqual(self.monitor.toggle_pause.call_count, 28)
        rows = handeye.read_json(self.samples)["samples"]
        self.assertEqual([x["split"] for x in rows], ["fit"]*10 + ["validation"]*4)
        self.assertEqual(rows[10]["base_from_tool"], self.rows[11]["base_from_tool"])
        report = handeye.read_json(self.report)
        self.assertTrue(report["validation_passed"])
        self.assertEqual(report["validation"]["count"], 4)
        self.assertIn("Validation 4/4", self.output.getvalue())
        self.assertIn("p95_mm", self.output.getvalue())

    def test_validation_failure_keeps_samples_and_failed_report(self):
        self.rows[-1]["point_camera_m"][0] += .05
        self.assertEqual(handeye.main(self.args), 3)
        self.assertEqual(len(handeye.read_json(self.samples)["samples"]), 14)
        self.assertFalse(handeye.read_json(self.report)["validation_passed"])
        self.assertIn("未通过", self.output.getvalue())

    def test_solver_failure_keeps_samples(self):
        self.solve.side_effect = ValueError("匹配点不足")
        with self.assertRaisesRegex(ValueError, "匹配点不足"):
            handeye.main(self.args)
        self.assertEqual(len(handeye.read_json(self.samples)["samples"]), 14)
        self.assertFalse(self.report.exists())

    def test_late_report_collision_is_not_overwritten(self):
        self.monitor.verify_exit.side_effect = lambda: self.report.write_bytes(b"existing")
        with self.assertRaises(FileExistsError):
            handeye.main(self.args)
        self.assertEqual(self.report.read_bytes(), b"existing")
        self.assertEqual(len(handeye.read_json(self.samples)["samples"]), 14)

    def assert_aborted(self, error, count):
        with self.assertRaises(error):
            handeye.main(self.args)
        self.assertEqual(len(handeye.read_json(self.samples)["samples"]), count)
        self.assertTrue(self.marker.exists())
        self.assertFalse(self.report.exists())
        self.solve.assert_not_called()
        self.assertNotIn("验证通过", self.output.getvalue())

    def test_early_quit_keeps_partial_data_and_latch(self):
        self.key.side_effect = [255]*6 + [ord("q")]
        self.assert_aborted(ValueError, 1)

    def test_existing_latch_is_not_removed_or_overwritten(self):
        self.marker.write_bytes(b"previous fault")
        with self.assertRaisesRegex(ValueError, "已锁定"):
            handeye.main(self.args)
        self.assertEqual(self.marker.read_bytes(), b"previous fault")
        self.driver.assert_not_called()
        self.open_camera.assert_not_called()
        self.solve.assert_not_called()

    def test_timeout_before_first_display_is_not_a_closed_window(self):
        self.frames.read.side_effect = [None, RuntimeError("camera disconnected")]
        self.visible.return_value = 0
        self.assert_aborted(RuntimeError, 0)
        self.visible.assert_not_called()

    def test_interruption_during_capture_keeps_latch(self):
        self.key.side_effect = [255]*6 + [KeyboardInterrupt()]
        self.assert_aborted(KeyboardInterrupt, 1)

    def test_window_close_keeps_latch(self):
        self.visible.return_value = 0
        self.assert_aborted(ValueError, 0)

    def test_already_destroyed_window_does_not_hide_abort(self):
        self.visible.side_effect = capture.cv2.error("window gone")
        self.destroy.side_effect = capture.cv2.error("window gone")
        self.assert_aborted(ValueError, 0)

    def test_escape_takes_priority_over_auto_finish(self):
        self.key.side_effect = lambda delay: 27 if self.index == 96 else self.press(delay)
        self.assert_aborted(ValueError, 14)

    def test_failed_monitor_exit_does_not_solve_or_unlock(self):
        self.monitor.verify_exit.side_effect = ValueError("控制器复检失败")
        self.assert_aborted(ValueError, 14)
