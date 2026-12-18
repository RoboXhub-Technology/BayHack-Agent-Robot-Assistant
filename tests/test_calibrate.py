from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from bayhack import calibrate
from bayhack.calibration_plan import EXAMPLE
from bayhack.calibration_session import Session


class CalibrationCliTests(unittest.TestCase):
    def test_ctrl_c_before_gui_start_does_not_print_traceback(self):
        with patch.object(calibrate, "Session", side_effect=KeyboardInterrupt), redirect_stderr(StringIO()) as err:
            self.assertEqual(calibrate.main(["--check"]), 130)
        self.assertIn("已中断", err.getvalue())

    def test_interrupted_camera_preview_releases_monitor_once(self):
        ui = SimpleNamespace(show=lambda session, args: 130)
        with patch.dict(sys.modules, {"bayhack.calibration_ui": ui}), \
                patch("bayhack.calibration_live.LiveMonitor") as monitor:
            self.assertEqual(calibrate.main(["--camera"]), 130)
            monitor.return_value.__enter__.assert_called_once()
            monitor.return_value.__exit__.assert_called_once()

    def test_modes_are_exclusive_and_never_accept_control_options(self):
        for args in (["--camera", "--check"], ["--camera", "--plan", str(EXAMPLE)],
                     ["--camera", "--fit-count", "12"], ["--replay", "file"],
                     ["--orbbec-serial", "s"], ["--execute"], ["--gravity-assist", "can2"],
                     ["--channel", "can2"], ["--ca"]):
            with self.subTest(args=args), redirect_stderr(StringIO()), self.assertRaises(SystemExit) as exc:
                calibrate.main(args)
            self.assertEqual(exc.exception.code, 2)

    def test_rejects_bad_user_plan_before_rendering_or_writing(self):
        with tempfile.TemporaryDirectory() as folder:
            plan = Path(folder) / "points.json"
            data = json.loads(EXAMPLE.read_text(encoding="utf-8"))
            data["points"][-1]["q"][-1] = 2.
            plan.write_text(json.dumps(data))
            with redirect_stderr(StringIO()) as err, patch("bayhack.calibration_session.Simulator",
                                                           side_effect=AssertionError):
                self.assertEqual(calibrate.main(["--check", "--plan", str(plan)]), 1)
            self.assertIn("24", err.getvalue())
            self.assertIn("夹爪", err.getvalue())

    def test_headless_failure_does_not_claim_success_or_open_a_gui(self):
        with tempfile.TemporaryDirectory() as folder:
            session = Session(EXAMPLE, output=folder)
            session.frame.depth_m[:] = 0
            with patch.object(calibrate, "Session", return_value=session), redirect_stdout(StringIO()) as out:
                self.assertEqual(calibrate.main(["--check"]), 3)
            self.assertIn("深度", out.getvalue())
            self.assertEqual(list(Path(folder).iterdir()), [])

    def test_oversize_file_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            plan = Path(folder) / "points.json"
            plan.write_bytes(b" " * (256*1024+1))
            with self.assertRaisesRegex(ValueError, "256"):
                Session(plan)
