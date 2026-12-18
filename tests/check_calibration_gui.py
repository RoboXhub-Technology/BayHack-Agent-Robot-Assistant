"""Optional desktop smoke test: python3 tests/check_calibration_gui.py.

Only a hidden Tk window and a temporary directory are used. No camera or ROS.
"""
from pathlib import Path
import sys
import tempfile
import tkinter as tk
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bayhack.calibration_plan import EXAMPLE
from bayhack.calibration_session import Session
from bayhack.calibration_ui import CalibrationWindow


class CalibrationWindowTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = tk.Tk()
        self.addCleanup(self.root.destroy)
        self.root.attributes("-alpha", 0.0)
        self.errors = []
        self.root.report_callback_exception = lambda kind, value, tb: self.errors.append(value)
        self.session = Session(EXAMPLE, output=temporary.name)
        args = SimpleNamespace(camera=False, plan=EXAMPLE, fit_count=18, replay=None)
        self.ui = CalibrationWindow(self.root, self.session, args)
        self.root.after_cancel(self.ui.timer)
        self.root.update()

    def click_tips(self):
        x, y, sw, sh, iw, ih = self.ui.mapping
        for u, v in self.session.frame.centers:
            self.ui.canvas.event_generate("<Button-1>", x=round(x+(u+.5)*sw/iw), y=round(y+(v+.5)*sh/ih))
        self.assertEqual(self.session.state, "ready")

    def test_select_pause_resume_and_view_report(self):
        self.click_tips()
        self.ui.buttons["action"].invoke()
        self.ui.tick()
        self.root.after_cancel(self.ui.timer)
        self.ui.buttons["action"].invoke()
        self.assertEqual(self.session.state, "paused")
        self.ui.buttons["action"].invoke()
        for _ in range(2500):
            previous = len(self.session.samples)
            self.session.step()
            if previous != len(self.session.samples):
                self.ui.draw()
                self.root.update()
            if self.session.state != "running":
                break
        self.assertEqual(self.session.state, "passed")
        self.assertEqual(len(self.session.samples), 24)
        self.ui.buttons["action"].invoke()
        self.root.update()
        self.assertTrue(any(isinstance(w, tk.Toplevel) for w in self.root.winfo_children()))
        self.assertEqual(self.errors, [])

    def test_reselection_resize_and_invalid_import(self):
        self.root.geometry("890x590")
        self.root.update()
        self.click_tips()
        self.ui.buttons["reset"].invoke()
        self.assertEqual(self.session.state, "select")
        with patch("bayhack.calibration_ui.filedialog.askopenfilename", return_value=str(EXAMPLE.with_suffix(".missing"))), \
                patch("bayhack.calibration_ui.messagebox.showerror") as warning:
            self.ui.buttons["open"].invoke()
            warning.assert_called_once()
        self.assertIs(self.ui.session, self.session)
        self.assertEqual(self.errors, [])


if __name__ == "__main__":
    unittest.main()
