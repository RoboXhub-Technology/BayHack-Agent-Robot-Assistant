"""Optional desktop smoke test: python3 tests/check_calibration_gui.py.

Only a hidden Tk window and a temporary directory are used. No camera or ROS.
"""
import json
from pathlib import Path
import signal
import sys
import tempfile
import tkinter as tk
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from bayhack.calibration_plan import EXAMPLE
from bayhack.calibration_session import Session
from bayhack.calibration_ui import CalibrationWindow, window_size


class CalibrationWindowTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = tk.Tk()
        self.root.attributes("-alpha", 0.0)
        self.errors = []
        self.root.report_callback_exception = lambda kind, value, tb: self.errors.append(value)
        self.session = Session(EXAMPLE, output=temporary.name)
        args = SimpleNamespace(camera=False, plan=EXAMPLE, fit_count=18, replay=None)
        self.ui = CalibrationWindow(self.root, self.session, args)
        self.addCleanup(self.ui.close)
        if self.root.tk.call("tk", "windowingsystem") == "x11":
            self.root.attributes("-zoomed", False)
        self.root.after_cancel(self.ui.timer)
        self.ui.timer = None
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
        report = next(w for w in self.root.winfo_children() if isinstance(w, tk.Toplevel))
        report.focus_force()
        report.event_generate("<Escape>")
        self.root.update()
        self.assertFalse(report.winfo_exists())
        self.assertFalse(self.ui.closing)
        self.assertEqual(self.errors, [])

    def test_small_desktops_keep_controls_and_image_in_view(self):
        self.ui.restart(EXAMPLE.with_name("b601-virtual-teach-24.json"))
        self.session = self.ui.session
        for width, height in [(1024, 600), (800, 480), (1366, 768)]:
            with self.subTest(screen=(width, height)):
                w, h = window_size(width, height)
                self.assertLessEqual(w, width-70)
                self.assertLessEqual(h, height-90)
                self.root.geometry(f"{w}x{h}")
                self.root.update()
                self.assertEqual((self.ui.w, self.ui.h), (w, h))
                for key, button in self.ui.buttons.items():
                    self.assertTrue(button.winfo_ismapped(), key)
                    x, y = button.winfo_x(), button.winfo_y()
                    self.assertGreaterEqual(min(x, y), 0, key)
                    self.assertLessEqual(x + button.winfo_width(), w, key)
                    self.assertLessEqual(y + button.winfo_height(), h, key)
                self.assertLess(self.ui.buttons["exit"].winfo_x(), 32)
                self.click_tips()
                self.ui.reselect()
        self.assertEqual(self.errors, [])

    def test_window_manager_close_works_with_report_grab(self):
        self.click_tips()
        self.ui.action()
        self.ui.results()
        self.root.update()
        self.assertIsInstance(self.root.grab_current(), tk.Toplevel)
        self.root.tk.call(self.root.protocol("WM_DELETE_WINDOW"))
        self.assertTrue(self.ui.closing)
        self.assertEqual(self.errors, [])

    def test_escape_from_a_focused_button_cancels_timers(self):
        self.ui.tick()
        button = self.ui.buttons["help"]
        button.focus_force()
        button.event_generate("<Escape>")
        self.assertTrue(self.ui.closing)
        self.assertIsNone(self.ui.timer)
        self.ui.close()
        self.assertEqual(self.errors, [])

    def test_exit_button_preserves_complete_samples(self):
        self.click_tips()
        self.ui.action()
        for _ in range(20):
            self.session.step()
            if self.session.samples:
                break
        self.assertEqual(len(self.session.samples), 1)
        self.ui.buttons["exit"].invoke()
        self.assertTrue(self.ui.closing)
        saved = json.loads((self.session.folder / "samples.json").read_text(encoding="utf-8"))
        self.assertEqual(len(saved["samples"]), 1)
        self.assertFalse((self.session.folder / "simulation.json").exists())
        self.assertEqual(self.errors, [])

    def test_terminal_interrupt_during_step_leaves_mainloop_and_restores_handlers(self):
        self.click_tips()
        self.ui.action()
        previous = signal.getsignal(signal.SIGINT)
        self.ui.timer = self.root.after(1, self.ui.tick)
        self.root.after(1500, self.ui.close)  # Bound the test if polling regresses.
        with patch.object(self.session, "step", side_effect=lambda: signal.raise_signal(signal.SIGINT)) as step:
            self.assertEqual(self.ui.run(), 130)
        step.assert_called_once()
        self.assertTrue(self.ui.closing)
        self.assertIsNone(self.ui.signal_timer)
        self.assertIs(signal.getsignal(signal.SIGINT), previous)
        self.assertEqual(self.errors, [])

    def test_terminal_suspend_pauses_instead_of_freezing_window(self):
        self.click_tips()
        self.ui.action()
        with patch.object(signal, "SIGTSTP", getattr(signal, "SIGTSTP", 20), create=True):
            self.ui.request_signal(signal.SIGTSTP, None)
            self.ui.poll_signals()
        self.assertEqual(self.session.state, "paused")
        self.ui.buttons["exit"].invoke()
        self.assertTrue(self.ui.closing)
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
