"""Desktop settings, process ownership and cooperative worker cancellation."""
import json
from dataclasses import asdict
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from bayhack import desktop
from bayhack.rs import ENABLED_CODES, State


class DesktopServiceTests(unittest.TestCase):
    def test_desktop_exec_quotes_spaces_and_escapes_field_codes(self):
        entry = desktop.desktop_entry('/home/test/repo with spaces/100%/$arm')
        self.assertIn('Exec="/home/test/repo with spaces/100%%/\\\\$arm"', entry)
        self.assertIn("Terminal=false\n", entry)

    def test_bad_or_missing_settings_fall_back_to_defaults(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"settings.json"
            self.assertEqual(desktop.load_settings(path), {})
            for content in ("[", "null", "[]", '{"channel":"can3"}'):
                path.write_text(content, encoding="utf-8")
                self.assertEqual(desktop.load_settings(path), {"channel": "can3"} if content.startswith('{') else {})

    def test_existing_controller_connection_displays_placeholder_feedback(self):
        state = State((0.,)*7, (0.,)*7, (0,)*7, True, True, "mit", "IDLE", ())
        update = Mock()
        with patch.object(desktop, "connect_or_start", return_value={"started": False, "status": asdict(state)}):
            message = desktop.start_controller("can2", update=update)
        self.assertIn("已连接现有", message)
        self.assertIn("状态码=(0, 0, 0, 0, 0, 0, 0)", message)
        update.assert_called_once_with(state)

    def test_wrong_channel_never_starts_controller(self):
        with patch("bayhack.rs_connection.subprocess.Popen") as launch, self.assertRaises(ValueError):
            desktop.start_controller("can2; echo wrong")
        launch.assert_not_called()

    def test_initial_size_fits_1080_by_720_with_desktop_panels(self):
        self.assertEqual(desktop.window_size(1080, 720), (960, 600))
        self.assertEqual(desktop.window_size(800, 600), (736, 480))
        self.assertEqual(desktop.angle_text(1.18682389135614), "1.1868")


class DesktopWindowTests(unittest.TestCase):
    def setUp(self):
        import tkinter as tk
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"display unavailable: {exc}")
        self.root.withdraw()
        self.addCleanup(self.destroy_root)
        self.app = desktop.Desktop(self.root, simulate=True)

    def destroy_root(self):
        for timer in self.root.tk.splitlist(self.root.tk.call("after", "info")):
            self.root.after_cancel(timer)
        self.root.destroy()

    def show_at(self, width, height):
        self.root.attributes("-alpha", 0.)
        self.root.geometry(f"{width}x{height}")
        self.root.deiconify()
        self.root.update()

    def assert_visible(self, widget):
        self.assertTrue(widget.winfo_ismapped())
        x = widget.winfo_rootx()-self.root.winfo_rootx()
        y = widget.winfo_rooty()-self.root.winfo_rooty()
        self.assertGreaterEqual(x, 0)
        self.assertGreaterEqual(y, 0)
        self.assertLessEqual(x+widget.winfo_width(), self.root.winfo_width()+1)
        self.assertLessEqual(y+widget.winfo_height(), self.root.winfo_height()+1)

    def pump_until(self, predicate):
        deadline = time.monotonic()+3
        while not predicate() and time.monotonic() < deadline:
            self.root.update()
            time.sleep(.005)
        self.assertTrue(predicate())
        self.app.drain()

    def test_task_runs_off_ui_thread_and_stop_remains_responsive(self):
        entered = threading.Event()
        def task(*_, stop, **kwargs):
            entered.set()
            stop.wait(2)
            raise desktop.MotionStopped("stopped")
        with patch.object(desktop, "run_feature", side_effect=task), patch.object(desktop, "start_controller") as launch:
            self.app.run()
            self.assertTrue(entered.wait(1))
            self.assertTrue(self.app.worker.is_alive())
            self.app.request_stop()
            self.pump_until(lambda: not self.app.worker.is_alive())
        self.assertEqual(str(self.app.run_button["state"]), "normal")
        self.assertIn("stopped", self.app.output.get("1.0", "end"))
        launch.assert_not_called()

    def test_invalid_parameters_do_not_start_a_worker(self):
        self.app.seconds.set("invalid")
        self.app.run()
        self.app.drain()
        self.assertIsNone(self.app.worker)
        self.assertIn("参数错误", self.app.output.get("1.0", "end"))

    def test_controls_and_logs_stay_visible_at_small_window_sizes(self):
        for width, height in ((960, 600), (900, 518), (736, 480), (540, 420)):
            with self.subTest(width=width, height=height):
                self.show_at(width, height)
                for widget in (self.app.controller_button, self.app.run_button, self.app.stop_button,
                               self.app.read_button, self.app.output, self.app.footer, self.app.selector):
                    self.assert_visible(widget)
                self.assertGreaterEqual(self.app.output.winfo_height(), 40)

    def test_targets_reflow_scroll_and_use_measured_degrees(self):
        self.app.feature.set(next(f.title for f in desktop.FEATURES if f.key == "move"))
        self.app.feature_changed()
        self.show_at(540, 420)
        self.assertTrue(self.app.target_panel.winfo_ismapped())
        self.assertLessEqual(self.app.form.winfo_width(), self.app.canvas.winfo_width())
        self.app.canvas.yview_moveto(1.)
        self.root.update()
        self.assert_visible(self.app.copy_button)
        self.app.last_state = State((0., 1., 1.2, 0., 0., 0., 0.), (0.,)*7,
                                    ENABLED_CODES, True, True, "mit", "IDLE", ())
        self.app.copy_pose()
        self.assertEqual(self.app.target[1].get(), "57.2958")
        self.assertEqual(self.app.target[2].get(), "68.7549")

    def test_status_read_ignores_invalid_motion_fields_and_updates_zero_codes(self):
        self.app.seconds.set("invalid")
        self.app.target[0].set("invalid")
        state = State((0.,)*7, (0.,)*7, (0,)*7, False, False, "mit", "IDLE", ())
        def task(key, settings, *, update, **kwargs):
            self.assertEqual(key, "status")
            update(state)
        with patch.object(desktop, "run_feature", side_effect=task):
            self.app.read_status()
            self.pump_until(lambda: not self.app.worker.is_alive())
        self.assertEqual(self.app.last_state, state)
        self.assertIn("enabled=False", self.app.feedback.get())
        self.assertIn("(0, 0, 0, 0, 0, 0, 0)", self.app.feedback.get())
