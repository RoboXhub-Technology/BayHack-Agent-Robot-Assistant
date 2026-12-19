"""Desktop settings, process ownership and cooperative worker cancellation."""
import json
from dataclasses import asdict
import math
from pathlib import Path
import signal
import tempfile
import threading
import time
import unittest
from unittest.mock import MagicMock, Mock, patch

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

    def test_rehab_stop_signals_only_the_game_and_drains_its_messages(self):
        stop, update, log = threading.Event(), Mock(), Mock()
        game = MagicMock()
        game.stdout = iter(["game running\n", "game cancelled\r\n"])
        game.poll.return_value = None
        game.wait.return_value = 130

        def launch(*args, **kwargs):
            stop.set()
            manager = MagicMock()
            manager.__enter__.return_value = game
            return manager

        with patch.object(desktop.sys, "platform", "linux"), patch.object(desktop.os, "access", return_value=True), \
             patch.object(Path, "is_file", return_value=True), \
             patch.object(desktop, "start_controller", return_value="controller connected") as connect, \
             patch.object(desktop.subprocess, "Popen", side_effect=launch) as popen:
            with self.assertRaises(desktop.MotionStopped):
                desktop.start_rehab("can2", stop=stop, update=update, log=log)
        connect.assert_called_once_with("can2", update=update, log=log)
        self.assertEqual(popen.call_args.args[0][-3:], ["--autonomous", "--channel", "can2"])
        self.assertTrue(popen.call_args.kwargs["start_new_session"])
        game.send_signal.assert_called_once_with(signal.SIGINT)
        game.terminate.assert_not_called()
        self.assertEqual([call.args[0] for call in log.call_args_list],
                         ["controller connected", "game running", "game cancelled"])

    def test_rehab_missing_hand_environment_or_model_does_not_start_controller(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(desktop, "ROOT", Path(folder)), \
             patch.object(desktop.sys, "platform", "linux"), patch.object(desktop.os, "access", return_value=False) as access, \
             patch.object(desktop, "start_controller") as connect, patch.object(desktop.subprocess, "Popen") as launch:
            with self.assertRaisesRegex(ValueError, "缺少手部环境"):
                desktop.start_rehab("can2", stop=threading.Event(), update=Mock(), log=Mock())
            access.return_value = True
            with self.assertRaisesRegex(ValueError, "缺少手部模型"):
                desktop.start_rehab("can2", stop=threading.Event(), update=Mock(), log=Mock())
            models = Path(folder)/".runtime/hand-models"
            models.mkdir(parents=True)
            (models/"hand_landmarker.task").touch()
            with self.assertRaisesRegex(ValueError, "--pose-only"):
                desktop.start_rehab("can2", stop=threading.Event(), update=Mock(), log=Mock())
        connect.assert_not_called()
        launch.assert_not_called()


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

    def test_copy_pose_projects_tiny_negative_feedback_and_rounds_within_limits(self):
        start = (2.8, -.002301, 3.14, 0., 0., 0., 0.)
        self.app.last_state = State(start, (0.,)*7, ENABLED_CODES, True, True, "mit", "IDLE", ())
        self.app.copy_pose()
        values = [math.radians(float(v.get())) for v in self.app.target]
        self.assertLessEqual(values[0], 2.8)
        self.assertEqual(values[1], 0.)
        self.assertLessEqual(values[2], 3.14)
        self.assertEqual(self.app.last_state.positions, start)

    def test_rehab_is_explicit_and_does_not_parse_manual_trajectory_fields(self):
        self.app.feature.set("自主康复训练")
        self.app.feature_changed()
        self.app.seconds.set("invalid")
        with patch.object(desktop, "start_rehab") as start:
            self.app.run()
            start.assert_not_called()
            self.app.simulate.set(False)
            self.app.run()
            self.pump_until(lambda: not self.app.worker.is_alive())
        self.assertEqual(start.call_args.args, (self.app.channel.get(),))
        self.assertIs(start.call_args.kwargs["stop"], self.app.stop)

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
