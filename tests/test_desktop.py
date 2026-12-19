"""Desktop settings, process ownership and cooperative worker cancellation."""
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from bayhack import desktop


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

    def test_controller_is_detached_and_has_one_process_slot(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(desktop.Path, "home", return_value=Path(folder)), \
                patch("bayhack.rs_start.check_controller_start") as check, \
                patch.object(desktop.subprocess, "Popen") as launch, patch.object(desktop.time, "sleep"):
            launch.return_value.poll.return_value = None
            launch.return_value.pid = 123
            report = desktop.start_controller("can2")
        check.assert_called_once_with("can2")
        self.assertIn("123", report)
        command = launch.call_args.args[0]
        self.assertEqual(command[:2], ["flock", "--nonblock"])
        self.assertEqual(command[-2:], ["model:=rs", "channel:=can2"])
        self.assertTrue(launch.call_args.kwargs["start_new_session"])
        launch.return_value.terminate.assert_not_called()
        launch.return_value.kill.assert_not_called()

    def test_wrong_channel_never_starts_controller(self):
        with patch.object(desktop.subprocess, "Popen") as launch, self.assertRaises(ValueError):
            desktop.start_controller("can2; echo wrong")
        launch.assert_not_called()


class DesktopWindowTests(unittest.TestCase):
    def setUp(self):
        import tkinter as tk
        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            self.skipTest(f"display unavailable: {exc}")
        self.root.withdraw()
        self.addCleanup(self.root.destroy)
        self.app = desktop.Desktop(self.root, simulate=True)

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
