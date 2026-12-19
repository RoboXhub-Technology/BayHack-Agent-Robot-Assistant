"""Exercise the actual startup preflight without ROS, SocketCAN or a shell launch."""
from contextlib import ExitStack, nullcontext, redirect_stderr
from dataclasses import replace
from io import StringIO
from pathlib import Path
import shutil
import subprocess
import sys
import unittest
from unittest.mock import patch

from bayhack import rs_start
from bayhack.can_diag import Adapter, Link


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/rs_start.sh"
BASH = shutil.which("bash")
if sys.platform == "win32":
    git = shutil.which("git")
    shell = Path(git).parent.parent / "bin/bash.exe" if git else None
    BASH = str(shell) if shell and shell.is_file() else None


class ControllerStartTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        self.err = use(redirect_stderr(StringIO()))
        self.tty = use(patch.object(sys.stdin, "isatty", return_value=True))
        use(patch.object(sys.stderr, "isatty", return_value=True))
        use(patch.object(rs_start, "operator_lock", return_value=nullcontext()))
        use(patch("secrets.token_hex", return_value="aabbcc"))
        self.answer = use(patch("builtins.input", return_value="ENABLE-aabbcc"))
        self.locked = use(patch("bayhack.rs_guard.inhibited", return_value=False))
        self.processes = use(patch("bayhack.can_diag.controller_processes", return_value=[]))
        self.graph = use(patch("bayhack.can_diag.command", return_value="/robot_state_publisher"))
        self.adapter = Adapter("can2", "1-2.1", "8", 11)
        self.link = Link(True, True, "ERROR-ACTIVE", 1_000_000, 10, 10, 0, 0, 0, 0)
        self.sample = use(patch("bayhack.rs_home.can_sample", return_value=(self.adapter, self.link)))

    def test_confirmed_start_rechecks_graph_and_bus_and_keeps_latch(self):
        self.locked.return_value = True
        with patch("bayhack.rs_guard.LATCH") as latch, patch.object(rs_start, "run") as interact:
            self.assertEqual(rs_start.main(["--channel", "can2", "--check-controller-start"]), 0)
        interact.assert_not_called()
        latch.unlink.assert_not_called()
        self.assertIn("启动不会解锁", self.err.getvalue())
        self.assertEqual(self.sample.call_count, 2)
        self.sample.assert_called_with("can2")
        self.assertEqual(self.graph.call_count, 2)
        self.graph.assert_called_with("ros2", "node", "list", "--no-daemon", "--spin-time", "2", timeout=6)

    def test_local_controller_even_in_another_domain(self):
        self.processes.return_value = ["123"]
        with self.assertRaisesRegex(ValueError, "已有 Seeed"):
            rs_start.check_controller_start("can2")
        self.graph.assert_not_called()
        self.answer.assert_not_called()

    def test_discovery_timeout_or_controller_during_confirmation(self):
        self.graph.side_effect = subprocess.TimeoutExpired("ros2", 6)
        self.assertEqual(rs_start.main(["--channel", "can2", "--check-controller-start"]), 1)
        self.assertIn("未启动", self.err.getvalue())
        self.answer.assert_not_called()
        self.graph.side_effect = ["", "/ns/reBotArmController"]
        with self.assertRaisesRegex(ValueError, "ROS 已发现"):
            rs_start.check_controller_start("can2")

    def test_stdin_must_be_interactive_and_authorization_current(self):
        self.tty.return_value = False
        with self.assertRaisesRegex(ValueError, "交互终端"):
            rs_start.check_controller_start("can2")
        self.tty.return_value = True
        with patch("time.monotonic", side_effect=[1., 17.]), self.assertRaisesRegex(ValueError, "超时"):
            rs_start.check_controller_start("can2")
        self.answer.return_value = "bad"
        with self.assertRaisesRegex(ValueError, "未确认"):
            rs_start.check_controller_start("can2")

    def test_changed_device_error_counts_or_lock_abort(self):
        for update in ((replace(self.adapter, ifindex=22), self.link),
                       (self.adapter, replace(self.link, rx_errors=1)),
                       (self.adapter, replace(self.link, tx_errors=1))):
            self.sample.side_effect = [(self.adapter, self.link), update]
            with self.assertRaisesRegex(ValueError, "PCAN"):
                rs_start.check_controller_start("can2")
        self.sample.side_effect = None
        self.locked.side_effect = [False, True]
        with self.assertRaisesRegex(ValueError, "动作锁"):
            rs_start.check_controller_start("can2")

    @unittest.skipUnless(BASH, "Bash unavailable")
    def test_help_and_invalid_options_do_not_source_ros(self):
        subprocess.run([BASH, "-n", str(SCRIPT)], check=True, timeout=5)
        for args, code in (([], 0), (["--help"], 0), (["--execute"], 2), (["controller", "interact"], 2)):
            result = subprocess.run([BASH, str(SCRIPT), *args], capture_output=True, timeout=5)
            self.assertEqual(result.returncode, code)
