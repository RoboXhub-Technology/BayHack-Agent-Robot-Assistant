"""Run a copy of the launcher in an isolated tree with fake ROS setup files."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/rehab.sh"
BASH = shutil.which("bash")
if sys.platform == "win32":
    git = shutil.which("git")
    shell = Path(git).parent.parent / "bin/bash.exe" if git else None
    BASH = str(shell) if shell and shell.is_file() else None


@unittest.skipUnless(BASH, "Bash unavailable")
class LauncherTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.cwd = Path(temp.name)
        root = self.cwd / "demo repo"
        self.script = root / "scripts/rehab.sh"
        self.script.parent.mkdir(parents=True)
        src = SCRIPT.read_text(encoding="utf-8")
        src = src.replace("/opt/ros/humble/setup.bash", "./base.bash")
        src = src.replace("$HOME/rebotarm_ros2/install/setup.bash", "./overlay.bash")
        self.script.write_bytes(src.encode())
        (root / "base.bash").write_bytes(b"export BASE=1\n")
        (root / "overlay.bash").write_bytes(b"export OVERLAY=1\n")
        self.python = root / ".runtime/hand-venv/bin/python"

    def launch(self, *args, **changes):
        env = os.environ.copy()
        for key in ("BASE", "OVERLAY", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "BAYHACK_ROS_SETUP", "BAYHACK_ARM_SETUP"):
            env.pop(key, None)
        env.update(changes)
        result = subprocess.run([BASH, str(self.script), *args], cwd=self.cwd, env=env,
                                capture_output=True, encoding="utf-8", timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        return result.stdout.splitlines()

    def test_help_before_setup_and_exact_mode_forwarding(self):
        help_text = "\n".join(self.launch("--help"))
        for option in ("/bayhack/voice_text", "--difficulty", "--hold-seconds", "--radius-percent", "--autonomous"):
            self.assertIn(option, help_text)
        self.python.parent.mkdir(parents=True)
        self.python.write_bytes(b'#!/usr/bin/env bash\necho "$BASE:$OVERLAY:$ROS_DOMAIN_ID:$ROS_LOCALHOST_ONLY"\n'
                                b'printf "%s\\n" "$@"\n')
        self.python.chmod(0o755)
        self.assertEqual(self.launch(), ["1::42:1", "-m", "bayhack.rehab"])
        settings = ["--difficulty", "instant", "--hold-seconds", "0", "--radius-percent", "16"]
        self.assertEqual(self.launch(*settings), ["1::42:1", "-m", "bayhack.rehab", *settings])
        for args in (["--mirror", "can2", "--ws-url", "ws://localhost:8000/ws/arm"],
                     ["--ws-url", "ws://localhost:8000/ws/arm", "--mirror=can2"]):
            self.assertEqual(self.launch(*args), ["1:1:42:1", "-m", "bayhack.rehab", *args])
        args = ["--execute", "--plan", "my route.json", "--resume-at", "left"]
        self.assertEqual(self.launch(*args, ROS_DOMAIN_ID="8", ROS_LOCALHOST_ONLY="0"),
                         ["1:1:8:0", "-m", "bayhack.rehab", *args])
        args = ["--autonomous", "--channel", "can2"]
        self.assertEqual(self.launch(*args), ["1:1:42:1", "-m", "bayhack.rehab", *args])
        root = self.script.parent.parent
        (root/"robot base.bash").write_bytes(b"export BASE=2\n")
        (root/"robot overlay.bash").write_bytes(b"export OVERLAY=3\n")
        self.assertEqual(self.launch(*args, BAYHACK_ROS_SETUP="./robot base.bash",
                                     BAYHACK_ARM_SETUP="./robot overlay.bash"),
                         ["2:3:42:1", "-m", "bayhack.rehab", *args])
