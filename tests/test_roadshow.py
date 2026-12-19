"""Exercise the camera launcher with a fake virtual environment and no devices."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/roadshow.sh"
BASH = shutil.which("bash")
if sys.platform == "win32":
    git = shutil.which("git")
    shell = Path(git).parent.parent / "bin/bash.exe" if git else None
    BASH = str(shell) if shell and shell.is_file() else None


@unittest.skipUnless(BASH, "Bash unavailable")
class RoadshowTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.cwd = Path(temp.name)
        root = self.cwd / "demo repo"
        self.script = root / "scripts/roadshow.sh"
        self.script.parent.mkdir(parents=True)
        shutil.copyfile(SCRIPT, self.script)
        self.python = root / ".runtime/hand-venv/bin/python"
        self.model = root / ".runtime/hand-models/hand_landmarker.task"
        self.output = root / "arguments.txt"

    def launch(self, *args):
        return subprocess.run([BASH, str(self.script), *args], cwd=self.cwd,
                              capture_output=True, encoding="utf-8", timeout=10)

    def fake_python(self):
        self.python.parent.mkdir(parents=True)
        self.python.write_bytes(b'#!/usr/bin/env bash\nprintf "%s\\n" "$@" > arguments.txt\n')
        self.python.chmod(0o755)

    def test_help_before_setup_and_no_argument_forwarding(self):
        help_text = self.launch("--help")
        self.assertEqual(help_text.returncode, 0, help_text.stderr)
        self.assertIn("hand-setup", help_text.stdout)
        self.fake_python()
        self.model.parent.mkdir(parents=True)
        self.model.write_bytes(b"fixture")
        for args in (("--execute",), ("--count", "9"), ("--help", "--execute")):
            self.assertEqual(self.launch(*args).returncode, 2)
        self.assertFalse(self.output.exists())

    def test_missing_environment_and_model_give_setup_command(self):
        missing = self.launch()
        self.assertEqual(missing.returncode, 1)
        self.assertIn("bash scripts/jetson.sh hand-setup", missing.stderr)
        self.fake_python()
        self.model.parent.mkdir(parents=True)
        self.model.touch()
        empty = self.launch()
        self.assertEqual(empty.returncode, 1)
        self.assertIn("hand_landmarker.task", empty.stderr)
        self.assertIn("hand-setup", empty.stderr)
        self.assertFalse(self.output.exists())

    def test_fixed_camera_only_invocation_from_outside_checkout(self):
        self.fake_python()
        self.model.parent.mkdir(parents=True)
        self.model.write_bytes(b"fixture")
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.output.read_text().splitlines(), [
            "-m", "bayhack.stage", "--desk", "--count", "3", "--lift-mm", "30",
            "--tolerance-mm", "10",
        ])
