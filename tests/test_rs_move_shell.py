"""Exercise rs_move.sh with temporary ROS setup files and a stand-in system Python."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
BASH = shutil.which("bash")
if sys.platform == "win32":
    git = shutil.which("git")
    shell = Path(git).parent.parent / "bin/bash.exe" if git else None
    BASH = str(shell) if shell and shell.is_file() else None


@unittest.skipUnless(BASH, "Bash unavailable")
class MoveLauncherTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.cwd = Path(temp.name)
        self.root = self.cwd / "repo with spaces"
        self.script = self.root / "scripts/rs_move.sh"
        self.script.parent.mkdir(parents=True)
        src = (SCRIPTS / "rs_move.sh").read_text(encoding="utf-8")
        src = src.replace("/opt/ros/humble/setup.bash", "./base.bash")
        src = src.replace("$HOME/rebotarm_ros2/install/setup.bash", "./overlay.bash")
        self.assertIn('exec /usr/bin/python3 -m bayhack.rs_move "$@"', src)
        self.script.write_bytes(src.replace("/usr/bin/python3", "./python-stub").encode())

    def launch(self, *args, **changes):
        env = os.environ.copy()
        for key in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY"):
            env.pop(key, None)
        env.update(changes)
        return subprocess.run([BASH, str(self.script), *args], cwd=self.cwd, env=env,
                              capture_output=True, encoding="utf-8", timeout=10)

    def test_help_before_ros_or_python_installation(self):
        for args in (["-h"], ["--help"], ["--execute", "--help"]):
            result = self.launch(*args)
            self.assertEqual(result.returncode, 0, result.stderr)
            for flag in ("--execute", "--deg", "--rad"):
                self.assertIn(flag, result.stdout)

    def install_stub(self):
        (self.root / "base.bash").write_bytes(b"export SETUP_ORDER=base\n")
        (self.root / "overlay.bash").write_bytes(b'export SETUP_ORDER="$SETUP_ORDER,overlay"\n')
        python = self.root / "python-stub"
        python.write_bytes(b'#!/usr/bin/env bash\necho "$SETUP_ORDER:$ROS_DOMAIN_ID:$ROS_LOCALHOST_ONLY"\n'
                           b'printf "%s\\n" "$@"\n')
        python.chmod(0o755)

    def test_no_arguments_are_added_and_endpoints_can_override_ros_defaults(self):
        self.install_stub()
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines(), ["base,overlay:42:1", "-m", "bayhack.rs_move"])
        for flag, target in (("--rad", "-0.08"), ("--deg", "-5")):
            args = [flag, "=", "=", "=", "=", "=", target, "--seconds", "4", "--channel", "can2", "--execute"]
            result = self.launch(*args, ROS_DOMAIN_ID="8", ROS_LOCALHOST_ONLY="0")
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(result.stdout.splitlines(), ["base,overlay:8:0", "-m", "bayhack.rs_move", *args])

    def test_explicit_reinspection_is_separate_and_cannot_start_motion(self):
        self.install_stub()
        result = self.launch("unlock")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines(), ["base,overlay:42:1", "-m", "bayhack.rs",
                                                      "unlock", "--channel", "can2"])
        result = self.launch("unlock", "--execute")
        self.assertEqual(result.returncode, 2)
        self.assertEqual(result.stdout, "")

    def test_missing_overlay_stops_before_execution(self):
        (self.root / "base.bash").write_bytes(b"true\n")
        result = self.launch("--execute")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("overlay.bash", result.stderr)
        self.assertNotIn("python-stub", result.stderr)
