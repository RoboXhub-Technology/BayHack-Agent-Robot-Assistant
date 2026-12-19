"""Build the competition page with just the standard library, no hardware."""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from bayhack import stage


class StageTests(unittest.TestCase):
    def test_self_contained_offline_page_and_synthetic_validation(self):
        html = stage.render().decode()
        self.assertIn("connect-src 'none'", html)
        self.assertNotIn("<script src=", html)
        self.assertNotIn("<!--DATA-->", html)
        config = json.loads(html.split('id="config">', 1)[1].split('</script>', 1)[0])
        self.assertFalse(config["camera"])
        self.assertEqual(config["plan"], json.loads(stage.PLAN.read_bytes())["points"])
        replay = config["replay"]
        self.assertTrue(replay["synthetic"])
        self.assertEqual(replay["fit_count"], 18)
        self.assertEqual(len(replay["samples"]), 24)
        self.assertTrue(all(len(row["tips"]) == 2 for row in replay["samples"]))
        errors = sorted(row["error"] for row in replay["samples"][18:])
        self.assertAlmostEqual(.75 * errors[-1] + .25 * errors[-2], replay["p95_mm"], delta=.0001)
        self.assertNotIn("base_from_camera", html)
        self.assertIn("connect-src 'self'", stage.render(camera=True).decode())

    def test_cli_without_any_site_packages(self):
        cmd = [sys.executable, "-S", "-X", "utf8", "-c",
               "from bayhack.stage import render; import sys; assert render(); "
               "assert not set(sys.modules) & {'cv2','rclpy','mediapipe','bayhack.rs','pyorbbecsdk'}"]
        subprocess.run(cmd, check=True, cwd=stage.PACKAGE.parent)

    def test_no_open_regeneration_preserves_changed_files(self):
        with tempfile.TemporaryDirectory() as name, patch.object(stage, "PACKAGE", Path(name)/"pkg"), \
                patch.object(stage, "render", return_value=b"demo"), patch.object(stage.webbrowser, "open") as op, \
                redirect_stdout(StringIO()):
            target = Path(name)/"runs/bayhack-demo.html"
            for _ in range(2):
                self.assertEqual(stage.main(["--no-open"]), 0)
                self.assertEqual(target.read_bytes(), b"demo")
            target.write_bytes(b"edited")
            self.assertEqual(stage.main(["--no-open"]), 0)
            self.assertEqual(target.read_bytes(), b"edited")
            self.assertEqual(next(target.parent.glob("bayhack-demo-*.html")).read_bytes(), b"demo")
            op.assert_not_called()

    def test_no_invisible_camera_fallback(self):
        with redirect_stderr(StringIO()) as errors, patch.object(stage, "preview") as preview:
            with self.assertRaises(SystemExit):
                stage.main(["--orbbec-serial", "serial"])
            with tempfile.TemporaryDirectory() as root:
                self.assertEqual(stage.main(["--camera", "--model", str(Path(root)/"missing.task")]), 1)
            preview.assert_not_called()
            self.assertIn("hand-setup", errors.getvalue())
            self.assertIn("离线仿真", errors.getvalue())

    def test_color_only_is_explicit_and_limited_to_camera_preview(self):
        with patch.object(stage, "live") as live, redirect_stderr(StringIO()):
            with self.assertRaises(SystemExit):
                stage.main(["--color-only"])
            live.assert_not_called()
            self.assertEqual(stage.main(["--camera"]), 0)
            self.assertFalse(live.call_args.args[0].color_only)
            self.assertEqual(stage.main(["--camera", "--color-only"]), 0)
            self.assertTrue(live.call_args.args[0].color_only)
        self.assertIn('"colorOnly": true', stage.render(camera=True, color_only=True).decode())

    def test_desk_arguments_are_distinct_from_stage_and_require_depth(self):
        with patch.object(stage, "live") as live, redirect_stderr(StringIO()):
            for args in (["--out","desk.json"], ["--desk","--color-only"], ["--desk","--count","0"],
                         ["--desk","--lift-mm","nan"], ["--desk","--tolerance-mm","inf"],
                         ["--desk","--lift-mm","30","--tolerance-mm","30"]):
                with self.subTest(args=args), self.assertRaises(SystemExit):
                    stage.main(args)
            live.assert_not_called()
            self.assertEqual(stage.main(["--desk"]), 0)
            args = live.call_args.args[0]
            self.assertTrue(args.camera)
            self.assertEqual((args.count,args.lift_mm,args.tolerance_mm), (5,50,10))

    def test_desk_can_start_while_motion_lock_is_preserved(self):
        from threading import Event
        from bayhack import rs_guard, stage_camera

        collected = Event()
        def fake_packets(model, stop, *, desk, recording, **kwargs):
            self.assertFalse(kwargs["color_only"])
            self.assertFalse(recording(0))
            desk.log.record({"kind":"table", "synthetic":True})
            collected.set()
            yield {"id":1, "ms":100}
            stop.wait(2)

        def close_browser(*_):
            self.assertTrue(collected.wait(2))
            raise KeyboardInterrupt

        with tempfile.TemporaryDirectory() as root, redirect_stdout(StringIO()):
            latch = Path(root) / "old.inhibit"
            latch.write_text("joint5 trip")
            output = Path(root) / "desk.json"
            with patch.object(rs_guard, "LATCH", latch, create=True), patch.object(rs_guard, "Driver") as driver, \
                    patch.object(stage_camera, "camera_packets", fake_packets), \
                    patch.object(stage, "show", close_browser):
                args = ["--desk","--model",__file__,"--out",str(output)]
                self.assertEqual(stage.main(args),130)
                self.assertTrue(rs_guard.LATCH.exists())
                driver.assert_not_called()
            data = json.loads(output.read_bytes())
            self.assertFalse(data["handeye_calibration"] or data["robot_motion"] or data["complete"])
            self.assertEqual(data["events"], [{"kind":"table","synthetic":True}])
            self.assertEqual(latch.read_text(),"joint5 trip")

    @unittest.skipUnless(shutil.which("node"), "optional Node.js tests")
    def test_hand_game(self):
        subprocess.run(["node", str(Path(__file__).with_name("stage_game.cjs"))], check=True, timeout=10)
