"""Exercise the offline session without a GUI, device, model or ROS graph."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from bayhack.calibration_plan import EXAMPLE, fk, parse_plan
from bayhack.calibration_session import Session
from bayhack.tip_tracking import TipResult


TIPS = ((26, 36), (62, 36))
OTHER = ((26, 36), (76, 36))


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


class SessionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.output = self.root / "output"
        self.plan = parse_plan(EXAMPLE.read_text(encoding="utf-8"))
        for guard in (patch.dict(sys.modules, {"rclpy": None, "motorbridge": None, "pyorbbecsdk": None,
                                             "bayhack.rs_ros": None, "bayhack.rs_guard": None}),
                      patch("bayhack.rgbd.open_pipeline", side_effect=AssertionError),
                      patch("socket.socket.connect", side_effect=AssertionError),
                      patch("cv2.imshow", side_effect=AssertionError)):
            guard.start()
            self.addCleanup(guard.stop)

    def replay(self, order, *, holes=(), synthetic=True, overrides=None):
        # A small stationary texture isolates acquisition from motion. The
        # measured translations differ deliberately from the plan by 4 mm.
        gray = np.random.default_rng(42).integers(0, 256, (72, 96), dtype=np.uint8)
        color = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        depth = np.full(gray.shape, 700, dtype=np.uint16)
        for name, image in (("rgb.png", color), ("depth.png", depth), ("hole.png", depth * 0)):
            ok, data = cv2.imencode(".png", image)
            self.assertTrue(ok)
            (self.root / name).write_bytes(data.tobytes())
        rows = []
        for i, index in enumerate(order):
            point = self.plan[index]
            measured = fk(point.q)
            measured[0, 3] += .004
            us = 1_000_000 + i * 80_000
            row = dict(rgb="rgb.png", depth="hole.png" if i in holes else "depth.png",
                       timestamp_us=us, pose_timestamp_ns=us * 1000 + 1_234_567,
                       base_from_tool=measured.tolist(), gripper_rad=point.q[6])
            row.update((overrides or {}).get(i, {}))
            rows.append(row)
        camera = dict(serial="test", K=[[400, 0, 48], [0, 400, 36], [0, 0, 1]], distortion=[0] * 5)
        data = dict(schema=1, synthetic=synthetic, camera=camera, width=96, height=72, frames=rows)
        path = self.root / "manifest.json"
        path.write_text(json.dumps(data), encoding="utf-8")
        return Session(EXAMPLE, replay=path, output=self.output)

    def begin(self, s, seeds=TIPS):
        s.select(seeds)
        self.assertEqual(s.state, "ready", s.message)
        s.start()
        self.assertEqual(s.state, "running", s.message)

    def finish(self, s, limit):
        for _ in range(limit):
            if s.state != "running":
                break
            s.step()
        self.assertTrue(s.finished, (s.index, s.state, s.message))

    def test_example_tracks_all_poses_solves_and_isolates_simulation(self):
        self.addCleanup(cv2.setNumThreads, cv2.getNumThreads())
        cv2.setNumThreads(1)  # Keep the 1,000+ small optical-flow jobs inexpensive.
        s = Session(EXAMPLE, output=self.output)
        initial = s.frame
        s.next_frame()
        self.assertIs(s.frame, initial)
        self.begin(s, initial.centers)
        self.finish(s, 2500)
        self.assertEqual(s.state, "passed", s.message)
        self.assertEqual({p.name for p in s.folder.iterdir()}, {"samples.json", "simulation.json"})
        data = read(s.folder / "samples.json")
        self.assertEqual(data["source"], "simulation")
        self.assertTrue(data["synthetic"] and data["camera"]["synthetic"])
        self.assertEqual([row["name"] for row in data["samples"]], [p.name for p in self.plan])
        self.assertEqual([row["index"] for row in data["samples"]], list(range(1, 25)))
        self.assertEqual([row["split"] for row in data["samples"]], ["fit"] * 18 + ["validation"] * 6)
        result = read(s.folder / "simulation.json")
        self.assertEqual(result["format"], "bayhack.virtual-calibration")
        self.assertTrue(result["synthetic"])
        self.assertNotIn("base_from_camera", result)
        report = result["report"]
        self.assertEqual(report["fit_session"], data["session_id"])
        self.assertTrue(report["geometry_ok"] and report["validation_passed"])
        self.assertEqual(report["validation"]["count"], 6)
        self.assertLessEqual(report["validation"]["p95_mm"], 6)
        s.reselect()
        s.start()
        s.step()
        self.assertEqual((s.state, len(s.samples)), ("passed", 24))

    def test_png_replay_waits_for_matching_poses_and_keeps_measured_tf_on_eof(self):
        s = self.replay([1] * 7 + [0] * 6 + [1] * 6)
        self.begin(s)
        for _ in range(6):
            s.step()
        self.assertFalse(s.samples)  # Recording began at point 2.
        self.finish(s, 15)
        self.assertEqual(s.state, "error")
        self.assertIn("录制结束", s.message)
        self.assertIsNone(s.report)
        self.assertEqual([p.name for p in s.folder.iterdir()], ["samples.json"])
        data = read(s.folder / "samples.json")
        self.assertEqual(data["source"], "recording")
        self.assertTrue(data["synthetic"] and data["camera"]["synthetic"])
        self.assertEqual(len(data["samples"]), 2)
        for i, row in enumerate(data["samples"]):
            expected = fk(self.plan[i].q)
            expected[0, 3] += .004
            np.testing.assert_array_equal(row["base_from_tool"], expected)
            self.assertEqual(row["tf_timestamp_ns"], row["camera_timestamp_us"] * 1000 + 1_234_567)
            self.assertAlmostEqual(row["point_camera_m"][2], .7, places=5)

    def test_pause_and_reselection_restart_stability_without_losing_saved_points(self):
        s = self.replay([0] * 12 + [1] * 6)
        s.start()
        self.assertIsNone(s.folder)
        s.select(((0, 0), (1, 1)))
        self.assertEqual(s.state, "select")
        s.select(OTHER)
        self.assertEqual(s.state, "ready")
        s.reselect()  # A mistaken first pair can be corrected before saving.
        self.begin(s)
        folder = s.folder
        for _ in range(5):
            s.step()
        s.pause()
        frame = s.frame
        s.next_frame()
        s.step()
        self.assertIs(s.frame, frame)
        s.start()
        for _ in range(5):
            s.step()
        self.assertFalse(s.samples)
        s.step()
        self.assertEqual(len(s.samples), 1)
        s.reselect()
        s.select(OTHER)  # The first saved physical spacing must now be preserved.
        self.assertEqual(s.state, "select")
        self.begin(s)
        for _ in range(6):
            s.step()
        self.assertEqual(s.folder, folder)
        self.assertEqual(len(read(folder / "samples.json")["samples"]), 2)

    def test_occlusion_requires_new_seeds_and_can_skip_bad_frame_without_advancing_target(self):
        s = self.replay([0] * 11, holes=(2, 3))
        self.begin(s)
        s.step()
        s.step()
        self.assertEqual(s.state, "running")
        self.assertFalse(s.samples)
        s.step()
        self.assertEqual(s.state, "select")
        s.select(TIPS)
        self.assertEqual(s.state, "select")
        s.next_frame()
        self.assertEqual((s.index, s.frame.timestamp), (0, 1.32))
        self.begin(s)
        for _ in range(6):
            s.step()
        self.assertEqual(len(s.samples), 1)
        s.reselect()
        s.next_frame()
        self.assertEqual(s.state, "error")
        self.assertIn("录制结束", s.message)

    def test_rejects_gripper_change_at_start_and_during_acquisition(self):
        mismatch = {"gripper_rad": self.plan[0].q[6] + .1}
        with self.assertRaisesRegex(ValueError, "夹爪"):
            self.replay([0], overrides={0: mismatch})
        s = self.replay([0] * 2, overrides={1: mismatch})
        self.begin(s)
        self.finish(s, 1)
        self.assertIn("夹爪", s.message)
        self.assertEqual(s.state, "error")
        self.assertFalse(s.samples)

    def test_approach_inside_target_gate_does_not_consume_the_final_hold(self):
        # Already inside the 10 mm target gate, but still moving. Exactly six
        # stationary frames at 80 ms intervals follow, without extra dwell.
        overrides = {}
        for i, x in enumerate((-.008, -.005, -.002, 0.)):
            pose = fk(self.plan[0].q)
            pose[0, 3] += x
            overrides[i] = {"base_from_tool": pose.tolist()}
        s = self.replay([0]*10, overrides=overrides)
        self.begin(s)
        for _ in range(8):
            s.step()
        self.assertEqual(len(s.samples), 0)
        s.step()
        self.assertEqual(len(s.samples), 1)
        self.assertGreaterEqual(s.samples[0]["camera_timestamp_us"], 1_320_000)

    def test_timeout_uses_recorded_time(self):
        s = self.replay([0, 0], overrides={1: dict(timestamp_us=10_000_000, pose_timestamp_ns=10_000_000_000)})
        self.begin(s)
        self.finish(s, 1)
        self.assertEqual(s.state, "error")
        self.assertIn("超时", s.message)

    def test_start_collision_cannot_overwrite_another_session_on_retry(self):
        s = self.replay([0] * 8)
        s.select(TIPS)
        existing = self.output / ("calibration-" + s.data["session_id"][:12])
        existing.mkdir(parents=True)
        other = existing / "samples.json"
        other.write_bytes(b"untouched")
        for _ in range(2):
            with self.assertRaises(FileExistsError):
                s.start()
            self.assertIsNone(s.folder)
        self.assertEqual(other.read_bytes(), b"untouched")

    def test_write_failure_preserves_last_checkpoint(self):
        s = self.replay([0] * 7 + [1] * 6)
        self.begin(s)
        for _ in range(6):
            s.step()
        path = s.folder / "samples.json"
        first = path.read_bytes()
        with patch("bayhack.calibration_session.save_json", side_effect=OSError("写入失败")):
            self.finish(s, 6)
        self.assertEqual(s.state, "error")
        self.assertEqual(len(s.samples), 1)
        self.assertEqual(path.read_bytes(), first)

    def test_independent_validation_decides_recording_filename_and_synthetic_isolation(self):
        order = [0] + [i for i in range(len(self.plan)) for _ in range(6)]
        for synthetic, bias, filename in ((False, .04, "failed.json"), (False, 0, "calibration.json"),
                                          (True, 0, "simulation.json")):
            with self.subTest(synthetic=synthetic, bias=bias):
                # Exercise the recording output branches with a temporary
                # fixture. Only the image detector is replaced for this test.
                s = self.replay(order, synthetic=synthetic)

                def detect(*args, **kwargs):
                    center = s.frame.transform[:3, 3] + [0, 0, 1]
                    if s.index >= s.fit_count:
                        center[0] += bias
                    points = center + np.array([[-.03, 0., 0.], [.03, 0., 0.]])
                    return TipResult(TIPS, points, True, "", 1.)

                with patch.object(s.tracker, "update", side_effect=detect):
                    self.begin(s)
                    self.finish(s, len(order))
                self.assertEqual(s.state, "failed" if bias else "passed", s.message)
                self.assertEqual({p.name for p in s.folder.iterdir()}, {"samples.json", filename})
                report = read(s.folder / filename)
                if synthetic:
                    self.assertTrue(report["synthetic"])
                    report = report["report"]
                self.assertEqual(report["source"], "recording")
                self.assertEqual(report["validation_passed"], not bias)
                self.assertAlmostEqual(report["validation"]["p95_mm"], bias * 1000, places=4)
                self.assertLess(report["fit"]["max_mm"], .01)
