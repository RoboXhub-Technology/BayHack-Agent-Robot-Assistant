"""Exercise the acquisition state machine with textured RGB-D arrays and a virtual clock."""
from contextlib import ExitStack, redirect_stdout
from dataclasses import replace
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from bayhack.calibration_plan import Waypoint, fk
from bayhack.rgbd import Camera, Frame
from bayhack.sequence_capture import CaptureSequence
from bayhack.sequence_plan import Route


class SequenceCaptureTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(redirect_stdout(StringIO()))
        self.out = Path(stack.enter_context(tempfile.TemporaryDirectory())) / "samples.json"
        points = tuple(Waypoint(f"P{i+1}", (.15*(i-14), .1, .2, 0., 0., 0., .6), 3.)
                       for i in range(14))
        via = ((Waypoint("via", (-2.025, *points[0].q[1:]), 2.),),) + ((),)*12
        fold = (Waypoint("closing", (*points[-1].q[:6], .3), 3.),
                Waypoint("closed", (*points[-1].q[:6], 0.), 3.),
                Waypoint("folded", (0.,)*7, 2.))
        route = Route(points, fold, 10, "can2", "Test-01", via)
        camera = Camera(128, 96, np.array([[480., 0., 64.], [0., 480., 48.], [0., 0., 1.]]), np.zeros(5))
        self.tips = ((40, 48), (80, 48))
        self.image = np.full((96, 128, 3), 110, np.uint8)
        rng = np.random.default_rng(42)
        for u, v in self.tips:
            self.image[v-9:v+10, u-9:u+10] = rng.integers(0, 256, (19, 19, 1), dtype=np.uint8)
        self.depth = np.full((96, 128), .8, np.float32)
        self.seq = CaptureSequence(route, camera, {"serial": "Test-01"}, self.out, synthetic=True)
        self.now = 1.
        self.emitted = []

    def read(self):
        return json.loads(self.out.read_text(encoding="utf-8"))

    def folded(self):
        first = self.seq.route.points[0]
        approach = (Waypoint("start-folded", (0.,)*7, 3.),
                    Waypoint("closed", (*first.q[:6], 0.), 3.),
                    Waypoint("half-open", (*first.q[:6], .3), 3.))
        route = replace(self.seq.route, approach=approach)
        self.seq = CaptureSequence(route, self.seq.camera, {}, self.out, synthetic=True)

    def test_from_fold_needs_fresh_authorization_and_never_tracks_before_first_sample_pose(self):
        self.folded()
        for kwargs in (dict(no_frame=True), dict(send_ready=False), dict(pose=1), dict(arrived=False)):
            self.tick(**kwargs)
            self.assertFalse(self.seq.can_unfold)
            with self.assertRaises(ValueError):
                self.seq.unfold(self.now)
        self.tick()
        self.seq.click(self.tips[0])
        self.assertFalse(self.out.exists())
        self.assertFalse(self.seq.tips)
        self.assertTrue(self.seq.can_unfold)
        with self.assertRaises(ValueError):
            self.seq.start(self.now)
        self.assertEqual(self.seq.unfold(self.now), 1)
        self.assertFalse(self.read()["samples"])
        with self.assertRaises(ValueError):
            self.seq.unfold(self.now)
        with patch.object(self.seq.tracker, "update", side_effect=AssertionError):
            for index in (1, 2, 3):
                self.assertEqual(self.seq.index, index)
                self.seq.click(self.tips[0])
                self.seq.reset()
                self.assertIsNone(self.tick(arrived=False))
                self.assertIsNone(self.tick(no_frame=True))
                self.assertIsNone(self.tick(send_ready=False))
                self.assertIsNone(self.tick(pose=0))
                self.assertEqual(self.tick(), index+1 if index < 3 else None)
            self.assertIsNone(self.tick(dt=12.))
        self.assertEqual(self.seq.state, "select")
        self.assertEqual(self.read()["samples"], [])
        self.start()
        self.assertEqual(self.sample(), 4)
        self.assertEqual(self.read()["samples"][0]["name"], "P1")

    def test_approach_timeout_or_write_failure_never_skips_to_sampling(self):
        self.folded()
        self.tick()
        with patch("bayhack.sequence_capture.save_json", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                self.seq.unfold(self.now)
        self.assertEqual(self.seq.index, 0)
        self.tick()
        self.assertEqual(self.seq.unfold(self.now), 1)
        self.assertIsNone(self.tick(dt=9.9, no_frame=True))
        with self.assertRaisesRegex(ValueError, "展开.*超时"):
            self.tick(dt=.11)
        self.assertEqual(self.emitted, [])
        self.assertFalse(self.read()["sequence_complete"])
        self.assertFalse(self.read()["samples"])

    def measured(self, index):
        # A small offset distinguishes the measured TF from the commanded FK.
        matrix = fk(self.seq.path[index].q)
        matrix[0, 3] += .0007
        return matrix

    def tick(self, *, dt=.08, arrived=True, send_ready=True, stamp=None, device=None, pose=None,
             image=None, depth=None, no_frame=False):
        self.now += dt
        frame = transform = None
        if not no_frame:
            epoch = self.now + 1000.
            frame = Frame(self.image if image is None else image, self.depth if depth is None else depth,
                          round(self.now*1e6) if device is None else device, self.now, epoch)
            transform = (round(epoch*1e9) if stamp is None else stamp,
                         self.measured(self.seq.index if pose is None else pose))
        index = self.seq.step(self.now, frame, transform, arrived, send_ready=send_ready)
        if index is not None:
            self.emitted.append(index)
        return index

    def select(self):
        for pixel in self.tips:
            self.seq.click(pixel)
        self.assertIsNone(self.tick())
        self.assertEqual(self.seq.state, "ready")

    def start(self):
        self.select()
        self.seq.start(self.now)
        self.assertEqual(self.read()["samples"], [])

    def sample(self):
        self.assertEqual(self.seq.state, "sample")
        for _ in range(5):
            self.assertIsNone(self.tick())
        return self.tick()

    def advance_to_fold(self):
        self.start()
        for _ in range(200):
            if self.seq.state == "fold":
                return
            self.tick()
        self.fail("未进入收尾阶段")

    def test_select_clicks_and_resets_never_start_or_write(self):
        with self.assertRaises(ValueError):
            self.seq.start(self.now)
        self.select()
        self.seq.reset()
        self.assertEqual(self.seq.state, "select")
        self.select()
        for _ in range(12):
            self.seq.click((1, 1))
            self.assertIsNone(self.tick())
        self.assertFalse(self.out.exists())
        self.assertEqual(self.seq.samples, [])
        self.seq.start(self.now)
        with self.assertRaises(ValueError):
            self.seq.start(self.now)
        self.assertEqual(self.read()["samples"], [])

    def test_start_requires_fresh_tf_even_with_fresh_images(self):
        self.select()
        stamp = self.seq.last_tf
        for _ in range(5):
            self.tick(stamp=stamp)
        with self.assertRaises(ValueError):
            self.seq.start(self.now)
        self.assertFalse(self.out.exists())

    def test_only_advertise_start_on_current_synchronized_frame_and_settled_arm(self):
        self.select()
        self.assertTrue(self.seq.can_start)
        for kwargs in (dict(device=self.seq.last_device), dict(no_frame=True), dict(send_ready=False)):
            self.tick(dt=.04, **kwargs)
            self.assertFalse(self.seq.can_start)
            self.assertNotIn("S to start", self.seq.notice)
            with self.assertRaises(ValueError):
                self.seq.start(self.now)
        self.tick()
        self.assertTrue(self.seq.can_start)
        self.assertFalse(self.out.exists())

    def test_duplicate_tf_device_frames_and_clicks_cannot_fill_stability_window(self):
        self.start()
        self.tick()
        for _ in range(7):
            self.seq.click((10, 10))
            self.seq.reset()
            self.assertIsNone(self.tick(stamp=self.seq.last_tf))
        for _ in range(7):
            self.assertIsNone(self.tick(device=self.seq.last_device))
        self.assertEqual(self.seq.state, "sample")
        self.assertEqual(self.read()["samples"], [])
        self.assertEqual(self.sample(), 1)
        self.assertEqual(self.emitted, [1])

    def test_interrupted_stationarity_requires_an_entire_new_window(self):
        self.start()
        for _ in range(5):
            self.tick()
        self.assertIsNone(self.tick(arrived=False))
        self.assertEqual(self.sample(), 1)

    def test_waits_for_permission_to_send_at_each_sample_and_intermediate_point(self):
        self.start()
        for _ in range(12):
            self.assertIsNone(self.tick(send_ready=False))
        self.assertEqual(self.read()["samples"], [])
        self.assertEqual(self.tick(), 1)
        for _ in range(8):
            self.assertIsNone(self.tick(send_ready=False))
        self.assertEqual(self.emitted, [1])
        self.assertEqual(self.tick(), 2)
        self.assertEqual(len(self.read()["samples"]), 1)

    def test_stationary_depth_hole_retries_without_reselecting_or_losing_previous_samples(self):
        self.start()
        self.assertEqual(self.sample(), 1)
        self.assertEqual(self.tick(), 2)
        self.assertIsNone(self.tick())
        for _ in range(12):
            self.assertIsNone(self.tick(depth=np.zeros_like(self.depth)))
        self.assertEqual(len(self.read()["samples"]), 1)
        self.assertEqual(self.sample(), 3)
        self.assertEqual([s["name"] for s in self.read()["samples"]], ["P1", "P2"])

    def test_in_transit_neither_records_nor_skips_an_intermediate_target(self):
        self.start()
        self.assertEqual(self.sample(), 1)
        for _ in range(9):
            self.assertIsNone(self.tick(arrived=False))
        self.assertIsNone(self.tick(pose=2))
        self.assertEqual(self.emitted, [1])
        self.assertEqual(self.tick(), 2)
        self.assertIsNone(self.tick(pose=1))
        for _ in range(7):
            self.assertIsNone(self.tick(arrived=False))
        self.assertEqual(len(self.read()["samples"]), 1)
        self.assertIsNone(self.tick())
        self.assertEqual(self.seq.state, "sample")
        self.assertEqual(self.sample(), 3)

    def test_ten_second_sample_deadline_does_not_depend_on_frames(self):
        self.start()
        self.assertAlmostEqual(self.seq.deadline-self.now, 10.)
        self.assertIsNone(self.tick(no_frame=True, dt=9.9))
        with self.assertRaisesRegex(ValueError, "采样.*超时"):
            self.tick(no_frame=True, dt=.11)
        self.assertEqual(self.emitted, [])
        self.assertEqual(self.read()["samples"], [])

    def test_each_motion_has_its_own_ten_second_deadline_with_continuous_tracking(self):
        self.start()
        self.assertEqual(self.sample(), 1)
        self.assertAlmostEqual(self.seq.deadline-self.now, 10.)
        for _ in range(60):
            self.assertIsNone(self.tick(dt=.16, arrived=False))
        self.assertEqual(self.tick(), 2)
        self.assertAlmostEqual(self.seq.deadline-self.now, 10.)
        for _ in range(62):
            self.assertIsNone(self.tick(dt=.16, arrived=False))
        with self.assertRaisesRegex(ValueError, "换姿.*超时"):
            self.tick(dt=.1)
        self.assertEqual(self.emitted, [1, 2])
        self.assertEqual(len(self.read()["samples"]), 1)

    def test_fold_timeout_does_not_retry_or_mark_complete(self):
        self.advance_to_fold()
        emitted = self.emitted.copy()
        self.assertIsNone(self.tick(no_frame=True, dt=9.9, send_ready=False))
        with self.assertRaisesRegex(ValueError, "折叠.*超时"):
            self.tick(no_frame=True, dt=.11)
        self.assertEqual(self.emitted, emitted)
        self.assertFalse(self.read()["sequence_complete"])
        with self.assertRaises(ValueError):
            self.seq.finish((0.,)*7)

    def test_camera_time_reversal_during_motion_is_fatal(self):
        self.start()
        self.sample()
        with self.assertRaisesRegex(ValueError, "相机时间戳倒退"):
            self.tick(device=self.seq.last_device-1)
        self.assertEqual(self.emitted, [1])

    def test_motion_does_not_extrapolate_tracking_across_missing_frames(self):
        self.start()
        self.sample()
        with self.assertRaisesRegex(ValueError, "跟踪中断"):
            self.tick(dt=.25, no_frame=True)
        self.assertEqual(self.emitted, [1])

    def test_lost_texture_in_motion_does_not_emit_next_target_or_fold(self):
        self.start()
        self.sample()
        with self.assertRaisesRegex(ValueError, "跟踪"):
            self.tick(image=np.zeros_like(self.image))
        self.assertEqual(self.emitted, [1])
        self.assertFalse(self.read()["sequence_complete"])
        with self.assertRaises(ValueError):
            self.seq.finish((0.,)*7)

    def test_failed_write_preserves_previous_file_and_emits_nothing(self):
        self.start()
        self.sample()
        self.tick()
        self.tick()
        before = self.out.read_bytes()
        with patch("bayhack.sequence_capture.save_json", side_effect=OSError("disk full")):
            with self.assertRaisesRegex(OSError, "disk full"):
                self.sample()
        self.assertEqual(self.out.read_bytes(), before)
        self.assertEqual(len(self.seq.samples), 1)
        self.assertEqual(self.emitted, [1, 2])
        self.assertEqual(self.seq.index, 2)

    def test_complete_plan_records_only_measurements_and_folds_once(self):
        self.advance_to_fold()
        saved = self.read()
        self.assertFalse(saved["sequence_complete"])
        self.assertEqual(len(saved["samples"]), 14)
        for i, (row, point) in enumerate(zip(saved["samples"], self.seq.route.points, strict=True)):
            self.assertEqual((row["index"], row["name"]), (i+1, point.name))
            self.assertEqual(row["split"], "fit" if i < 10 else "validation")
            np.testing.assert_array_equal(row["base_from_tool"], self.measured(self.seq.path.index(point)))
            self.assertAlmostEqual(row["point_camera_m"][2], .8)
        for _ in self.seq.route.return_to_fold:
            self.assertIsNone(self.tick(arrived=False, no_frame=True))
            self.assertIsNone(self.tick(send_ready=False, no_frame=True))
            self.tick(no_frame=True)
        self.assertEqual(self.seq.state, "done")
        for _ in range(5):
            self.assertIsNone(self.tick(dt=10., no_frame=True))
        self.assertEqual(self.emitted, list(range(1, len(self.seq.path))))
        self.assertFalse(self.read()["sequence_complete"])
        self.seq.finish((0.,)*7)
        final = self.read()
        self.assertTrue(final["sequence_complete"])
        self.assertEqual(final["final_rad"], [0.]*7)
        self.assertEqual(final["samples"], saved["samples"])
