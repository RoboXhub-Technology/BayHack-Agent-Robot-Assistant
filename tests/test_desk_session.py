"""Synthetic, timestamped desk observations. No device or filesystem access."""
import io
import json
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace

import numpy as np

from bayhack.desk import DeskSession
from bayhack.rgbd import Camera, Frame


class DeskSessionTests(unittest.TestCase):
    def setUp(self):
        output = redirect_stdout(io.StringIO())
        output.__enter__()
        self.addCleanup(output.__exit__, None, None, None)
        self.camera = Camera(320, 240, np.array([[280., 0, 159.5], [0, 280., 119.5], [0, 0, 1.]]),
                             np.zeros(5))
        self.bgr = np.zeros((240, 320, 3), dtype=np.uint8)
        self.depth = np.full((240, 320), .8)
        self.ms = 0
        self.events = []
        self.log = SimpleNamespace(record=self.record, path="fake.json")
        self.session = DeskSession(self.log, count=1, seed=8)

    def record(self, event):
        self.events.append(json.loads(json.dumps(event, allow_nan=False)))

    def tick(self, n=1, *, hands=0, palm=None, wrist=None, step=100, active=True, depth=True):
        for _ in range(n):
            self.ms += step
            frame = Frame(self.bgr, self.depth if depth else None, self.ms * 1000, self.ms / 1000, None)
            self.session.observe(self.camera, {"name": "synthetic"}, frame, self.ms, hands,
                                 palm, wrist, active=active)
            json.dumps(self.session.snapshot(), allow_nan=False)

    def start_palm(self):
        self.tick(5)
        self.assertEqual(self.session.phase, "palm")
        return dict(hands=1, palm=[*self.session.target, 750.], wrist=[.5, .5, 770.])

    def test_tilted_table_targets_and_wrist_lift_use_different_distances(self):
        # A known plane n.xyz + 800 = 0 in millimetres. The two targets have
        # the same height above it but quite different optical depths.
        normal = np.array([.28, -.16, -np.sqrt(1 - .28**2 - .16**2)])
        y, x = np.indices(self.depth.shape)
        self.depth = -.8 / (normal[0] * (x - 159.5) / 280 + normal[1] * (y - 119.5) / 280 + normal[2])

        def at_height(uv, height_mm):
            x, y = uv
            ray = np.array([(319 * x - 159.5) / 280, (239 * y - 119.5) / 280, 1.])
            return [x, y, (height_mm - 800) / (normal @ ray)]

        self.session = DeskSession(self.log, count=2, seed=8)
        self.start_palm()
        wrist = at_height((.5, .5), 30)
        first = at_height(self.session.target, 60)
        self.tick(3, hands=1, palm=first, wrist=wrist)
        self.assertEqual(len(self.events), 1)
        self.tick(hands=1, palm=first, wrist=wrist)
        self.assertAlmostEqual(self.session.snapshot()["reference_mm"], 60)
        second = at_height(self.session.target, 60)
        self.assertGreater(abs(first[2] - second[2]), 10)
        self.tick(4, hands=1, palm=[*self.session.target, first[2]], wrist=wrist)
        self.assertEqual(self.session.index, 1)
        self.assertAlmostEqual(self.session.snapshot()["z_error_mm"], first[2] - second[2])
        self.tick(4, hands=1, palm=second, wrist=wrist)
        self.assertAlmostEqual(self.events[-1]["optical_z_error_mm"], 0)
        self.assertEqual(self.session.phase, "rest")
        self.assertIsNone(self.session.target)
        self.tick(8, hands=1, palm=second, wrist=wrist)
        self.assertEqual(self.session.phase, "rest")
        self.tick(hands=1, palm=second, wrist=wrist)
        self.assertAlmostEqual(self.session.snapshot()["baseline_mm"], 30)
        self.assertEqual([r["kind"] for r in self.events], ["table", "palm", "palm", "rest"])

        # Move 50 mm perpendicular to the table and project back to a landmark.
        xyz = np.array([0., 0., wrist[2]]) + 50 * normal
        raised = [(280 * xyz[0] / xyz[2] + 159.5) / 319, (280 * xyz[1] / xyz[2] + 119.5) / 239, xyz[2]]
        self.assertNotAlmostEqual(wrist[2] - raised[2], 50)
        self.tick(4, hands=1, palm=second, wrist=raised)
        self.assertEqual(self.session.phase, "lift")
        self.tick(hands=1, palm=second, wrist=raised, step=50)
        self.assertEqual(self.session.phase, "done")
        final = self.events[-1]
        self.assertEqual(final["kind"], "done")
        self.assertEqual(final["device_us"], self.ms * 1000)
        np.testing.assert_allclose(final["wrist_camera_mm"], xyz)
        self.assertAlmostEqual(final["wrist_height_mm"], 80)
        self.assertAlmostEqual(final["raised_mm"], 50)
        self.assertAlmostEqual(final["lateral_mm"], 0)
        self.tick(6, hands=1, palm=second, wrist=raised)
        self.assertIs(self.events[-1], final)

    def test_table_requires_five_consecutive_clear_consistent_frames(self):
        for invalid in (dict(hands=1), dict(active=False), dict(depth=False)):
            self.tick(4)
            self.tick(**invalid)
            self.assertEqual(self.session.snapshot()["progress"], 0)
        self.tick(4)
        self.depth += .008
        self.tick(4)
        self.assertFalse(self.events)
        self.tick()
        self.assertAlmostEqual(self.events[0]["plane"]["offset_m"], .808)
        self.assertEqual(self.events[0]["camera"], {"name": "synthetic"})

    def test_invalid_hand_depth_pause_or_missed_target_breaks_hold(self):
        hand = self.start_palm()
        x, y = self.session.target
        for invalid in (dict(hands=0), dict(hands=2), dict(active=False), dict(depth=False),
                        dict(palm=None), dict(wrist=None), dict(wrist=[.5, .5, None]),
                        dict(palm=[x, y, float("nan")]), dict(wrist=[.5, .5, 0]),
                        dict(palm=[x, y, 820]), dict(wrist=[.5, .5, 300]),
                        dict(palm=[x + .07, y, 750])):
            with self.subTest(invalid=invalid):
                self.tick(3, **hand)
                self.tick(**(hand | invalid))
                self.assertEqual(self.session.index, 0)
                self.assertEqual(self.session.snapshot()["progress"], 0)
        self.assertEqual(len(self.events), 1)
        self.tick(4, **hand)
        self.assertEqual(self.session.phase, "rest")

    def test_duplicate_timestamps_gap_and_motion_do_not_count_as_stability(self):
        hand = self.start_palm()
        self.tick(2, **hand, step=150)
        self.tick(5, **hand, step=0)
        self.tick(**hand, step=150)
        self.assertEqual(self.session.index, 0)  # 300 ms, only three distinct frames
        self.tick(**hand, step=251)
        self.assertEqual(self.session.snapshot()["progress"], 0)
        self.tick(2, **hand)
        hand["palm"][2] -= 20
        self.tick(**hand)
        self.assertEqual(self.session.snapshot()["progress"], 0)
        self.tick(3, **hand)
        self.assertEqual(self.session.phase, "rest")
        self.assertAlmostEqual(self.events[-1]["palm_height_mm"], 70)

    def test_palm_depth_and_rest_height_include_exact_endpoints(self):
        for error, height in ((-10., -8.), (10., 90.)):
            with self.subTest(error=error, height=height):
                self.session = DeskSession(self.log, count=2, seed=8)
                hand = self.start_palm()
                self.tick(4, **hand)
                hand["palm"] = [*self.session.target, 750 + error * 1.01]
                self.tick(4, **hand)
                self.assertEqual(self.session.phase, "palm")
                hand["palm"][2] = 750 + error
                self.tick(4, **hand)
                self.assertEqual(self.session.phase, "rest")
                hand["wrist"][2] = 800 - height
                self.tick(9, **hand)
                self.assertEqual(self.session.phase, "lift")
                self.assertAlmostEqual(self.session.snapshot()["baseline_mm"], height)

    def test_lift_includes_both_tolerance_boundaries_despite_roundoff(self):
        for rise in (40., 60.):
            with self.subTest(rise=rise):
                self.session = DeskSession(self.log, count=1, seed=8)
                hand = self.start_palm()
                self.tick(4, **hand)
                self.tick(9, **hand)
                # The 770 -> 710 mm case gives 60.00000000000006 after conversion.
                hand["wrist"][2] = 770 - rise
                self.tick(5, **hand)
                self.assertEqual(self.session.phase, "done")
                self.assertAlmostEqual(self.events[-1]["raised_mm"], rise)

    def test_rest_position_lift_tolerance_and_lateral_motion(self):
        self.session = DeskSession(self.log, count=1, lift_mm=65, tolerance_mm=5, seed=8)
        hand = self.start_palm()
        self.tick(4, **hand)
        for wrist in ([.25, .5, 770], [.5, .5, 700]):
            self.tick(9, **(hand | dict(wrist=wrist)))
            self.assertEqual(self.session.phase, "rest")
        self.tick(9, **hand)
        self.assertEqual(self.session.phase, "lift")
        for z in (711, 699):
            self.tick(5, **(hand | dict(wrist=[.5, .5, z])))
            self.assertEqual(self.events[-1]["kind"], "lift")
            self.assertEqual(self.session.snapshot()["progress"], 0)
        hand["wrist"] = [.5, .5, 705]
        self.tick(4, **hand)
        last = self.events[-1]
        self.tick(5, **(hand | dict(wrist=[.7, .5, 705])))
        self.assertIs(self.events[-1], last)
        self.assertEqual(self.session.snapshot()["progress"], 0)
        self.tick(4, **hand)
        self.assertEqual(self.session.phase, "lift")
        self.tick(**hand)
        self.assertEqual(self.session.phase, "done")
        self.assertAlmostEqual(self.events[-1]["raised_mm"], 65)
