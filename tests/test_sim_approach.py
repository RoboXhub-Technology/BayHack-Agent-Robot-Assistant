"""Synthetic camera visibility across unfolding, sampling and folding."""
from dataclasses import replace
import unittest

import numpy as np

from bayhack.calibration_plan import EXAMPLE, Waypoint, parse_plan
from bayhack.calibration_sim import Simulator


class ApproachTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = EXAMPLE.with_name("b601-virtual-teach-24.json")
        cls.sweep = parse_plan(source.read_text(encoding="utf-8"))[:2]
        first, last = cls.sweep
        cls.approach = [
            Waypoint("folded", (0.,) * 7, .5),
            Waypoint("closed", (*first.q[:6], 0.), .5),
            Waypoint("opening", (*first.q[:6], .2), .5),
        ]
        cls.plan = [*cls.approach, *cls.sweep, Waypoint("closing", (*last.q[:6], 0.), .5)]

    def assert_hidden(self, frame):
        self.assertEqual(frame.centers, ())
        self.assertFalse(frame.depth_m.any())

    def test_only_first_settled_sampling_frame_exposes_click_targets(self):
        start = len(self.approach)
        sim = Simulator(self.plan, tracking_start=start, tracking_count=start + len(self.sweep))
        reference = Simulator(self.sweep)
        self.assertEqual(sim.profile, reference.profile)
        self.assert_hidden(sim.read())
        for index in range(1, start + 1):
            sim.advance(index)
            frame = sim.read()
            self.assertTrue(frame.moving)
            while frame.moving:
                self.assert_hidden(frame)
                frame = sim.read()
            if index < start:
                self.assert_hidden(frame)

        # Hidden frames must not change the viewing geometry or even consume
        # the simulated depth noise used in the original sampling-only run.
        original = reference.read()
        self.assertEqual(len(frame.centers), 2)
        self.assertEqual(frame.centers, original.centers)
        self.assertEqual(frame.gripper, self.sweep[0].q[6])
        np.testing.assert_array_equal(frame.transform, original.transform)
        np.testing.assert_array_equal(frame.bgr, original.bgr)
        np.testing.assert_array_equal(frame.depth_m, original.depth_m)
        for x, y in frame.centers:
            self.assertGreater(frame.depth_m[y, x], 0.)

        sim.advance(start + 1)
        frame = sim.read()
        self.assertTrue(frame.moving)
        while frame.moving:
            self.assertEqual(len(frame.centers), 2)
            frame = sim.read()
        self.assertEqual(len(frame.centers), 2)
        sim.advance(start + 2)
        frame = sim.read()
        while frame.moving:
            self.assert_hidden(frame)
            frame = sim.read()
        self.assert_hidden(frame)

    def test_open_gripper_during_approach_does_not_enable_early_guides(self):
        first = self.sweep[0]
        approach = replace(first, name="open but approaching", q=(.1, *first.q[1:]))
        sim = Simulator([approach, *self.sweep], tracking_start=1)
        self.assert_hidden(sim.read())
        sim.advance(1)
        self.assert_hidden(sim.read())

    def test_default_view_still_rejects_closed_sampling_pose(self):
        with self.assertRaisesRegex(ValueError, "两指过近"):
            Simulator([self.approach[1], *self.sweep])

    def test_invalid_or_empty_tracking_range(self):
        for start, stop in ((-1, 2), (1, 1), (2, 1), (0, 3), (2, None), (True, 2), (0, 1.5)):
            with self.subTest(start=start, stop=stop), self.assertRaisesRegex(ValueError, "跟踪区间"):
                Simulator(self.sweep, tracking_start=start, tracking_count=stop)
