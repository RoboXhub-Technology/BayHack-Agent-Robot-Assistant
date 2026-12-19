"""Offline single-segment checks against the B601-RS geometry."""
import json
import math
import unittest
from unittest.mock import patch

import numpy as np

from bayhack.calibration_plan import frames
from bayhack.rehab_arm import _checked_motion
from bayhack.rs import LIMITS
from bayhack.rs_move_plan import plan_move


START = (0.,) * 6 + (-.473,)
WRIST = (0.,) * 5 + (.12,)


class MovePlanTests(unittest.TestCase):
    def test_j6_rotates_tool_without_translation_and_keeps_real_gripper(self):
        motion, report = plan_move(START, WRIST, 4)
        self.assertEqual(_checked_motion(motion), motion)
        self.assertFalse(motion.gripper)
        self.assertEqual(motion.start, START)
        self.assertEqual(motion.end, (*WRIST, -.473))
        self.assertEqual(json.loads(json.dumps(report, allow_nan=False)), report)
        self.assertEqual(report["samples"], 13)
        np.testing.assert_allclose(report["start_xyz_mm"], [301.71017, .0002609, 217.746707], atol=1e-6)
        self.assertEqual(report["start_xyz_mm"], report["end_xyz_mm"])
        self.assertAlmostEqual(report["rotation_deg"], math.degrees(.12))
        self.assertAlmostEqual(report["min_height_mm"], 75.)
        self.assertAlmostEqual(report["path_mm"], 0.)

    def test_path_length_follows_the_tool_arc_and_includes_endpoints(self):
        target = [.183, 0, 0, 0, 0, 0]
        with patch("bayhack.rs_move_plan.frames", wraps=frames) as sampled:
            motion, report = plan_move(list(START), target, 2)
        q = np.array([call.args[0][:6] for call in sampled.call_args_list])
        self.assertEqual(len(q), report["samples"])
        np.testing.assert_array_equal(q[0], START[:6])
        np.testing.assert_array_equal(q[-1], target)
        self.assertLessEqual(np.abs(np.diff(q, axis=0)).max(), .01)
        self.assertGreater(report["path_mm"], math.dist(report["start_xyz_mm"], report["end_xyz_mm"]))
        target[0] = 0
        self.assertEqual(motion.end[0], .183)

    def test_requires_exactly_six_targets_and_seven_measured_values(self):
        for target in (None, WRIST[:5], (*WRIST, 0), "000000", set(WRIST)):
            with self.subTest(target=target), self.assertRaises(ValueError):
                plan_move(START, target, 4)
        for start in (None, START[:6], (*START, 0), (*START[:6], -.501), (*START[:6], 5.01)):
            with self.subTest(start=start), self.assertRaises(ValueError):
                plan_move(start, WRIST, 4)

    def test_real_and_requested_angles_reject_invalid_values(self):
        for value in (True, False, None, "0", math.nan, math.inf, -math.inf, 10**400):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    plan_move(START, (value, *WRIST[1:]), 4)
                with self.assertRaises(ValueError):
                    plan_move((value, *START[1:]), WRIST, 4)
                with self.assertRaises(ValueError):
                    plan_move((*START[:6], value), WRIST, 4)
        for i, (low, high) in enumerate(LIMITS[:6]):
            for value in (low-.001, high+.001):
                target = list(WRIST)
                target[i] = value
                with self.subTest(i=i, value=value), self.assertRaisesRegex(ValueError, f"joint{i+1}"):
                    plan_move(START, target, 4)

    def test_measured_near_zero_feedback_adds_a_physical_sample_but_keeps_commands_legal(self):
        reported = (0., -.005369, -.001, 0., 0., 0., START[-1])
        motion, report = plan_move(reported, WRIST, 4, measured=True)
        self.assertEqual(motion.start, START)
        self.assertEqual(report["samples"], 14)
        self.assertNotEqual(report["start_xyz_mm"], plan_move(START, WRIST, 4)[1]["start_xyz_mm"])
        with self.assertRaisesRegex(ValueError, "joint2"):
            plan_move((0., -.010001, *reported[2:]), WRIST, 4, measured=True)
        with self.assertRaisesRegex(ValueError, "joint2"):
            plan_move(reported, (0., -.002301, *WRIST[2:]), 4, measured=True)

    def test_segment_limits_apply_before_geometry(self):
        with patch("bayhack.rs_move_plan.frames") as sampled:
            for delta, seconds in ((0, 4), (.025, 4), (.8, 1), (.3, 1), (.12, 0),
                                   (.12, -1), (.12, True), (.12, float("nan")), (.12, None)):
                with self.subTest(delta=delta, seconds=seconds), self.assertRaises(ValueError):
                    plan_move(START, (*WRIST[:5], delta), seconds)
            sampled.assert_not_called()

    def test_rejects_below_plane_midpoint_even_with_both_endpoints_above(self):
        start = (0, .775, 0, 0, -.14, 0, 0)
        target = (0, .775, 0, 0, .14, 0)
        for q in (start, (*target, 0)):
            self.assertTrue(all(matrix[2, 3] > 0 for matrix in frames(q)[1:]))
        with self.assertRaisesRegex(ValueError, "gripper_end.*低于基座安装面"):
            plan_move(start, target, 4)

    def test_rejects_below_plane_link_even_with_tool_above(self):
        start = (0, 2.3, .1, -.1, 1.55, 0, 0)
        self.assertGreater(frames(start)[-1][2, 3], 0)
        with self.assertRaisesRegex(ValueError, "link5.*低于基座安装面"):
            plan_move(start, (*start[:5], .12), 4)

    def test_invalid_fk_cannot_pass_even_for_intermediate_links(self):
        for row, col, value in ((1, 3, math.nan), (0, 0, 2.), (3, 0, .02)):
            chain = frames((0.,)*7)
            chain[1][row, col] = value
            with self.subTest(value=value), patch("bayhack.rs_move_plan.frames", return_value=chain), \
                    self.assertRaisesRegex(ValueError, "正运动学"):
                plan_move(START, WRIST, 4)
