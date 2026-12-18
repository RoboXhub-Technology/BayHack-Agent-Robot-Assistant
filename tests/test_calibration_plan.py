from dataclasses import FrozenInstanceError, replace
import json
import unittest

import numpy as np

from bayhack.calibration_plan import (EXAMPLE, LIMITS, Waypoint, fk, frames, interpolate,
                                      parse_plan, validate_calibration)
from bayhack.handeye import solve
from bayhack.rs import LIMITS as RS_LIMITS


class PlanParsingTests(unittest.TestCase):
    def setUp(self):
        self.row = {"name": "  观察位 ", "q": [0, 1, 1.2, 0, 0, 0, 2.1], "seconds": 2}
        self.data = {"format": "bayhack.rs.virtual-teach", "version": 1,
                     "model": "B601-RS", "units": "rad", "points": [self.row]}

    def parse(self, **changes):
        return parse_plan(json.dumps({**self.data, **changes}))

    def test_order_and_immutable_normalized_waypoints(self):
        points = self.parse(points=[self.row, {**self.row, "name": "\ufeff" + "💡" * 24, "seconds": 30}])
        self.assertEqual(points[0], Waypoint("观察位", (0., 1., 1.2, 0., 0., 0., 2.1), 2.))
        self.assertIsInstance(points[0].seconds, float)
        self.assertEqual(points[1].name, "💡" * 24)
        with self.assertRaises(FrozenInstanceError):
            points[0].seconds = 1.
        with self.assertRaises(TypeError):
            points[0].q[0] = 1.

    def test_strict_header_and_duplicate_json_fields(self):
        for change in (dict(version=True), dict(version=2), dict(format="site"), dict(model="B601-DM"),
                       dict(units="deg"), dict(commissioned=False), dict(points=None)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.parse(**change)
        for bad in (None, b"{}", "null", "[1]", "{", "{}", json.dumps(self.data) + " extra"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                parse_plan(bad)
        text = json.dumps(self.data)
        for bad in (text.replace('"version":', r'"\u0076ersion": 2, "version":'),
                    text.replace('"name":', '"name": "a", "name":')):
            with self.assertRaisesRegex(ValueError, "重复"):
                parse_plan(bad)

    def test_field_errors_report_the_point_number(self):
        for key, values in (("name", ["", False, "观察位", "夹" * 25, "a\0", "b\n", "\u0085c"]),
                            ("seconds", [.499, 30.001, "3", True, float("nan"), float("inf")]),
                            ("q", [[], "0000000", [0] * 6, [0] * 8]), ("skill", ["home"])):
            for value in values:
                row = {**self.row, "name": "下一点", key: value}
                with self.subTest(key=key, value=value), self.assertRaisesRegex(ValueError, "第 2 个"):
                    self.parse(points=[self.row, row])

    def test_maximum_sequence_length_and_minimum_seconds(self):
        self.assertEqual(self.parse(points=[]), [])
        rows = [{**self.row, "name": str(i), "seconds": .5} for i in range(61)]
        self.assertEqual(len(self.parse(points=rows[:60])), 60)
        with self.assertRaises(ValueError):
            self.parse(points=rows)


class KinematicsTests(unittest.TestCase):
    def test_joint_limits_match_teach_and_rs(self):
        self.assertEqual(LIMITS, RS_LIMITS)
        for i, (low, high) in enumerate(LIMITS):
            for value in (low, high):
                q = [0.] * 7
                q[i] = value
                self.assertTrue(np.isfinite(fk(q)).all())
            for value in (low - 1e-8, high + 1e-8, False, "0", None, float("inf"), float("nan")):
                q = [0.] * 7
                q[i] = value
                with self.subTest(i=i, value=value), self.assertRaises(ValueError):
                    fk(q)

    def test_zero_joint_coordinates_are_in_metres(self):
        chain = frames(np.zeros(7))
        np.testing.assert_array_equal(chain[0], np.eye(4))
        np.testing.assert_allclose(np.asarray(chain)[:, :3, 3], [
            [0., 0., 0.],
            [-.00034283, -.00098683, .075],
            [.02000017, .02625017, .145],
            [-.21599983, .02625017, .145],
            [.01200017, .030750437211, .217745983470],
            [.09900017, .000000613525, .265746096421],
            [.13550017, .000000260897, .217746096422],
            [.301710169999, .000000260902, .217746706946],
        ], atol=1e-11, rtol=0)

    def test_full_tool_transform_agrees_with_browser_fixture(self):
        q = (.37, 1.52, 1.697, -.55, .42, -.75, 2.1)
        np.testing.assert_allclose(fk(q), [
            [.940212906243, .214145297625, .264842372817, .471242065298],
            [.072684793722, .633531145329, -.770295533325, -.094181048593],
            [-.332741058026, .743491815290, .580089052561, .393297372714],
            [0., 0., 0., 1.],
        ], atol=1e-11, rtol=0)
        np.testing.assert_array_equal(fk(q), frames((*q[:6], 5.))[-1])

    def test_quintic_playback_preserves_endpoints(self):
        start, end = zip(*LIMITS)
        self.assertEqual(interpolate(start, end, 0), start)
        self.assertEqual(interpolate(start, end, 1), end)
        progress = np.asarray([interpolate(start, end, t) for t in np.linspace(0, 1, 101)])
        self.assertTrue((np.diff(progress, axis=0) >= 0).all())
        self.assertAlmostEqual(progress[10, 6], .0428)
        self.assertAlmostEqual(progress[90, 6], 4.9572)
        for t in (-1, 1.01, float("nan"), "1", True):
            with self.subTest(t=t), self.assertRaises(ValueError):
                interpolate(start, end, t)
        with self.assertRaises(ValueError):
            interpolate(start, [], 0)


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.points = parse_plan(EXAMPLE.read_text(encoding="utf-8"))

    def test_fit_validation_split(self):
        validate_calibration(self.points[:14], fit_count=10)
        for count in (9, 21, 18., True):
            with self.subTest(count=count), self.assertRaises(ValueError):
                validate_calibration(self.points, count)
        with self.assertRaisesRegex(ValueError, "4 个验证点"):
            validate_calibration(self.points[:13], 10)

    def test_gripper_must_stay_fixed_across_split(self):
        q = self.points[18].q
        self.points[18] = replace(self.points[18], q=(*q[:6], q[6] + 1e-12))
        validate_calibration(self.points)
        self.points[18] = replace(self.points[18], q=(*q[:6], q[6] + .01))
        with self.assertRaisesRegex(ValueError, "第 19 个.*夹爪"):
            validate_calibration(self.points)

    def test_nearby_position_and_orientation_rejected_across_split(self):
        q = self.points[0].q
        for twist in (0., .05):
            self.points[-1] = replace(self.points[-1], q=(*q[:5], q[5] + twist, q[6]))
            with self.assertRaisesRegex(ValueError, "第 24 个.*第 1 个.*重复"):
                validate_calibration(self.points)
        self.points[-1] = replace(self.points[-1], q=(*q[:5], q[5] + .2, q[6]))
        validate_calibration(self.points)

    def test_virtual_example_fits_unknown_offset_and_six_holdouts(self):
        self.assertEqual(len(self.points), 24)
        validate_calibration(self.points)
        offset = np.array([.008, -.003, .005])
        samples = []
        for i, point in enumerate(self.points):
            tool = fk(point.q)
            self.assertGreater(point.q[6], 0)
            self.assertLess(tool[2, 0], -.95)
            self.assertGreater(tool[1, 1], .95)
            observed = tool[:3, :3] @ offset + tool[:3, 3] + [0., 0., .6]
            samples.append({"split": "fit" if i < 18 else "validation", "base_from_tool": tool,
                            "point_camera_m": observed})
        report = solve({"schema": 1, "units": "m", "camera": {"synthetic": True}, "samples": samples,
                        "base_frame": "base_link", "tool_frame": "gripper_end"})
        self.assertTrue(report["geometry_ok"])
        self.assertTrue(report["validation_passed"])
        self.assertEqual(report["fit"]["count"], 18)
        self.assertEqual(report["validation"]["count"], 6)
        np.testing.assert_allclose(report["tip_offset_tool_m"], offset, atol=1e-9)
