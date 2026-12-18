import copy
from contextlib import nullcontext, redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from bayhack.handeye import read_json, rotation_vector, solve, synthetic_data, verify_existing
from bayhack.handeye_capture import Observation, StableSamples, capture_session, new_pose
from bayhack.robot_tf import transform_matrix
from bayhack.rs_gravity import GUIDING, HOLDING


class HandEyeTests(unittest.TestCase):
    def test_unknown_tip_offset_with_training_outliers(self):
        report = solve(synthetic_data())
        self.assertTrue(report["validation_passed"])
        self.assertEqual(report["rejected_fit_rows"], [5, 18])
        self.assertLess(report["validation"]["p95_mm"], 2.5)
        np.testing.assert_allclose(report["tip_offset_tool_m"], [.012, -.008, .113], atol=.002)
        matrix = np.asarray(report["base_from_camera"])
        np.testing.assert_allclose(matrix[:3, :3], rotation_vector((.16, -.32, .20)), atol=.004)
        np.testing.assert_allclose(matrix[:3, 3], [.32, -.16, .58], atol=.003)

    def test_holdout_is_evaluated_without_removing_bad_points(self):
        normal = synthetic_data()
        shifted = copy.deepcopy(normal)
        for row in shifted["samples"]:
            if row["split"] == "validation":
                row["point_camera_m"][0] += .04
        expected, report = solve(normal), solve(shifted)
        self.assertEqual(expected["base_from_camera"], report["base_from_camera"])
        self.assertFalse(report["validation_passed"])
        self.assertEqual(report["validation"]["count"], 8)
        self.assertGreater(report["validation"]["p95_mm"], 35)

    def test_known_offset_with_constant_orientation(self):
        rng = np.random.default_rng(11)
        sample = synthetic_data()
        offset = np.array([.012, -.008, .113])
        for row in sample["samples"]:
            p = rng.uniform((-.2, -.15, .45), (.2, .15, .85))
            transform = np.eye(4)
            transform[:3, 3] = p + [.2, -.1, .3] - offset
            row.update(point_camera_m=p.tolist(), base_from_tool=transform.tolist())
        with self.assertRaises(ValueError):
            solve(sample)
        report = solve(sample, tip_offset_m=offset)
        self.assertTrue(report["validation_passed"])
        self.assertLess(report["validation"]["p95_mm"], 1e-6)

    def test_requires_independent_validation(self):
        sample = synthetic_data()
        sample["samples"] = [s for s in sample["samples"] if s["split"] == "fit"]
        report = solve(sample)
        self.assertIsNone(report["validation"])
        self.assertFalse(report["validation_passed"])

    def test_quick_recheck_keeps_existing_transform(self):
        source = synthetic_data()
        fit = solve(source)
        with self.assertRaisesRegex(ValueError, "独立会话"):
            verify_existing(fit, source)
        later = synthetic_data(seed=11)
        later["samples"] = [s for s in later["samples"] if s["split"] == "validation"]
        report = verify_existing(fit, later)
        self.assertTrue(report["validation_passed"])
        self.assertEqual(report["base_from_camera"], fit["base_from_camera"])
        later["camera"] = {"serial": "another-camera"}
        with self.assertRaisesRegex(ValueError, "camera"):
            verify_existing(fit, later)

    def test_tf_quaternion(self):
        q = (0, 0, np.sqrt(.5), np.sqrt(.5))
        matrix = transform_matrix((.2, -.1, .4), q)
        result = matrix @ [1, 0, 0, 1]
        np.testing.assert_allclose(result, [.2, .9, .4, 1], atol=1e-8)
        with self.assertRaises(ValueError):
            transform_matrix([0, 0, 0], [0, 0, 0, 0])


class StableSampleTests(unittest.TestCase):
    @staticmethod
    def sample(i, *, x=0.0, stamp=None):
        transform = np.eye(4)
        transform[:3, 3] = (.35, .02, .13)
        return Observation(i * .05, i if stamp is None else stamp, i,
                           np.array((x, .1, .65)), transform, [])

    def test_requires_stable_depth_and_fresh_pose(self):
        stable = StableSamples()
        for i in range(10):
            self.assertIsNone(stable.update(self.sample(i, stamp=0)))
        stable.update(None)
        for i in range(10):
            self.assertIsNone(stable.update(self.sample(i, x=.020 * (i % 2))))
        stable.update(None)
        result = None
        for i in range(10):
            result = stable.update(self.sample(i))
        self.assertIsNotNone(result)
        self.assertFalse(new_pose(result.base_from_tool, [{"base_from_tool": result.base_from_tool.tolist()}]))

    def test_slower_tf_does_not_clear_stable_window(self):
        stable = StableSamples()
        accepted = []
        for i in range(20):
            obs = self.sample(i, stamp=1 + i // 2)
            if (value := stable.update(obs)) is not None:
                accepted.append(value)
        self.assertTrue(accepted)


class HandGuidedCaptureTests(unittest.TestCase):
    def run_capture(self, keys, *, fail_start=False):
        frames = [SimpleNamespace(received_at=i*.08, device_us=i*80_000, host_epoch_s=None,
                                  bgr=np.zeros((80, 100, 3), dtype=np.uint8), depth_m=None) for i in range(len(keys))]
        key_stream = iter(keys)
        with (
            tempfile.TemporaryDirectory() as folder,
            patch("bayhack.rs.operator_lock"), patch("bayhack.rs_ros.Driver"),
            patch("bayhack.rs_gravity.GravityAssist") as assist_class,
            patch("bayhack.handeye_capture.RobotTF") as tf_class,
            patch("bayhack.handeye_capture.RgbdCamera") as camera_class,
            patch("bayhack.handeye_capture.LatestRgbdFrames") as frames_class,
            patch("bayhack.handeye_capture.TipTracker") as tracker_class,
            patch.multiple("bayhack.handeye_capture.cv2", namedWindow=lambda *_: None,
                           setMouseCallback=lambda *_: None, imshow=lambda *_: None,
                           waitKey=lambda _: next(key_stream), destroyWindow=lambda *_: None),
            redirect_stdout(StringIO()) as output, redirect_stderr(StringIO()) as errors,
        ):
            assist = assist_class.return_value
            assist.mode = HOLDING

            def start():
                if fail_start:
                    assist.mode = None
                    raise ValueError("切换后位置复核失败")
                assist.mode = GUIDING

            assist.start.side_effect = start
            assist.hold.side_effect = lambda: setattr(assist, "mode", HOLDING)
            assist.ready_to_sample.side_effect = lambda: assist.mode == HOLDING
            tf_class.return_value.__enter__.return_value.read.side_effect = [(i+1, np.eye(4)) for i in range(len(keys))]
            camera = camera_class.return_value.__enter__.return_value
            camera.profile = {"synthetic": True}
            camera.read.side_effect = frames
            camera.camera.point.return_value = np.array([0., 0., .6])
            frames_class.return_value = nullcontext(camera)
            tracker_class.return_value.update.return_value = [(30, 40), (60, 40)]
            out = Path(folder) / "points.json"
            capture_session(out, "base_link", "gripper_end", gravity_channel="can2")
            samples = read_json(out)["samples"]
            self.assertIn(f"共 {len(samples)} 个样本", output.getvalue())
            return assist, camera, samples, errors.getvalue()

    def test_samples_only_after_confirmed_hold_and_quits_after_hold(self):
        # A long pause while guiding could satisfy the camera stability test alone.
        keys = [ord("g"), ord("q"), *([-1] * 5), ord("h"), *([-1] * 6), ord("q")]
        assist, camera, samples, errors = self.run_capture(keys)
        self.assertEqual(errors, "")
        assist.start.assert_called_once()
        assist.hold.assert_called_once()
        self.assertEqual(camera.discard.call_count, 2)
        self.assertEqual(len(samples), 1)
        self.assertGreater(samples[0]["camera_timestamp_us"], 7 * 80_000)

    def test_locked_session_ignores_repeat_keys_and_records_no_samples(self):
        keys = [ord("g"), ord("h"), ord("g"), *([-1] * 8), ord("q")]
        assist, camera, samples, errors = self.run_capture(keys, fail_start=True)
        self.assertEqual(errors.count("切换后位置复核失败"), 1)
        assist.start.assert_called_once()
        assist.hold.assert_not_called()
        assist.report_exit.assert_called_once()
        camera.discard.assert_called_once()
        self.assertEqual(samples, [])
