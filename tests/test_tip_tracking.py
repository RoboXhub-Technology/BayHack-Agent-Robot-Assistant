import unittest
from unittest.mock import patch

import cv2
import numpy as np

from bayhack.rgbd import Camera
from bayhack.tip_tracking import TipTracker


class TipTrackingTests(unittest.TestCase):
    def setUp(self):
        self.tracker = TipTracker()
        matrix = np.array([[480., 0, 320.], [0, 480., 240.], [0, 0, 1.]])
        self.camera = Camera(640, 480, matrix, np.zeros(5))
        rng = np.random.default_rng(42)
        self.texture = [cv2.resize(rng.choice([40, 220], (6, 6)).astype(np.uint8),
                                   (17, 17), interpolation=cv2.INTER_NEAREST) for _ in range(2)]

    def scene(self, *, x=300, y=240, gap=42, z=None):
        # 70 mm between tips at 22 to 54 pixels of image separation.
        tips = ((x, y), (x + gap, y))
        bgr = np.full((480, 640, 3), 98, np.uint8)
        depth = np.zeros((480, 640), np.float32)
        for (u, v), texture in zip(tips, self.texture):
            bgr[v-8:v+9, u-8:u+9] = texture[:, :, None]
            depth[v-8:v+9, u-8:u+9] = 480 * .070 / gap if z is None else z
        return bgr, depth, tips

    def start(self):
        bgr, depth, tips = self.scene()
        result = self.tracker.update(bgr, depth, self.camera, 0., seeds=tips)
        self.assertTrue(result.ok, result.reason)
        return bgr, depth, tips

    def test_tracks_small_steps_without_snapping_or_losing_identity(self):
        for gap in (22, 42, 54):
            for i in range(12):
                bgr, depth, tips = self.scene(x=300 + i * 4, y=240 - i * 3, gap=gap)
                result = self.tracker.update(bgr, depth, self.camera, i / 30, seeds=tips if not i else None)
                self.assertTrue(result.ok, (i, gap, result.reason))
                np.testing.assert_allclose(result.tips, tips, atol=.25)
                np.testing.assert_allclose(result.points, [self.camera.point(t, depth) for t in tips], atol=.001)
                self.assertGreater(result.confidence, .9)
                self.assertLessEqual(result.confidence, 1.)
                result.points[:] = 0  # Consumers cannot mutate the tracked 3D reference.

    def test_explicit_seeds_required_and_reset_discards_all_state(self):
        bgr, depth, tips = self.scene()
        self.assertFalse(self.tracker.update(bgr, depth, self.camera, 0.).ok)
        for seeds in ([], [tips[0]], [tips[0], tips[0]], [(0, 0), tips[1]], [(np.nan, 0), tips[1]]):
            self.assertFalse(self.tracker.update(bgr, depth, self.camera, 0., seeds=seeds).ok)
        self.assertFalse(self.tracker.update(bgr * 0, depth, self.camera, 0., seeds=tips).ok)
        self.assertFalse(self.tracker.update(bgr, depth * 0, self.camera, 0., seeds=tips).ok)
        self.start()
        self.tracker.reset()
        self.assertFalse(self.tracker.update(bgr, depth, self.camera, .03).ok)

    def test_depth_hole_skips_frame_but_recovers_once(self):
        self.start()
        bgr, depth, tips = self.scene(x=304)
        depth[240, 304] = 0
        result = self.tracker.update(bgr, depth, self.camera, .04)
        self.assertFalse(result.ok)
        self.assertIsNone(result.points)
        np.testing.assert_allclose(result.tips, tips, atol=.25)
        bgr, depth, tips = self.scene(x=308)
        self.assertTrue(self.tracker.update(bgr, depth, self.camera, .08).ok)
        for stamp in (.12, .16):
            result = self.tracker.update(bgr, depth * 0, self.camera, stamp)
            self.assertFalse(result.ok)
        self.assertFalse(result.tips)
        self.assertIn("重新选点", result.reason)
        self.assertFalse(self.tracker.update(bgr, depth, self.camera, .20).ok)
        self.assertTrue(self.tracker.update(bgr, depth, self.camera, .20, seeds=tips).ok)

    def test_bad_timing_or_resolution_requires_reselection(self):
        for stamp in (0., -.01, .3, float("nan")):
            bgr, depth, _ = self.start()
            result = self.tracker.update(bgr, depth, self.camera, stamp)
            self.assertFalse(result.ok)
            self.assertFalse(self.tracker.update(bgr, depth, self.camera, .04).ok)
        self.start()
        self.assertFalse(self.tracker.update(bgr, depth[:-1], self.camera, .04).ok)

    def test_appearance_recheck_detects_occlusion_even_with_plausible_flow(self):
        bgr, depth, tips = self.start()
        bgr[232:249, 292:309] = self.texture[1][:, :, None]
        with patch("bayhack.tip_tracking._flow", return_value=np.array(tips, dtype=np.float32)):
            result = self.tracker.update(bgr, depth, self.camera, .04)
        self.assertFalse(result.ok)
        self.assertIn("外观", result.reason)
        self.assertFalse(result.tips)
        bgr, depth, _ = self.scene()
        self.assertFalse(self.tracker.update(bgr, depth, self.camera, .08).ok)

    def test_rejects_flow_roundtrip_error(self):
        bgr, depth, tips = self.start()
        pixels = np.array(tips, np.float32).reshape(2, 1, 2)
        valid = np.ones(2, np.uint8)
        with patch("cv2.calcOpticalFlowPyrLK", side_effect=[(pixels, valid, None), (pixels + 2, valid, None)]):
            result = self.tracker.update(bgr, depth, self.camera, .04)
        self.assertFalse(result.ok)
        self.assertIn("光流", result.reason)

    def test_depth_geometry_rejects_spacing_change_and_common_jump(self):
        bgr, depth, _ = self.start()
        depth[232:249, 292:309] += .12
        result = self.tracker.update(bgr, depth, self.camera, .04)
        self.assertIn("三维间距", result.reason)
        self.assertIsNone(result.points)
        self.start()
        bgr, depth, _ = self.scene(z=.86)
        result = self.tracker.update(bgr, depth, self.camera, .04)
        self.assertIn("突变", result.reason)
        self.assertIsNone(result.points)
