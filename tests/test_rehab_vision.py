"""Synthetic, aligned RGB-D fixtures. No camera, controller or MediaPipe installation."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from bayhack.rehab_vision import TipTracker
from bayhack.rgbd import Camera, Frame


_CENTER = (160, 120)
_LANDMARKS = {0: (160, 184), 5: (124, 104), 9: (148, 104),
              13: (172, 104), 17: (196, 104)}


def image(*centers):
    bgr = np.zeros((240, 320, 3), np.uint8)
    for center in centers:
        cv2.circle(bgr, center, 6, (30, 210, 45), -1)
    return bgr


class VisionTests(unittest.TestCase):
    def setUp(self):
        clock = patch("bayhack.rehab_vision.time", monotonic=lambda: 1., time=lambda: 2.)
        clock.start()
        self.addCleanup(clock.stop)
        k = np.array([[500., 0, 160.], [0, 400., 120.], [0, 0, 1.]])
        self.camera = Camera(320, 240, k, np.zeros(5))
        self.bgr = image(_CENTER)
        self.depth = np.full((240, 320), .5, np.float32)
        self.hand = [SimpleNamespace(x=x/319, y=y/239)
                     for x, y in (_LANDMARKS.get(i, _CENTER) for i in range(21))]
        self.tracker = TipTracker()
        self.tracker.select(self.bgr, _CENTER)
        self.stamp = 0

    def observe(self, hands=None, **changes):
        self.stamp += 1
        frame = Frame(**{**dict(bgr=self.bgr, depth_m=self.depth, device_us=self.stamp,
                                received_at=1., host_epoch_s=None), **changes})
        result = self.tracker.observe(self.camera, frame, [self.hand] if hands is None else hands)
        self.assertTrue(result.reason.isascii())
        return result

    def test_select_requires_green_feature_at_click_and_resets_failed_selection(self):
        for bgr, pixel in ((self.bgr, (167, 120)), (self.bgr, (-1, 120)),
                           (self.bgr, (np.nan, 0)), (self.bgr, (1,)), (None, _CENTER),
                           (image(_CENTER, (178, 120)), _CENTER),
                           (np.full_like(self.bgr, (0, 230, 0)), _CENTER)):
            with self.subTest(pixel=pixel), self.assertRaises(ValueError):
                self.tracker.select(bgr, pixel)
        self.assertIsNone(self.observe().tip)

    def test_tracks_click_offset_not_centroid_and_ignores_distant_background(self):
        self.tracker.select(self.bgr, (164, 120))
        result = self.observe(bgr=image((163, 118), (278, 70)))
        self.assertEqual(result.tip, (167, 118))
        self.assertTrue(result.hit)
        self.assertAlmostEqual(result.distance_mm, np.hypot(7, 2.5))

    def test_occlusion_ambiguous_pair_and_large_jump_require_reselection(self):
        for bgr in (image(), image((150, 120), (170, 120)), image((225, 120))):
            with self.subTest():
                self.tracker.select(self.bgr, _CENTER)
                lost = self.observe(bgr=bgr)
                self.assertIsNone(lost.tip)
                self.assertFalse(lost.hit)
                self.assertFalse(self.observe().hit)
        self.tracker.select(self.bgr, _CENTER)
        self.assertTrue(self.observe().hit)

    def test_exact_20_mm_diameter_respects_both_focal_lengths_and_depth(self):
        result = self.observe(bgr=image((170, 120)))
        self.assertTrue(result.hit)
        self.assertAlmostEqual(result.distance_mm, 10.)
        np.testing.assert_allclose(result.palm, _CENTER)
        self.assertEqual(result.circle.shape, (64, 2))
        np.testing.assert_array_equal(np.ptp(result.circle, axis=0), [20, 16])
        self.assertFalse(self.observe(bgr=image((160, 129))).hit)
        self.depth.fill(1.)
        result = self.observe(bgr=image((170, 120)))
        self.assertFalse(result.hit)
        self.assertAlmostEqual(result.distance_mm, 20.)
        np.testing.assert_array_equal(np.ptp(result.circle, axis=0), [10, 8])

    def test_bad_intrinsics_cannot_create_hit(self):
        self.camera.matrix[0, 0] = 0.
        self.assertFalse(self.observe().hit)

    def test_finger_depth_never_sets_the_scale_even_if_it_covers_a_landmark(self):
        self.depth[111:130, 151:170] = .2
        self.bgr = image(_CENTER, (124, 104))
        self.depth[95:117, 115:137] = .25
        result = self.observe()
        self.assertTrue(result.hit)
        self.assertAlmostEqual(result.palm_depth_mm, 500)
        self.depth.fill(0.)
        self.depth[111:130, 151:170] = .2
        self.assertFalse(self.observe().hit)

    def test_rejects_split_depth_or_insufficient_fresh_samples(self):
        self.assertTrue(self.observe().hit)
        self.depth[:, :160] = .9
        self.assertFalse(self.observe().hit)
        self.depth.fill(0.)
        for x, y in ((124, 104), (196, 104)):
            self.depth[y-4:y+5, x-4:x+5] = .5
        for depth in (self.depth, None, self.depth[:-1], np.full_like(self.depth, np.nan)):
            result = self.observe(depth_m=depth)
            self.assertFalse(result.hit)
            self.assertIsNone(result.palm_depth_mm)
            self.assertIsNone(result.distance_mm)
            self.assertIsNone(result.circle)
        self.depth[180:189, 156:165] = .5
        self.assertTrue(self.observe().hit)

    def test_no_hand_ambiguous_or_invalid_hand_and_stale_frames_never_hit(self):
        self.assertTrue(self.observe().hit)
        for changes in (dict(device_us=1), dict(received_at=.8), dict(received_at=1.1),
                        dict(host_epoch_s=1.), dict(bgr=self.bgr[1:])):
            self.assertFalse(self.observe(**changes).hit)
        for hands in ([], [self.hand, self.hand], [self.hand[:-1]], [[self.hand[0]] * 21]):
            self.assertFalse(self.observe(hands).hit)
        self.hand[9].x = float("nan")
        self.assertFalse(self.observe().hit)
