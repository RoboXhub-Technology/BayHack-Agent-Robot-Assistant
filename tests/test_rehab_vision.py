"""Synthetic wrist-camera color, optional depth and hand landmarks."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from bayhack.rehab_vision import PRESETS, PalmTracker, Scoring, target_circle
from bayhack.rgbd import Camera, Frame


_OFFSETS = {0: (0, 64), 5: (-36, -16), 9: (-12, -16), 13: (12, -16), 17: (36, -16)}


def hand(width=320, height=240, dx=0., dy=0.):
    return [SimpleNamespace(x=.5+(x+dx)/(width-1), y=.5+(y+dy)/(height-1))
            for x, y in (_OFFSETS.get(i, (0, 0)) for i in range(21))]


class VisionTests(unittest.TestCase):
    def setUp(self):
        clock = patch("bayhack.rehab_vision.time", monotonic=lambda: 1., time=lambda: 2.)
        clock.start()
        self.addCleanup(clock.stop)
        k = np.array([[500., 0, 142.], [0, 400., 108.], [0, 0, 1.]])
        self.camera = Camera(320, 240, k, np.zeros(5))
        self.bgr = np.zeros((240, 320, 3), np.uint8)
        self.depth = np.full((240, 320), .5, np.float32)
        self.hand = hand()
        self.tracker = PalmTracker()
        self.stamp = 0

    def observe(self, hands=None, **changes):
        self.stamp += 1
        frame = Frame(**{**dict(bgr=self.bgr, depth_m=self.depth, device_us=self.stamp,
                                received_at=1., host_epoch_s=None), **changes})
        return self.tracker.observe(self.camera, frame, [self.hand] if hands is None else hands)

    def test_center_hit_on_first_frame_independent_of_color_or_principal_point(self):
        for color in ((0, 0, 0), (0, 255, 0), (100, 84, 55)):
            self.bgr[:] = color
            result = self.observe()
            self.assertTrue(result.valid)
            self.assertTrue(result.inside(320, 240))
            np.testing.assert_allclose(result.palm, (159.5, 119.5))
            self.assertAlmostEqual(result.distance_px, 0.)
            self.assertAlmostEqual(result.palm_depth_mm, 500.)

    def test_only_the_wrist_and_four_knuckles_set_the_palm_average(self):
        for i, landmark in enumerate(self.hand):
            if i not in _OFFSETS:
                landmark.x = landmark.y = 0.
        self.hand[5].x += 10/319
        result = self.observe()
        np.testing.assert_allclose(result.palm, (161.5, 119.5))
        self.assertAlmostEqual(result.distance_px, 2.)

    def test_screenshot_offset_and_preset_sizes(self):
        self.camera = Camera(1280, 720, self.camera.matrix, self.camera.distortion)
        self.bgr = np.zeros((720, 1280, 3), np.uint8)
        result = self.observe([hand(1280, 720, dx=25.1)], depth_m=None)
        self.assertAlmostEqual(result.distance_px, 25.1)
        self.assertEqual(Scoring(), PRESETS["easy"])
        self.assertEqual(target_circle(1280, 720), target_circle(1280, 720, PRESETS["easy"]))
        for name, seconds, radius in (("instant", 0., 100.8), ("easy", .12, 72.), ("standard", .35, 43.2)):
            with self.subTest(preset=name):
                settings = PRESETS[name]
                self.assertEqual(settings.hold_seconds, seconds)
                self.assertAlmostEqual(target_circle(1280, 720, settings)[1], radius)
                self.assertTrue(result.inside(1280, 720, settings))

    def test_settings_validate_ranges_including_nonfinite_numbers(self):
        for seconds, percent in ((0., 1.), (5., 40.)):
            settings = Scoring(hold_seconds=seconds, radius_percent=percent)
            self.assertEqual(settings.hold_seconds, seconds)
            self.assertAlmostEqual(target_circle(320, 240, settings)[1], 240 * percent / 100)
        for field, outside in (("hold_seconds", (-.01, 5.01)), ("radius_percent", (.99, 40.01))):
            for value in (*outside, np.nan, np.inf, -np.inf):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    Scoring(**{field: value})

    def test_circle_scales_with_short_edge_and_includes_exact_boundary(self):
        for w, h in ((320, 240), (640, 480), (480, 641), (1280, 720), (1920, 1080)):
            self.camera = Camera(w, h, self.camera.matrix, self.camera.distortion)
            self.bgr = np.zeros((h, w, 3), np.uint8)
            for settings in (*PRESETS.values(), Scoring(.08, 8.5)):
                with self.subTest(width=w, height=h, settings=settings):
                    center, r = target_circle(w, h, settings)
                    self.assertEqual(center, ((w-1)/2, (h-1)/2))
                    self.assertAlmostEqual(r, min(w, h) * settings.radius_percent / 100)
                    for x, y in ((1., 0.), (0., -1.), (-.6, .8)):
                        for distance in (r-.1, r, r+.1):
                            result = self.observe([hand(w, h, x*distance, y*distance)], depth_m=None)
                            self.assertEqual(result.inside(w, h, settings), distance <= r)
                            self.assertAlmostEqual(result.distance_px, distance)

    def test_same_observation_can_be_scored_at_different_radii_regardless_of_depth(self):
        for depth in (None, self.depth, np.full_like(self.depth, .06)):
            result = self.observe([hand(dx=12., dy=9.)], depth_m=depth)
            self.assertTrue(result.valid)
            self.assertFalse(result.inside(320, 240, PRESETS["standard"]))
            self.assertTrue(result.inside(320, 240))
            self.assertAlmostEqual(result.distance_px, 15.)
            outside = self.observe([hand(dx=40.)], depth_m=depth)
            for settings in PRESETS.values():
                self.assertFalse(outside.inside(320, 240, settings))

    def assert_no_depth(self, depth):
        result = self.observe(depth_m=depth)
        self.assertTrue(result.valid)
        self.assertTrue(result.inside(320, 240))
        self.assertAlmostEqual(result.distance_px, 0.)
        self.assertIsNone(result.palm_depth_mm)

    def test_depth_optional_and_never_reused_across_color_frames(self):
        for z in (.12, .121, .15, .179, .18, .45):
            with self.subTest(z=z):
                self.depth.fill(z)
                result = self.observe()
                self.assertTrue(result.inside(320, 240))
                self.assertAlmostEqual(result.palm_depth_mm, z*1000, places=4)
                self.assert_no_depth(None)
        for z in (0., .05, .119, np.nan, np.inf, -1., 5.):
            self.depth.fill(z)
            self.assert_no_depth(self.depth)
        self.depth.fill(.45)
        self.assertAlmostEqual(self.observe().palm_depth_mm, 450., places=4)

    def test_split_depth_or_insufficient_fresh_samples_omit_telemetry_only(self):
        self.depth[:, :160] = .9
        self.assert_no_depth(self.depth)
        self.depth.fill(0.)
        for x, y in ((124, 104), (196, 104)):
            self.depth[y-4:y+5, x-4:x+5] = .5
        for depth in (self.depth, self.depth[:-1], np.ones_like(self.depth, np.uint16)):
            self.assert_no_depth(depth)
        self.depth[180:189, 156:165] = .5
        # Three matching background islands cannot establish a palm depth.
        self.assert_no_depth(self.depth)

    def test_bad_depth_intrinsics_do_not_change_color_hit(self):
        self.camera = Camera(320, 240, np.eye(2), np.zeros(5))
        self.assert_no_depth(self.depth)

    def test_missing_or_near_interior_discards_background_depth(self):
        for z in (0., .08, .25, np.nan):
            self.depth[109:170, 134:187] = z
            self.assert_no_depth(self.depth)
        self.depth.fill(.5)
        self.depth[100:109, 120:129] = .08
        self.assert_no_depth(self.depth)

    def test_ambiguous_malformed_or_absent_hand_never_hits(self):
        for hands in ([], [self.hand, self.hand], [self.hand[:-1]], [[self.hand[0]] * 21],
                      [[None]*21], [[]]):
            result = self.observe(hands)
            self.assertTrue(result.valid)
            self.assertFalse(result.inside(320, 240, PRESETS["instant"]))
            self.assertIsNone(result.palm)
            self.assertIsNone(result.distance_px)
            self.assertIsNone(result.palm_depth_mm)
        for value in (float("nan"), -1., 1.01, None, [0.]):
            self.hand[9].x = value
            self.assertFalse(self.observe().inside(320, 240, PRESETS["instant"]))

    def test_invalid_images_cannot_count_as_empty_or_aligned(self):
        for image in (None, self.bgr[1:], self.bgr[:, :, 0], self.bgr.astype(np.float32)):
            for hands in ([], [self.hand]):
                result = self.observe(hands, bgr=image)
                self.assertFalse(result.valid)
                self.assertFalse(result.inside(320, 240, PRESETS["instant"]))

    def test_stale_repeated_reordered_or_nonfinite_stamps_invalidate_whole_frame(self):
        self.assertTrue(self.observe().inside(320, 240))
        for changes in (dict(device_us=1), dict(device_us=0), dict(device_us=np.nan),
                        dict(device_us=None), dict(received_at=None), dict(host_epoch_s=""),
                        dict(device_us=np.inf), dict(received_at=.8), dict(received_at=1.1),
                        dict(received_at=np.nan), dict(host_epoch_s=1.), dict(host_epoch_s=np.nan)):
            with self.subTest(changes=changes):
                result = self.observe(**changes)
                self.assertFalse(result.valid)
                self.assertFalse(result.inside(320, 240, PRESETS["instant"]))
                self.assertIsNone(result.palm)
        self.assertTrue(self.observe(host_epoch_s=2.).inside(320, 240))
