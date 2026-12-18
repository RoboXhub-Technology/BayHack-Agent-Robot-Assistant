"""Synthetic optical-Z images with known plane equations. No camera access."""
from dataclasses import replace
import json
import math
import unittest

import cv2
import numpy as np

from bayhack.desk_plane import Plane, fit_plane
from bayhack.rgbd import Camera


class DeskPlaneTests(unittest.TestCase):
    def setUp(self):
        self.camera = Camera(320, 240, np.array([[275., 0, 159.5], [0, 270., 119.5], [0, 0, 1.]]),
                             np.array([-.28, .12, .005, -.002, 0.]))
        self.depth = np.full((240, 320), .8, dtype=np.float32)

    def tilted(self, normal, offset=.7, camera=None):
        camera = self.camera if camera is None else camera
        y, x = np.indices(self.depth.shape)
        uv = np.stack((x, y), axis=-1).astype(float).reshape(-1, 1, 2)
        xy = cv2.undistortPoints(uv, camera.matrix, camera.distortion).reshape(240, 320, 2)
        return -offset / (xy @ normal[:2] + normal[2])

    def test_horizontal_plane_direction_height_and_json(self):
        plane = fit_plane(self.camera, self.depth)
        self.assertEqual(plane.inliers, 320)
        self.assertAlmostEqual(plane.offset_m, .8)
        np.testing.assert_allclose(plane.normal, [0., 0., -1.], atol=1e-8)
        self.assertAlmostEqual(plane.height_mm([.1, -.1, .72]), 80., places=3)
        self.assertAlmostEqual(plane.height_mm([0., .05, .83]), -30., places=3)
        self.assertAlmostEqual(plane.height_mm(plane.center_m), 0.)
        report = json.loads(json.dumps(plane.as_dict(), allow_nan=False))
        self.assertEqual(report["inliers"], 320)
        self.assertEqual(report["normal"], plane.normal.tolist())
        self.assertEqual(report["rms_mm"], plane.rms_mm)
        self.assertEqual(report["offset_m"], plane.offset_m)
        with self.assertRaises(ValueError):
            plane.height_mm([0., float("nan"), .7])

    def test_tilted_distorted_table_with_foreground_and_depth_holes(self):
        normal = np.array([.22, -.44, -.87])
        normal /= np.linalg.norm(normal)
        depth = self.tilted(normal)
        depth += np.random.default_rng(42).normal(0., .001, size=depth.shape)
        depth[80:160, 130:190] -= .11
        depth[60:110, 75:105] = 0.
        depth[155:195, 190:235] = np.nan
        plane = fit_plane(self.camera, depth)
        self.assertLess(plane.inliers, 320)
        self.assertGreater(plane.inliers, 200)
        self.assertLess(plane.rms_mm, 1.5)
        self.assertAlmostEqual(plane.offset_m, .7, delta=.002)
        np.testing.assert_allclose(plane.normal, normal, atol=.002)
        # A normal displacement differs from the optical depth difference.
        point = np.array([0., 0., -.7 / normal[2]]) + .08 * normal
        self.assertAlmostEqual(plane.height_mm(point), 80., delta=.5)
        self.assertEqual(plane.as_dict(), fit_plane(self.camera, depth).as_dict())

    def test_agreement_checks_angle_and_distance_at_both_centroids(self):
        level = fit_plane(self.camera, self.depth)
        self.assertTrue(level.agrees(fit_plane(self.camera, self.depth + .005)))
        self.assertFalse(level.agrees(fit_plane(self.camera, self.depth - .007)))
        def slope(degrees, x=0.):
            radians = math.radians(degrees)
            normal = np.array([math.sin(radians), 0., -math.cos(radians)])
            center = np.array([x, 0., .8 + x * math.tan(radians)])
            return Plane(normal, -float(normal @ center), 0., 320, center)
        self.assertTrue(level.agrees(slope(1.9)))
        self.assertFalse(level.agrees(slope(2.1)))
        self.assertFalse(level.agrees(slope(1.9, .25)))
        self.assertFalse(slope(1.9, .25).agrees(level))
        self.assertFalse(level.agrees(None))

    def test_missing_invalid_or_insufficient_depth(self):
        for value in (None, self.depth[:, :-1], self.depth[:, :, None], np.zeros_like(self.depth),
                      self.depth * np.nan, self.depth * np.inf, self.depth * 10, self.depth * .1):
            with self.assertRaises(ValueError):
                fit_plane(self.camera, value)
        self.depth[:116] = self.depth[124:] = 0.
        with self.assertRaises(ValueError):
            fit_plane(self.camera, self.depth)

    def test_large_occlusion_or_disjoint_planes_do_not_define_a_table(self):
        self.depth[:, :160] = .6
        with self.assertRaisesRegex(ValueError, "内点不足"):
            fit_plane(self.camera, self.depth)
        self.depth[:, :160] = 0.
        with self.assertRaisesRegex(ValueError, "覆盖不足"):
            fit_plane(self.camera, self.depth)

    def test_invalid_camera_and_degenerate_cloud(self):
        for matrix in (np.zeros((3, 3)), np.eye(3) * np.nan, np.diag([1e10, 1e10, 1.])):
            with self.assertRaises(ValueError):
                fit_plane(replace(self.camera, matrix=matrix), self.depth)

    def test_edge_on_plane_and_excessive_depth_scatter(self):
        camera = replace(self.camera, matrix=np.diag([540., 540., 1.]))
        camera.matrix[:2, 2] = [159.5, 119.5]
        normal = np.array([0., math.sqrt(1 - .3**2), -.3])
        with self.assertRaisesRegex(ValueError, "角度"):
            fit_plane(camera, self.tilted(normal, .3, camera))
        noise = np.random.default_rng(12).uniform(-.009, .009, self.depth.shape)
        with self.assertRaisesRegex(ValueError, "残差"):
            fit_plane(self.camera, self.depth + noise)
