import unittest
from types import SimpleNamespace

import numpy as np

from bayhack.hand_view import MatchGate, _tool_point, compare, hand_points, plane_depth, target_points, wrist_lift
from bayhack.handeye import rotation_vector
from bayhack.rgbd import Camera


class DepthInteractionTests(unittest.TestCase):
    def setUp(self):
        self.camera = Camera(100, 80, np.array(((100., 0, 50), (0, 100., 40), (0, 0, 1))), np.zeros(5))
        self.depth = np.ones((80, 100)) * .6
        self.landmarks = [SimpleNamespace(x=50/99, y=40/79) for _ in range(21)]

    def test_project_deproject_and_depth_edges(self):
        p = self.camera.point((60, 35), self.depth)
        np.testing.assert_allclose(p, [.06, -.03, .6])
        np.testing.assert_allclose(self.camera.project(p), [60, 35])
        self.depth[:, 50:] = .9
        self.assertIsNone(self.camera.point((50, 40), self.depth))
        self.depth[:] = 0
        self.assertIsNone(self.camera.point((60, 35), self.depth))

    def test_match_requires_both_pixel_and_depth_agreement(self):
        hand = hand_points(self.landmarks, self.camera, self.depth)
        self.assertTrue(compare(hand, (54, 44), .607, 10, .010)[2])
        self.assertTrue(compare(hand, (54, 44), .610, 10, .010)[2])
        self.assertFalse(compare(hand, (54, 44), .619, 10, .010)[2])
        self.assertFalse(compare(hand, (70, 40), .607, 10, .010)[2])
        self.depth[:] = 0
        hand = hand_points(self.landmarks, self.camera, self.depth)
        self.assertIsNone(compare(hand, (50, 40), .6, 10, .010))

    def test_match_requires_contiguous_samples_and_dwell(self):
        gate = MatchGate()
        for stamp in (0., .05, .10):
            self.assertFalse(gate.update(True, stamp))
        self.assertFalse(gate.update(False, .12))
        for stamp in (.16, .22, .28):
            self.assertFalse(gate.update(True, stamp))
        self.assertTrue(gate.update(True, .35))
        self.assertTrue(gate.matched)
        for stamp in (.40, .46, .52, .60):
            self.assertFalse(gate.update(True, stamp))
        self.assertFalse(gate.update(False, .65))
        self.assertFalse(gate.matched)
        self.assertFalse(gate.update(True, 1.0))

    def test_random_targets_are_reproducible_and_distinct(self):
        targets = target_points(1280, 720, 6, 12)
        self.assertEqual(targets, target_points(1280, 720, 6, 12))
        self.assertEqual(len(set(targets)), 6)

    def test_tilted_camera_gives_each_virtual_target_its_own_depth(self):
        transform = np.eye(4)
        transform[:3, :3] = rotation_vector((.2, 0., 0.))
        upper = plane_depth(self.camera, (50, 20), transform, .6)
        lower = plane_depth(self.camera, (50, 60), transform, .6)
        self.assertGreater(upper, lower)
        point = transform @ [*(self.camera.ray((50, 20)) * upper), 1.]
        self.assertAlmostEqual(point[2], .6)

    def test_actual_gripper_alignment_uses_tool_offset_and_depth(self):
        camera_transform = np.eye(4)
        camera_transform[:3, 3] = [.2, -.15, 0.]
        tool_transform = camera_transform.copy()
        tool_transform[:3, 3] += [0., 0., .55]
        frame = SimpleNamespace(host_epoch_s=20.0)
        tf = SimpleNamespace(read=lambda stamp: (1, tool_transform) if stamp == 20.0 else None)
        uv, depth = _tool_point(self.camera, tf, frame, camera_transform, np.array([0., 0., .05]))
        np.testing.assert_allclose(uv, (50, 40))
        hand = hand_points(self.landmarks, self.camera, self.depth)
        self.assertTrue(compare(hand, uv, depth, 10, .010)[2])
        self.assertFalse(compare(hand, uv, depth + .02, 10, .010)[2])
        frame.host_epoch_s = 21.0
        self.assertIsNone(_tool_point(self.camera, tf, frame, camera_transform, np.array([0., 0., .05])))

    def test_wrist_lift_keeps_base_xy_for_a_tilted_camera(self):
        transform = np.eye(4)
        transform[:3, :3] = rotation_vector((.4, .1, 0.))
        transform[:3, 3] = [.1, -.2, .5]
        wrist = np.array([.02, .10, .6])
        start, end = wrist_lift(wrist, transform, .05)
        np.testing.assert_allclose(start, (transform @ [*wrist, 1.])[:3])
        np.testing.assert_allclose(end - start, [0., 0., .05])
