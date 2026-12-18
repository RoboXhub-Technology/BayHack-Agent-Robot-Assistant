import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from bayhack.handeye_capture import StableSamples
from bayhack.sample_feedback import SampleFeedback


class SampleFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.feedback = SampleFeedback()
        self.stable = StableSamples()
        self.tips = [(20, 40), (60, 40)]
        self.points = {tip: np.array([tip[0] * .001, 0., .6]) for tip in self.tips}
        self.camera = Mock()
        self.camera.point.side_effect = lambda xy, _: self.points[xy]

    def evaluate(self, index, **changes):
        frame = SimpleNamespace(received_at=index * .08, device_us=index * 80000, depth_m=None)
        params = dict(tips=self.tips, camera=self.camera, frame=frame, tf=(index + 1, np.eye(4)),
                      stable=self.stable, recorded=[])
        candidate, prompt = self.feedback.evaluate(**{**params, **changes})
        self.assertTrue(prompt.isascii())
        self.assertTrue(self.feedback.message)
        return candidate, prompt

    def test_select_lost_and_reselect(self):
        self.assertIn("Click both", self.evaluate(0, tips=[])[1])
        self.assertIn("second", self.evaluate(1, tips=self.tips[:1])[1])
        self.assertIn("lost", self.evaluate(2, tips=[])[1])
        self.feedback.reset()
        self.assertIn("Click both", self.evaluate(3, tips=[])[1])
        self.camera.point.assert_not_called()

    def test_invalid_inputs_discard_partial_window(self):
        for changes, text in ((dict(frame=None), "RGB-D"), (dict(ready=False), "arm"),
                              (dict(tf=None), "TF"), (dict(tips=[]), "lost")):
            with self.subTest(changes=changes):
                self.evaluate(0)
                self.assertIn(text, self.evaluate(1, **changes)[1])
                self.assertFalse(self.stable.window)
        for i, tip in enumerate(self.tips, 1):
            self.evaluate(0)
            point, self.points[tip] = self.points[tip], None
            self.assertIn(f"Tip {i}", self.evaluate(1)[1])
            self.assertFalse(self.stable.window)
            self.points[tip] = point
        self.camera.point.side_effect = [None, None]
        self.assertIn("Both depths", self.evaluate(2)[1])

    def test_new_pose_and_midpoint_then_duplicate_rejected(self):
        for i in range(5):
            candidate, prompt = self.evaluate(i)
            self.assertIsNone(candidate)
            self.assertIn("Checking", prompt)
        candidate, _ = self.evaluate(5)
        np.testing.assert_allclose(candidate.camera_point, [.04, 0., .6])
        self.assertEqual(candidate.tip_pixels, [[20., 40.], [60., 40.]])
        duplicate, prompt = self.evaluate(6, recorded=[{"base_from_tool": np.eye(4).tolist()}])
        self.assertIsNone(duplicate)
        self.assertIn("already recorded", prompt)

    def test_repeated_tf_and_unstable_depth_do_not_generate_samples(self):
        self.evaluate(0)
        self.assertIn("new TF", self.evaluate(1, tf=(1, np.eye(4)))[1])
        self.assertEqual(len(self.stable.window), 1)
        for i in range(2, 10):
            self.points[self.tips[0]][2] = .6 + .04 * (i % 2)
            candidate, prompt = self.evaluate(i)
            self.assertIsNone(candidate)
        self.assertIn("unstable", prompt)
