"""Use synthetic frames and stub HighGUI calls. No desktop or camera required."""
import unittest
from unittest.mock import DEFAULT, patch

import cv2
import numpy as np

from bayhack import wave_view as wave


START = dict(live=False, phase="left", palm=None, progress=0., remaining=12.3)


class RenderingTests(unittest.TestCase):
    def test_native_size_mirror_preserves_source_and_uses_display_space_palm(self):
        for w, h in ((640, 360), (800, 450)):
            with self.subTest(width=w):
                frame = np.zeros((h, w, 3), np.uint8)
                frame[:, :w // 2] = (23, 58, 181)
                original = frame.copy()
                view = wave.draw(frame, **{**START, "palm": (.1, .5)})
                self.assertEqual(view.shape, frame.shape)
                self.assertTrue(np.array_equal(frame, original))
                np.testing.assert_array_equal(view[3 * h // 4], frame[3 * h // 4, ::-1])
                y, x = h // 2, round(.1 * (w - 1))
                self.assertEqual(tuple(view[y, x]), wave._MINT)
                self.assertEqual(tuple(view[y, w - 1 - x]), (23, 58, 181))
                self.assertTrue(np.array_equal(view[y, :x - 20], frame[y, ::-1][:x - 20]))

    def test_two_target_geometry_and_clockwise_dwell_ring(self):
        self.assertEqual((wave.TARGET_X, wave.RADIUS), ((.32, .68), .15))
        for w, h in ((640, 360), (800, 450)):
            with self.subTest(width=w):
                frame = np.zeros((h, w, 3), np.uint8)
                left, right = (round(x * w) for x in wave.TARGET_X)
                y, r = h // 2, round(h * wave.RADIUS)
                first = wave.draw(frame, **START)
                self.assertEqual(tuple(first[y, left + r]), wave._GOLD)
                self.assertNotEqual(tuple(first[y, right + r]), wave._GOLD)
                second = wave.draw(frame, **{**START, "phase": "right", "progress": .5})
                self.assertNotEqual(tuple(second[y, left + r]), wave._GOLD)
                self.assertEqual(tuple(second[y, right - r]), wave._GOLD)
                self.assertEqual(tuple(second[y, right + r]), wave._MINT)

    def test_mode_label_timer_and_instructions(self):
        frame = np.zeros((360, 640, 3), np.uint8)
        for live in (False, True):
            for phase in ("left", "right", "moving", "done"):
                with self.subTest(live=live, phase=phase), patch.object(cv2, "putText", wraps=cv2.putText) as put:
                    wave.draw(frame, **{**START, "live": live, "phase": phase})
                    labels = [call.args[1] for call in put.call_args_list]
                    self.assertIn("LIVE J6" if live else "PREVIEW", labels)
                    self.assertNotIn("PREVIEW" if live else "LIVE J6", labels)
                    self.assertIn("12.3 s", labels)
                    if phase == "moving":
                        self.assertIn("Waiting for J6 feedback" if live else "Simulating wave", labels)
                    if phase == "done":
                        self.assertIn("Wave complete" if live else "Preview complete", labels)

    def test_only_live_execution_displays_signed_measured_and_target_delta(self):
        frame = np.zeros((360, 640, 3), np.uint8)
        for live, phase, angles, expected in (
                (True, "moving", (3.219, 6.8755), "J6 +3.22 / +6.88 deg"),
                (True, "moving", (-1.6, -6.8755), "J6 -1.60 / -6.88 deg"),
                (True, "moving", (0., -6.8755), "J6 +0.00 / -6.88 deg"),
                (True, "moving", None, None),
                (True, "moving", (float("nan"), 6.88), None),
                (True, "moving", (1.2, float("inf")), None),
                (True, "right", (1.2, 6.88), None),
                (False, "moving", (1.2, 6.88), None)):
            with self.subTest(live=live, phase=phase, angles=angles), patch.object(
                    cv2, "putText", wraps=cv2.putText) as put:
                wave.draw(frame, live=live, phase=phase, palm=None, progress=1.,
                          remaining=0., wrist_deg=angles)
                labels = [call.args[1] for call in put.call_args_list]
                self.assertEqual("KEEP CLEAR" in labels, live and phase == "moving")
                self.assertEqual("MEASURED / TARGET" in labels, expected is not None)
                self.assertEqual([s for s in labels if s.endswith(" deg")], [expected] if expected else [])
                if live and phase == "moving" and expected is None:
                    self.assertIn("Waiting for J6 feedback", labels)
                    self.assertFalse(any("moving" in s or "complete" in s for s in labels))


class WaveViewTests(unittest.TestCase):
    def setUp(self):
        calls = patch.multiple(cv2, namedWindow=DEFAULT, resizeWindow=DEFAULT, imshow=DEFAULT,
                               waitKey=DEFAULT, getWindowProperty=DEFAULT, destroyWindow=DEFAULT)
        calls.start()
        self.addCleanup(calls.stop)
        cv2.waitKey.return_value = -1
        cv2.getWindowProperty.return_value = 1.
        self.frame = np.zeros((450, 800, 3), np.uint8)

    def test_small_resizable_window_displays_rendered_frame(self):
        with wave.WaveView() as view:
            view.show(self.frame, **START)
            cv2.resizeWindow.assert_called_once_with(wave.WINDOW, 640, 360)
            name, image = cv2.imshow.call_args.args
            self.assertEqual(name, wave.WINDOW)
            np.testing.assert_array_equal(image, wave.draw(self.frame, **START))
            view.poll()
        cv2.destroyWindow.assert_called_once_with(wave.WINDOW)

    def test_quit_keys_interrupt_the_caller_and_close_the_window(self):
        for key in (27, ord("q"), ord("Q")):
            with self.subTest(key=key):
                cv2.waitKey.return_value = key
                cv2.destroyWindow.reset_mock()
                with self.assertRaises(KeyboardInterrupt), wave.WaveView() as view:
                    view.show(self.frame, **START)
                cv2.destroyWindow.assert_called_once_with(wave.WINDOW)

    def test_closed_window_is_not_reopened_by_next_frame(self):
        with self.assertRaises(KeyboardInterrupt), wave.WaveView() as view:
            view.show(self.frame, **START)
            cv2.getWindowProperty.return_value = 0.
            view.show(self.frame, **START)
        self.assertEqual(cv2.imshow.call_count, 1)

    def test_backend_destroys_window_while_pumping_events(self):
        cv2.getWindowProperty.side_effect = cv2.error("missing window")
        cv2.destroyWindow.side_effect = cv2.error("already closed")
        with self.assertRaises(KeyboardInterrupt), wave.WaveView() as view:
            view.show(self.frame, **START)

    def test_initialization_failure_releases_window(self):
        cv2.resizeWindow.side_effect = cv2.error("cannot resize")
        with self.assertRaises(cv2.error), wave.WaveView():
            self.fail()
        cv2.destroyWindow.assert_called_once_with(wave.WINDOW)
