"""Exercise the actual render and mouse callback without a desktop."""
import unittest
from unittest.mock import DEFAULT, patch

import cv2
import numpy as np

from bayhack import rehab_view as ui
from bayhack.rehab_sensor import Sample
from bayhack.rehab_vision import Observation
from bayhack.rgbd import Frame


class GameViewTests(unittest.TestCase):
    def setUp(self):
        stub = patch.multiple(cv2, namedWindow=DEFAULT, resizeWindow=DEFAULT,
                              setMouseCallback=DEFAULT, imshow=DEFAULT, waitKey=DEFAULT,
                              getWindowProperty=DEFAULT, destroyWindow=DEFAULT)
        stub.start()
        self.addCleanup(stub.stop)
        cv2.getWindowProperty.return_value = 1.
        cv2.waitKey.return_value = -1
        self.view = ui.GameView(True)
        self.view.__enter__()
        self.addCleanup(self.view.__exit__)
        self.mouse = cv2.setMouseCallback.call_args.args[1]
        bgr = np.zeros((480, 640, 3), np.uint8)
        bgr[:, :320, 2] = 217
        self.sample = Sample(Frame(bgr, None, 1, 0., None), Observation(), 0)

    def show(self, phase, target="A"):
        self.view.show(self.sample, phase, 0, 0., target)
        self.assertIsNone(self.view.poll())

    def down(self, x=900, y=525):
        self.mouse(cv2.EVENT_LBUTTONDOWN, x, y, cv2.EVENT_FLAG_LBUTTON, None)

    def up(self, x=900, y=525):
        self.mouse(cv2.EVENT_LBUTTONUP, x, y, 0, None)

    def test_select_unmirrored_pixels_and_ignore_letterboxing(self):
        self.show("select")
        # A 4:3 image in the 704x396 camera area has 88 px of padding on each side.
        canvas = cv2.imshow.call_args.args[1]
        self.assertEqual(canvas[271, 240, 2], 217)
        self.assertEqual(canvas[271, 504, 2], 0)
        self.down(30, 200)
        self.up(30, 200)
        self.assertIsNone(self.view.poll())
        self.down(240, 271)
        self.up(240, 271)
        self.assertEqual(self.view.poll(), ("select", (160, 240)))
        self.assertIsNone(self.view.poll())

    def test_waiting_disables_clicks_with_or_without_last_frame(self):
        for sample in (None, self.sample):
            self.view.show(sample, "waiting", 0, 0., "")
            self.view.poll()
            self.down()
            self.up()
            self.assertIsNone(self.view.poll())
        cv2.getWindowProperty.return_value = 0.
        with self.assertRaises(KeyboardInterrupt):
            self.view.poll()

    def test_overlay_real_measurement_and_preview_preserve_source(self):
        source = self.sample.frame.bgr.copy()
        ring = cv2.ellipse2Poly((320, 240), (14, 14), 0, 0, 360, 5)
        obs = Observation((327, 240), (320., 240.), 5.2, ring, True, "Projected hit", 433.)
        sample = Sample(self.sample.frame, obs, 1)
        with ui.GameView(False) as preview, patch.object(cv2, "putText", wraps=cv2.putText) as put:
            preview.show(sample, "align", 3, .5, "T1")
        labels = [call.args[1] for call in put.call_args_list]
        for label in ("CAMERA ONLY", "03", "T1", "5.2 mm", "433 mm"):
            self.assertIn(label, labels)
        self.assertTrue(any("20 mm" in label and "Projection only" in label for label in labels))
        self.assertNotIn("NEXT", labels)
        np.testing.assert_array_equal(self.sample.frame.bgr, source)

    def test_next_only_in_ready_after_paint_and_one_per_confirmation(self):
        for phase in ("select", "check", "clear", "moving", "align"):
            self.show(phase)
            self.down()
            self.up()
            self.assertIsNone(self.view.poll())
        self.view.show(self.sample, "ready", 0, 0., "A")
        self.down()
        self.up()
        self.assertIsNone(self.view.poll())
        self.down()
        self.show("ready")
        self.up()
        self.assertEqual(self.view.poll(), ("next", None))
        self.down()
        self.up()
        self.assertIsNone(self.view.poll())
        self.show("moving")
        self.show("ready")
        self.down()
        self.up()
        self.assertEqual(self.view.poll(), ("next", None))

    def test_neither_keyboard_nor_partial_click_nor_drag_confirms(self):
        self.show("ready")
        for key in (13, 32, ord("n")):
            cv2.waitKey.return_value = key
            self.assertIsNone(self.view.poll())
        self.up()
        self.down(300)
        self.up()
        self.down()
        self.up(400)
        self.down()
        self.mouse(cv2.EVENT_MOUSEMOVE, 0, 0, cv2.EVENT_FLAG_LBUTTON, None)
        self.up()
        self.assertIsNone(self.view.poll())

    def test_click_cannot_cross_target_or_state_change(self):
        self.show("ready")
        self.down()
        self.show("ready", "B")
        self.up()
        self.assertIsNone(self.view.poll())
        self.down()
        self.up()
        self.show("clear")
        self.show("ready", "B")
        self.assertIsNone(self.view.poll())

    def test_quit_or_close_preempts_pending_click_and_prevents_reopening(self):
        self.show("ready")
        self.down()
        self.up()
        for key in (27, ord("Q"), ord("q")):
            cv2.waitKey.return_value = key
            with self.assertRaises(KeyboardInterrupt):
                self.view.poll()
        cv2.waitKey.return_value = -1
        self.down(950, 30)
        with self.assertRaises(KeyboardInterrupt):
            self.view.poll()
        cv2.getWindowProperty.return_value = 0.
        with self.assertRaises(KeyboardInterrupt):
            self.view.show(self.sample, "ready", 0, 0., "A")
        cv2.imshow.assert_called_once()

    def test_window_setup_failure_releases_resources(self):
        cv2.setMouseCallback.side_effect = cv2.error("camera window failed")
        with self.assertRaises(cv2.error), ui.GameView(False):
            self.fail()
        cv2.destroyWindow.assert_called_once_with(ui.WINDOW)
