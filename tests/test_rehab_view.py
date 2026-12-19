"""Exercise the actual render and mouse callback without a desktop."""
import unittest
from unittest.mock import DEFAULT, patch

import cv2
import numpy as np

from bayhack import rehab_view as ui
from bayhack.rehab_sensor import Sample
from bayhack.rehab_vision import PRESETS, Observation, Scoring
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

    def test_unmirrored_feed_and_fixed_center_target_need_no_selection(self):
        for h, w in ((480, 640), (720, 1280), (600, 400)):
            with self.subTest(height=h, width=w):
                bgr = np.zeros((h, w, 3), np.uint8)
                bgr[:, :w//2, 2] = 217
                self.sample = Sample(Frame(bgr, None, 1, 0., None), Observation(valid=True), 0)
                self.show("align")
                canvas = cv2.imshow.call_args.args[1]
                cx, cy = 372, 271
                self.assertEqual(canvas[cy, cx-100, 2], 217)
                self.assertEqual(canvas[cy, cx+100, 2], 0)
                radius = round(.10 * min(w, h) * min(704/w, 396/h))
                for dx in (-radius, 0, radius):
                    np.testing.assert_array_equal(canvas[cy, cx+dx], ui._WHITE)
                for x, y in ((30, 200), (240, 271), (cx, cy), (800, 200)):
                    self.down(x, y)
                    self.up(x, y)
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

    def test_depth_dropout_keeps_center_prompt_and_progress_with_fresh_color(self):
        obs = Observation(palm=(319.5, 239.5), distance_px=0., valid=True)
        sample = Sample(self.sample.frame, obs, 1)
        with patch.object(ui, "caption", wraps=ui.caption) as caption, patch.object(ui, "_label") as label:
            self.view.show(sample, "align", 0, .5, "")
            labels = [c.args[1] for c in label.call_args_list]
            self.assertEqual(labels.count("--"), 1)
            self.assertIn("0.0 px", labels)
            self.assertIn("48.0 px", labels)
            self.assertIn("请将掌心对准画面中心", [c.args[1] for c in caption.call_args_list])
            self.assertTrue(any("深度仅供参考" in c.args[1] for c in caption.call_args_list))
            canvas = cv2.imshow.call_args.args[1]
            np.testing.assert_array_equal(canvas[271, 372], ui._GOLD)
            np.testing.assert_array_equal(canvas[271, 417], ui._MINT)

    def test_radius_hold_time_hit_color_and_highlight_follow_the_same_setting(self):
        obs = Observation(palm=(359.5, 239.5), distance_px=40., valid=True)
        sample = Sample(self.sample.frame, obs, 1)
        for rule, radius, message, active, inside in (
                (PRESETS["instant"], 67.2, "即得分", 0, True),
                (PRESETS["easy"], 48., "0.12 秒", 1, True),
                (PRESETS["standard"], 28.8, "0.35 秒", 2, False),
                (Scoring(.25, 8), 38.4, "0.25 秒", None, False)):
            with self.subTest(rule=rule), patch.object(ui, "caption", wraps=ui.caption) as captions, \
                    patch.object(ui, "_label", wraps=ui._label) as labels:
                self.view.show(sample, "align", 0, 0., "", scoring=rule)
                canvas = cv2.imshow.call_args.args[1]
                self.assertTrue(any(message in c.args[1] for c in captions.call_args_list))
                if active is None:
                    self.assertTrue(any("自定义半径 8%" in c.args[1] for c in captions.call_args_list))
                self.assertIn(f"{radius:.1f} px", [c.args[1] for c in labels.call_args_list])
                offset, = [c.args for c in labels.call_args_list if c.args[1] == "40.0 px"]
                self.assertEqual(offset[5], ui._MINT if inside else ui._WHITE)
                px = round(radius * 396/480)
                np.testing.assert_array_equal(canvas[271, 372-px], ui._WHITE)
                for i, x in enumerate((76, 198, 320)):
                    np.testing.assert_array_equal(canvas[516, x], ui._MINT if i == active else ui._PANEL)

    def test_waiting_preserves_video_without_old_metrics_or_authorization(self):
        obs = Observation(palm=(319.5, 239.5), distance_px=0., palm_depth_mm=433., valid=True)
        sample = Sample(self.sample.frame, obs, 1)
        for phase in ("waiting", "depth"):
            with patch.object(ui, "_label") as label:
                self.show("ready")
                self.down()
                label.reset_mock()
                self.view.show(sample, phase, 0, .5, "T1")
                self.up()
                self.assertIsNone(self.view.poll())
                labels = [c.args[1] for c in label.call_args_list]
                self.assertEqual(labels.count("--"), 2)
                self.assertNotIn("NEXT", labels)
                canvas = cv2.imshow.call_args.args[1]
                self.assertEqual(canvas[271, 240, 2], 217)
                self.assertEqual(canvas[271, 372, 2], 0)

    def test_overlay_real_measurement_and_preview_preserve_source(self):
        source = self.sample.frame.bgr.copy()
        obs = Observation(palm=(325., 240.), distance_px=5.5, palm_depth_mm=433., valid=True)
        sample = Sample(self.sample.frame, obs, 1)
        with ui.GameView(False) as preview, patch.object(cv2, "putText", wraps=cv2.putText) as put:
            preview.show(sample, "align", 3, .5, "T1")
        labels = [call.args[1] for call in put.call_args_list]
        for label in ("CAMERA ONLY", "03", "T1", "5.5 px", "433 mm"):
            self.assertIn(label, labels)
        self.assertNotIn("NEXT", labels)
        np.testing.assert_array_equal(self.sample.frame.bgr, source)

    def test_english_fallback_without_fonts_still_explains_alignment(self):
        with patch("bayhack.rehab_guide._caption", return_value=None), \
                patch.object(cv2, "putText", wraps=cv2.putText) as put:
            self.show("align")
            labels = [call.args[1] for call in put.call_args_list]
            self.assertIn("Align your palm with the center", labels)
            self.assertTrue(any("Depth is optional" in text for text in labels))
            self.assertTrue(any("Instant" in text for text in labels))

    def test_difficulty_buttons_and_digits_are_limited_to_the_visible_alignment_stage(self):
        self.view.show(self.sample, "align", 0, 0., "")
        cv2.waitKey.return_value = ord("1")
        self.assertIsNone(self.view.poll())  # Ignore queued key until first paint.
        for key, x, name in (("1", 76, "instant"), ("2", 198, "easy"), ("3", 320, "standard")):
            cv2.waitKey.return_value = ord(key)
            self.assertEqual(self.view.poll(), ("difficulty", name))
            cv2.waitKey.return_value = -1
            self.down(x)
            self.up(x)
            self.assertEqual(self.view.poll(), ("difficulty", name))
            self.assertIsNone(self.view.poll())
        self.down(76)
        self.up(320)
        self.assertIsNone(self.view.poll())
        for phase in ("check", "moving", "ready", "waiting", "depth", "clear", "complete", "offline"):
            self.show(phase)
            self.down(76)
            self.up(76)
            cv2.waitKey.return_value = ord("1")
            self.assertIsNone(self.view.poll())
            cv2.waitKey.return_value = -1

    def test_difficulty_click_cannot_become_a_move_or_survive_a_rule_change(self):
        self.show("align")
        self.down(76)
        self.show("ready")
        self.up()
        self.assertIsNone(self.view.poll())
        self.show("align")
        self.down(76)
        self.up(76)
        self.view.show(self.sample, "align", 0, 0., "A", PRESETS["standard"])
        self.assertIsNone(self.view.poll())

    def test_next_only_in_ready_after_paint_and_one_per_confirmation(self):
        for phase in ("check", "clear", "moving", "align", "offline", "level", "point", "complete", "depth"):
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
