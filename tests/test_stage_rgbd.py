"""The stage can keep fresh color without weakening the calibration reader."""
from contextlib import nullcontext
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from bayhack import rgbd


class StageRgbdTests(unittest.TestCase):
    def setUp(self):
        self.pipeline = Mock()
        self.sdk = Mock()
        self.config = self.sdk.Config.return_value
        self.modes = self.sdk.OBFrameAggregateOutputMode
        self.align = self.sdk.AlignFilter.return_value.process
        self.align.side_effect = lambda pair: pair
        self.decoder = Mock(interframe=False)
        self.image = np.zeros((24, 32, 3), dtype=np.uint8)
        self.decoder.decode.side_effect = lambda color: [(color.get_timestamp_us(), self.image)]
        self.now = 10.
        self.clock = SimpleNamespace(monotonic=lambda: self.now, time=lambda: 1000. + self.now)
        patches = patch.multiple(
            rgbd, time=self.clock, open_pipeline=Mock(return_value=nullcontext((self.sdk, self.pipeline))),
            rgbd_profiles=Mock(return_value=(Mock(), Mock())), ColorDecoder=Mock(return_value=self.decoder),
            Camera=Mock(from_profile=Mock(return_value=rgbd.Camera(32, 24, np.eye(3), np.zeros(5)))),
        )
        patches.start()
        self.addCleanup(patches.stop)

    def pair(self, stamp, mm=None, *, offset=0, age=0.):
        pair = Mock()
        pair.as_frame_set.return_value = pair
        color = pair.get_color_frame.return_value
        color.get_timestamp_us.return_value = stamp
        color.get_system_timestamp_us.return_value = round((self.clock.time()-age)*1e6)
        if mm is None:
            pair.get_depth_frame.return_value = None
        else:
            depth = pair.get_depth_frame.return_value
            depth.get_timestamp_us.return_value = stamp + offset
            depth.get_width.return_value = 32
            depth.get_height.return_value = 24
            depth.get_format.return_value.name = "Y16"
            depth.get_depth_scale.return_value = 1.
            depth.get_data.return_value = np.full((24, 32), mm, dtype=np.uint16)
        return pair

    def test_strict_by_default_even_if_sdk_delivers_incomplete_frames(self):
        self.pipeline.wait_for_frames.side_effect = [self.pair(100000), self.pair(135000, 710, offset=25001),
                                                     self.pair(170000, 770), self.pair(205000, 780)]
        self.align.side_effect = [None, self.pair(205000, 780)]
        with rgbd.RgbdCamera() as camera:
            self.config.set_frame_aggregate_output_mode.assert_called_once_with(self.modes.FULL_FRAME_REQUIRE)
            for _ in range(3):
                self.assertIsNone(camera.read())
            np.testing.assert_allclose(camera.read().depth_m, .78)
        self.pipeline.enable_frame_sync.assert_called_once()
        self.pipeline.stop.assert_called_once()
        with self.assertRaises(ValueError):
            rgbd.RgbdCamera(preview="False")

    def test_only_explicit_preview_can_skip_depth(self):
        for args in (dict(color_only=True), dict(preview=False, color_only=True),
                     dict(preview=1, color_only=True), dict(preview=True, color_only="False")):
            with self.subTest(args=args), self.assertRaises(ValueError):
                rgbd.RgbdCamera(**args)
        rgbd.open_pipeline.assert_not_called()

    def test_single_stream_preview_never_needs_depth_profiles_alignment_or_sync(self):
        first = self.pair(100000)
        self.pipeline.wait_for_frames.side_effect = [first, self.pair(100000), self.pair(135000, age=.3)]
        profile = Mock()
        with patch.object(rgbd, "color_profiles", return_value=[profile, Mock()]) as colors, \
                rgbd.RgbdCamera(preview=True, color_only=True) as camera:
            colors.assert_called_once_with(self.sdk, self.pipeline, self.pipeline.get_device().get_device_info())
            rgbd.rgbd_profiles.assert_not_called()
            self.config.enable_stream.assert_called_once_with(profile)
            self.config.set_frame_aggregate_output_mode.assert_not_called()
            self.pipeline.enable_frame_sync.assert_not_called()
            self.pipeline.disable_frame_sync.assert_not_called()
            self.sdk.AlignFilter.assert_not_called()
            self.assertIsNone(camera.profile["depth"])
            self.assertIsNone(camera.profile["d2c"])
            packet = camera.read()
            self.assertEqual(packet.device_us, 100000)
            self.assertIs(packet.bgr, self.image)
            self.assertIsNone(packet.depth_m)
            first.get_depth_frame.assert_not_called()
            self.assertIsNone(camera.read())
            self.assertIsNone(camera.read())
        self.pipeline.stop.assert_called_once()

    def test_missing_skewed_or_repeated_depth_returns_only_color_then_recovers(self):
        pairs = [self.pair(100000, 730, offset=25000), self.pair(135000, 900, offset=-10000),
                 self.pair(170000), self.pair(205000, 800, offset=-25001), self.pair(240000, 830)]
        self.pipeline.wait_for_frames.side_effect = pairs
        with rgbd.RgbdCamera(preview=True) as camera:
            self.config.set_frame_aggregate_output_mode.assert_called_once_with(self.modes.COLOR_FRAME_REQUIRE)
            self.pipeline.enable_frame_sync.assert_called_once()
            self.pipeline.disable_frame_sync.assert_not_called()
            np.testing.assert_allclose(camera.read().depth_m, .73)
            for stamp in (135000, 170000, 205000):
                frame = camera.read()
                self.assertEqual(frame.device_us, stamp)
                self.assertIs(frame.bgr, self.image)
                self.assertIsNone(frame.depth_m)
            np.testing.assert_allclose(camera.read().depth_m, .83)
        self.assertEqual(self.align.call_count, 2)
        self.pipeline.stop.assert_called_once()

    def test_d2c_missing_or_previous_output_does_not_replace_current_depth(self):
        good = self.pair(100000, 700)
        self.pipeline.wait_for_frames.side_effect = [good] + [self.pair(i, 810) for i in (135000, 170000, 205000)]
        self.align.side_effect = [good, None, self.pair(170000), good]
        with rgbd.RgbdCamera(preview=True) as camera:
            np.testing.assert_allclose(camera.read().depth_m, .7)
            for _ in range(3):
                self.assertIsNone(camera.read().depth_m)

    def test_delayed_h264_preserves_source_arrival_and_never_uses_next_packets_depth(self):
        self.decoder.interframe = True
        self.decoder.decode.side_effect = [[], [(100000, self.image)], [(135000, self.image)]]
        self.pipeline.wait_for_frames.side_effect = [self.pair(100000), self.pair(135000, 810), self.pair(170000)]
        with rgbd.RgbdCamera(preview=True) as camera:
            self.assertIsNone(camera.read())
            self.now += .035
            color = camera.read()
            self.assertEqual((color.device_us, color.received_at, color.depth_m), (100000, 10., None))
            self.now += .035
            paired = camera.read()
            self.assertEqual((paired.device_us, paired.received_at), (135000, 10.035))
            np.testing.assert_allclose(paired.depth_m, .81)
        self.assertEqual(self.decoder.decode.call_count, 3)

    def test_preview_still_drops_missing_duplicate_stale_and_slow_frames(self):
        def delayed(pair):
            self.now += .2
            return pair
        self.align.side_effect = delayed
        self.pipeline.wait_for_frames.side_effect = [None, self.pair(100000), self.pair(100000),
                                                     self.pair(135000, age=.25), self.pair(170000, 740)]
        with rgbd.RgbdCamera(preview=True) as camera:
            self.assertIsNone(camera.read())
            self.assertIsNotNone(camera.read())
            for _ in range(3):
                self.assertIsNone(camera.read())

    def test_nonconsecutive_duplicate_pts_cannot_refresh_an_old_preview_packet(self):
        self.decoder.interframe = True
        self.decoder.decode.side_effect = [[], [], [(100000, self.image)]]
        self.pipeline.wait_for_frames.side_effect = [self.pair(100000), self.pair(135000), self.pair(100000, 850)]
        with rgbd.RgbdCamera(preview=True) as camera:
            self.assertIsNone(camera.read())
            self.assertIsNone(camera.read())
            self.now += .05
            packet = camera.read()
            self.assertEqual(packet.received_at, 10.)
            self.assertIsNone(packet.depth_m)
        self.align.assert_not_called()

    def test_malformed_images_and_processing_errors_are_not_silently_ignored(self):
        bad = self.pair(135000, 800)
        bad.get_depth_frame.return_value.get_width.return_value = 16
        self.pipeline.wait_for_frames.side_effect = [self.pair(100000), bad, self.pair(170000, 700)]
        self.align.side_effect = [bad, RuntimeError("SDK error")]
        with rgbd.RgbdCamera(preview=True) as camera:
            self.image = np.zeros((24, 32), np.uint8)
            with self.assertRaisesRegex(ValueError, "预览彩色图"):
                camera.read()
            self.image = np.zeros((24, 32, 3), np.uint8)
            with self.assertRaisesRegex(ValueError, "D2C"):
                camera.read()
            with self.assertRaisesRegex(RuntimeError, "SDK error"):
                camera.read()
