import contextlib
import io
import json
import sys
import tempfile
import time
from ipaddress import IPv4Address
from pathlib import Path
from queue import Empty, Queue
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from bayhack.__main__ import main
from bayhack.orbbec import FEMTO_MEGA_PID, open_pipeline, orbbec_frame
from bayhack.rgbd import LatestRgbdFrames, RgbdCamera, rgbd_profiles


def video_profile(width, height, fps, fmt):
    profile = Mock()
    profile.get_width.return_value = width
    profile.get_height.return_value = height
    profile.get_fps.return_value = fps
    profile.get_format.return_value.name = fmt
    profile.get_intrinsic.return_value = SimpleNamespace(fx=50, fy=50, cx=width/2, cy=height/2)
    profile.get_distortion.return_value.model.name = "NONE"
    profile.as_video_stream_profile.return_value = profile
    return profile


def profile_list(*profiles):
    mocked = Mock()
    mocked.get_default_video_stream_profile.return_value = profiles[0]
    mocked.get_count.return_value = len(profiles)
    mocked.get_stream_profile_by_index.side_effect = profiles.__getitem__
    return mocked


def frameset(stamp, distance=None, *, depth_stamp=None):
    image = np.full((48, 64, 3), (0, 0, 255), dtype=np.uint8)
    depth = None
    if distance is not None:
        depth = Mock()
        depth.get_timestamp_us.return_value = stamp if depth_stamp is None else depth_stamp
        depth.get_width.return_value = 64
        depth.get_height.return_value = 48
        depth.get_format.return_value.name = "Y16"
        depth.get_depth_scale.return_value = 1.
        depth.get_data.return_value = np.full((48, 64), distance, dtype=np.uint16)
    color = Mock()
    color.get_timestamp_us.return_value = stamp
    color.get_system_timestamp_us.side_effect = lambda: int(time.time() * 1_000_000)
    color.get_width.return_value = 64
    color.get_height.return_value = 48
    color.get_format.return_value.name = "MJPG"
    color.get_data.return_value = cv2.imencode(".jpg", image)[1]
    pair = Mock()
    pair.get_color_frame.return_value = color
    pair.get_depth_frame.return_value = depth
    pair.as_frame_set.return_value = pair
    return pair, image


class LatestRgbdFramesTests(unittest.TestCase):
    def test_consumes_frames_while_the_caller_is_paused(self):
        frames = Queue()

        def capture():
            try:
                return frames.get(timeout=.01)
            except Empty:
                return None

        with LatestRgbdFrames(capture) as reader:
            first = SimpleNamespace(received_at=time.monotonic())
            frames.put(first)
            latest = SimpleNamespace(received_at=time.monotonic())
            frames.put(latest)
            with reader.ready:
                self.assertTrue(reader.ready.wait_for(lambda: reader.latest is latest, timeout=1))
            self.assertIs(reader.read(), latest)
            reader.discard()
            frames.put(latest)
            self.assertIsNone(reader.read())

    def test_camera_error_reaches_the_caller(self):
        with LatestRgbdFrames(Mock(side_effect=ValueError("camera disconnected"))) as reader:
            for _ in range(10):
                try:
                    reader.read()
                except ValueError as error:
                    self.assertEqual(str(error), "camera disconnected")
                    return
            self.fail("camera error was not forwarded")


class OrbbecTests(unittest.TestCase):
    def setUp(self):
        self.pipeline = Mock()
        self.context = Mock()
        self.context.query_devices.return_value.get_count.return_value = 1
        self.sdk = SimpleNamespace(
            Context=Mock(return_value=self.context), Pipeline=Mock(return_value=self.pipeline),
            Config=Mock(), OBSensorType=SimpleNamespace(COLOR_SENSOR=object(), DEPTH_SENSOR=object()),
            OBUvcBackendType=SimpleNamespace(AUTO=object()),
            OBFrameAggregateOutputMode=SimpleNamespace(COLOR_FRAME_REQUIRE=object(), FULL_FRAME_REQUIRE=object()),
            OBStreamType=SimpleNamespace(COLOR_STREAM=object()), AlignFilter=Mock(),
            OBLogLevel=SimpleNamespace(WARNING=object(), NONE=object()), OBError=RuntimeError,
        )
        self.sdk.AlignFilter.return_value.process.side_effect = lambda pair: pair
        self.info = self.pipeline.get_device.return_value.get_device_info.return_value
        self.info.get_name.return_value = "Gemini 336L"
        self.info.get_pid.return_value = 0x0807
        self.info.get_serial_number.return_value = "example-camera"
        self.info.get_firmware_version.return_value = "example-firmware"
        self.pipeline.get_stream_profile_list.return_value = profile_list(video_profile(64, 48, 30, "MJPG"))
        modules = patch.dict(sys.modules, {"pyorbbecsdk": self.sdk})
        modules.start()
        self.addCleanup(modules.stop)

    def test_sdk_color_frame_saved_as_bgr(self):
        # A red MJPG frame gives a red PNG after capture and color conversion.
        pair, original = frameset(1)
        self.pipeline.wait_for_frames.return_value = pair
        output_json = io.StringIO()
        fake_sys = SimpleNamespace(platform="linux", stderr=io.StringIO(), stdout=output_json)
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(output_json), patch(
                "bayhack.orbbec.sys", fake_sys):
            output = str(Path(folder) / "rgb.png")
            self.assertEqual(main(["capture", "--orbbec", "--out", output]), 0)
            image = cv2.imdecode(np.fromfile(output, dtype=np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(image.shape, original.shape)
            self.assertGreater(int(image[0, 0, 2]), 240)
            self.assertLess(int(image[0, 0, 0]), 10)
        self.context.set_uvc_backend_type.assert_called_once_with(self.sdk.OBUvcBackendType.AUTO)
        self.pipeline.get_stream_profile_list.assert_called_once_with(self.sdk.OBSensorType.COLOR_SENSOR)
        self.assertEqual(self.pipeline.wait_for_frames.call_count, 5)
        self.pipeline.stop.assert_called_once()

    def test_no_color_frame_releases_pipeline(self):
        self.pipeline.wait_for_frames.return_value = None
        with self.assertRaisesRegex(ValueError, "彩色帧等待超时"):
            orbbec_frame()
        self.pipeline.stop.assert_called_once()

    def test_missing_sdk_is_an_actionable_error(self):
        with patch.dict(sys.modules, {"pyorbbecsdk": None}), self.assertRaisesRegex(ValueError, "pyorbbecsdk2"):
            orbbec_frame()

    def test_selects_usb_camera_by_serial(self):
        devices = self.context.query_devices.return_value
        devices.get_count.return_value = 2
        with open_pipeline(serial="femto-serial"):
            pass
        devices.get_device_by_serial_number.assert_called_once_with("femto-serial")
        devices.get_device_by_index.assert_not_called()

    def test_femto_mega_prefers_live_rgbd_profiles_over_4k(self):
        self.info.get_pid.return_value = FEMTO_MEGA_PID
        selected = video_profile(1280, 720, 30, "MJPG")
        colors = profile_list(video_profile(3840, 2160, 25, "H264"), selected)
        depth = video_profile(640, 576, 30, "Y16")
        self.pipeline.get_stream_profile_list.side_effect = [colors, profile_list(depth)]
        self.assertEqual(rgbd_profiles(self.sdk, self.pipeline, self.info), (selected, depth))

    def test_rgbd_cli_uses_explicit_network_camera(self):
        self.info.get_name.return_value = "Femto Mega"
        self.info.get_pid.return_value = FEMTO_MEGA_PID
        self.pipeline.get_stream_profile_list.side_effect = [self.pipeline.get_stream_profile_list.return_value,
                                                             profile_list(video_profile(64, 48, 30, "Y16"))]
        self.pipeline.wait_for_frames.return_value = frameset(25_000, 750)[0]
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.assertEqual(main(["rgbd-check", "--orbbec-ip", "192.168.1.10"]), 0)
        self.context.create_net_device.assert_called_once_with("192.168.1.10", 8090)
        self.context.query_devices.assert_not_called()
        report = json.loads(output.getvalue())
        self.assertEqual(report["device"], "Femto Mega")
        self.assertEqual(report["depth_median_mm"], 750.)
        self.assertEqual(report["depth_valid_percent"], 100.)
        self.pipeline.stop.assert_called_once()

    @patch("bayhack.rgbd.ColorDecoder")
    def test_delayed_color_uses_only_matching_depth(self, color_decoder):
        color_list = profile_list(video_profile(64, 48, 25, "H264"))
        self.pipeline.get_stream_profile_list.side_effect = [color_list, profile_list(video_profile(64, 48, 30, "Y16"))]
        first, image = frameset(100_000, 900)
        missing_depth, _ = frameset(140_000)
        wrong_depth, _ = frameset(180_000, 1500, depth_stamp=220_000)
        decoder = color_decoder.return_value
        decoder.interframe = True
        decoder.decode.side_effect = [[], [(100_000, image)], [(180_000, image)]]
        self.pipeline.wait_for_frames.side_effect = [first, missing_depth, wrong_depth]
        with RgbdCamera(ip=IPv4Address("192.168.1.10")) as camera:
            self.assertIsNone(camera.read())
            frame = camera.read()
            self.assertEqual(frame.device_us, 100_000)
            np.testing.assert_allclose(frame.depth_m, .9)
            self.assertIsNone(camera.read())
        self.sdk.AlignFilter.return_value.process.assert_called_once_with(first)
        self.sdk.Config.return_value.set_frame_aggregate_output_mode.assert_called_once_with(
            self.sdk.OBFrameAggregateOutputMode.COLOR_FRAME_REQUIRE)
