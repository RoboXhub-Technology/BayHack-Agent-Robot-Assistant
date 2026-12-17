import contextlib
import io
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from bayhack.__main__ import main
from bayhack.orbbec import orbbec_frame


class OrbbecTests(unittest.TestCase):
    def setUp(self):
        self.pipeline = Mock()
        self.context = Mock()
        self.context.query_devices.return_value.get_count.return_value = 1
        self.sdk = SimpleNamespace(
            Context=Mock(return_value=self.context), Pipeline=Mock(return_value=self.pipeline),
            Config=Mock(), OBSensorType=SimpleNamespace(COLOR_SENSOR=object()),
            OBUvcBackendType=SimpleNamespace(LIBUVC=object()),
            OBLogLevel=SimpleNamespace(WARNING=object(), NONE=object()), OBError=RuntimeError,
        )
        modules = patch.dict(sys.modules, {"pyorbbecsdk": self.sdk})
        modules.start()
        self.addCleanup(modules.stop)

    def test_sdk_color_frame_saved_as_bgr(self):
        # A red MJPG frame gives a red PNG after capture and color conversion.
        original = np.full((48, 64, 3), (0, 0, 255), dtype=np.uint8)
        _, jpeg = cv2.imencode(".jpg", original)
        color = Mock()
        color.get_format.return_value.name = "MJPG"
        color.get_width.return_value = 64
        color.get_height.return_value = 48
        color.get_data.return_value = jpeg
        self.pipeline.wait_for_frames.return_value.get_color_frame.return_value = color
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
        self.context.set_uvc_backend_type.assert_called_once_with(self.sdk.OBUvcBackendType.LIBUVC)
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
