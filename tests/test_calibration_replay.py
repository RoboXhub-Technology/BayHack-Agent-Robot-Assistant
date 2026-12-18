import json
from pathlib import Path
import stat
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from bayhack.calibration_replay import Replay, ReplayFrame
from bayhack.rgbd import Camera


class ReplayTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name).resolve() / "frames.json"
        (self.path.parent / "rgb").mkdir()
        self.bgr = np.full((48, 64, 3), [10, 70, 190], dtype=np.uint8)
        self.mm = np.full((48, 64), 765, dtype=np.uint16)
        self.mm[0, 0] = 0
        self.png("rgb/彩色.png", self.bgr)
        self.png("depth.png", self.mm)
        self.camera = dict(serial="virtual", firmware="example", d2c="software",
                           color=[64, 48, 30, "MJPG"], depth=[32, 24, 30, "Y16"],
                           K=[[60, 0, 32], [0, 60, 24], [0, 0, 1]], distortion=[0] * 5)
        tf = np.eye(4)
        tf[:3, 3] = [.3, -.15, .12]
        self.row = dict(rgb="rgb/彩色.png", depth="depth.png", timestamp_us=1_000_000,
                        pose_timestamp_ns=1_001_000_000, base_from_tool=tf.tolist(), gripper_rad=-.473)
        self.data = dict(schema=1, synthetic=True, width=64, height=48, camera=self.camera, frames=[self.row])

    def png(self, name, image):
        ok, data = cv2.imencode(".png", image)
        self.assertTrue(ok)
        (self.path.parent / name).write_bytes(data.tobytes())

    def replay(self, **changes):
        self.path.write_text(json.dumps({**self.data, **changes}, ensure_ascii=False), encoding="utf-8")
        return Replay(self.path)

    def test_reads_one_pair_at_a_time_keeps_native_profile_and_uses_recorded_time(self):
        later = dict(self.row, rgb="next.png", timestamp_us=1_050_000, pose_timestamp_ns=1_051_000_000)
        with patch("socket.socket.connect", side_effect=AssertionError), \
                patch("bayhack.rgbd.open_pipeline", side_effect=AssertionError), \
                patch("cv2.imdecode", wraps=cv2.imdecode) as decode:
            replay = self.replay(frames=[self.row, later])
            decode.assert_not_called()
            self.assertTrue(replay.synthetic)
            self.assertEqual(self.camera, replay.profile)
            self.assertIsInstance(replay.camera, Camera)
            first = replay.read()
            self.assertIsInstance(first, ReplayFrame)
            self.assertEqual(decode.call_count, 2)
            self.assertEqual(first.bgr.dtype, np.uint8)
            np.testing.assert_array_equal(first.bgr, self.bgr)
            self.assertEqual(first.depth_m.dtype, np.float32)
            np.testing.assert_allclose(first.depth_m, self.mm / 1000)
            np.testing.assert_allclose(replay.camera.point((32, 24), first.depth_m), [0, 0, .765])
            np.testing.assert_array_equal(first.transform, self.row["base_from_tool"])
            self.assertEqual((first.timestamp, first.stamp_ns, first.gripper), (1., 1_001_000_000, -.473))
            self.png("next.png", self.bgr)
            self.assertEqual(replay.read().timestamp, 1.05)
            self.assertIsNone(replay.read())
            self.assertIsNone(replay.read())
            self.assertEqual(decode.call_count, 4)

    def test_capture_time_boundary_and_non_synthetic_metadata(self):
        row = dict(self.row, pose_timestamp_ns=850_000_000)
        replay = self.replay(synthetic=False, camera=dict(self.camera, distortion=[0.] * 8), frames=[row])
        self.assertFalse(replay.synthetic)
        self.assertEqual(replay.read().stamp_ns, 850_000_000)

    def test_rejects_bad_metadata_and_missing_or_conflicting_provenance(self):
        for change in (dict(schema=True), dict(schema=2), dict(width=4097), dict(height=0), dict(height=True),
                       dict(width=4096, height=4096), dict(frames=[]), dict(frames={}), dict(synthetic=1),
                       dict(camera=dict(self.camera, synthetic=False)), dict(camera=None)):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "清单"):
                self.replay(**change)
        del self.data["synthetic"]
        with self.assertRaisesRegex(ValueError, "synthetic"):
            self.replay()

    def test_rejects_malformed_manifest_and_duplicate_keys(self):
        for source in (b"", b"not-json", b"[]", b'{"camera":1,"camera":2}', b"\x80\x05pickle"):
            self.path.write_bytes(source)
            with self.subTest(source=source), self.assertRaisesRegex(ValueError, "清单"):
                Replay(self.path)

    def test_rejects_invalid_intrinsics(self):
        for props in (dict(serial=""), dict(color=[640, 480, 15, "MJPG"]), dict(K=[[1]]),
                      dict(K=[[True, 0, 5], [0, 2, 4], [0, 0, 1]]),
                      dict(K=[[0, 0, 5], [0, 2, 4], [0, 0, 1]]),
                      dict(K=[[5, 0, 128], [0, 2, 4], [0, 0, 1]]),
                      dict(distortion=[float("nan")] * 5), dict(distortion=["0"] * 8), dict(distortion=[])):
            with self.subTest(props=props), self.assertRaisesRegex(ValueError, "清单"):
                self.replay(camera=dict(self.camera, **props))

    def test_rejects_out_of_order_or_unsynchronized_feedback_without_skipping(self):
        valid = dict(self.row, timestamp_us=1_050_000, pose_timestamp_ns=1_050_000_000)
        for change in (dict(timestamp_us=1_000_000), dict(timestamp_us=990_000),
                       dict(pose_timestamp_ns=1_001_000_000), dict(pose_timestamp_ns=1_000_000_000),
                       dict(timestamp_us=1_050_000.), dict(timestamp_us=True), dict(pose_timestamp_ns=False),
                       dict(pose_timestamp_ns=1_200_000_001), dict(timestamp_us=1_300_000)):
            with self.subTest(change=change):
                replay = self.replay(frames=[self.row, dict(valid, **change), valid])
                replay.read()
                for _ in range(2):
                    with self.assertRaisesRegex(ValueError, "第 2 帧"):
                        replay.read()

    def test_rejects_bad_measurements(self):
        for change in (dict(base_from_tool=np.diag([-1, 1, 1, 1]).tolist()),
                       dict(base_from_tool=np.diag([1, 1, 1, 0]).tolist()),
                       dict(base_from_tool=np.diag([float("inf"), 1, 1, 1]).tolist()),
                       dict(base_from_tool=np.eye(4).astype(str).tolist()),
                       dict(gripper_rad=-.501), dict(gripper_rad=5.1), dict(gripper_rad=True)):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "第 1 帧"):
                self.replay(frames=[dict(self.row, **change)]).read()

    def test_rejects_absolute_escaped_or_remote_images_before_decoding(self):
        for name in ("../outside.png", "rgb/../../a.png", "C:/file.png", "rgb/./file.png", "/x.png",
                     "//server/share.png", r"..\x.png", "https://example.com/image.png", "frame.npy"):
            with self.subTest(name=name), patch("cv2.imdecode", side_effect=AssertionError), \
                    self.assertRaisesRegex(ValueError, "路径"):
                self.replay(frames=[dict(self.row, rgb=name)]).read()

    def test_rejects_linked_images_and_nested_junctions(self):
        lstat = Path.lstat
        for link, mode, attrs in (("rgb", stat.S_IFDIR, stat.FILE_ATTRIBUTE_REPARSE_POINT),
                                  ("depth.png", stat.S_IFLNK, 0)):
            def metadata(item):
                if item.name == link:
                    return SimpleNamespace(st_mode=mode, st_file_attributes=attrs)
                return lstat(item)

            with self.subTest(link=link), patch.object(Path, "lstat", metadata), \
                    self.assertRaisesRegex(ValueError, "链接"):
                self.replay().read()

    def test_size_and_png_pixel_types_checked_before_decoding(self):
        for image in (self.mm, self.mm.astype(np.uint8), self.bgr.astype(np.uint16), self.bgr[:, :-1]):
            self.png(self.row["rgb"], image)
            with patch("cv2.imdecode", side_effect=AssertionError), self.assertRaisesRegex(ValueError, "PNG"):
                self.replay().read()
        self.png(self.row["rgb"], self.bgr)
        for image in (self.bgr, self.mm.astype(np.uint8), self.mm[:-1, :]):
            self.png(self.row["depth"], image)
            with self.assertRaisesRegex(ValueError, "PNG"):
                self.replay().read()
        (self.path.parent / "depth.png").write_bytes(b"not a PNG")
        with self.assertRaisesRegex(ValueError, "PNG"):
            self.replay().read()
