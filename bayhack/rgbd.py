"""Gemini RGB-D frames aligned to the native color image, in meters."""
from dataclasses import dataclass
import time

import cv2
import numpy as np

from .orbbec import frame_to_bgr, open_usb_pipeline


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    matrix: np.ndarray
    distortion: np.ndarray

    @classmethod
    def from_profile(cls, profile):
        i = profile.get_intrinsic()
        matrix = np.array(((i.fx, 0, i.cx), (0, i.fy, i.cy), (0, 0, 1)), dtype=float)
        d = profile.get_distortion()
        name = d.model.name
        if name == "NONE":
            coeff = np.zeros(5)
        elif name in ("BROWN_CONRADY", "BROWN_CONRADY_K6"):
            coeff = [d.k1, d.k2, d.p1, d.p2, d.k3]
            if name == "BROWN_CONRADY_K6":
                coeff.extend((d.k4, d.k5, d.k6))
        else:
            raise ValueError(f"彩色流畸变模型 {name} 需要 SDK 矫正后再采样")
        if not np.isfinite(matrix).all() or min(i.fx, i.fy) <= 0 or not np.isfinite(coeff).all():
            raise ValueError("彩色相机内参无效")
        return cls(profile.get_width(), profile.get_height(), matrix, np.asarray(coeff, dtype=float))

    def point(self, xy, depth_m, *, radius=3):
        if depth_m.shape != (self.height, self.width):
            raise ValueError("深度图须与彩色图同尺寸并对齐")
        x, y = map(float, xy)
        if not np.isfinite((x, y)).all() or not (0 <= x < self.width and 0 <= y < self.height):
            return None
        u, v = min(round(x), self.width - 1), min(round(y), self.height - 1)
        patch = depth_m[max(0, v-radius):v+radius+1, max(0, u-radius):u+radius+1]
        samples = patch[np.isfinite(patch) & (patch > 0) & (patch < 5)]
        if len(samples) < max(5, (patch.size + 1) // 2):
            return None
        lo, z, hi = np.percentile(samples, (10, 50, 90))
        center = depth_m[v, u]
        # Reject the mixed foreground/background samples common at soft finger edges.
        if not np.isfinite(center) or center <= 0 or hi - lo > 0.015 or abs(center - z) > 0.010:
            return None
        return self.ray((x, y)) * z

    def ray(self, xy):
        point = np.asarray(xy, dtype=float).reshape(1, 1, 2)
        ray = cv2.undistortPoints(point, self.matrix, self.distortion)[0, 0]
        return np.array((ray[0], ray[1], 1.0))

    def project(self, point):
        point = np.asarray(point, dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all() or point[2] <= 0:
            return None
        pixel, _ = cv2.projectPoints(point.reshape(1, 3), np.zeros(3), np.zeros(3),
                                     self.matrix, self.distortion)
        return tuple(pixel[0, 0])


@dataclass(frozen=True)
class Frame:
    bgr: np.ndarray
    depth_m: np.ndarray
    device_us: int
    received_at: float
    host_epoch_s: float | None


class RgbdCamera:
    def __enter__(self):
        try:
            import pyorbbecsdk as sdk
        except ImportError as error:
            raise ValueError("请使用装有 pyorbbecsdk2 的 Gemini Python 环境") from error
        self.sdk = sdk
        self.context, self.pipeline = open_usb_pipeline(sdk)
        self.last_us = -1
        color_list = self.pipeline.get_stream_profile_list(sdk.OBSensorType.COLOR_SENSOR)
        depth_list = self.pipeline.get_stream_profile_list(sdk.OBSensorType.DEPTH_SENSOR)
        color = color_list.get_default_video_stream_profile()
        depth = depth_list.get_default_video_stream_profile()
        if depth.get_fps() != color.get_fps():
            depth = depth_list.get_video_stream_profile(depth.get_width(), depth.get_height(),
                                                        depth.get_format(), color.get_fps())
        self.camera = Camera.from_profile(color)
        info = self.pipeline.get_device().get_device_info()
        self.profile = {"serial": info.get_serial_number(), "firmware": info.get_firmware_version(),
                        "d2c": "software", "color": self._stream_info(color), "depth": self._stream_info(depth),
                        "K": self.camera.matrix.tolist(), "distortion": self.camera.distortion.tolist()}
        config = sdk.Config()
        config.enable_stream(color)
        config.enable_stream(depth)
        self.aligner = sdk.AlignFilter(sdk.OBStreamType.COLOR_STREAM)
        self.pipeline.start(config)
        try:
            self.pipeline.enable_frame_sync()
        except BaseException:
            self.pipeline.stop()
            raise
        return self

    @staticmethod
    def _stream_info(stream):
        return [stream.get_width(), stream.get_height(), stream.get_fps(), stream.get_format().name]

    def __exit__(self, *_):
        self.pipeline.stop()

    def read(self):
        pair = self.pipeline.wait_for_frames(200)
        if not pair:
            return None
        color, depth = pair.get_color_frame(), pair.get_depth_frame()
        if not color or not depth:
            return None
        received_at = time.monotonic()
        stamp = color.get_timestamp_us()
        if stamp <= self.last_us or abs(stamp - depth.get_timestamp_us()) > 25_000:
            return None
        self.last_us = stamp
        host_stamp = color.get_system_timestamp_us() * 1e-6
        host_epoch = host_stamp if abs(time.time() - host_stamp) < 60 else None
        if host_epoch is not None and abs(time.time() - host_epoch) > 0.15:
            return None
        aligned = self.aligner.process(pair)
        if not aligned:
            return None
        aligned = aligned.as_frame_set()
        color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
        if not color or not depth:
            return None
        image = frame_to_bgr(color)
        shape = (self.camera.height, self.camera.width)
        if image.shape[:2] != shape or (depth.get_height(), depth.get_width()) != shape:
            raise ValueError("D2C 的图像尺寸与彩色内参不符")
        if depth.get_format().name not in ("Y16", "Z16"):
            raise ValueError("对齐后的深度流须为 16 位深度")
        scale = depth.get_depth_scale() * 0.001
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("Gemini 深度比例无效")
        meters = np.frombuffer(depth.get_data(), dtype=np.uint16).reshape(shape).astype(np.float32) * scale
        return Frame(image, meters, stamp, received_at, host_epoch)
