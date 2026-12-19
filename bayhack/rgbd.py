"""Capture Orbbec RGB-D frames aligned to the native color image, in meters."""
from collections import OrderedDict
from contextlib import ExitStack
from dataclasses import dataclass
from threading import Condition, Event, Thread
import time

import cv2
import numpy as np

from .orbbec import VIDEO_CODECS, ColorDecoder, color_profiles, open_pipeline, sdk_to_stderr, stream_info, video_profiles

DEPTH_FORMATS = {"Y16", "Z16"}
MAX_SKEW_US = 25_000
MAX_FRAME_AGE_S = 0.15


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
    depth_m: np.ndarray | None  # None only for explicit color-preview fallback.
    device_us: int
    received_at: float
    host_epoch_s: float | None


class LatestRgbdFrames:
    """Drain the SDK on one thread while the caller waits on robot services."""
    def __init__(self, source, *, stop=None):
        self.source = source
        self.ready = Condition()
        self.stop = stop if stop is not None else Event()
        self.latest = None
        self.failure = None
        self.accept_after = 0.0

    def __enter__(self):
        self.thread = Thread(target=self._capture, name="bayhack-rgbd")
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.stop.set()
        self.thread.join()

    def _capture(self):
        try:
            while not self.stop.is_set():
                frame = self.source()
                if frame is not None:
                    with self.ready:
                        if frame.received_at > self.accept_after:
                            self.latest = frame
                            self.ready.notify()
        except Exception as error:
            with self.ready:
                self.failure = error
                self.ready.notify()

    def discard(self):
        with self.ready:
            self.latest = None
            self.accept_after = time.monotonic()

    def read(self):
        with self.ready:
            self.ready.wait_for(lambda: self.latest is not None or self.failure is not None, timeout=0.05)
            if self.failure is not None:
                raise self.failure
            frame, self.latest = self.latest, None
        if frame is not None and time.monotonic() - frame.received_at <= MAX_FRAME_AGE_S:
            return frame
        return None


class RgbdCamera:
    """Require aligned depth by default. Only stage preview may use color alone."""
    def __init__(self, *, ip=None, serial=None, preview=False, color_only=False, low_latency=False):
        if any(type(option) is not bool for option in (preview, color_only, low_latency)):
            raise ValueError("preview、color_only 和 low_latency 需为布尔值")
        if color_only and not preview:
            raise ValueError("仅预览模式可以单独开启彩色流")
        self.ip = ip
        self.serial = serial
        self.preview = preview
        self.color_only = color_only
        self.low_latency = low_latency
        self.streaming = False

    def __enter__(self):
        with ExitStack() as stack:
            sdk, self.pipeline = stack.enter_context(open_pipeline(ip=self.ip, serial=self.serial))
            info = self.pipeline.get_device().get_device_info()
            if self.color_only:
                color, depth = color_profiles(sdk, self.pipeline, info)[0], None
            else:
                color, depth = rgbd_profiles(sdk, self.pipeline, info, low_latency=self.low_latency)
            self.camera = Camera.from_profile(color)
            self.device_name = info.get_name()
            self.profile = {"serial": info.get_serial_number(), "firmware": info.get_firmware_version(),
                            "d2c": None if self.color_only else "software", "color": stream_info(color),
                            "depth": None if self.color_only else stream_info(depth),
                            "K": self.camera.matrix.tolist(), "distortion": self.camera.distortion.tolist()}
            self.decoder = ColorDecoder(color.get_format().name)
            config = sdk.Config()
            config.enable_stream(color)
            if not self.color_only:
                config.enable_stream(depth)
                # Inter-frame codecs and preview also need unmatched color packets.
                modes = sdk.OBFrameAggregateOutputMode
                allow_color = self.preview or self.decoder.interframe
                config.set_frame_aggregate_output_mode(modes.COLOR_FRAME_REQUIRE if allow_color
                                                       else modes.FULL_FRAME_REQUIRE)
                self.aligner = sdk.AlignFilter(sdk.OBStreamType.COLOR_STREAM)
                self.aligner.set_match_target_resolution(True)
            self.pipeline.start(config)
            self.streaming = True
            stack.callback(self.stop)
            if not self.color_only:
                self.pipeline.enable_frame_sync()
            self.last_input_us = self.last_output_us = -1
            self.last_depth_us = -1
            self.pending = OrderedDict()
            self.resources = stack.pop_all()
        return self

    def __exit__(self, *exc):
        self.pending.clear()
        return self.resources.__exit__(*exc)

    def stop(self):
        """Stop the Orbbec pipeline, including an outstanding frame wait."""
        if self.streaming:
            self.pipeline.stop()
            self.streaming = False

    def read(self):
        pair = self.pipeline.wait_for_frames(200)
        if not pair:
            return None
        color = pair.get_color_frame()
        if not color:
            return None
        received_at = time.monotonic()
        stamp = color.get_timestamp_us()
        if stamp == self.last_input_us or (stamp < self.last_input_us and not self.decoder.interframe):
            return None
        self.last_input_us = stamp
        host_stamp = color.get_system_timestamp_us() * 1e-6
        host_age = abs(time.time() - host_stamp)
        host_epoch = host_stamp if host_age < 60 else None
        depth = None if self.color_only else pair.get_depth_frame()
        if stamp > self.last_output_us and (host_epoch is None or host_age <= MAX_FRAME_AGE_S):
            depth_us = depth.get_timestamp_us() if depth else None
            matched = depth_us is not None and abs(stamp - depth_us) <= MAX_SKEW_US
            # The decoder can emit a previous color packet. Keep its own
            # arrival and pair under its PTS. A repeated preview PTS must
            # not make an older packet fresh or give it new depth.
            keep = stamp not in self.pending if self.preview else matched
            if keep:
                self.pending[stamp] = (pair if matched else None, depth_us, received_at, host_epoch)
                if len(self.pending) > 8:
                    self.pending.popitem(last=False)

        for decoded_stamp, image in reversed(self.decoder.decode(color)):
            candidate = self.pending.pop(decoded_stamp, None)
            if candidate is None or decoded_stamp <= self.last_output_us:
                continue
            saved_pair, depth_us, arrival, epoch = candidate
            if (time.monotonic() - arrival > MAX_FRAME_AGE_S
                    or (epoch is not None and abs(time.time() - epoch) > MAX_FRAME_AGE_S)):
                continue
            if self.preview:
                frame = self._preview_frame(saved_pair, depth_us, image, decoded_stamp, arrival, epoch)
            else:
                frame = self._aligned_frame(saved_pair, image, decoded_stamp, arrival, epoch)
            if frame is not None:
                self.last_output_us = decoded_stamp
                return frame
        return None

    def _preview_frame(self, pair, depth_us, image, stamp, arrival, epoch):
        if image.shape != (self.camera.height, self.camera.width, 3) or image.dtype != np.uint8:
            raise ValueError("预览彩色图格式或尺寸与相机配置不符")
        if pair is not None and depth_us > self.last_depth_us:
            frame = self._aligned_frame(pair, image, stamp, arrival, epoch)
            if (time.monotonic() - arrival > MAX_FRAME_AGE_S
                    or (epoch is not None and abs(time.time() - epoch) > MAX_FRAME_AGE_S)):
                return None
            if frame is not None:
                self.last_depth_us = depth_us
                return frame
        return Frame(image, None, stamp, arrival, epoch)

    def _aligned_frame(self, pair, image, stamp, received_at, host_epoch):
        aligned = self.aligner.process(pair)
        if not aligned:
            return None
        aligned = aligned.as_frame_set()
        if self.preview and not aligned:
            return None
        depth = aligned.get_depth_frame()
        if not depth:
            return None
        if self.preview and depth.get_timestamp_us() != pair.get_depth_frame().get_timestamp_us():
            return None
        shape = (self.camera.height, self.camera.width)
        if image.shape[:2] != shape or (depth.get_height(), depth.get_width()) != shape:
            raise ValueError("D2C 的图像尺寸与彩色内参不符")
        if depth.get_format().name not in DEPTH_FORMATS:
            raise ValueError("对齐后的深度流须为 16 位深度")
        scale = depth.get_depth_scale() * 0.001
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("Orbbec 深度比例无效")
        meters = np.frombuffer(depth.get_data(), dtype=np.uint16).reshape(shape).astype(np.float32) * scale
        return Frame(image, meters, stamp, received_at, host_epoch)


def _low_latency_pair(colors, depths):
    """Prefer compact, matched native streams for the live rehab reader."""
    def rank(pair):
        color, depth = pair
        cw, ch, fps, fmt = stream_info(color)
        dw, dh, _, _ = stream_info(depth)
        return (not (480 <= cw <= 848 and 270 <= ch <= 480),
                fmt in VIDEO_CODECS,
                fps > 30,
                abs(fps - 30),
                abs(cw - 640) + min(abs(ch - 400), abs(ch - 480)),
                fmt != "MJPG",
                dw > 848 or dh > 576,
                abs(dw - 640) + min(abs(dh - 400), abs(dh - 480)))

    matched = ((color, depth) for color in colors for depth in depths
               if color.get_fps() >= 15 and color.get_fps() == depth.get_fps())
    return min(matched, key=rank, default=None)


def rgbd_profiles(sdk, pipeline, info, *, low_latency=False):
    colors = color_profiles(sdk, pipeline, info)
    depth_list = pipeline.get_stream_profile_list(sdk.OBSensorType.DEPTH_SENSOR)
    depths = list(video_profiles(depth_list, DEPTH_FORMATS))
    if not depths:
        raise ValueError("相机没有可用的 Y16 或 Z16 深度流")
    if low_latency:
        pair = _low_latency_pair(colors, depths)
        if pair is not None:
            return pair
    preferred_depth = stream_info(depths[0])
    for color in colors:
        if color.get_fps() < min(15, colors[0].get_fps()):
            continue
        same_rate = [depth for depth in depths if depth.get_fps() == color.get_fps()]
        if same_rate:
            return color, min(same_rate, key=lambda depth: stream_info(depth)[:2] != preferred_depth[:2])
    # Ethernet modes can expose different color and depth rates. Each frameset is still checked for skew.
    color = colors[0]
    return color, min(depths, key=lambda depth: abs(depth.get_fps() - color.get_fps()))


def check_rgbd(*, ip=None, serial=None):
    with sdk_to_stderr(), RgbdCamera(ip=ip, serial=serial) as camera:
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            frame = camera.read()
            if frame is None:
                continue
            valid = frame.depth_m[(frame.depth_m > 0) & np.isfinite(frame.depth_m)]
            if valid.size:
                return {"device": camera.device_name, "connection": "ethernet" if ip is not None else "usb",
                        **camera.profile, "depth_valid_percent": round(100 * valid.size / frame.depth_m.size, 2),
                        "depth_median_mm": round(float(np.median(valid) * 1000), 1)}
    raise ValueError("等待有效的彩深对齐帧超时。请关闭其他取流程序，并在相机有效距离内放置物体。")
