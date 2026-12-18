"""Capture one BGR frame from an Orbbec RGB sensor using the optional SDK v2."""
from contextlib import redirect_stdout
import os
import sys

import cv2
import numpy as np


def frame_to_bgr(frame):
    data = frame.get_data().reshape(-1)
    fmt = frame.get_format().name
    width, height = frame.get_width(), frame.get_height()
    if not data.size or width <= 0 or height <= 0:
        raise ValueError("Orbbec 返回了空彩色帧。")
    if fmt == "MJPG":
        image = cv2.imdecode(data, cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("Orbbec 的 MJPG 彩色帧无法解码。")
        return image
    if fmt in ("RGB", "BGR"):
        image = data.reshape(height, width, 3)
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR) if fmt == "RGB" else image.copy()
    if fmt in ("YUYV", "YUY2", "UYVY"):
        layout = cv2.COLOR_YUV2BGR_UYVY if fmt == "UYVY" else cv2.COLOR_YUV2BGR_YUY2
        return cv2.cvtColor(data.reshape(height, width, 2), layout)
    if fmt in ("NV12", "NV21", "I420"):
        layout = {"NV12": cv2.COLOR_YUV2BGR_NV12, "NV21": cv2.COLOR_YUV2BGR_NV21,
                  "I420": cv2.COLOR_YUV2BGR_I420}
        return cv2.cvtColor(data.reshape(height * 3 // 2, width), layout[fmt])
    raise ValueError(f"暂不支持 Orbbec 彩色格式 {fmt}。可从 Orbbec Viewer 导出图片给 --image。")


def orbbec_frame():
    # The native SDK writes to stdout when imported. Preserve the CLI's JSON stream.
    sys.stdout.flush()
    with os.fdopen(os.dup(1), "wb") as saved_stdout, redirect_stdout(sys.stderr):
        try:
            os.dup2(2, 1)
            return _capture_frame()
        finally:
            os.dup2(saved_stdout.fileno(), 1)


def _capture_frame():
    try:
        import pyorbbecsdk as sdk
    except ImportError as exc:
        raise ValueError("无法导入 Orbbec SDK v2，请在当前 Python 环境安装 pyorbbecsdk2。"
                         f"详细信息 {exc}") from exc
    try:
        return _capture(sdk)
    except sdk.OBError as exc:
        raise ValueError(f"Orbbec SDK 取帧失败，{exc}。"
                         "请检查 USB 3 链路、Orbbec udev 规则和其他取流进程。") from exc


def open_usb_pipeline(sdk):
    sdk.Context.set_logger_to_console(sdk.OBLogLevel.WARNING)
    sdk.Context.set_logger_to_file(sdk.OBLogLevel.NONE, "")
    context = sdk.Context()
    if sys.platform.startswith("linux"):
        context.set_uvc_backend_type(sdk.OBUvcBackendType.LIBUVC)
    context.enable_net_device_enumeration(False)
    devices = context.query_devices()
    count_devices = devices.get_count()
    if count_devices == 0:
        raise ValueError("Orbbec SDK 未找到 USB 相机。若 lsusb 已列出设备，请检查 Orbbec udev 规则，"
                         "关闭其他取流程序并尝试用 USB 3 数据线直连。")
    if count_devices > 1:
        raise ValueError("--orbbec 需要只连接一台 Orbbec 相机。")
    return context, sdk.Pipeline(devices.get_device_by_index(0))


def _capture(sdk):
    context, pipeline = open_usb_pipeline(sdk)
    profiles = pipeline.get_stream_profile_list(sdk.OBSensorType.COLOR_SENSOR)
    config = sdk.Config()
    config.enable_stream(profiles.get_default_video_stream_profile())
    pipeline.start(config)
    try:
        count = 0
        for _ in range(12):
            frames = pipeline.wait_for_frames(400)
            color = frames.get_color_frame() if frames is not None else None
            if color is not None:
                count += 1
                if count == 5:  # Allow auto-exposure to settle before selecting a frame.
                    return frame_to_bgr(color)
        raise ValueError("Orbbec 彩色帧等待超时。请关闭 Viewer、颠球相机程序或相机 ROS 节点后重试。")
    finally:
        pipeline.stop()
