"""Orbbec SDK v2 device selection and color decoding."""
from contextlib import contextmanager, redirect_stdout
from fractions import Fraction
from ipaddress import IPv4Address
import os
from pathlib import Path
import sys
import time

NETWORK_PORT = 8090
FEMTO_MEGA_PID = 0x0669
VIDEO_CODECS = {"H264": "h264", "H265": "hevc", "HEVC": "hevc"}
COLOR_FORMATS = {"MJPG", "RGB", "BGR", "RGBA", "BGRA", "YUYV", "YUY2", "UYVY", "NV12", "NV21", "I420",
                 *VIDEO_CODECS}


def add_orbbec_selection(group):
    group.add_argument("--orbbec-ip", type=IPv4Address, help="Orbbec 网口相机的 IPv4 地址")
    group.add_argument("--orbbec-serial", help="连接多台 USB Orbbec 相机时指定序列号")


@contextmanager
def capture_slot():
    """Keep the stage preview and quick capture mutually exclusive in this checkout."""
    path = Path(__file__).resolve().parent.parent / ".runtime" / "stage-camera.lock"
    path.parent.mkdir(exist_ok=True)
    with path.open("a") as lock:
        try:
            if sys.platform == "win32":
                import msvcrt
                lock.seek(0)
                msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (BlockingIOError, PermissionError) as error:
            raise ValueError("相机预览或快速采样正在运行。若在演示，请在 stage 终端按 Ctrl+C 释放相机。") from error
        yield


def frame_to_bgr(frame):
    import cv2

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
    if fmt in ("RGBA", "BGRA"):
        conversion = cv2.COLOR_RGBA2BGR if fmt == "RGBA" else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(data.reshape(height, width, 4), conversion)
    if fmt in ("YUYV", "YUY2", "UYVY"):
        layout = cv2.COLOR_YUV2BGR_UYVY if fmt == "UYVY" else cv2.COLOR_YUV2BGR_YUY2
        return cv2.cvtColor(data.reshape(height, width, 2), layout)
    if fmt in ("NV12", "NV21", "I420"):
        layout = {"NV12": cv2.COLOR_YUV2BGR_NV12, "NV21": cv2.COLOR_YUV2BGR_NV21,
                  "I420": cv2.COLOR_YUV2BGR_I420}
        return cv2.cvtColor(data.reshape(height * 3 // 2, width), layout[fmt])
    raise ValueError(f"暂不支持 Orbbec 彩色格式 {fmt}。可从 Orbbec Viewer 导出图片给 --image。")


class ColorDecoder:
    """Keep the inter-frame decoder alive and return each image with its source timestamp."""
    def __init__(self, format_name):
        self.decoder = None
        codec = VIDEO_CODECS.get(format_name)
        if codec:
            try:
                import av
            except ImportError as error:
                raise ValueError("压缩彩色流需要 PyAV。请在当前环境安装 pyorbbecsdk2 及其 av 依赖。") from error
            self.av = av
            self.decoder = av.CodecContext.create(codec, "r")
            self.decoder.thread_count = 1

    @property
    def interframe(self):
        return self.decoder is not None

    def decode(self, color):
        stamp = color.get_timestamp_us()
        if self.decoder is None:
            return [(stamp, frame_to_bgr(color))]
        data = color.get_data()
        if not data.size:
            return []
        packet = self.av.Packet(data.tobytes())
        packet.pts = stamp
        packet.time_base = Fraction(1, 1_000_000)
        try:
            frames = self.decoder.decode(packet)
        except self.av.error.InvalidDataError:
            # Opening the stream can start between keyframes.
            return []
        return [(frame.pts, frame.to_ndarray(format="bgr24")) for frame in frames if frame.pts is not None]


@contextmanager
def sdk_to_stderr():
    # Keep SDK messages out of commands that print JSON.
    sys.stdout.flush()
    with os.fdopen(os.dup(1), "wb") as saved_stdout, redirect_stdout(sys.stderr):
        try:
            os.dup2(2, 1)
            yield
        finally:
            os.dup2(saved_stdout.fileno(), 1)


@contextmanager
def open_pipeline(*, ip=None, serial=None):
    if ip is not None and serial is not None:
        raise ValueError("网口 IP 和 USB 序列号只能选一种")
    try:
        import pyorbbecsdk as sdk
    except ImportError as exc:
        raise ValueError("无法导入 Orbbec SDK v2，请在当前 Python 环境安装 pyorbbecsdk2。"
                         f"详细信息 {exc}") from exc
    try:
        sdk.Context.set_logger_to_console(sdk.OBLogLevel.WARNING)
        sdk.Context.set_logger_to_file(sdk.OBLogLevel.NONE, "")
        context = sdk.Context()
        context.enable_net_device_enumeration(False)
        if ip is not None:
            device = context.create_net_device(str(ip), NETWORK_PORT)
            if device is None:
                raise ValueError(f"未找到网口相机 {ip}，请核对相机供电和 Jetson 的网络设置。")
        else:
            if sys.platform.startswith("linux"):
                # The SDK selects V4L2 for Femto Mega and LibUVC for Gemini 336L.
                context.set_uvc_backend_type(sdk.OBUvcBackendType.AUTO)
            devices = context.query_devices()
            count = devices.get_count()
            if not count:
                raise ValueError("未找到 Orbbec USB 相机。请检查供电、USB 3 链路和 Orbbec udev 规则。"
                                 "使用网口时请指定 --orbbec-ip。")
            if serial is not None:
                device = devices.get_device_by_serial_number(serial)
            elif count == 1:
                device = devices.get_device_by_index(0)
            else:
                serials = ", ".join(devices.get_device_serial_number_by_index(i) for i in range(count))
                raise ValueError(f"检测到多台 Orbbec USB 相机，请用 --orbbec-serial 指定序列号。检测到 {serials}")
            if device is None:
                raise ValueError(f"未找到序列号为 {serial} 的 Orbbec USB 相机")
        yield sdk, sdk.Pipeline(device)
    except sdk.OBError as exc:
        hint = (f"请核对相机 {ip} 的供电、网段和占用情况。" if ip is not None
                else "请检查 USB 3 链路、Orbbec udev 规则和取流程序占用情况。")
        raise ValueError(f"Orbbec SDK 取帧失败，{exc}。{hint}") from exc


def stream_info(profile):
    return [profile.get_width(), profile.get_height(), profile.get_fps(), profile.get_format().name]


def video_profiles(profiles, formats):
    default = profiles.get_default_video_stream_profile()
    if default.get_format().name in formats:
        yield default
    for i in range(profiles.get_count()):
        profile = profiles.get_stream_profile_by_index(i).as_video_stream_profile()
        if profile.get_format().name in formats and stream_info(profile) != stream_info(default):
            yield profile


def color_profiles(sdk, pipeline, device_info):
    profiles = pipeline.get_stream_profile_list(sdk.OBSensorType.COLOR_SENSOR)
    colors = list(video_profiles(profiles, COLOR_FORMATS))
    if not colors:
        raise ValueError("相机没有可解码的彩色流")
    if device_info.get_pid() == FEMTO_MEGA_PID:
        # Prefer modes suited to live preview on Jetson over the camera's 4K modes.
        def rank(profile):
            w, h, fps, fmt = stream_info(profile)
            return (fps < 15, w > 1920 or h > 1080, abs(fps - 30), abs(w - 1280) + abs(h - 720),
                    fmt in VIDEO_CODECS)

        colors.sort(key=rank)
    return colors


def orbbec_frame(*, ip=None, serial=None):
    with sdk_to_stderr(), open_pipeline(ip=ip, serial=serial) as (sdk, pipeline):
        info = pipeline.get_device().get_device_info()
        profile = color_profiles(sdk, pipeline, info)[0]
        decoder = ColorDecoder(profile.get_format().name)
        config = sdk.Config()
        config.enable_stream(profile)
        pipeline.start(config)
        try:
            count = 0
            deadline = time.monotonic() + 6
            for _ in range(75 if decoder.interframe else 12):
                if time.monotonic() >= deadline:
                    break
                frames = pipeline.wait_for_frames(400)
                color = frames.get_color_frame() if frames is not None else None
                if color is not None:
                    for _, image in decoder.decode(color):
                        count += 1
                        if count == 5:  # Allow auto-exposure to settle before selecting a frame.
                            return image
            raise ValueError("Orbbec 彩色帧等待超时。请关闭 Viewer、颠球相机程序或相机 ROS 节点后重试。")
        finally:
            pipeline.stop()
