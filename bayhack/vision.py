"""One local BGR frame at a time. No persistent video stream or cloud SDK."""
import base64
from pathlib import Path
import sys

import cv2
import numpy as np


def sample():
    frame = np.full((480, 800, 3), 242, dtype=np.uint8)
    cv2.rectangle(frame, (100, 160), (259, 319), (40, 35, 223), -1)
    cv2.circle(frame, (400, 240), 75, (75, 160, 25), -1)
    triangle = np.array([[620, 150], [530, 320], [710, 320]], dtype=np.int32)
    cv2.fillConvexPoly(frame, triangle, (221, 100, 20))
    return frame


def camera_frame(index):
    backend = cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY
    device = cv2.VideoCapture(index, backend)
    try:
        if not device.isOpened():
            hint = ""
            if backend == cv2.CAP_V4L2:
                hint = "用 v4l2-ctl --list-devices 核对彩色节点。Orbbec USB 相机可用 --orbbec。"
            raise ValueError(f"无法打开相机 {index}，请检查权限、占用和设备编号。{hint}")
        device.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        device.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        for _ in range(5):  # Discard initial auto-exposure frames.
            ok, frame = device.read()
            if not ok or frame is None or not frame.size:
                raise ValueError("相机未返回有效画面，请确认所选节点支持彩色取帧。")
        return frame
    finally:
        device.release()


def read_frame(args):
    ip = getattr(args, "orbbec_ip", None)
    serial = getattr(args, "orbbec_serial", None)
    if args.image is not None:
        data = np.fromfile(args.image, dtype=np.uint8)
        frame = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        if frame is None:
            raise ValueError(f"无法解码图片 {args.image}")
    elif getattr(args, "orbbec", False) or ip is not None or serial is not None:
        from .orbbec import orbbec_frame

        frame = orbbec_frame(ip=ip, serial=serial)
    elif args.camera is not None:
        if args.camera < 0:
            raise ValueError("相机编号必须为非负整数")
        frame = camera_frame(args.camera)
    else:
        frame = sample()
    h, w = frame.shape[:2]
    scale = min(1.0, args.max_side / max(w, h))
    if min(w, h) * scale < 32 or max(w, h) > 100 * min(w, h):
        raise ValueError("画面过窄或过小，请提供常规比例图片。")
    if scale < 1:
        frame = cv2.resize(frame, (round(w * scale), round(h * scale)), interpolation=cv2.INTER_AREA)
    return frame


def data_uri(frame):
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
    if not ok:
        raise ValueError("JPEG 编码失败")
    return "data:image/jpeg;base64," + base64.b64encode(buf).decode("ascii")


def pixel_box(box, frame):
    # Qwen3-VL uses coordinates relative to the image, in [0,1000].
    h, w = frame.shape[:2]
    return [round(v * (size - 1) / 1000) for v, size in zip(box, (w, h, w, h))]


def save(frame, output, box=None):
    path = Path(output)
    ext = path.suffix.lower()
    if ext not in (".png", ".jpg", ".jpeg"):
        raise ValueError("输出文件应为 PNG 或 JPEG。")
    if box:
        frame = frame.copy()
        x1, y1, x2, y2 = pixel_box(box, frame)
        cv2.rectangle(frame, (x1, y1), (x2, y2), (25, 30, 30), 4)
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 245, 255), 2)
        cv2.drawMarker(frame, ((x1 + x2) // 2, (y1 + y2) // 2),
                       (0, 245, 255), cv2.MARKER_CROSS, 18, 2)
    ok, buf = cv2.imencode(ext, frame)
    if not ok:
        raise ValueError("输出图片编码失败")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as stream:
        stream.write(buf)
