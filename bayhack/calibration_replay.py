"""Offline RGB-D calibration recordings, version 1 (UTF-8 JSON).

Required manifest fields: schema=1, synthetic (boolean), width, height,
camera (the original RgbdCamera.profile with serial, K and distortion), frames.
Each frames entry names two PNG files relative to the manifest using '/'.
rgb is 8-bit RGB. depth is aligned, single-channel uint16 in millimetres.
timestamp_us and pose_timestamp_ns share one clock origin, increase strictly
and differ by at most 150 ms. base_from_tool is the measured 4x4 rigid TF
from gripper_end into base_link in metres. gripper_rad is the measured angle.
Mark simulated input synthetic=true and keep it separate from real data.

Only the bounded manifest stays in memory. Image pairs are decoded on read().
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import stat
import struct

import cv2
import numpy as np

from .handeye import rigid_transform
from .rgbd import Camera


@dataclass(frozen=True)
class ReplayFrame:
    bgr: np.ndarray
    depth_m: np.ndarray
    timestamp: float
    stamp_ns: int
    transform: np.ndarray
    gripper: float


def _object(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("JSON 字段重复")
    return result


def _number(value):
    return type(value) in (float, int) and math.isfinite(value)


def _array(value, shape):
    items = np.asarray(value, dtype=object)
    if items.shape != shape or not all(_number(v) for v in items.flat):
        raise ValueError(f"需要形状为 {shape} 的有限数值数组")
    return items.astype(float)


def _camera(profile, width, height):
    if not all(type(d) is int and 0 < d <= 4096 for d in (width, height)) or width * height > 4096 * 3072:
        raise ValueError("图像宽高无效或超过 4096 × 3072 像素预算")
    if not isinstance(profile.get("serial"), str) or not profile["serial"].strip():
        raise ValueError("需要相机序列号")
    if "color" in profile and profile["color"][:2] != [width, height]:
        raise ValueError("彩色相机配置与回放尺寸不符")
    K = _array(profile["K"], (3, 3))
    if (K[0, 0] <= 0 or K[1, 1] <= 0 or K[0, 1] != 0 or K[1, 0] != 0
            or not 0 <= K[0, 2] < width or not 0 <= K[1, 2] < height
            or not np.array_equal(K[2], [0, 0, 1])):
        raise ValueError("彩色相机内参 K 无效")
    distortion = profile["distortion"]
    if not isinstance(distortion, list) or len(distortion) not in (5, 8):
        raise ValueError("相机畸变系数应为 5 或 8 项")
    return Camera(width, height, K, _array(distortion, (len(distortion),)))


def _check_path(path, directory=False):
    info = path.lstat()
    kind_ok = stat.S_ISDIR(info.st_mode) if directory else stat.S_ISREG(info.st_mode)
    if not kind_ok or getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT:
        raise ValueError(f"拒绝链接或异常文件类型 {path.name}")
    return info


def _read_file(path, limit):
    size = _check_path(path).st_size
    if not 0 < size <= limit:
        raise ValueError(f"文件为空或过大 {path.name}")
    with path.open("rb") as file:
        data = file.read(size + 1)
    if len(data) != size:
        raise ValueError(f"读取时文件大小发生变化 {path.name}")
    return data


class Replay:
    def __init__(self, path: Path):
        try:
            path = Path(path).absolute()
            if str(path).startswith(("//", "\\\\")) or path.suffix.lower() != ".json":
                raise ValueError("回放清单须为本地 JSON 文件")
            self._root = path.parent
            manifest = json.loads(_read_file(path, 32 << 20).decode("utf-8"), object_pairs_hook=_object)
            if type(manifest["schema"]) is not int or manifest["schema"] != 1:
                raise ValueError("仅支持回放版本 1")
            self.synthetic = manifest["synthetic"]
            self.profile = manifest["camera"]
            if not isinstance(self.profile, dict) or type(self.synthetic) is not bool:
                raise ValueError("需要 camera 对象及布尔型 synthetic 标记")
            if self.profile.get("synthetic", self.synthetic) is not self.synthetic:
                raise ValueError("相机与清单的 synthetic 标记冲突")
            self.camera = _camera(self.profile, manifest["width"], manifest["height"])
            self._frames = manifest["frames"]
            if not isinstance(self._frames, list) or not self._frames:
                raise ValueError("frames 必须为非空列表")
        except (OSError, KeyError, TypeError, ValueError, OverflowError, RecursionError) as error:
            raise ValueError(f"无法读取回放清单，{error}") from error
        self._index = 0
        self._last_us = self._last_ns = -1

    def _png(self, name, *, depth):
        if not isinstance(name, str) or not name.lower().endswith(".png") or any(c in name for c in "\\:\x00"):
            raise ValueError("图像须为本地相对 PNG 路径")
        parts = name.split("/")
        if any(not p or p.endswith((" ", ".")) for p in parts):
            raise ValueError("图像路径不能包含绝对路径、空目录或相对跳转")
        path = self._root
        for folder in parts[:-1]:
            path = path / folder
            _check_path(path, directory=True)
        w, h = self.camera.width, self.camera.height
        raw = _read_file(path / parts[-1], 4 * w * h + 65536)
        # Check the on-disk pixel format and allocation size before OpenCV decodes.
        header = b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR" + struct.pack(">II", w, h)
        if not raw.startswith(header + (b"\x10\x00" if depth else b"\x08\x02")):
            raise ValueError(f"PNG 尺寸、位深或通道不符 {name}")
        image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_UNCHANGED)
        shape, dtype = ((h, w), np.uint16) if depth else ((h, w, 3), np.uint8)
        if image is None or image.shape != shape or image.dtype != dtype:
            raise ValueError(f"PNG 解码失败 {name}")
        return image

    def read(self) -> ReplayFrame | None:
        if self._index == len(self._frames):
            return None
        row = self._frames[self._index]
        try:
            us, ns = row["timestamp_us"], row["pose_timestamp_ns"]
            if not (type(us) is int and self._last_us < us < 2**53
                    and type(ns) is int and self._last_ns < ns < 2**63):
                raise ValueError("图像及位姿时间戳必须为严格递增的非负整数")
            if abs(us * 1000 - ns) > 150_000_000:
                raise ValueError("图像与位姿时间差超过 150 毫秒，请核对时钟基准")
            transform = rigid_transform(_array(row["base_from_tool"], (4, 4)))
            gripper = row["gripper_rad"]
            if not _number(gripper) or not -.5 <= gripper <= 5:
                raise ValueError("夹爪反馈须在 [-0.5, 5] rad 内")
            bgr = self._png(row["rgb"], depth=False)
            depth = self._png(row["depth"], depth=True)
        except (OSError, KeyError, TypeError, ValueError, OverflowError, cv2.error) as error:
            raise ValueError(f"回放第 {self._index + 1} 帧无效，{error}") from error
        self._index += 1
        self._last_us, self._last_ns = us, ns
        return ReplayFrame(bgr, depth.astype(np.float32) / 1000, us / 1e6, ns, transform, float(gripper))
