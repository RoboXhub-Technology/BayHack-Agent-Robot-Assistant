"""Track two user-selected physical features in aligned RGB-D frames."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


MAX_GAP_S = .18
MAX_STEP_PX = 12.
MAX_RETURN_ERROR_PX = 1.
MAX_STEP_M = .040
MIN_CORRELATION = .72
PATCH = 13


@dataclass(frozen=True)
class TipResult:
    tips: tuple[tuple[float, float], ...]
    points: np.ndarray | None
    ok: bool
    reason: str
    confidence: float


def _flow(previous, gray, pixels):
    settings = dict(winSize=(15, 15), maxLevel=1)
    before = pixels.reshape(2, 1, 2)
    after, valid, _ = cv2.calcOpticalFlowPyrLK(previous, gray, before, None, **settings)
    if after is None or valid is None or not valid.all() or not np.isfinite(after).all():
        return None
    if np.linalg.norm(after - before, axis=2).max() > MAX_STEP_PX:
        return None
    back, valid, _ = cv2.calcOpticalFlowPyrLK(gray, previous, after, None, **settings)
    if back is None or valid is None or not valid.all() or not np.isfinite(back).all():
        return None
    if np.linalg.norm(back - before, axis=2).max() > MAX_RETURN_ERROR_PX:
        return None
    return after.reshape(2, 2)


class TipTracker:
    """Track only from explicit seeds. A lost pair needs two new selections."""

    def __init__(self):
        self.reset()

    def reset(self):
        self._previous = self._timestamp = self._pixels = self._templates = None
        self._spacing = self._points = None
        self._depth_gap = False
        self._reason = "请选择两个指尖的固定纹理点"

    def _lost(self, reason):
        self.reset()
        self._reason = reason + "，请重新选点"
        return TipResult((), None, False, self._reason, 0.)

    def update(self, bgr, depth_m, camera, timestamp, *, seeds=None, fixed=False):
        """Return camera-frame XYZ in metres. Confidence is the weaker template match."""
        if seeds is not None:
            self.reset()
        elif self._previous is None:
            return TipResult((), None, False, self._reason, 0.)
        if not math.isfinite(timestamp) or (self._timestamp is not None and (
                timestamp <= self._timestamp or (not fixed and timestamp - self._timestamp > MAX_GAP_S))):
            return self._lost("帧时间异常或间隔过长")
        if (not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3
                or min(bgr.shape[:2]) < PATCH + 2 or bgr.shape[:2] != (camera.height, camera.width)
                or (depth_m is not None and depth_m.shape != bgr.shape[:2])):
            return self._lost("彩深图像与相机尺寸或格式不符")
        gray = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (3, 3), .65)
        if seeds is not None:
            try:
                pixels = np.array(seeds, dtype=np.float32)
            except (TypeError, ValueError, OverflowError):
                return self._lost("选点坐标无效")
            if pixels.shape != (2, 2) or not np.isfinite(pixels).all():
                return self._lost("需要两组有效的像素坐标")
        elif fixed:
            # Only for a verified stationary hold. Recheck the exact two pixels
            # against their original templates, never search across a gap in motion.
            if gray.shape != self._previous.shape:
                return self._lost("图像分辨率已变化")
            pixels = self._pixels
        else:
            if gray.shape != self._previous.shape:
                return self._lost("图像分辨率已变化")
            pixels = _flow(self._previous, gray, self._pixels)
            if pixels is None:
                return self._lost("指尖光流跟踪丢失或移动过快")

        h, w = gray.shape
        margin = PATCH // 2 + 1
        if np.any(pixels < margin) or np.any(pixels >= (w - margin, h - margin)):
            return self._lost("指尖太靠近画面边缘")
        if np.linalg.norm(pixels[0] - pixels[1]) < PATCH:
            return self._lost("两处指尖特征太近")
        tips = tuple((float(x), float(y)) for x, y in pixels)
        patches = [cv2.getRectSubPix(gray, (PATCH, PATCH), tip) for tip in tips]
        if any(patch.std() < 8 for patch in patches):
            return self._lost("指尖纹理不足或被遮挡")
        if seeds is not None:
            self._templates = patches
            score = 1.
        else:
            # Compare with the original selections, never learn an occluder.
            score = min(float(cv2.matchTemplate(p, t, cv2.TM_CCOEFF_NORMED)[0, 0])
                        for p, t in zip(patches, self._templates))
            if not MIN_CORRELATION <= score <= 1:
                return self._lost("指尖外观不匹配或被遮挡")

        self._previous, self._pixels, self._timestamp = gray, pixels, timestamp
        points = [camera.point(tip, depth_m, radius=3) for tip in tips] if depth_m is not None else [None, None]
        if any(point is None for point in points):
            if seeds is not None or self._depth_gap:
                return self._lost("指尖深度无效")
            self._depth_gap = True
            return TipResult(tips, None, False, "指尖深度缺失，暂停记录并等待下一帧", 0.)
        xyz = np.asarray(points, dtype=float)
        if xyz.shape != (2, 3) or not np.isfinite(xyz).all() or np.any(xyz[:, 2] <= 0):
            return self._lost("三维坐标无效")
        spacing = float(np.linalg.norm(xyz[0] - xyz[1]))
        if seeds is not None:
            if not .008 <= spacing <= .15:
                return self._lost("两处选点的三维间距异常")
            self._spacing = spacing
        elif abs(spacing - self._spacing) > max(.006, .12 * self._spacing):
            return self._lost("双指三维间距变化过大")
        elif np.linalg.norm(xyz - self._points, axis=1).max() > (.004 if fixed else MAX_STEP_M):
            return self._lost("指尖三维位置突变")
        self._depth_gap = False
        self._points = xyz.copy()
        return TipResult(tips, xyz, True, "双指跟踪有效", score)
