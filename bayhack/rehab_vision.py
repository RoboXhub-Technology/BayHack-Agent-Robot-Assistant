"""2-D palm alignment in the native color image. Depth is optional telemetry."""
from __future__ import annotations

from dataclasses import dataclass
import math
import time

import cv2
import numpy as np

from .rgbd import Camera, Frame, MAX_FRAME_AGE_S


_PALM = (0, 5, 9, 13, 17)
# Frame.depth_m is float32. Its 120 mm value is just below Python's 0.12.
MIN_DEPTH_M = float(np.float32(.12))


@dataclass(frozen=True)
class Scoring:
    """Local game settings. Never used to determine whether the arm can move."""
    hold_seconds: float = .12
    radius_percent: float = 10.

    def __post_init__(self):
        if not 0 <= self.hold_seconds <= 5:
            raise ValueError("计分停留时间须在 0 至 5 秒之间")
        if not 1 <= self.radius_percent <= 40:
            raise ValueError("目标半径须占画面短边的 1% 至 40%")


PRESETS = {"instant": Scoring(0, 14), "easy": Scoring(), "standard": Scoring(.35, 6)}


@dataclass(frozen=True)
class Observation:
    palm: tuple[float, float] | None = None
    distance_px: float | None = None
    palm_depth_mm: float | None = None
    valid: bool = False  # Fresh, usable color image, even if it contains no hand.

    def inside(self, width, height, scoring=Scoring()):
        _, radius = target_circle(width, height, scoring)
        return (self.valid and self.palm is not None and self.distance_px is not None
                and 0 <= self.distance_px <= radius + 1e-6)


def target_circle(width, height, scoring=Scoring()):
    """Use exactly the same unmirrored color-pixel target for drawing and scoring."""
    return ((width - 1) / 2, (height - 1) / 2), min(width, height) * scoring.radius_percent / 100


def _palm_pixels(camera, hands):
    try:
        if hands is None or len(hands) != 1 or len(hands[0]) != 21:
            return None
        points = np.array([(hands[0][i].x, hands[0][i].y) for i in _PALM], dtype=float)
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, OverflowError):
        return None
    if (points.shape != (5, 2) or not np.isfinite(points).all()
            or np.any(points < 0) or np.any(points > 1)):
        return None
    points *= (camera.width - 1, camera.height - 1)
    if cv2.contourArea(cv2.convexHull(points.astype(np.float32))) < 100:
        return None
    return points


def _palm_supported(depth, points, z_m):
    # Isolated landmark patches can land on the background when a nearby
    # hand creates a depth hole. Require support inside the palm too.
    inner = np.rint(.65 * points + .35 * points.mean(axis=0)).astype(np.int32)
    x, y, w, h = cv2.boundingRect(inner)
    inside = np.zeros((h, w), np.uint8)
    inner -= (x, y)
    cv2.fillConvexPoly(inside, cv2.convexHull(inner), 1)
    # Bound sample count when the hand fills most of the image.
    step = max(1, (max(w, h)+95)//96)
    samples = depth[y:y+h:step, x:x+w:step][inside[::step, ::step] > 0]
    valid = np.isfinite(samples) & (samples > 0) & (samples < 5.)
    agrees = valid & (samples >= MIN_DEPTH_M) & (np.abs(samples-z_m) <= .025)
    return np.count_nonzero(agrees) >= max(12, .5*samples.size, .80*np.count_nonzero(valid))


def _palm_depth(camera, depth, points):
    if (not isinstance(depth, np.ndarray) or depth.shape != (camera.height, camera.width)
            or depth.dtype.kind != "f"):
        return None
    # Sample each landmark once, slightly inward if the first patch is invalid.
    center = points.mean(axis=0)
    values = []
    locations = []
    for point in points:
        for sample in (point, .75 * point + .25 * center):
            if any(math.dist(sample, previous) < 7 for previous in locations):
                continue
            try:
                xyz = camera.point(sample, depth, radius=3)
            except cv2.error:
                # A failed depth projection can't invalidate a color-space hit.
                return None
            if xyz is not None and xyz[2] < MIN_DEPTH_M:
                # Do not silently drop a too-near foreground in favor of a
                # surface behind it, or report its distance as the palm Z.
                return None
            if xyz is not None and xyz[2] < 5.:
                values.append(xyz[2] * 1000)
                locations.append(sample)
                break
    if len(values) < 3:
        return None
    # Discard one stray background depth. Reject split or poorly supported surfaces.
    z = np.asarray(values)
    good = z[np.abs(z - np.median(z)) <= 25.]
    if len(good) < max(3, len(values) - 1) or np.ptp(good) > 40.:
        return None
    depth_mm = float(np.mean(good))
    return depth_mm if _palm_supported(depth, points, depth_mm/1000.) else None


class PalmTracker:
    """Only one fresh color frame can contribute to one dwell update."""

    def __init__(self):
        self._last_us = -1

    def observe(self, camera: Camera, frame: Frame, hands, *, max_age=MAX_FRAME_AGE_S) -> Observation:
        try:
            fresh = (math.isfinite(frame.device_us) and frame.device_us >= 0
                     and frame.device_us > self._last_us
                     and 0 <= time.monotonic() - frame.received_at <= max_age
                     and (frame.host_epoch_s is None
                          or abs(time.time() - frame.host_epoch_s) <= max_age))
        except (TypeError, ValueError, OverflowError):
            return Observation()
        if not fresh:
            return Observation()
        self._last_us = frame.device_us
        if (not isinstance(frame.bgr, np.ndarray) or frame.bgr.dtype != np.uint8
                or frame.bgr.shape != (camera.height, camera.width, 3)
                or min(camera.height, camera.width) < 32):
            return Observation()
        points = _palm_pixels(camera, hands)
        if points is None:
            return Observation(valid=True)
        palm = tuple(map(float, points.mean(axis=0)))
        center, _ = target_circle(camera.width, camera.height)
        distance = math.dist(palm, center)
        depth = _palm_depth(camera, frame.depth_m, points)
        return Observation(palm=palm, distance_px=distance, palm_depth_mm=depth, valid=True)
