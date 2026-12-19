"""Wrist-camera alignment in a plane at palm depth. Never infer contact or 3-D clearance."""
from __future__ import annotations

from dataclasses import dataclass
import math
import time

import cv2
import numpy as np

from .rgbd import Camera, Frame, MAX_FRAME_AGE_S


_PALM = (0, 5, 9, 13, 17)
_RADIUS_MM = 10.
_ANGLES = np.arange(64) * (2 * np.pi / 64)
_RING = np.column_stack((np.cos(_ANGLES), np.sin(_ANGLES), np.zeros_like(_ANGLES))) * _RADIUS_MM


@dataclass(frozen=True)
class Observation:
    """Unmirrored color pixels and a projected distance, not tip-to-skin distance."""
    tip: tuple[int, int] | None = None
    palm: tuple[float, float] | None = None
    distance_mm: float | None = None
    circle: np.ndarray | None = None
    hit: bool = False
    reason: str = "Click green tip"
    palm_depth_mm: float | None = None


def _green(bgr):
    if (not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8
            or bgr.ndim != 3 or bgr.shape[2] != 3 or min(bgr.shape[:2]) < 32):
        raise ValueError("Invalid color frame")
    return cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), (35, 60, 35), (88, 255, 255))


def _palm_pixels(camera, hands):
    try:
        if hands is None or len(hands) != 1 or len(hands[0]) != 21:
            return None
        points = np.array([(hands[0][i].x, hands[0][i].y) for i in _PALM], dtype=float)
    except (AttributeError, IndexError, KeyError, TypeError, ValueError):
        return None
    if not np.isfinite(points).all() or np.any(points < 0) or np.any(points > 1):
        return None
    points *= (camera.width - 1, camera.height - 1)
    if cv2.contourArea(cv2.convexHull(points.astype(np.float32))) < 100:
        return None
    return points


def _palm_depth(camera, depth, green, points):
    if (not isinstance(depth, np.ndarray) or depth.shape != green.shape
            or depth.dtype.kind != "f"):
        return None
    # Sample each landmark once, slightly inward if the first patch is invalid.
    # Never sample the palm center. Exclude the green finger and its D2C fringe.
    center = points.mean(axis=0)
    values = []
    locations = []
    for point in points:
        for sample in (point, .75 * point + .25 * center):
            x, y = np.rint(sample).astype(int)
            if green[max(y-6, 0):y+7, max(x-6, 0):x+7].any():
                continue
            if any(math.dist(sample, previous) < 7 for previous in locations):
                continue
            xyz = camera.point(sample, depth, radius=3)
            if xyz is not None and .18 <= xyz[2] < 5.:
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
    return float(np.mean(good))


class TipTracker:
    """Match the selected green silhouette in a bounded window on a wrist-mounted camera."""

    def __init__(self):
        self._template = None
        self._last_us = -1

    def select(self, frame_bgr, xy):
        self._template = None
        green = _green(frame_bgr)
        try:
            x, y = (round(float(v)) for v in xy)
        except (OverflowError, TypeError, ValueError) as error:
            raise ValueError("Invalid tip pixel") from error
        h, w = green.shape
        r = min(36, max(12, round(.045 * min(h, w))))
        if not (r <= x < w-r and r <= y < h-r) or not green[y, x]:
            raise ValueError("Click on the green tip, away from the border")
        patch = green[y-r:y+r+1, x-r:x+r+1]
        _, labels = cv2.connectedComponents(patch)
        template = cv2.compare(labels, int(labels[r, r]), cv2.CMP_EQ)
        area = cv2.countNonZero(template)
        if area < 24 or area > .85 * template.size:
            raise ValueError("Select a distinct green tip edge")
        self._template = template
        self._shape = green.shape
        self._anchor = (x, y)
        if self._track(green) != self._anchor:
            self._template = None
            raise ValueError("Ambiguous tip, click a distinct green end")

    def _track(self, green):
        if self._template is None or self._shape != green.shape:
            return None
        # Match only green components, so skin/background changes behind the
        # finger do not update the seed. Pixel offset preserves the actual click.
        x, y = self._anchor
        r = self._template.shape[0] // 2
        reach = 3 * r
        left, top = max(x-reach, 0), max(y-reach, 0)
        roi = green[top:y+reach+1, left:x+reach+1]
        _, labels, stats, _ = cv2.connectedComponentsWithStats(roi)
        min_area = .6 * cv2.countNonZero(self._template)
        candidates = np.flatnonzero(stats[1:, cv2.CC_STAT_AREA] >= min_area) + 1
        if not 1 <= len(candidates) <= 8:
            return None
        matches = []
        for index in candidates:
            component = cv2.compare(labels, int(index), cv2.CMP_EQ)
            scores = cv2.matchTemplate(component, self._template, cv2.TM_CCOEFF_NORMED)
            scores[component[r:-r, r:-r] == 0] = -1
            _, best, _, (u, v) = cv2.minMaxLoc(scores)
            matches.append((best, (left + r + u, top + r + v)))
            # A repeated shape or a featureless straight edge has no unique tip.
            cv2.circle(scores, (u, v), max(4, r // 3), -1., -1)
            matches.append((float(scores.max()), None))
        matches.sort(key=lambda item: item[0], reverse=True)
        best, tip = matches[0]
        if best < .75 or best - matches[1][0] < .07:
            return None
        return tip

    def observe(self, camera: Camera, frame: Frame, hands) -> Observation:
        if (not math.isfinite(frame.device_us) or frame.device_us <= self._last_us
                or not 0 <= time.monotonic() - frame.received_at <= MAX_FRAME_AGE_S
                or (frame.host_epoch_s is not None
                    and not abs(time.time() - frame.host_epoch_s) <= MAX_FRAME_AGE_S)):
            return Observation(reason="Stale frame")
        self._last_us = frame.device_us
        try:
            green = _green(frame.bgr)
        except ValueError:
            return Observation(reason="Invalid color frame")
        if green.shape != (camera.height, camera.width):
            return Observation(reason="Check camera alignment")
        tip = self._track(green)
        if tip is None:
            self._template = None  # No automatic reacquisition after ambiguity or loss.
            return Observation()
        points = _palm_pixels(camera, hands)
        if points is None:
            return Observation(tip=tip, reason="Show one open palm")
        palm = tuple(map(float, points.mean(axis=0)))
        if (camera.matrix.shape != (3, 3) or min(camera.matrix[0, 0], camera.matrix[1, 1]) <= 0
                or not np.isfinite(camera.matrix).all() or not np.isfinite(camera.distortion).all()):
            return Observation(tip=tip, palm=palm, reason="Check camera intrinsics")
        depth = _palm_depth(camera, frame.depth_m, green, points)
        if depth is None:
            return Observation(tip=tip, palm=palm, reason="Need clear palm depth")
        # Both rays intersect the SAME fronto-parallel plane at the palm's Z.
        # Use full intrinsics and lens distortion, including unequal fx and fy.
        center = camera.ray(palm) * depth
        distance = float(np.linalg.norm(camera.ray(tip) * depth - center))
        ring, _ = cv2.projectPoints(center + _RING, np.zeros(3), np.zeros(3),
                                    camera.matrix, camera.distortion)
        if not math.isfinite(distance) or not np.isfinite(ring).all():
            return Observation(tip=tip, palm=palm, reason="Check camera intrinsics")
        circle = np.rint(ring.reshape(-1, 2)).astype(np.int32)
        hit = distance <= _RADIUS_MM + 1e-6
        return Observation(tip, palm, distance, circle, hit,
                           "Projected hit" if hit else "Align in image", depth)
