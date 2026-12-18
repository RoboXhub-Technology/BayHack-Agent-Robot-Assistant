"""Fit the cleared tabletop in optical camera coordinates. No robot transform."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


_COLS, _ROWS = 20, 16
_MIN_SUPPORT = _COLS * _ROWS // 2
_BAND_M = .010
_MAX_RMS_MM = 4.


@dataclass(frozen=True)
class Plane:
    normal: np.ndarray
    offset_m: float
    rms_mm: float
    inliers: int
    center_m: np.ndarray

    def height_mm(self, point_m):
        """Signed perpendicular distance. Positive is on the camera side."""
        xyz = np.asarray(point_m, dtype=float)
        if xyz.shape != (3,) or not np.isfinite(xyz).all():
            raise ValueError("需要有效的相机三维坐标，单位米")
        return float(self.normal @ xyz + self.offset_m) * 1000

    def agrees(self, other):
        # Compare at both local centers. Offsets alone measure distance at
        # the camera origin, which can hide a rotation over the actual desk.
        return (isinstance(other, Plane)
                and float(self.normal @ other.normal) >= math.cos(math.radians(2)) - 1e-12
                and abs(self.height_mm(other.center_m)) <= 6. + 1e-9
                and abs(other.height_mm(self.center_m)) <= 6. + 1e-9)

    def as_dict(self):
        return {"normal": self.normal.tolist(), "offset_m": float(self.offset_m),
                "rms_mm": float(self.rms_mm), "inliers": int(self.inliers),
                "center_m": self.center_m.tolist()}


def _samples(camera, depth_m):
    width, height = camera.width, camera.height
    if not isinstance(depth_m, np.ndarray) or depth_m.shape != (height, width) or depth_m.dtype.kind not in "fiu":
        raise ValueError("请开启 RGB-D，桌面深度图须与彩色图对齐且尺寸一致")
    xs = np.rint(np.linspace(.18, .82, _COLS) * (width - 1)).astype(int)
    ys = np.rint(np.linspace(.22, .78, _ROWS) * (height - 1)).astype(int)
    if np.any(np.diff(xs) <= 0) or np.any(np.diff(ys) <= 0):
        raise ValueError("图像分辨率过低，无法覆盖桌面采样区域")
    x, y = np.meshgrid(xs, ys)
    depth = depth_m[y, x]
    valid = np.isfinite(depth) & (depth >= .18) & (depth < 5.)
    if valid.sum() < _MIN_SUPPORT:
        raise ValueError("桌面有效深度不足，请清空画面中央区域并检查相机距离")
    uv = np.column_stack((x[valid], y[valid])).astype(float)
    matrix = np.asarray(camera.matrix, dtype=float)
    distortion = np.asarray(camera.distortion, dtype=float)
    if (matrix.shape != (3, 3) or min(matrix[0, 0], matrix[1, 1]) <= 0
            or not np.isfinite(matrix).all() or not np.isfinite(distortion).all()):
        raise ValueError("彩色相机内参或畸变系数无效")
    try:
        rays = cv2.undistortPoints(uv.reshape(-1, 1, 2), matrix, distortion).reshape(-1, 2)
    except cv2.error as exc:
        raise ValueError("无法按彩色相机内参校正桌面采样点") from exc
    if not np.isfinite(rays).all():
        raise ValueError("桌面采样点畸变校正失败")
    xyz = np.column_stack((rays, np.ones(len(rays)))) * depth[valid, None]
    return xyz, uv


def _consensus(xyz):
    # Batch 64 deterministic RANSAC trials. Each hypothesis is a unit normal
    # from three non-collinear points. Never fit a full-resolution point cloud.
    triples = np.random.default_rng(601).integers(len(xyz), size=(3, 64))
    a, b, c = xyz[triples]
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    keep = lengths > 1e-5
    if not keep.any():
        raise ValueError("桌面采样点分布退化，请扩大可见桌面范围")
    normals = normals[keep] / lengths[keep, None]
    distances = np.einsum("ij,ij->i", a[keep], normals)
    residuals = np.abs(np.einsum("ij,kj->ik", normals, xyz) - distances[:, None])
    support = residuals <= _BAND_M
    return support[support.sum(axis=1).argmax()]


def fit_plane(camera, depth_m) -> Plane:
    """Estimate a dominant planar surface in the central 64% × 56% of the image."""
    xyz, uv = _samples(camera, depth_m)
    mask = _consensus(xyz)
    # Refine the winning hypothesis and reclassify against all valid points.
    for _ in range(6):
        count = int(mask.sum())
        if count < _MIN_SUPPORT or count < .60 * len(xyz):
            raise ValueError("桌面平面内点不足，请移开手和其他遮挡物")
        points = xyz[mask]
        center = points.mean(axis=0)
        try:
            _, singular, axes = np.linalg.svd(points - center, full_matrices=False)
        except np.linalg.LinAlgError as exc:
            raise ValueError("桌面平面拟合失败，请检查相机和深度图") from exc
        normal = axes[-1]
        offset = -float(normal @ center)
        next_mask = np.abs(xyz @ normal + offset) <= _BAND_M
        if np.array_equal(next_mask, mask):
            break
        mask = next_mask
    else:
        raise ValueError("桌面拟合未收敛，请移开遮挡物并保持相机静止")

    # Do not accept a small planar object, a strip or a nearly edge-on view.
    pixels = uv[mask]
    quadrants = (pixels[:, 0] >= camera.width/2).astype(int) + 2 * (pixels[:, 1] >= camera.height/2)
    if (np.bincount(quadrants, minlength=4).min() < 12
            or np.any(np.ptp(pixels, axis=0) < [.45 * camera.width, .39 * camera.height])
            or singular[1] / math.sqrt(count) < .02):
        raise ValueError("桌面覆盖不足，请让平整桌面覆盖中央区域的四个角")
    if offset < 0:
        normal, offset = -normal, -offset
    if offset < .35 * np.linalg.norm(center):
        raise ValueError("相机看向桌面的角度过低，请提高俯视角度")
    rms_mm = float(singular[-1]) * 1000 / math.sqrt(count)
    if rms_mm > _MAX_RMS_MM:
        raise ValueError(f"桌面拟合残差 {rms_mm:.1f} mm 过大，请确认桌面平整且无遮挡")
    return Plane(normal, offset, rms_mm, count, center)
