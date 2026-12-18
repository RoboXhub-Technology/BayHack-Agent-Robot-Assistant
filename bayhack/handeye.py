"""Fit an eye-to-hand transform from aligned RGB-D points and read-only robot poses."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import tempfile

import numpy as np

from .orbbec import add_orbbec_selection

SCHEMA = 1
MIN_FIT = 10
MIN_VALIDATION = 4


def save_json(path, data, *, replace=False):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not replace:
        with path.open("x", encoding="utf-8") as file:
            json.dump(data, file, ensure_ascii=False, indent=2, allow_nan=False)
            file.write("\n")
        return
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as file:
        temp = Path(file.name)
        try:
            json.dump(data, file, ensure_ascii=False, indent=2, allow_nan=False)
            file.write("\n")
            file.close()
            os.replace(temp, path)
        finally:
            temp.unlink(missing_ok=True)


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def vector(value, shape):
    array = np.asarray(value, dtype=float)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"需要形状为 {shape} 的有限数值")
    return array


def rigid_transform(value):
    matrix = vector(value, (4, 4))
    rotation = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or abs(np.linalg.det(rotation) - 1) > 1e-5):
        raise ValueError("坐标变换必须包含正交旋转和齐次末行")
    return matrix


def skew(vectors):
    x, y, z = np.asarray(vectors).T
    zero = np.zeros_like(x)
    return np.stack((zero, -z, y, z, zero, -x, -y, x, zero), axis=-1).reshape(-1, 3, 3)


def rotation_vector(delta):
    angle = np.linalg.norm(delta)
    a = skew(delta)[0]
    if angle < 1e-8:
        return np.eye(3) + a + 0.5 * (a @ a)
    return np.eye(3) + (math.sin(angle) / angle) * a + ((1 - math.cos(angle)) / angle**2) * (a @ a)


def project_rotation(matrix):
    u, _, vt = np.linalg.svd(matrix)
    sign = np.linalg.det(u @ vt)
    return u @ np.diag((1.0, 1.0, sign)) @ vt


def least_squares(matrix, target):
    result, _, rank, _ = np.linalg.lstsq(matrix, target, rcond=1e-9)
    if rank != matrix.shape[1]:
        raise ValueError("采样姿态不足以区分外参与工具偏移，请增加深度层和不同方向的工具姿态")
    return result


def fit_once(p, q, b, offset):
    """p is camera point, and [q,b] is base_from_tool for each observation."""
    origin = p.mean(axis=0)
    centered = p - origin
    estimated = offset is None
    identity = np.broadcast_to(np.eye(3), q.shape)
    if estimated:
        affine = np.einsum("ab,nc->nabc", np.eye(3), centered).reshape(-1, 3, 9)
        design = np.concatenate((affine, identity, -q), axis=2).reshape(-1, 15)
        initial = least_squares(design, b.reshape(-1))
        rotation = project_rotation(initial[:9].reshape(3, 3))
        linear = np.concatenate((identity, -q), axis=2).reshape(-1, 6)
        translation, offset = least_squares(linear, (b - centered @ rotation.T).reshape(-1)).reshape(2, 3)
    else:
        target = b + q @ offset
        translation = target.mean(axis=0)
        rotation = project_rotation((target - translation).T @ centered)

    for _ in range(16 if estimated else 0):
        rotated = centered @ rotation.T
        residual = rotated + translation - (b + q @ offset)
        design = np.concatenate((-skew(rotated), identity, -q), axis=2).reshape(-1, 9)
        delta = least_squares(design, -residual.reshape(-1))
        if np.linalg.norm(delta) < 1e-10:
            break
        cost = float(np.sum(residual**2))
        for scale in (1.0, 0.5, 0.25, 0.125):
            step = delta * scale
            new_r = rotation_vector(step[:3]) @ rotation
            new_t, new_o = translation + step[3:6], offset + step[6:]
            if np.sum((centered @ new_r.T + new_t - (b + q @ new_o)) ** 2) < cost:
                rotation, translation, offset = new_r, new_t, new_o
                break
        else:
            break
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation - rotation @ origin
    return transform, offset


def distances(p, q, b, fit):
    matrix, offset = fit
    return np.linalg.norm(p @ matrix[:3, :3].T + matrix[:3, 3] - (b + q @ offset), axis=1)


def _arrays(rows):
    camera = [vector(row["point_camera_m"], (3,)) for row in rows]
    transforms = [rigid_transform(row["base_from_tool"]) for row in rows]
    p = np.asarray(camera).reshape(-1, 3)
    t = np.asarray(transforms).reshape(-1, 4, 4)
    if np.any(p[:, 2] <= 0):
        raise ValueError("相机光学坐标系的 Z 必须为正")
    return p, t[:, :3, :3], t[:, :3, 3]


def metrics(errors):
    if not len(errors):
        return None
    mm = np.asarray(errors) * 1000
    return {"count": len(mm), "rms_mm": float(np.sqrt(np.mean(mm**2))),
            "p95_mm": float(np.percentile(mm, 95)), "max_mm": float(mm.max()),
            "errors_mm": mm.tolist()}


def solve(data, *, tip_offset_m=None, inlier_mm=10.0, validation_p95_mm=6.0):
    if data["schema"] != SCHEMA or data["units"] != "m":
        raise ValueError("采样文件版本不符或坐标单位不是米")
    if not all(math.isfinite(x) and x > 0 for x in (inlier_mm, validation_p95_mm)):
        raise ValueError("误差阈值必须为正")
    rows = data["samples"]
    if any(row["split"] not in ("fit", "validation") for row in rows):
        raise ValueError("采样用途必须为 fit 或 validation")
    fit_ids = [i for i, row in enumerate(rows) if row["split"] == "fit"]
    validation_ids = [i for i, row in enumerate(rows) if row["split"] == "validation"]
    if len(fit_ids) < MIN_FIT:
        raise ValueError(f"至少采集 {MIN_FIT} 个分布在工作空间的拟合点")
    train = _arrays([rows[i] for i in fit_ids])
    validation = _arrays([rows[i] for i in validation_ids])
    p, q, _ = train
    known_offset = None if tip_offset_m is None else vector(tip_offset_m, (3,))

    rng = np.random.default_rng(42)
    subset_size = 8 if known_offset is None else 4
    indices = [np.arange(len(p))]
    indices.extend(rng.choice(len(p), subset_size, replace=False) for _ in range(128))
    best_mask, best_score = None, (-1, -float("inf"))
    for idx in indices:
        try:
            if np.linalg.matrix_rank(p[idx] - p[idx].mean(axis=0), tol=1e-4) < 2:
                continue
            trial = fit_once(*(a[idx] for a in train), known_offset)
        except (ValueError, np.linalg.LinAlgError):
            continue
        errors = distances(*train, trial)
        mask = errors <= inlier_mm * 0.001
        score = (int(mask.sum()), -float(np.median(errors[mask]))) if mask.any() else (0, -float("inf"))
        if score > best_score:
            best_mask, best_score = mask, score
    if best_mask is None or best_mask.sum() < max(MIN_FIT - 2, math.ceil(len(p) * 0.65)):
        raise ValueError("匹配点不足，检查指尖误跟踪、深度空洞以及工具姿态覆盖")

    fit = fit_once(*(a[best_mask] for a in train), known_offset)
    errors = distances(*train, fit)
    final_mask = errors <= inlier_mm * 0.001
    if final_mask.sum() < max(MIN_FIT - 2, math.ceil(len(p) * 0.65)):
        raise ValueError("复核后的拟合点不足")
    positions = p[final_mask]
    spread = np.linalg.svd(positions - positions.mean(axis=0), compute_uv=False) / math.sqrt(len(positions))
    rotations = q[final_mask]
    orientation_spread = float(np.linalg.svd((rotations - rotations.mean(axis=0)).reshape(-1, 3),
                                             compute_uv=False)[-1] / math.sqrt(len(rotations)))
    measured = metrics(distances(*validation, fit))
    geometry_ok = bool(spread[1] >= 0.025 and spread[2] >= 0.008
                       and (known_offset is not None or orientation_spread >= 0.035))
    passed = bool(geometry_ok and measured and measured["count"] >= MIN_VALIDATION
                  and measured["p95_mm"] <= validation_p95_mm and measured["max_mm"] <= 10.0)
    return {"schema": SCHEMA, "units": "m", "camera": data["camera"],
            "base_frame": data["base_frame"], "tool_frame": data["tool_frame"],
            "fit_session": data.get("session_id"),
            "base_from_camera": fit[0].tolist(), "tip_offset_tool_m": fit[1].tolist(),
            "estimated_tip_offset": known_offset is None,
            "fit": metrics(errors[final_mask]), "validation": measured,
            "rejected_fit_rows": [i + 1 for i, keep in zip(fit_ids, final_mask) if not keep],
            "fit_spread_mm": (spread * 1000).tolist(), "orientation_spread": orientation_spread,
            "geometry_ok": geometry_ok, "validation_passed": passed,
            "validation_limits_mm": {"p95": validation_p95_mm, "max": 10.0}}


def verify_existing(calibration, data):
    for key in ("schema", "units", "camera", "base_frame", "tool_frame"):
        if calibration[key] != data[key]:
            raise ValueError(f"{key} 与原标定不一致，需要重新标定")
    session = data.get("session_id")
    if not session or session in (calibration.get("fit_session"), calibration.get("verification_session")):
        raise ValueError("复验需要新采集的独立会话")
    points = _arrays(data["samples"])
    matrix = rigid_transform(calibration["base_from_camera"])
    offset = vector(calibration["tip_offset_tool_m"], (3,))
    result = metrics(distances(*points, (matrix, offset)))
    limits = calibration["validation_limits_mm"]
    passed = bool(calibration["geometry_ok"] and result and result["count"] >= MIN_VALIDATION
                  and result["p95_mm"] <= limits["p95"] and result["max_mm"] <= limits["max"])
    return {**calibration, "validation": result, "verification_session": session, "validation_passed": passed}


def synthetic_data(seed=10):
    rng = np.random.default_rng(seed)
    rotation = rotation_vector((0.16, -0.32, 0.20))
    translation = np.array((0.32, -0.16, 0.58))
    offset = np.array((0.012, -0.008, 0.113))
    rows = []
    for i in range(32):
        p = rng.uniform((-0.19, -0.16, 0.48), (0.19, 0.16, 0.88))
        tool_r = rotation_vector(rng.uniform(-0.55, 0.55, size=3))
        tool = np.eye(4)
        tool[:3, :3] = tool_r
        tool[:3, 3] = rotation @ p + translation - tool_r @ offset
        observed = p + rng.normal(0.0, 0.0007, size=3)
        if i in (4, 17):
            observed += (0.055, -0.035, 0.06)
        rows.append({"split": "fit" if i < 24 else "validation", "point_camera_m": observed.tolist(),
                     "base_from_tool": tool.tolist()})
    return {"schema": SCHEMA, "units": "m", "base_frame": "base_link", "tool_frame": "gripper_end",
            "session_id": f"synthetic-{seed}", "camera": {"synthetic": True}, "samples": rows}


def _save_report(path, report):
    save_json(path, report)
    print(json.dumps({key: report[key] for key in ("fit", "validation", "rejected_fit_rows",
                                                  "geometry_ok", "validation_passed")}, indent=2))
    return 0 if report["validation_passed"] else 3


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    capture = sub.add_parser("capture", allow_abbrev=False, help="从相机和 TF 只读采样")
    capture.add_argument("--out", type=Path, required=True)
    capture.add_argument("--base-frame", default="base_link")
    capture.add_argument("--tool-frame", default="gripper_end")
    capture.add_argument("--gravity-assist", metavar="CAN", help=argparse.SUPPRESS)
    capture.add_argument("--rs-monitor", metavar="CAN", help="只读监测 B601-RS，例如 can2，无重力切换")
    capture.add_argument("--quick", action="store_true",
                         help=f"须配合 --rs-monitor，采满 {MIN_FIT} 个拟合和 {MIN_VALIDATION} 个验证姿态后自动求解")
    add_orbbec_selection(capture.add_mutually_exclusive_group())
    synthetic = sub.add_parser("synthetic", help="生成可复现的标定测试数据")
    synthetic.add_argument("--out", type=Path, required=True)
    fit = sub.add_parser("solve", help="拟合外参并独立验证")
    fit.add_argument("samples", type=Path)
    fit.add_argument("--out", type=Path, required=True)
    fit.add_argument("--tip-offset-m", type=float, nargs=3)
    fit.add_argument("--inlier-mm", type=float, default=10.0)
    fit.add_argument("--validation-p95-mm", type=float, default=6.0)
    verify = sub.add_parser("verify", help="用新采样复验已有标定，不重新拟合")
    verify.add_argument("calibration", type=Path)
    verify.add_argument("samples", type=Path)
    verify.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.command == "capture":
        if args.gravity_assist is not None:
            parser.error("--gravity-assist 已停用。官方启动会短暂失能，有坠落风险。请停机检查，勿用旧版重试。")
        if args.quick and args.rs_monitor is None:
            parser.error("--quick 需要 --rs-monitor，例如 --rs-monitor can2")
        if args.rs_monitor is not None and not re.fullmatch(r"can[0-9]+", args.rs_monitor):
            parser.error("--rs-monitor 需要实际 SocketCAN 名称，例如 can2")
        if args.quick:
            target = args.out.with_name(args.out.stem + "-calibration.json")
            if target.exists() or target.is_symlink():
                raise FileExistsError(f"标定报告已存在 {target}，请给本次采样取新文件名")
        from .handeye_capture import capture_session

        data = capture_session(args.out, args.base_frame, args.tool_frame, ip=args.orbbec_ip,
                               serial=args.orbbec_serial, monitor_channel=args.rs_monitor, quick=args.quick)
        if args.quick:
            # Only solve once the monitor's final checks and teardown have succeeded.
            result = _save_report(target, solve(data))
            print(f"标定报告保存到 {target}，独立验证{'通过' if result == 0 else '未通过'}。")
            return result
    elif args.command == "synthetic":
        save_json(args.out, synthetic_data())
    else:
        if args.command == "verify":
            report = verify_existing(read_json(args.calibration), read_json(args.samples))
        else:
            report = solve(read_json(args.samples), tip_offset_m=args.tip_offset_m,
                           inlier_mm=args.inlier_mm, validation_p95_mm=args.validation_p95_mm)
        return _save_report(args.out, report)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, OSError, KeyError, RuntimeError, ImportError) as error:
        raise SystemExit(str(error)) from error
    except KeyboardInterrupt:
        raise SystemExit(130)
