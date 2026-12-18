"""Read-only palm matching, gripper alignment and wrist lift preview."""
from __future__ import annotations

import argparse
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
import math
from pathlib import Path
import time

import cv2
import numpy as np

from .handeye import read_json, rigid_transform, vector
from .orbbec import add_orbbec_selection
from .rgbd import RgbdCamera
from .robot_tf import RobotTF

PALM_LANDMARKS = (0, 5, 9, 13, 17)
WINDOW = "BayHack palm and wrist preview"


@dataclass(frozen=True)
class Hand:
    palm_uv: tuple
    wrist_uv: tuple
    palm_m: np.ndarray | None
    wrist_m: np.ndarray | None


def hand_points(landmarks, camera, depth):
    if len(landmarks) != 21:
        return None
    pixels = np.array([(landmarks[i].x * (camera.width - 1), landmarks[i].y * (camera.height - 1))
                       for i in PALM_LANDMARKS], dtype=float)
    if (not np.isfinite(pixels).all() or np.any(pixels < 0)
            or np.any(pixels[:, 0] >= camera.width) or np.any(pixels[:, 1] >= camera.height)):
        return None
    palm = tuple(pixels.mean(axis=0))
    wrist = tuple(pixels[0])
    return Hand(palm, wrist, camera.point(palm, depth, radius=4), camera.point(wrist, depth, radius=3))


def target_points(width, height, count, seed):
    if not 1 <= count <= 9:
        raise ValueError("目标数量须为 1 至 9")
    grid = [(round(x * (width - 1)), round(y * (height - 1)))
            for y in (0.28, 0.50, 0.72) for x in (0.27, 0.50, 0.73)]
    order = np.random.default_rng(seed).permutation(len(grid))[:count]
    return [grid[i] for i in order]


class MatchGate:
    """Use increasing timestamps and contiguous valid frames for each match."""
    def __init__(self, dwell=0.18, max_gap=0.18):
        self.dwell = dwell
        self.max_gap = max_gap
        self.reset()

    def reset(self):
        self.last = None
        self.since = None
        self.count = 0
        self.matched = False

    def update(self, match, stamp):
        contiguous = self.last is None or 0 < stamp - self.last <= self.max_gap
        self.last = stamp
        if not match or not contiguous:
            self.since = None
            self.count = 0
            self.matched = False
            return False
        if self.matched:
            return False
        if self.since is None:
            self.since = stamp
        self.count += 1
        if self.count >= 3 and stamp - self.since >= self.dwell:
            self.matched = True
            return True
        return False


def compare(hand, target, reference_depth_m, radius_px, tolerance_m):
    if hand is None or hand.palm_m is None or target is None:
        return None
    pixel_error = math.dist(hand.palm_uv, target)
    depth_error = abs(float(hand.palm_m[2]) - reference_depth_m)
    depth_matches = depth_error <= tolerance_m or math.isclose(depth_error, tolerance_m, abs_tol=1e-7)
    return pixel_error, depth_error, pixel_error <= radius_px and depth_matches


def plane_depth(camera, pixel, base_from_camera, height_m):
    dz = float(base_from_camera[2, :3] @ camera.ray(pixel))
    depth = (height_m - base_from_camera[2, 3]) / dz if abs(dz) > 1e-6 else math.inf
    if not 0.18 <= depth <= 5.0:
        raise ValueError("虚拟平面在目标光线上没有有效深度，请检查相机和基座平面高度")
    return depth


def wrist_lift(wrist_camera_m, base_from_camera, lift_m):
    start = base_from_camera[:3, :3] @ wrist_camera_m + base_from_camera[:3, 3]
    return start, start + np.array((0.0, 0.0, lift_m))


def _camera_from_base(point, base_from_camera):
    return base_from_camera[:3, :3].T @ (point - base_from_camera[:3, 3])


def _visible_pixel(camera, point):
    uv = camera.project(point)
    if uv is not None and 0 <= uv[0] < camera.width - .5 and 0 <= uv[1] < camera.height - .5:
        return uv
    return None


def _draw_hand(view, hand, base_from_camera, radius_px):
    if hand is None:
        return
    for label, uv, point, color in (("palm", hand.palm_uv, hand.palm_m, (30, 230, 120)),
                                    ("wrist", hand.wrist_uv, hand.wrist_m, (255, 170, 45))):
        pixel = tuple(map(round, uv))
        cv2.circle(view, pixel, 5, color, -1)
        depth = "depth unavailable" if point is None else f"z {point[2] * 1000:.0f} mm"
        cv2.putText(view, f"{label}  {depth}", (pixel[0] + 8, max(20, pixel[1] - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, .54, color, 2)
    if radius_px:
        cv2.circle(view, tuple(map(round, hand.palm_uv)), radius_px, (30, 230, 120), 1)
    if base_from_camera is not None and hand.wrist_m is not None:
        base = base_from_camera[:3, :3] @ hand.wrist_m + base_from_camera[:3, 3]
        text = "wrist base  " + " ".join(f"{p * 1000:+.0f}" for p in base) + " mm"
        cv2.putText(view, text, (12, view.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, .58, (255, 170, 45), 2)


def _tool_point(camera, tf, frame, base_from_camera, tool_offset):
    live = tf.read(frame.host_epoch_s)
    if live is None:
        return
    _, base_from_tool = live
    base_tip = base_from_tool[:3, :3] @ tool_offset + base_from_tool[:3, 3]
    camera_tip = _camera_from_base(base_tip, base_from_camera)
    uv = _visible_pixel(camera, camera_tip)
    return (uv, float(camera_tip[2])) if uv is not None else None


def _draw_tool(view, tool):
    pixel = tuple(map(round, tool[0]))
    color = (255, 210, 80)
    cv2.drawMarker(view, pixel, color, cv2.MARKER_CROSS, 18, 2)
    cv2.putText(view, f"gripper center  z {tool[1] * 1000:.0f} mm", (pixel[0] + 8, max(20, pixel[1] - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, .50, color, 1)


def _draw_lift(view, camera, hand, base_from_camera, lift_mm):
    label = f"Virtual wrist lift  +{lift_mm:g} mm"
    if hand is None or hand.wrist_m is None:
        return label + "  |  need one wrist with valid depth"
    start, end = wrist_lift(hand.wrist_m, base_from_camera, lift_mm * .001)
    label += f"  |  base Z {start[2] * 1000:.0f} to {end[2] * 1000:.0f} mm"
    uv = _visible_pixel(camera, _camera_from_base(end, base_from_camera))
    if uv is None:
        return label + "  |  target outside view"
    a, b = tuple(map(round, hand.wrist_uv)), tuple(map(round, uv))
    color = (40, 200, 255)
    cv2.arrowedLine(view, a, b, color, 2, tipLength=.22)
    cv2.circle(view, b, 7, color, 2)
    return label


def run(args):
    try:
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions
        from mediapipe.tasks.python import vision
    except ImportError as error:
        raise ValueError("需要 MediaPipe Tasks，请参照 docs/hand-interaction.md 安装") from error
    if not args.model.is_file():
        raise FileNotFoundError(args.model)
    calibration = read_json(args.calibration) if args.calibration else None
    options = vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=str(args.model), delegate=BaseOptions.Delegate.CPU),
        running_mode=vision.RunningMode.VIDEO, num_hands=2,
        min_hand_detection_confidence=0.65, min_hand_presence_confidence=0.65,
        min_tracking_confidence=0.60,
    )
    with ExitStack() as stack:
        capture = stack.enter_context(RgbdCamera(ip=args.orbbec_ip, serial=args.orbbec_serial))
        camera = capture.camera
        detector = stack.enter_context(vision.HandLandmarker.create_from_options(options))
        tf, base_from_camera, tool_offset = None, None, None
        if args.calibration:
            if (not isinstance(calibration, dict) or calibration.get("validation_passed") is not True
                    or calibration.get("camera") != capture.profile):
                raise ValueError("标定尚未通过独立验证，或当前相机和流配置不一致")
            base_from_camera = rigid_transform(calibration["base_from_camera"])
            if args.lift_mm is None:
                tool_offset = vector(calibration["tip_offset_tool_m"], (3,))
                tf = stack.enter_context(RobotTF(calibration["base_frame"], calibration["tool_frame"]))
        targets, depths = [], []
        if args.depth_mm is not None or args.plane_base_z_mm is not None:
            targets = target_points(camera.width, camera.height, args.count, args.seed)
            if args.depth_mm is not None:
                depths = [args.depth_mm * .001] * len(targets)
            else:
                depths = [plane_depth(camera, pixel, base_from_camera, args.plane_base_z_mm * .001) for pixel in targets]
        if args.lift_mm is None and args.radius_px >= min(camera.width, camera.height) * 0.10:
            raise ValueError("像素半径须小于图像短边的 10%，以分开虚拟目标")
        gate, index = MatchGate(), 0
        stamps = deque(maxlen=90)
        measured_ms = deque(maxlen=10_000)
        invalid_frames = 0
        last_ms = -1
        waiting = np.zeros((camera.height, camera.width, 3), dtype=np.uint8)
        cv2.putText(waiting, "Waiting for synchronized RGB-D", (12, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, .68, (235, 220, 100), 2)
        try:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        except cv2.error as error:
            raise ValueError("实时预览需要 Jetson 桌面终端和支持窗口的 OpenCV") from error
        try:
            while True:
                frame = capture.read()
                if frame is None:
                    invalid_frames += 1
                    gate.reset()
                    cv2.imshow(WINDOW, waiting)
                else:
                    image = mp.Image(image_format=mp.ImageFormat.SRGB,
                                     data=cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2RGB))
                    timestamp_ms = max(last_ms + 1, frame.device_us // 1000)
                    last_ms = timestamp_ms
                    result = detector.detect_for_video(image, timestamp_ms)
                    hand = hand_points(result.hand_landmarks[0], camera, frame.depth_m) if (
                        len(result.hand_landmarks) == 1) else None
                    elapsed = time.monotonic() - frame.received_at
                    fresh = elapsed <= 0.15 and (frame.host_epoch_s is None or
                                                 abs(time.time() - frame.host_epoch_s) <= 0.20)
                    stamps.append(elapsed * 1000)
                    measured_ms.append(elapsed * 1000)
                    invalid_frames += int(not fresh)
                    hand = hand if fresh else None
                    tool = _tool_point(camera, tf, frame, base_from_camera, tool_offset) if tf and fresh else None
                    view = frame.bgr.copy()
                    if args.lift_mm is not None:
                        label = _draw_lift(view, camera, hand, base_from_camera, args.lift_mm)
                    else:
                        if args.tool_match:
                            reference = tool
                        else:
                            reference = (targets[index], depths[index]) if index < len(targets) else None
                        errors = compare(hand, *reference, args.radius_px, args.tolerance_mm * .001) if reference else None
                        within_limits = bool(errors and errors[2])
                        matched_now = gate.update(within_limits, frame.received_at)
                        if args.tool_match:
                            label = "Gripper alignment | " + ("stable match" if gate.matched else "observing")
                            if matched_now:
                                print("观察到夹爪中心与手掌稳定匹配", flush=True)
                            if tool is None:
                                label += "  |  need fresh gripper TF in view"
                        else:
                            if matched_now:
                                index += 1
                                gate.reset()
                                print(f"虚拟目标 {index}/{len(targets)} 已匹配", flush=True)
                            label = f"Virtual targets {index}/{len(targets)}"
                            if reference:
                                target, reference_depth = reference
                                color = (0, 220, 100) if within_limits else (0, 190, 245)
                                cv2.drawMarker(view, target, color, cv2.MARKER_DIAMOND, 19, 2)
                                label += f"   z {reference_depth * 1000:.0f} mm"
                        if reference:
                            if errors:
                                label += f"   error {errors[0]:.1f} px / {errors[1]*1000:.1f} mm"
                            else:
                                label += "   need one palm with valid depth"
                    _draw_hand(view, hand, base_from_camera, args.radius_px if args.lift_mm is None else 0)
                    if tool:
                        _draw_tool(view, tool)
                    cv2.putText(view, label, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, .57, (235, 220, 100), 2)
                    cv2.putText(view, f"CPU hand preview P95 {np.percentile(stamps, 95):.0f} ms  |  Q quit",
                                (12, 62), cv2.FONT_HERSHEY_SIMPLEX, .56, (235, 220, 100), 1)
                    cv2.imshow(WINDOW, view)
                if (cv2.waitKey(1) & 0xFF) in (27, ord("q")):
                    break
        finally:
            cv2.destroyWindow(WINDOW)
        if measured_ms:
            p50, p95 = np.percentile(measured_ms, (50, 95))
            print(f"处理耗时 P50 {p50:.1f} ms，P95 {p95:.1f} ms。样本 {len(measured_ms)}，无效取帧或超龄 {invalid_frames} 次。")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True, help="MediaPipe hand_landmarker.task")
    add_orbbec_selection(parser.add_mutually_exclusive_group())
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--depth-mm", type=float, help="虚拟交互平面的光学深度")
    mode.add_argument("--plane-base-z-mm", type=float, help="基座坐标系中虚拟交互平面高度，需要已验收外参")
    mode.add_argument("--tool-match", action="store_true", help="用实时 TF 夹爪中心做只读匹配，需要已验收外参")
    mode.add_argument("--lift-mm", type=float, help="沿基座 Z 轴显示腕部抬升目标，需要已验收外参")
    parser.add_argument("--radius-px", type=int, default=32)
    parser.add_argument("--tolerance-mm", type=float, default=10.0)
    parser.add_argument("--count", type=int, default=6)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--calibration", type=Path, help="可选已验收外参，用于显示腕部和机器人指尖位置")
    args = parser.parse_args(argv)
    if args.depth_mm is not None and not 180 <= args.depth_mm <= 5000:
        parser.error("--depth-mm 必须在 180 到 5000 之间")
    if args.plane_base_z_mm is not None and (not args.calibration or not math.isfinite(args.plane_base_z_mm)):
        parser.error("--plane-base-z-mm 需要有效高度和 --calibration")
    if args.tool_match and not args.calibration:
        parser.error("--tool-match 需要 --calibration")
    if args.lift_mm is not None and (not args.calibration or not 0 < args.lift_mm <= 300):
        parser.error("--lift-mm 需要 --calibration 和 0 到 300 mm 范围内的正高度")
    if not (1 <= args.radius_px and 0 < args.tolerance_mm <= 100 and 1 <= args.count <= 9 and args.seed >= 0):
        parser.error("检查虚拟深度、半径、深度容差、目标数量和 seed")
    run(args)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError) as error:
        raise SystemExit(str(error)) from error
