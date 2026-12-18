"""CLI for image questions, symbolic pick-and-place and Jetson timing."""
import argparse
import json
import math
from pathlib import Path
import statistics
import sys

import cv2

from .client import LocalModel
from .orbbec import add_orbbec_selection
from .planning import Observation, pick_to_tray
from .vision import data_uri, pixel_box, read_frame, save


def arguments(argv):
    parser = argparse.ArgumentParser(prog="python3 -m bayhack")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("health", help="检查模型、版本和视觉能力")
    sub.add_parser("smoke", help="用真实模型测试已知目标和不存在的目标")
    demo = sub.add_parser("demo", help="离线测试图和模拟臂，不需要模型")
    demo.add_argument("--out", type=Path)
    rgbd = sub.add_parser("rgbd-check", help="检查 Orbbec 彩深同步、对齐和有效深度")
    add_orbbec_selection(rgbd.add_mutually_exclusive_group())
    for name, help_text in [
        ("capture", "保存单帧，无需模型"), ("ask", "单图问答"),
        ("plan", "定位目标并预览取放"), ("bench", "重复同一张图的定位请求")]:
        cmd = sub.add_parser(name, help=help_text)
        source = cmd.add_mutually_exclusive_group(required=True)
        source.add_argument("--image", type=Path, help="本地图片")
        source.add_argument("--camera", type=int, help="OpenCV 相机编号，Linux 对应 /dev/videoN")
        source.add_argument("--orbbec", action="store_true", help="从单台 USB Orbbec 相机读取彩色帧")
        add_orbbec_selection(source)
        source.add_argument("--sample", action="store_true", help="使用内置几何图案")
        cmd.add_argument("--max-side", type=int, default=960, help="等比缩放长边，默认 960")
        if name == "ask":
            cmd.add_argument("--question", default="描述画面中的物体、颜色和相对位置。")
        if name in ("plan", "bench"):
            cmd.add_argument("--target", required=True, help="单个物体名称，例如 红色方块")
        if name == "plan":
            cmd.add_argument("--simulate", action="store_true", help="输出模拟臂的状态变化")
        if name in ("capture", "plan"):
            cmd.add_argument("--out", type=Path, required=name == "capture", help="另存图片，拒绝覆盖")
        if name == "bench":
            cmd.add_argument("--runs", type=int, default=10)
    args = parser.parse_args(argv)
    if args.command == "demo":
        args.image, args.camera, args.max_side = None, None, 960
        args.target, args.simulate = "红色方块", True
    if not 128 <= getattr(args, "max_side", 960) <= 1920:
        parser.error("--max-side 应在 128 至 1920 之间")
    if not 1 <= getattr(args, "runs", 1) <= 1000:
        parser.error("--runs 应在 1 至 1000 之间")
    for key, limit in [("target", 80), ("question", 1000)]:
        if hasattr(args, key) and not 1 <= len(getattr(args, key).strip()) <= limit:
            parser.error(f"--{key} 应包含 1 至 {limit} 个字符")
    return args


def smoke(client):
    from .vision import sample

    report = client.health()
    uri = data_uri(sample())
    positive, first = client.infer(uri, "红色方块", locate=True)
    negative, second = client.infer(uri, "黄色五角星", locate=True)
    left, top, right, bottom = positive.box
    intersection = max(0, min(325, right) - max(125, left)) * max(0, min(667, bottom) - max(333, top))
    union = 200 * 334 + (right - left) * (bottom - top) - intersection
    iou = intersection / union
    passed = positive.rejection() is None and iou >= 0.5 and negative.status == "missing"
    return dict(report, passed=passed, red_square={"status": positive.status, "bbox_2d": positive.box,
                "iou": round(iou, 3), **first}, yellow_star={"status": negative.status, **second})


def benchmark(client, uri, target, runs):
    # Fail on invalid replies instead of dropping slow or unsuccessful samples.
    _, warmup = client.infer(uri, target, locate=True)
    samples = []
    for _ in range(runs):
        obs, timings = client.infer(uri, target, locate=True)
        samples.append({**timings, "status": obs.status, "rejection": obs.rejection(),
                        "bbox_2d": obs.box})
    latency = sorted(row["request_ms"] for row in samples)
    rates = [row["decode_tok_s"] for row in samples if row["decode_tok_s"] is not None]
    return {"runs": runs, "warmup_ms": warmup["request_ms"],
            "request_p50_ms": statistics.median(latency),
            "request_p95_ms": latency[math.ceil(0.95 * runs) - 1],
            "median_decode_tok_s": statistics.median(rates) if rates else None,
            "accepted": sum(row["rejection"] is None for row in samples), "samples": samples}


def execute(args):
    if args.command == "rgbd-check":
        from .rgbd import check_rgbd

        return check_rgbd(ip=args.orbbec_ip, serial=args.orbbec_serial)
    if args.command == "health":
        return LocalModel().health()
    if args.command == "smoke":
        return smoke(LocalModel())
    frame = read_frame(args)
    result = {"frame_wh": [frame.shape[1], frame.shape[0]]}
    if args.command == "capture":
        save(frame, args.out)
        return dict(result, output=str(args.out))
    if args.command == "demo":
        # A known fixture exercises the exact same parser, guards and simulator.
        obs = Observation.parse('{"status":"found","bbox_2d":[125,333,325,667],"reason":"预设测试框"}')
        result["source"] = "mock_observation_no_model"
    else:
        client = LocalModel()
        result.update(client.health())
        uri = data_uri(frame)
        if args.command == "ask":
            answer, timings = client.infer(uri, args.question)
            return dict(result, answer=answer, **timings)
        if args.command == "bench":
            return dict(result, target=args.target, **benchmark(client, uri, args.target, args.runs))
        obs, timing = client.infer(uri, args.target, locate=True)
        result.update(timing)
    box = obs.box if obs.status == "found" else None
    if args.out:
        save(frame, args.out, box)
        result["output"] = str(args.out)
    return dict(result, target=args.target, status=obs.status, reason=obs.reason, bbox_2d=box,
                bbox_pixels=pixel_box(box, frame) if box else None,
                plan=pick_to_tray(obs, args.simulate))


def main(argv=None):
    args = arguments(argv)
    try:
        report = execute(args)
        print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
        return 0 if report.get("plan", {}).get("accepted", True) and report.get("passed", True) else 3
    except (ValueError, OSError, cv2.error) as exc:
        print(f"失败，{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
