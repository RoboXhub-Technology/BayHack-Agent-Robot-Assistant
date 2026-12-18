"""Single-hand camera packets for the stage display, independent of the robot."""
from base64 import b64encode
from concurrent.futures import ThreadPoolExecutor, wait
from contextlib import ExitStack
import math
from pathlib import Path
from threading import Event
import time


def _landmarks(hands, camera, depth):
    if len(hands) != 1 or len(hands[0]) != 21:
        return None, None, None
    points = [[float(p.x), float(p.y)] for p in hands[0]]
    if not all(0 <= value <= 1 for pair in points for value in pair):
        return None, None, None

    def location(x, y, radius):
        # Depth is registered to the original color stream, not the JPEG.
        xy = (x * (camera.width - 1), y * (camera.height - 1))
        xyz = camera.point(xy, depth, radius=radius) if depth is not None else None
        z_mm = None
        if xyz is not None and 0 < xyz[2] < 5:
            z_mm = round(float(xyz[2]) * 1000, 1)
        return [x, y, z_mm]

    # Same wrist and four MCP landmarks as hand_view, without TF dependencies.
    palm = [sum(points[i][axis] for i in (0, 5, 9, 13, 17)) / 5 for axis in (0, 1)]
    return points, location(*palm, radius=4), location(*points[0], radius=3)


def camera_packets(model: Path, stop: Event, *, serial=None, ip=None, color_only=False,
                   desk=None, recording=None, local_view=False):
    """Yield fresh JPEGs with separately timestamped 2D/optical-Z measurements.

    Only one inference may be in flight. Its color, depth and timestamp always
    come from the same observation. New video never gives an old hand a new ID.
    """
    if stop.is_set():
        return
    if desk is not None and (color_only or recording is None):
        raise ValueError("桌面采样需要 RGB-D 和采样页面")
    if not model.is_file():
        raise FileNotFoundError(model)
    if ip is not None and serial is not None:
        raise ValueError("网口 IP 和 USB 序列号只能选一种")
    try:
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions, vision
    except ImportError as error:
        raise ValueError("需要 MediaPipe Tasks，请参照 docs/hand-interaction.md 安装") from error
    import cv2
    from .rgbd import LatestRgbdFrames, MAX_FRAME_AGE_S, RgbdCamera

    # Ask for two hands so a second participant invalidates the measurement.
    options = vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=str(model), delegate=BaseOptions.Delegate.CPU),
        running_mode=vision.RunningMode.VIDEO, num_hands=2,
        min_hand_detection_confidence=0.65, min_hand_presence_confidence=0.65,
        min_tracking_confidence=0.60,
    )
    with ExitStack() as stack:
        detector = stack.enter_context(vision.HandLandmarker.create_from_options(options))
        if stop.is_set():
            return
        capture = stack.enter_context(RgbdCamera(serial=serial, ip=ip, preview=True, color_only=color_only))
        frames = stack.enter_context(LatestRgbdFrames(capture.read))
        worker = stack.enter_context(ThreadPoolExecutor(max_workers=1, thread_name_prefix="stage-hand"))
        camera = capture.camera
        width = min(camera.width, 800)
        height = round(camera.height * width / camera.width)
        last_device_us = last_ms = -1
        packet_id = 0
        last_desk_ms = -1
        job = observation = None

        def detect(view, frame, stamp):
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(view, cv2.COLOR_BGR2RGB))
            result = detector.detect_for_video(image, stamp)
            hand = _landmarks(result.hand_landmarks, camera, frame.depth_m)
            return stamp, frame, len(result.hand_landmarks), hand

        while not stop.is_set():
            frame = frames.read()
            if stop.is_set():
                return
            if job is not None and job.done():
                observation, job = job.result(), None
            if (frame is None or not math.isfinite(frame.device_us) or frame.device_us <= last_device_us
                    or not 0 <= time.monotonic() - frame.received_at <= MAX_FRAME_AGE_S):
                continue
            if frame.host_epoch_s is not None and not abs(time.time() - frame.host_epoch_s) <= MAX_FRAME_AGE_S:
                continue
            ms = int(frame.received_at * 1000)
            if ms <= last_ms:
                continue
            last_device_us, last_ms = frame.device_us, ms
            view = frame.bgr
            if width < camera.width:
                view = cv2.resize(view, (width, height), interpolation=cv2.INTER_AREA)
            if job is None:
                job = worker.submit(detect, view, frame, ms)
            if local_view:
                # The desktop view can render BGR directly. Do not incur a
                # JPEG round trip or start an HTTP server for local gestures.
                picture = {"bgr": view}
            else:
                ok, jpeg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 82])
                if not ok:
                    raise ValueError("比赛画面 JPEG 编码失败")
                picture = {"jpg": b64encode(jpeg).decode("ascii")}
            # The web preview can display newer video with an older hand.
            # The local cue consumes each inference with its own image so a
            # new detection cannot replace an unconsumed multi-hand result.
            if local_view or wait([job], timeout=.008).done:
                observation, job = job.result(), None
            elapsed = time.monotonic() - frame.received_at
            if stop.is_set():
                return
            if not 0 <= elapsed <= MAX_FRAME_AGE_S:
                continue
            if frame.host_epoch_s is not None and not abs(time.time() - frame.host_epoch_s) <= .20:
                continue
            hand_ms = points = palm = wrist = None
            if observation is not None:
                stamp, source, hands, hand = observation
                epoch = source.host_epoch_s
                if (0 <= time.monotonic()-source.received_at <= MAX_FRAME_AGE_S and
                        (epoch is None or abs(time.time()-epoch) <= .20)):
                    hand_ms = stamp
                    points, palm, wrist = hand
                    if desk is not None and stamp > last_desk_ms:
                        last_desk_ms = stamp
                        desk.observe(camera, capture.profile, source, stamp, hands, palm, wrist,
                                     active=recording(stamp))
            packet_id += 1
            yield {"id": packet_id, **picture, "width": width, "height": height, "ms": ms,
                   "hand_ms": hand_ms, "points": points, "palm": palm, "wrist": wrist,
                   "delay": elapsed * 1000, **({"desk": desk.snapshot()} if desk is not None else {})}
