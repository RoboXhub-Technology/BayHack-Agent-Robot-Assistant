"""Local single-hand cue. No trajectory, ROS, CAN, network or file input."""
from contextlib import closing, contextmanager
import math
from threading import Event, Lock, Thread
import time

from .orbbec import capture_slot
from .rgbd import MAX_FRAME_AGE_S
from .stage_camera import camera_packets
from .wave_view import RADIUS, TARGET_X

MAX_AGE_MS = round(MAX_FRAME_AGE_S * 1000)
HOLD_MS = 350
GAP_MS = 180
CROSS_MS = 3000


class Sweep:
    """Hold each target on distinct inference frames and traverse the middle."""
    def __init__(self, start_ms):
        self.start = start_ms
        self.last = None
        self.reset()

    def reset(self):
        self.left_at = self.since = self.palm = None
        self.crossed = False
        self.progress = self.count = 0

    @property
    def phase(self):
        return "left" if self.left_at is None else "right"

    def matched(self, now):
        return (self.phase == "right" and self.progress == 1
                and 0 <= now - self.last <= MAX_AGE_MS)

    def update(self, packet, now):
        stamp = packet["hand_ms"]
        if stamp is None or stamp <= self.start or not 0 <= now-stamp <= MAX_AGE_MS:
            self.reset()
            return
        if stamp == self.last:  # Higher video rate than hand inference.
            return
        if self.last is not None and stamp < self.last:
            raise ValueError("手势时间戳倒退")
        if ((self.last is not None and stamp-self.last > GAP_MS)
                or (self.left_at is not None and stamp-self.left_at > CROSS_MS)):
            self.reset()
        self.last = stamp
        palm = packet["palm"]
        if palm is None or not all(0 <= v <= 1 for v in palm[:2]):
            self.reset()
            return
        x, y = 1-palm[0], palm[1]  # Match the mirrored desktop view.
        if self.palm is not None and math.dist(self.palm, (x, y)) > .16:
            self.reset()
        self.palm = (x, y)
        if self.left_at is not None and .46 <= x <= .54 and .25 <= y <= .75:
            self.crossed = True
        target = TARGET_X[0 if self.left_at is None else 1]
        w, h = packet["width"], packet["height"]
        inside = math.hypot((x-target)*w, (y-.5)*h) <= RADIUS*min(w, h)
        if not inside or (self.left_at is not None and not self.crossed):
            self.since = None
            self.count = self.progress = 0
            return
        if self.since is None:
            self.since = stamp
        self.count += 1
        self.progress = min(1., (stamp-self.since)/HOLD_MS, self.count/4)
        if self.left_at is None and self.progress == 1:
            self.left_at, self.since = stamp, None
            self.progress = self.count = 0


def _ms():
    return int(time.monotonic()*1000)


class Camera:
    """The camera worker updates the cue on every observation, even between UI draws."""
    def __init__(self):
        self.lock = Lock()
        self.stop = Event()
        self.packet = self.error = self.cue = None
        self.deadline = 0

    def collect(self, source):
        try:
            with closing(source) as stream:
                for packet in stream:
                    if self.stop.is_set():
                        return
                    with self.lock:
                        self.packet = packet
                        if self.cue:
                            self.cue.update(packet, _ms())
            if not self.stop.is_set():
                raise ValueError("相机流意外结束")
        except Exception as exc:
            with self.lock:
                self.error = exc

    def _check(self, now):
        if self.error is not None:
            raise ValueError(f"相机或手部识别异常，{self.error}") from self.error
        if self.stop.is_set() or self.packet is None or not 0 <= now-self.packet["ms"] <= 600:
            raise ValueError("未收到新鲜相机画面")

    def ready(self):
        with self.lock:
            if self.error is not None or self.packet is not None:
                self._check(_ms())
                return True
            return False

    def begin(self, deadline):
        with self.lock:
            self._check(_ms())
            self.cue = Sweep(_ms())
            self.deadline = deadline
            self.next_draw = 0.

    def require_match(self):
        with self.lock:
            now = _ms()
            self._check(now)
            if time.monotonic() >= self.deadline or not self.cue.matched(now):
                raise ValueError("手势已失效或确认超时，未发令")

    def display(self, view, *, live, moving_until=None, wrist_deg=None):
        with self.lock:
            now = _ms()
            self._check(now)
            cue = self.cue
            waiting = moving_until is None
            if waiting and time.monotonic() >= self.deadline:
                raise ValueError("等待挥手超时，未发令")
            matched = cue.matched(now)
            if time.monotonic() < self.next_draw:
                return matched
            self.next_draw = time.monotonic() + .033
            fresh = cue.last is not None and 0 <= now-cue.last <= MAX_AGE_MS
            frame = self.packet["bgr"]
            data = dict(live=live, phase=cue.phase if waiting else "moving",
                        palm=cue.palm if fresh else None, progress=cue.progress if fresh else 0.,
                        remaining=max(0., (self.deadline if waiting else moving_until)-time.monotonic()))
            if live and not waiting:
                data["wrist_deg"] = wrist_deg
        view.show(frame, **data)
        return matched


@contextmanager
def wave_camera(model, serial, ip):
    with capture_slot():
        camera = Camera()
        packets = camera_packets(model, camera.stop, serial=serial, ip=ip, color_only=True, local_view=True)
        worker = Thread(target=camera.collect, args=(packets,), name="wave-camera", daemon=True)
        worker.start()
        try:
            deadline = time.monotonic()+20
            while not camera.ready():
                if time.monotonic() >= deadline:
                    raise ValueError("相机启动超时，请检查相机是否被占用")
                time.sleep(.025)
            yield camera
        finally:
            camera.stop.set()
            worker.join(timeout=4)
            if worker.is_alive():
                raise RuntimeError("未确认相机线程退出，请检查设备")
