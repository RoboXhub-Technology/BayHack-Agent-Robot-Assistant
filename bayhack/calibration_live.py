"""Camera-only preview of two manually selected features in aligned RGB-D."""
from contextlib import ExitStack
import time

from .rgbd import Frame, LatestRgbdFrames, RgbdCamera
from .tip_tracking import MAX_GAP_S, TipResult, TipTracker


_WAITING = "等待相机彩色和深度图像"
_SELECT = "依次点击两个指尖的固定纹理点"


class LiveMonitor:
    """Call step on every display tick, including while selecting the two tips."""

    def __init__(self, *, ip=None, serial=None):
        self._ip, self._serial = ip, serial
        self._resources = None
        self._tracker = TipTracker()
        self.frame: Frame | None = None
        self.result: TipResult | None = None
        self.state, self.message = "select", _WAITING
        self.finished = False

    def __enter__(self):
        if self._resources is not None:
            raise RuntimeError("相机预览已打开")
        with ExitStack() as stack:
            source = stack.enter_context(RgbdCamera(ip=self._ip, serial=self._serial))
            self._reader = stack.enter_context(LatestRgbdFrames(source.read))
            self._camera = source.camera
            self._last = time.monotonic()
            self._resources = stack.pop_all()
        self.finished = False
        self.reselect()
        return self

    def __exit__(self, *exc):
        return self._close(*exc)

    def _close(self, *exc):
        self.finished = True
        self.frame = self.result = None
        self._tracker.reset()
        self._reader = self._camera = None
        resources, self._resources = self._resources, None
        if resources is not None:
            # Stop the reader thread before releasing its camera.
            return resources.__exit__(*exc)

    def _fail(self, reason):
        self.state, self.message = "error", reason
        try:
            self._close(None, None, None)
        except Exception as error:
            self.message += f"。关闭相机时发生错误，{error}"

    def reselect(self):
        if self.finished:
            return
        self._tracker.reset()
        self.result = None
        self.state = "select"
        self.message = _WAITING if self.frame is None else _SELECT

    def select(self, seeds):
        if self.finished or self.state != "select" or self.frame is None:
            return
        if time.monotonic() - self.frame.received_at > MAX_GAP_S:
            self.frame = None
            self.reselect()
            return
        self._track(seeds)

    def _track(self, seeds=None):
        frame = self.frame
        try:
            result = self._tracker.update(frame.bgr, frame.depth_m, self._camera,
                                          frame.device_us * 1e-6, seeds=seeds)
        except Exception as error:
            self._fail(f"指尖跟踪失败，{error}")
            return
        if not result.tips:
            self.reselect()
            self.message = result.reason
            return
        # A single missing depth frame can retain a valid pixel pair.
        self.result = result
        self.state = "running"
        self.message = "双指跟踪有效，仅供预览" if result.ok else "指尖深度暂时缺失，等待下一帧"

    def step(self):
        if self._resources is None:
            return
        try:
            frame = self._reader.read()
        except Exception as error:
            self._fail(f"相机取帧失败，{error}")
            return

        # Device timestamps measure image-to-image gaps. Host monotonic time
        # also detects a stalled stream while the device sends nothing.
        now = time.monotonic()
        if frame is None or not 0 <= now - frame.received_at <= MAX_GAP_S:
            if now - self._last >= 6:
                self._fail("已连续 6 秒未收到有效彩深图像，请检查相机连接和占用情况")
            elif now - self._last > MAX_GAP_S and self.frame is not None:
                self.frame = None
                self.reselect()
            return
        first = self.frame is None
        self.frame = frame
        if self.state == "running":
            # Two distinct device frames may share one coarse host clock tick.
            if not 0 <= frame.received_at - self._last <= MAX_GAP_S:
                self.reselect()
                self.message = "相机画面中断，请重新选点"
            else:
                self._track()
        elif first:
            self.message = _SELECT
        self._last = frame.received_at
