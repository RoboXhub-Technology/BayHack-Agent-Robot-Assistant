"""Constant-space statistics for passive, single-motor RS feedback.

A position-still window spans at least one second with no gap over 100 ms
and encoder travel within STILL_SPAN_RAD. Flag possible vibration only in
such a window, when at least 20% of readings exceed SETTLED_SPEED_RAD_S
in magnitude and those readings change sign at least six times. Samples
inside the speed band do not count as reversals. These are diagnostic
indicators only and do not establish that motion is safe.
"""
from math import isfinite
from typing import Protocol

from .rs import MOTORS, SETTLED_SPEED_RAD_S
from .rs_guard import STILL_SPAN_RAD


class Feedback(Protocol):
    motor_id: int
    at: float
    position: float
    velocity: float
    torque: float
    temperature: float
    mode: int
    faults: tuple[str, ...]


class MotorStats:
    def __init__(self, name: str):
        self.name = name
        self._span_limit = STILL_SPAN_RAD[MOTORS.index(name)]
        self.latest: Feedback | None = None
        self.count = self.still_windows = self.vibration_windows = 0
        self.consecutive_vibration = 0
        self._min_c = self._max_c = self._peak_nm = self._peak_rad_s = None
        self._window_ns = None

    def update(self, feedback: Feedback):
        t, q, v = feedback.at, feedback.position, feedback.velocity
        c, torque = feedback.temperature, feedback.torque
        if not all(map(isfinite, (t, q, v, c, torque))):
            raise ValueError(f"{self.name} 反馈含非有限数值")
        # Round monotonic seconds to ns so 0.3 -> 0.4 is exactly a 100 ms gap.
        now = round(t * 1_000_000_000)
        if self.latest is None:
            self._first_ns = now
            self._first_c = self._min_c = self._max_c = c
            self._min_q = self._max_q = q
            self._peak_nm = self._peak_rad_s = 0.
        else:
            if feedback.motor_id != self.latest.motor_id or t < self.latest.at:
                raise ValueError(f"{self.name} 电机编号改变或反馈时间倒退")
            if now - self._last_ns > 100_000_000:
                self._window_ns = None
                self.consecutive_vibration = 0
        self.latest = feedback
        self._last_ns = now
        self.count += 1
        self._min_c, self._max_c = min(self._min_c, c), max(self._max_c, c)
        self._min_q, self._max_q = min(self._min_q, q), max(self._max_q, q)
        self._peak_nm = max(self._peak_nm, abs(torque))
        self._peak_rad_s = max(self._peak_rad_s, abs(v))
        self._update_window(now, q, v)

    def _update_window(self, now, q, v):
        if self._window_ns is None:
            self._window_ns = now
            self._low = self._high = q
            self._samples = self._fast = self._reversals = 0
            self._direction = 0
        self._low, self._high = min(self._low, q), max(self._high, q)
        self._samples += 1
        if abs(v) > SETTLED_SPEED_RAD_S:
            self._fast += 1
            direction = 1 if v > 0 else -1
            if self._direction == -direction:
                self._reversals += 1
            self._direction = direction
        if now - self._window_ns < 1_000_000_000:
            return
        still = self._high - self._low <= self._span_limit
        suspect = still and self._fast * 5 >= self._samples and self._reversals >= 6
        self.still_windows += int(still)
        self.vibration_windows += int(suspect)
        self.consecutive_vibration = self.consecutive_vibration + 1 if suspect else 0
        self._window_ns = None  # The closing frame belongs only to this window.

    def summary(self):
        """Return full-run extrema and mean net temperature rise per minute."""
        last_c = self.latest.temperature if self.latest is not None else None
        rise = slope = span = None
        if self.count >= 2:
            rise = last_c - self._first_c
            span = self._max_q - self._min_q
            elapsed_ns = self._last_ns - self._first_ns
            if elapsed_ns >= 5_000_000_000:
                slope = rise * 60_000_000_000 / elapsed_ns
        return {
            "name": self.name, "count": self.count,
            "last_c": last_c, "min_c": self._min_c, "max_c": self._max_c,
            "rise_c": rise, "slope_c_min": slope, "peak_nm": self._peak_nm,
            "peak_rad_s": self._peak_rad_s, "span_rad": span,
            "still_windows": self.still_windows, "vibration_windows": self.vibration_windows,
        }
