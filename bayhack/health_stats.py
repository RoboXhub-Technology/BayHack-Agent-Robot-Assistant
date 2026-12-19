"""Constant-space statistics for passive, single-motor RS feedback.

A position-still window spans at least one second with no gap over 100 ms
and encoder travel within STILL_SPAN_RAD. Flag possible vibration only in
such a window, when at least 20% of readings exceed SETTLED_SPEED_RAD_S
in magnitude and those readings change sign at least six times. Samples
inside the speed band do not count as reversals. These are diagnostic
indicators only and do not establish that motion is safe.
"""
from collections import deque
from math import isfinite
from typing import Protocol

from .rs import MOTORS, SETTLED_SPEED_RAD_S
from .rs_guard import STILL_SPAN_RAD


_NS = 1_000_000_000
_MIN_WINDOW_NS = _NS
MAX_GAP_NS = 100_000_000
FAST_DENOMINATOR = 5  # At least one in five. Compare integer counts.
MIN_REVERSALS = 6
_WINDOW_HISTORY = 8
MIN_CONSECUTIVE = 2


def window_criteria():
    """Include the actual diagnostic limits with the recorded evidence."""
    return {
        "min_duration_s": _MIN_WINDOW_NS / _NS, "max_gap_s": MAX_GAP_NS / _NS,
        "speed_abs_gt_rad_s": SETTLED_SPEED_RAD_S, "fast_fraction_min": 1 / FAST_DENOMINATOR,
        "reversals_min": MIN_REVERSALS, "consecutive_min": MIN_CONSECUTIVE,
        "span_limit_rad": dict(zip(MOTORS, STILL_SPAN_RAD)), "max_per_motor": _WINDOW_HISTORY,
    }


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
        self.latest_ns: int | None = None
        self.count = self.still_windows = self.vibration_windows = 0
        self.consecutive_vibration = 0
        self._min_c = self._max_c = self._peak_nm = self._peak_rad_s = None
        self._window_ns = None
        self._windows = deque(maxlen=_WINDOW_HISTORY)

    def update(self, feedback: Feedback):
        t, q, v = feedback.at, feedback.position, feedback.velocity
        c, torque = feedback.temperature, feedback.torque
        if not all(map(isfinite, (t, q, v, c, torque))):
            raise ValueError(f"{self.name} 反馈含非有限数值")
        # Round monotonic seconds to ns so 0.3 -> 0.4 is exactly a 100 ms gap.
        now = round(t * _NS)
        if self.latest is None:
            self._first_ns = now
            self._first_c = self._min_c = self._max_c = c
            self._min_q = self._max_q = q
            self._peak_nm = self._peak_rad_s = 0.
        else:
            if feedback.motor_id != self.latest.motor_id or t < self.latest.at:
                raise ValueError(f"{self.name} 电机编号改变或反馈时间倒退")
            if now - self.latest_ns > MAX_GAP_NS:
                self._window_ns = None
                self.consecutive_vibration = 0
        self.latest = feedback
        self.latest_ns = now
        self.count += 1
        self._min_c, self._max_c = min(self._min_c, c), max(self._max_c, c)
        self._min_q, self._max_q = min(self._min_q, q), max(self._max_q, q)
        torque_abs, speed = abs(torque), abs(v)
        self._peak_nm = max(self._peak_nm, torque_abs)
        self._peak_rad_s = max(self._peak_rad_s, speed)
        return self._update_window(now, q, v, speed, torque_abs, c)

    def _update_window(self, now, q, v, speed, torque_abs, c):
        if self._window_ns is None:
            self._window_ns = now
            self._low = self._high = q
            self._samples = self._fast = self._positive = self._reversals = 0
            self._direction = 0
            self._window_min_c = self._window_max_c = c
            self._window_speed = self._window_torque = 0.
        if c < self._window_min_c:
            self._window_min_c = c
        if c > self._window_max_c:
            self._window_max_c = c
        if speed > self._window_speed:
            self._window_speed = speed
        if torque_abs > self._window_torque:
            self._window_torque = torque_abs
        self._low, self._high = min(self._low, q), max(self._high, q)
        self._samples += 1
        if speed > SETTLED_SPEED_RAD_S:
            self._fast += 1
            direction = 1 if v > 0 else -1
            if direction == 1:
                self._positive += 1
            if self._direction == -direction:
                self._reversals += 1
            self._direction = direction
        if now - self._window_ns < _MIN_WINDOW_NS:
            return
        span = self._high - self._low
        still = span <= self._span_limit
        suspect = (still and self._fast * FAST_DENOMINATOR >= self._samples
                   and self._reversals >= MIN_REVERSALS)
        self.still_windows += int(still)
        self.vibration_windows += int(suspect)
        self.consecutive_vibration = self.consecutive_vibration + 1 if suspect else 0
        # Only complete windows allocate a record. No per-frame buffering or I/O.
        self._windows.append((self._window_ns, now, dict(
            samples=self._samples, fast_positive=self._positive, fast_negative=self._fast-self._positive,
            fast_fraction=self._fast/self._samples, reversals=self._reversals, span_rad=span,
            min_c=self._window_min_c, max_c=self._window_max_c,
            peak_rad_s=self._window_speed, peak_nm=self._window_torque,
            still=still, suspect=suspect, consecutive_vibration=self.consecutive_vibration,
        )))
        self._window_ns = None  # The closing frame belongs only to this window.
        return suspect

    def windows(self, origin_s):
        """Return recent complete windows on the report's relative time axis."""
        origin = round(origin_s * _NS)
        return [dict(start_s=(start-origin)/_NS, end_s=(end-origin)/_NS,
                     duration_s=(end-start)/_NS, **values)
                for start, end, values in self._windows]

    def summary(self):
        """Return full-run extrema and mean net temperature rise per minute."""
        last_c = self.latest.temperature if self.latest is not None else None
        rise = slope = span = None
        if self.count >= 2:
            rise = last_c - self._first_c
            span = self._max_q - self._min_q
            elapsed_ns = self.latest_ns - self._first_ns
            if elapsed_ns >= 5_000_000_000:
                slope = rise * 60_000_000_000 / elapsed_ns
        return {
            "name": self.name, "count": self.count,
            "last_c": last_c, "min_c": self._min_c, "max_c": self._max_c,
            "rise_c": rise, "slope_c_min": slope, "peak_nm": self._peak_nm,
            "peak_rad_s": self._peak_rad_s, "span_rad": span,
            "still_windows": self.still_windows, "vibration_windows": self.vibration_windows,
        }
