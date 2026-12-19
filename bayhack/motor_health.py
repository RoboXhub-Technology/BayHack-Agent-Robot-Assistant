"""Passive RS supervision. A trip inhibits BayHack, never commands a motor."""
from collections import deque
from datetime import datetime, timezone
from itertools import islice
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

from .health_stats import MAX_GAP_NS, MIN_CONSECUTIVE, MotorStats, window_criteria
from .rs import MOTORS, require
from .rs_can_feedback import PassiveCAN
from .stillness import MIN_SPAN_NS, analyze_window, describe_issue, reversal_issue


# Project inhibition thresholds, independent of the drive's own thermal trips.
STOP_C = 60.
_NS = 1_000_000_000
MAX_AGE = MAX_GAP_NS / _NS
STARTUP_S = 1.
WARMUP_S = 2.2
POST_S = 2.
EVIDENCE_DIR = Path.home() / ".local/state/bayhack/motor-health"


class Recorder:
    """One run, one immutable first fault. Only the live reader can gate actions."""

    def __init__(self, channel, start, *, synthetic=False, strict_reversals=False):
        self.channel = channel
        self.start = start
        self.started_utc = datetime.now(timezone.utc).isoformat()
        self.synthetic = synthetic
        self.strict_reversals = strict_reversals
        self.reversal_warnings = set()
        self.axes = [MotorStats(name) for name in MOTORS]
        self.first = [None] * 7
        self.fault = None
        self.series = deque(maxlen=3100)  # 10 Hz, at most ~5 minutes, including post-trigger
        # Per-axis buffers prevent a high-rate joint from evicting the
        # slower gripper. The receive thread only appends frame references.
        self.traces = [deque(maxlen=4096) for _ in MOTORS]
        self._trigger = None
        self.last_hold = None
        self.next_point = start

    def trip(self, now, reason):
        if self.fault is None:
            self.fault = {"at_s": round(max(0., now-self.start), 6), "reason": str(reason)}
            self.record(now)

    def latest(self, now):
        now_ns = round(now * _NS)
        return [a.latest if a.latest and now_ns-a.latest_ns <= MAX_GAP_NS else None for a in self.axes]

    def record(self, now):
        def column(attr):
            return [round(getattr(f, attr), 7) if f else None for f in frames]

        frames = self.latest(now)
        t = round(max(0., now-self.start), 6)
        if self.series and t <= self.series[-1]["t"]:
            self.series.pop()
        self.series.append(dict(t=t, q=column("position"), v=column("velocity"),
                                tau=column("torque"), c=column("temperature")))
        self.next_point = now+.09999

    def feed(self, sample, now):
        """Check every raw frame, including faults that vanish before the next ROS publish."""
        i = sample.motor_id-1
        if not (0 <= i < 7 and all(math.isfinite(x) for x in (
                sample.at, sample.position, sample.velocity, sample.torque, sample.temperature))):
            self.trip(now, "电机身份或反馈数值无效")
            return
        name, axis = MOTORS[i], self.axes[i]
        # Compare kernel timestamps at nanosecond precision, including exactly 100 ms.
        sample_ns = round(sample.at * _NS)
        if not self.start <= sample.at <= now+.001 or round(now * _NS)-sample_ns > MAX_GAP_NS:
            self.trip(now, f"{name} CAN 接收时间异常或已过期")
            return
        if axis.latest:
            gap = sample.at-axis.latest.at
            if sample_ns <= axis.latest_ns:
                self.trip(now, f"{name} CAN 时间未递增")
                return
            if sample_ns-axis.latest_ns > MAX_GAP_NS:
                self.trip(now, f"{name} 反馈中断 {gap:.3f} 秒")
        else:
            if sample.at-self.start > STARTUP_S:
                self.trip(now, f"{name} 首帧超时")
            self.first[i] = sample.at
        closed_suspect = axis.update(sample)
        self.traces[i].append(sample)
        if sample.faults:
            self.trip(now, f"{name} 电机故障位 {', '.join(sample.faults)}，{sample.temperature:.1f} °C")
        elif sample.mode != 2:
            self.trip(now, f"{name} 模式码 {sample.mode}，需要已使能状态 2")
        elif sample.temperature <= 0:
            self.trip(now, f"{name} 温度 {sample.temperature:.1f} °C，请核实室内工位的温度反馈")
        elif sample.temperature >= STOP_C:
            self.trip(now, f"{name} 温度 {sample.temperature:.1f} °C，已达到项目阻断条件（≥ {STOP_C:g} °C）")
        elif self.fault is None and closed_suspect and axis.consecutive_vibration >= MIN_CONSECUTIVE:
            self._check_reversals(i, now)

    def _check_reversals(self, i, now):
        # A sign count alone is not a measurement of travel. Check both raw
        # windows AND their boundary, exactly once per closing CAN frame.
        axis = self.axes[i]
        first, last = axis.windows(self.start)[-2:]
        reason = "已启用原始换向计数单独阻断"
        if not self.strict_reversals:
            count = first["samples"] + last["samples"]
            frames = self.traces[i]
            reason = "两窗原频记录不完整"
            if len(frames) >= count:
                rows = [(f.at, f.position, f.velocity, f.torque)
                        for f in islice(frames, len(frames)-count, None)]
                reason = reversal_issue(axis.name, rows, first["samples"])
                if reason is None:
                    # This only suppresses a counter-only persistent trip.
                    # A warning NEVER counts as a successful hold check.
                    self.reversal_warnings.add(axis.name)
                    return
        self._trigger = axis.name, tuple(self.traces[i])
        self.trip(now, f"{axis.name} 连续两个低位移窗口速度频繁换向。末窗 {last['samples']} 帧，"
                  f"超限 {last['fast_fraction']:.1%}，换向 {last['reversals']} 次，"
                  f"位置极差 {last['span_rad']:.6f} rad。{reason}")

    def tick(self, now):
        now_ns = round(now * _NS)
        for name, axis in zip(MOTORS, self.axes):
            if axis.latest is None:
                if now-self.start > STARTUP_S:
                    self.trip(now, f"缺少 {name} 的 RS 帧，请核对通道、主机 ID 和控制器状态")
            elif now_ns-axis.latest_ns > MAX_GAP_NS:
                self.trip(now, f"{name} 反馈超过 {MAX_AGE*1000:g} ms 未更新")
        if now >= self.next_point and any(t is not None for t in self.first):
            self.record(now)

    def ready(self):
        return self.fault is None and all(
            first is not None and round(axis.latest.at-first, 9) >= WARMUP_S
            for first, axis in zip(self.first, self.axes))

    def recent_holds(self):
        """Snapshot at least 350 ms per motor, including the left boundary."""
        windows = {}
        for name, trace in zip(MOTORS, self.traces):
            samples = []
            if trace:
                edge = round(trace[-1].at*_NS)-MIN_SPAN_NS
                for f in reversed(trace):
                    samples.append((f.at, f.position, f.velocity, f.torque))
                    if round(f.at*_NS) <= edge:
                        break
                samples.reverse()
            windows[name] = samples
        return windows

    def _trace(self, name, frames):
        origin = round(self.start*_NS)
        return {"name": name, "columns": ["t_s", "q_rad", "v_rad_s", "tau_nm", "temp_c"],
                "samples": [[(round(f.at*_NS)-origin)/_NS, f.position, f.velocity,
                             f.torque, f.temperature] for f in frames]}

    def report(self, now):
        self.record(now)
        from .health_replay import analyze_recorded_windows
        windows = {a.name: a.windows(self.start) for a in self.axes}
        traces = {name: self._trace(name, frames) for name, frames in zip(MOTORS, self.traces) if frames}
        for name, trace in traces.items():
            for window, result in analyze_recorded_windows(name, trace, windows[name]):
                window["stillness"] = result
        return {"format": "bayhack.motor-health.v1", "channel": self.channel,
                "started_utc": self.started_utc, "duration_s": round(now-self.start, 6),
                "synthetic": self.synthetic, "motion_authorized": False, "stop_c": STOP_C,
                "fault": self.fault, "motors": [a.summary() for a in self.axes],
                "window_criteria": window_criteria(), "strict_reversals": self.strict_reversals,
                "reversal_warnings": sorted(self.reversal_warnings),
                "windows": windows, "motor_traces": traces, "last_hold": self.last_hold,
                "reversal_trace": self._trace(*self._trigger) if self._trigger else None,
                "series": list(self.series)}


def save_report(report, directory):
    """Never overwrite earlier evidence. Keep JSON even if rendering fails."""
    directory.mkdir(mode=0o700, parents=True, exist_ok=False)
    with (directory/"health.json").open("x", encoding="utf-8") as file:
        json.dump(report, file, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    from .health_report import render_report
    with (directory/"index.html").open("x", encoding="utf-8") as file:
        file.write(render_report(report))


def new_directory():
    return EVIDENCE_DIR / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S-%fZ")


class HealthGuard:
    """Dedicated RX thread. The ROS thread checks independently before each send.

    No synthetic or replay input on this path. The caller owns operator_lock.
    """
    def __init__(self, channel):
        self.channel = channel
        self._stop_at = None
        self._through = None
        self._lock = threading.Condition()
        self._announced = False
        self._unconfirmed = None
        self._worker = threading.Thread(target=self._read, name="bayhack-passive-can", daemon=True)
        self.recorder = None

    def start(self):
        strict = os.getenv("BAYHACK_RS_STRICT_REVERSALS", "0")
        require(strict in ("0", "1"), "BAYHACK_RS_STRICT_REVERSALS 只接受 0 或 1")
        self.recorder = Recorder(self.channel, time.monotonic(), strict_reversals=strict == "1")
        self._worker.start()

    def _announce(self):
        # Set the memory fault first. Never hold the sample lock doing I/O.
        from .rs_guard import latch
        fault = self.recorder.fault
        if fault and not self._announced:
            self._announced = True
            try:
                latch(f"{self.channel} 电机监测中止，{fault['reason']}")
            except OSError as exc:
                print(f"动作锁写入失败，{exc}。请立即按现场安全流程处理。", file=sys.stderr, flush=True)
            print(f"电机监测报警，{fault['reason']}。控制器仍可能在运行，请按现场安全流程处理。",
                  file=sys.stderr, flush=True)

    def _read(self):
        def failed(exc):
            with self._lock:
                self.recorder.trip(time.monotonic(), f"CAN 监测异常，{type(exc).__name__} {exc}")
                self._lock.notify_all()

        try:
            with PassiveCAN(self.channel) as bus:
                try:
                    self._consume(bus)
                except Exception as exc:
                    # Inhibit before potentially slow socket teardown.
                    failed(exc)
                    self._announce()
        except Exception as exc:
            failed(exc)
            self._announce()

    def _consume(self, bus):
        r = self.recorder
        while True:
            frame = bus.read(.015)
            with self._lock:
                now = time.monotonic()
                if frame is not None:
                    r.feed(frame, now)
                    self._through = frame.at
                r.tick(now)
                self._lock.notify_all()
                # Do not discard queued frames at the end of a successful run.
                if not r.fault and self._stop_at is not None and self._through is not None:
                    if self._through >= self._stop_at:
                        return
            if r.fault:
                self._announce()
                if now-r.start >= r.fault["at_s"]+POST_S:
                    return

    def _check(self):
        r = self.recorder
        now = time.monotonic()
        if not self._worker.is_alive() or self._stop_at is not None:
            r.trip(now, "电机监测线程未运行")
        r.tick(now)
        if r.fault:
            raise ValueError(f"电机健康检查中止，{r.fault['reason']}。请按工位安全流程处理，勿重试。")

    def ready(self):
        with self._lock:
            self._check()
            if self._unconfirmed:
                raise ValueError(self._unconfirmed)
            return self.recorder.ready()

    def check(self):
        require(self.ready(), "尚未取得七路连续电机健康反馈")

    def check_hold(self):
        """Only for a requested hold. Never classify an executing trajectory as drift."""
        with self._lock:
            self.check()
            windows = self.recorder.recent_holds()
        # Analyze outside the receive lock. Include frames that arrived
        # during analysis before returning a verdict on this hold.
        results = {name: analyze_window(rows, name) for name, rows in windows.items()}
        with self._lock:
            self.check()
            for name, trace in zip(MOTORS, self.recorder.traces):
                samples = windows[name]
                if results[name]["status"] == "stable" and trace and trace[-1].at != samples[-1][0]:
                    cutoff = samples[-1][0]
                    added = []
                    for f in reversed(trace):
                        if f.at <= cutoff:
                            break
                        added.append((f.at, f.position, f.velocity, f.torque))
                    samples.extend(reversed(added))
                    results[name] = analyze_window(samples, name)
            now = time.monotonic()
            origin = round(self.recorder.start*_NS)
            self.recorder.last_hold = {}
            for name, result in results.items():
                rows = windows[name]
                self.recorder.last_hold[name] = {
                    "samples": len(rows), "stillness": result.copy(),
                    "peak_rad_s": max((abs(row[2]) for row in rows), default=None),
                    "start_s": (round(rows[0][0]*_NS)-origin)/_NS if rows else None,
                    "end_s": (round(rows[-1][0]*_NS)-origin)/_NS if rows else None,
                }
                reason = f"{name} 未确认静止，{describe_issue(result)}"
                if result["status"] == "micro_motion":
                    # A single ambiguous short window denies this attempt.
                    # It does not by itself establish a new persistent fault.
                    self._unconfirmed = self._unconfirmed or reason
                elif result["status"] != "stable":
                    self.recorder.trip(now, reason)
                if rows and round(now*_NS)-round(rows[-1][0]*_NS) > MAX_GAP_NS:
                    self.recorder.trip(now, f"{name} 静止分析结果过期")
            self.check()
        return results

    def before_send(self):
        """Process any CAN backlog before dispatch, bounded by the freshness limit."""
        requested = time.monotonic()
        with self._lock:
            while self._through is None or self._through < requested:
                self._check()
                remaining = requested+MAX_AGE-time.monotonic()
                if remaining <= 0:
                    self.recorder.trip(time.monotonic(), "发令前 CAN 反馈未跟上当前时间")
                    break
                self._lock.wait(remaining)
            self.check()
            review_hold = bool(self.recorder.reversal_warnings)
        if review_hold:
            # Applies to all senders, including the demo and sequence ports.
            self.check_hold()

    def snapshot(self):
        with self._lock:
            self._check()
            return self.recorder.latest(time.monotonic()), [a.summary() for a in self.recorder.axes]

    def close(self, *, out=None):
        """Called after cancellation if needed. No post-trigger wait before inhibition."""
        from .rs_guard import latch
        r = self.recorder
        with self._lock:
            try:
                self._check()
            except ValueError:
                pass
            self._stop_at = time.monotonic()
        self._worker.join(POST_S+.5)
        with self._lock:
            if self._worker.is_alive():
                r.trip(time.monotonic(), "电机监测线程退出超时")
        lock_status = "BayHack 已锁定"
        if r.fault:
            try:
                latch(f"{self.channel} 电机监测中止，{r.fault['reason']}")
            except OSError as exc:
                lock_status = f"动作锁写入失败（{exc}），请勿执行任何动作"
        # Diagnostic work must never precede or mask the fallback latch.
        try:
            with self._lock:
                report = r.report(time.monotonic())
        except Exception as exc:
            if not r.fault:
                raise
            raise ValueError(f"电机监测中止，{r.fault['reason']}。{lock_status}。报告分析失败，{exc}") from exc
        if r.reversal_warnings:
            print(f"{'、'.join(sorted(r.reversal_warnings))} 原始速度频繁换向，已记录。"
                  "计数本身不锁定，仍须通过独立静止检查。", file=sys.stderr, flush=True)
        if r.fault or self._unconfirmed or r.reversal_warnings or out is not None:
            path = out or new_directory()
            try:
                save_report(report, path)
                print(f"电机监测报告已保存到 {path}", file=sys.stderr, flush=True)
                if r.fault:
                    from .health_replay import describe_trigger, independent_issues, reversal_window
                    trigger = reversal_window(report)
                    if trigger and "stillness" in trigger:
                        print(describe_trigger(report, trigger, trigger["stillness"]),
                              file=sys.stderr, flush=True)
                        covered = {name: [w for w in windows if "stillness" in w]
                                   for name, windows in report["windows"].items()}
                        for line in independent_issues(report, covered, include_primary=False):
                            print(line, file=sys.stderr, flush=True)
            except Exception as exc:
                if not r.fault:
                    raise
                print(f"电机故障报告写入失败，{exc}", file=sys.stderr, flush=True)
        if r.fault:
            raise ValueError(f"电机监测中止，{r.fault['reason']}。{lock_status}，控制器仍可能在运行。")
        if self._unconfirmed:
            raise ValueError(self._unconfirmed)
        return report
