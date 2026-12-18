"""Exercise the actual health thread on scripted CAN input and a monotonic test clock."""
from contextlib import ExitStack, redirect_stderr
from io import StringIO
import json
from pathlib import Path
import tempfile
from threading import Event
import unittest
from unittest.mock import patch

from bayhack import motor_health as health, rs_guard
from bayhack.rs_can_feedback import Feedback


def frame(motor, at, c=30.):
    return Feedback(motor, at, 0., 0., 0., c, 2, ())


class ScriptedCAN:
    """Block after warmup until the guard starts waiting for a send or close."""
    def __init__(self):
        self.now = 0.
        self.warm = Event()
        self.release = Event()
        self.exiting = Event()
        self.teardown = Event()
        self.teardown.set()
        self.frames = self.samples()

    def monotonic(self):
        return self.now

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.exiting.set()
        if not self.teardown.wait(5):
            raise TimeoutError("test did not release CAN teardown")

    def read(self, timeout):
        return next(self.frames)

    def samples(self):
        for i in range(46):
            self.now = i/20
            for motor in range(1, 8):
                yield frame(motor, self.now)
        # The last processed stamp is 2.250. Frames from 2.251 and 2.252
        # are already queued when the main thread requests a check at 2.253.
        self.now = 2.253
        self.warm.set()
        if not self.release.wait(5):
            raise TimeoutError("test did not release CAN queue")
        for now, sample in self.queue:
            self.now = now
            if isinstance(sample, Exception):
                raise sample
            yield sample
        raise AssertionError("unexpected CAN read beyond end of script")


QUEUED_HEAT = [(2.253, frame(1, 2.251)), (2.253, frame(2, 2.252, 75.)),
               (2.254, frame(2, 2.254)), (4.5, None)]


class HealthThreadTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        root = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        self.marker = root / "test.inhibit"
        self.evidence = root / "evidence"
        self.bus = ScriptedCAN()
        stack.enter_context(patch.object(rs_guard, "LATCH", self.marker))
        stack.enter_context(patch.object(health, "EVIDENCE_DIR", self.evidence))
        stack.enter_context(patch.object(health, "time", self.bus))
        stack.enter_context(patch.object(health, "PassiveCAN", return_value=self.bus))
        stack.enter_context(redirect_stderr(StringIO()))
        self.guard = health.HealthGuard("can2")

    def start(self, queue):
        self.bus.queue = queue
        self.guard.start()
        self.addCleanup(self.finish_worker)
        self.assertTrue(self.bus.warm.wait(5))
        self.assertTrue(self.guard.ready())

    def finish_worker(self):
        # Unblock the real thread before restoring mocks, even after an assertion failure.
        self.bus.release.set()
        self.bus.teardown.set()
        self.guard._worker.join(5)
        self.assertFalse(self.guard._worker.is_alive())

    def before_send(self):
        wait = self.guard._lock.wait

        def resume(timeout):
            self.bus.release.set()
            return wait(timeout)

        with patch.object(self.guard._lock, "wait", resume):
            self.guard.before_send()

    def close(self, release=None):
        join = self.guard._worker.join

        def resume(timeout):
            # The stop time must be captured before the worker gets the queue.
            (release or self.bus.release).set()
            join(timeout)

        with patch.object(self.guard._worker, "join", resume):
            return self.guard.close()

    def assert_fault(self, reason):
        with self.assertRaisesRegex(ValueError, reason):
            self.close()
        self.assertFalse(self.guard._worker.is_alive())
        self.assertIn(reason, json.loads(self.marker.read_text(encoding="utf-8"))["reason"])
        directory, = self.evidence.iterdir()
        report = json.loads((directory / "health.json").read_text(encoding="utf-8"))
        self.assertFalse(report["motion_authorized"])
        self.assertIn(reason, report["fault"]["reason"])
        html = (directory / "index.html").read_text(encoding="utf-8")
        record = html.split('<script type="application/json" id="record">', 1)[1].split("</script>", 1)[0]
        self.assertEqual(json.loads(record), report)
        return report

    def test_read_error_inhibits_while_socket_teardown_is_blocked(self):
        self.bus.teardown.clear()
        self.start([(2.254, OSError("CAN bus off"))])
        self.bus.release.set()
        self.assertTrue(self.bus.exiting.wait(5))
        self.assertTrue(self.guard._worker.is_alive())
        with self.assertRaisesRegex(ValueError, "CAN bus off"):
            self.guard.ready()
        self.assertTrue(self.marker.exists())
        self.bus.teardown.set()
        self.assert_fault("CAN bus off")

    def test_close_checks_queued_heat_before_success(self):
        self.start(QUEUED_HEAT)
        report = self.assert_fault("joint2 温度 75.0")
        self.assertEqual(report["motors"][1]["max_c"], 75.)
        self.assertEqual(report["motors"][1]["last_c"], 30.)

    def test_failed_latch_is_reported_and_does_not_skip_recording(self):
        self.start(QUEUED_HEAT)
        with patch.object(rs_guard, "latch", side_effect=PermissionError("read-only")):
            with self.assertRaisesRegex(ValueError, "动作锁写入失败"):
                self.close()
        self.assertFalse(self.marker.exists())
        directory, = self.evidence.iterdir()
        self.assertTrue((directory / "health.json").is_file())
        self.assertFalse(self.guard._worker.is_alive())

    def test_before_send_rejects_transient_queued_heat(self):
        self.start(QUEUED_HEAT)
        with self.assertRaisesRegex(ValueError, "joint2 温度 75.0"):
            self.before_send()
        self.assert_fault("joint2 温度 75.0")

    def test_missing_data_during_dispatch_check_blocks_without_reusing_cached_frames(self):
        self.start([(2.351, None), (4.5, None)])
        with self.assertRaisesRegex(ValueError, "joint1 反馈超过"):
            self.before_send()
        self.assert_fault("joint1 反馈超过")

    def test_healthy_dispatch_and_close_leave_no_marker_or_automatic_report(self):
        # The worker must pause after crossing the send boundary until close starts.
        closing = Event()

        def queue():
            yield 2.253, frame(1, 2.251)
            yield 2.254, frame(2, 2.254)
            if not closing.wait(5):
                raise TimeoutError("test did not request close")
            yield 2.255, frame(3, 2.255)

        self.start(queue())
        self.addCleanup(closing.set)
        self.before_send()
        self.assertEqual(self.guard.snapshot()[0][1].at, 2.254)
        report = self.close(closing)
        self.assertIsNone(report["fault"])
        self.assertFalse(report["motion_authorized"])
        self.assertFalse(self.guard._worker.is_alive())
        self.assertFalse(self.marker.exists())
        self.assertFalse(self.evidence.exists())
