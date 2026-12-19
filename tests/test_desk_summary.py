"""Verify that the completion screen uses only logged RGB-D observations."""
from contextlib import redirect_stdout
from io import StringIO
import json
from types import SimpleNamespace
import unittest

import numpy as np

from bayhack.desk import DeskSession
from bayhack.rgbd import Camera


class DeskSummaryTests(unittest.TestCase):
    def test_completed_summary_matches_saved_events(self):
        camera = Camera(320, 240, np.array([[280., 0, 159.5], [0, 280., 119.5], [0, 0, 1.]]),
                        np.zeros(5))
        frame = SimpleNamespace(depth_m=np.full((240, 320), .8))
        for last_step in (50, 100):
            with self.subTest(last_step=last_step), redirect_stdout(StringIO()):
                events = []
                log = SimpleNamespace(record=events.append, path="fake.json")
                session = DeskSession(log, count=2, seed=8, lift_mm=30, tolerance_mm=8)
                stamp = 10000

                def sample(count, palm=None, wrist=770., step=100):
                    nonlocal stamp
                    for _ in range(count):
                        self.assertIsNone(session.snapshot()["result"])
                        stamp += step
                        frame.device_us = stamp * 1000
                        session.observe(camera, {"serial": "private"}, frame, stamp,
                                        int(palm is not None), palm, [.5, .5, wrist])

                sample(5)
                sample(4, [*session.target, 750.])
                palm = [*session.target, 746.]
                sample(4, palm)
                sample(9, palm)
                sample(4, palm, 738.)
                sample(1, palm, 737., step=last_step)
                table, first, second, rest, *lift, done = events
                self.assertEqual(done["kind"], "done")
                self.assertIsNone(first["optical_z_error_mm"])
                self.assertAlmostEqual(second["optical_z_error_mm"], -4.)
                trace = {0: 0.}
                for event in [*lift, done]:
                    trace[event["ms"] - rest["ms"]] = event["raised_mm"]
                result = session.snapshot()["result"]
                self.assertEqual(result, dict(
                    count=2, raised_mm=done["raised_mm"], lateral_mm=done["lateral_mm"],
                    baseline_mm=rest["wrist_height_mm"], wrist_mm=done["wrist_height_mm"],
                    target_mm=30, tolerance_mm=8, duration_ms=done["ms"] - table["ms"],
                    palm_errors_mm=[None, second["optical_z_error_mm"]],
                    lift_trace=[[t, value] for t, value in trace.items()]))
                self.assertNotIn("private", json.dumps(result, allow_nan=False))
