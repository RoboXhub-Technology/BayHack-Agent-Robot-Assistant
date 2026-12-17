import base64
import contextlib
import io
import json
import os
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from bayhack.__main__ import main
from bayhack.planning import Observation, pick_to_tray
from bayhack.vision import camera_frame, sample

RED = {"status": "found", "bbox_2d": [125, 333, 325, 667], "reason": "红色方块"}
MISSING = {"status": "missing", "bbox_2d": [0, 0, 0, 0], "reason": "未找到"}


def invoke(*args):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = main(list(args))
    if code in (0, 3):
        return code, json.loads(out.getvalue())
    return code, err.getvalue()


class PlannerTests(unittest.TestCase):
    def test_bad_output(self):
        for obj in [None, [], {}, dict(RED, action="move"), dict(RED, status="go"),
                    dict(RED, reason=" "), dict(MISSING, bbox_2d=RED["bbox_2d"])]:
            with self.subTest(obj=obj), self.assertRaises(ValueError):
                Observation.parse(json.dumps(obj))
        with self.assertRaises(ValueError):
            Observation.parse('{"status":"blocked",' + json.dumps(RED)[1:])

    def test_invalid_box(self):
        for box in [[0, 0, 0, 0], [1, 2, 0, 4], [1, 5, 2, 4], [5, 5, 1001, 90],
                    [-1, 0, 5, 6], [False, 1, 2, 3], [0.1, 1, 2, 3], [20, 40], "1234"]:
            with self.subTest(box=box), self.assertRaises(ValueError):
                Observation.parse(json.dumps(dict(RED, bbox_2d=box)))

    def test_refusals(self):
        cases = [dict(MISSING, status=s) for s in ["missing", "ambiguous", "blocked"]]
        cases += [dict(RED, bbox_2d=b) for b in [[0, 50, 100, 150], [20, 20, 30, 75], [25, 30, 950, 900]]]
        for case in cases:
            with self.subTest(case=case):
                plan = pick_to_tray(Observation.parse(json.dumps(case)), True)
                self.assertFalse(plan["accepted"])
                self.assertEqual(plan["steps"], [])
                self.assertNotIn("trace", plan)

    def test_demo_and_no_overwrite(self):
        with TemporaryDirectory() as folder:
            path = str(Path(folder) / "测试图.png")
            code, result = invoke("demo", "--out", path)
            self.assertEqual(code, 0)
            self.assertEqual(result["bbox_pixels"], [100, 160, 260, 319])
            self.assertEqual(result["plan"]["trace"][-1]["item"], "tray")
            self.assertEqual(invoke("demo", "--out", path)[0], 1)
            code, result = invoke("capture", "--image", path, "--max-side", "640",
                                  "--out", str(Path(folder) / "copy.jpg"))
            self.assertEqual(result["frame_wh"], [640, 384])

    def test_bad_file(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "empty.jpg"
            path.touch()
            self.assertEqual(invoke("ask", "--image", str(path))[0], 1)

    @patch("bayhack.vision.cv2.VideoCapture")
    def test_device_release(self, factory):
        cam = factory.return_value
        cam.isOpened.return_value = True
        cam.read.return_value = (True, sample())
        self.assertEqual(camera_frame(0).shape, (480, 800, 3))
        self.assertEqual(cam.read.call_count, 5)
        cam.release.assert_called_once()
        cam.read.return_value = (False, None)
        with self.assertRaises(ValueError):
            camera_frame(0)
        self.assertEqual(cam.release.call_count, 2)


class FakeServer(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send_json(self, value, status=200):
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(json.dumps(value).encode())

    def do_GET(self):
        data = {"/health": {"status": "ok"}, "/v1/models": {"data": [{"id": "test-vl"}]},
                "/props": {"modalities": {"vision": self.server.vision}}}
        self.send_json(data[self.path], self.server.http_status)

    def do_POST(self):
        req = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        self.server.requests.append((self.path, req))
        content = self.server.answers.pop(0)
        self.send_json({"choices": [{"message": {"content": content}, "finish_reason": self.server.finish}],
                        "usage": {"completion_tokens": 40}, "timings": {"predicted_per_second": 13.5}})


class RoundTripTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = HTTPServer(("127.0.0.1", 0), FakeServer)
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.thread.join()
        cls.server.server_close()

    def setUp(self):
        env = patch.dict(os.environ, BAYHACK_PORT=str(self.server.server_port))
        env.start()
        self.addCleanup(env.stop)
        self.server.requests = []
        self.server.answers = [json.dumps(RED)]
        self.server.finish = "stop"
        self.server.http_status = 200
        self.server.vision = True

    def test_payload_and_preview(self):
        code, result = invoke("plan", "--target", "红色方块", "--sample")
        self.assertEqual(code, 0)
        self.assertNotIn("trace", result["plan"])
        path, req = self.server.requests[0]
        self.assertEqual(path, "/v1/chat/completions")
        self.assertFalse(req["cache_prompt"])
        self.assertEqual(req["model"], "test-vl")
        self.assertFalse(req["response_format"]["json_schema"]["schema"]["additionalProperties"])
        url = req["messages"][1]["content"][0]["image_url"]["url"]
        buf = np.frombuffer(base64.b64decode(url.split(",")[1]), dtype=np.uint8)
        self.assertEqual(cv2.imdecode(buf, cv2.IMREAD_COLOR).shape, sample().shape)

    def test_non_actions_and_truncation(self):
        self.server.answers = [json.dumps(MISSING), '{"action":"go"}', json.dumps(RED)]
        cmd = ("plan", "--target", "球", "--sample", "--simulate")
        code, result = invoke(*cmd)
        self.assertEqual(code, 3)
        self.assertNotIn("trace", result["plan"])
        self.assertEqual(invoke(*cmd)[0], 1)
        self.server.finish = "length"
        self.assertEqual(invoke(*cmd)[0], 1)

    def test_no_vision_or_loading(self):
        self.server.vision = False
        self.assertEqual(invoke("ask", "--sample")[0], 1)
        self.server.http_status = 503
        self.assertEqual(invoke("health")[0], 1)
        self.assertFalse(self.server.requests)

    def test_questions_are_text_only_replies(self):
        self.server.answers = ['{"step":"open_gripper"}']
        code, result = invoke("ask", "--sample")
        self.assertEqual(code, 0)
        self.assertNotIn("plan", result)
        self.assertNotIn("response_format", self.server.requests[0][1])

    def test_bench(self):
        self.server.answers *= 4
        code, report = invoke("bench", "--sample", "--target", "红色方块", "--runs", "3")
        self.assertEqual(code, 0)
        self.assertEqual(len(self.server.requests), 4)
        self.assertEqual(report["accepted"], 3)
        self.assertEqual(report["median_decode_tok_s"], 13.5)
        self.assertGreaterEqual(report["request_p95_ms"], report["request_p50_ms"])

    def test_smoke_checks_iou_and_absence(self):
        self.server.answers = list(map(json.dumps, [RED, MISSING, RED, RED, dict(RED, bbox_2d=[30, 30, 90, 90]), MISSING]))
        self.assertEqual(invoke("smoke")[0], 0)
        self.assertEqual(invoke("smoke")[0], 3)
        self.assertEqual(invoke("smoke")[0], 3)
