"""Loopback-only preview tests with synthetic packets and no camera or UI."""
from http.client import HTTPConnection
import json
from threading import Thread
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.parse import urlsplit

from bayhack import stage


class FramesTests(unittest.TestCase):
    def setUp(self):
        self.frames = stage.Frames()
        self.clock = SimpleNamespace(monotonic=lambda: 10.)
        clock = patch.object(stage, "time", self.clock)
        clock.start()
        self.addCleanup(clock.stop)

    def test_only_latest_fresh_packet_until_stop_and_source_closed(self):
        first = {"id": 1, "ms": 9900, "jpg": "first"}
        last = {"id": 2, "ms": 10000, "jpg": "last"}
        closed = []
        seen = []

        def source():
            try:
                yield first
                yield last
                seen.append(self.frames.read("1"))
                seen.append(self.frames.read("2"))
                self.frames.stop.set()
                yield {"id": 3, "ms": 10001}
            finally:
                closed.append(True)

        self.assertEqual(self.frames.read(None), (204, b""))
        self.frames.collect(source())
        self.assertEqual(closed, [True])
        self.assertIsNone(self.frames.error)
        self.assertEqual(seen[0], (200, json.dumps(last).encode()))
        self.assertEqual(seen[1], (204, b""))
        self.assertEqual(self.frames.latest[1], 2)

    def test_time_bounds_never_replay_stale_or_future_packets(self):
        for ms, status in ((9599, 204), (9600, 200), (10000, 200), (10001, 204)):
            with self.subTest(ms=ms):
                self.frames.latest = (ms, 1, b'{"id": 1}')
                self.assertEqual(self.frames.read(None), (status, b'{"id": 1}' if status == 200 else b""))

    def test_desk_only_accepts_images_after_start_while_page_is_active(self):
        self.assertFalse(self.frames.recording(10000))
        self.frames.viewing(True)
        self.assertFalse(self.frames.recording(9999))
        self.assertTrue(self.frames.recording(10020))
        self.assertFalse(self.frames.recording(10351))
        self.clock.monotonic = lambda: 11.
        self.frames.viewing(True)
        self.assertFalse(self.frames.recording(10020))
        self.assertTrue(self.frames.recording(11000))
        self.frames.viewing(False)
        self.assertFalse(self.frames.recording(11000))

    def test_unexpected_end_exception_or_invalid_json_replaces_success_with_error(self):
        closed = []

        def source(case):
            try:
                yield {"id": 1, "ms": 10000}
                if case == "disconnect":
                    raise OSError("disconnected")
                if case == "bad":
                    yield {"id": 2, "ms": 10001, "delay": float("nan")}
            finally:
                closed.append(case)

        for case, reason in (("end", "相机流已结束"), ("disconnect", "disconnected"), ("bad", "ValueError")):
            with self.subTest(case=case):
                frames = stage.Frames()
                frames.collect(source(case))
                self.assertIn(case, closed)
                status, body = frames.read(None)
                self.assertEqual(status, 503)
                self.assertIn(reason, json.loads(body)["error"])


class PreviewTests(unittest.TestCase):
    def test_interruption_releases_the_loopback_socket(self):
        with patch.object(stage, "render", return_value=b"page"), self.assertRaises(KeyboardInterrupt):
            with stage.preview(stage.Frames()) as (server, _):
                raise KeyboardInterrupt
        self.assertEqual(server.fileno(), -1)

    def test_only_token_page_and_frame_are_readable_from_the_bound_host(self):
        frames = stage.Frames()
        with patch.object(stage, "render", return_value=b"page") as render, \
                patch.object(stage, "time", SimpleNamespace(monotonic=lambda: 10.)), \
                stage.preview(frames) as (server, url):
            render.assert_called_once_with(camera=True, color_only=False, desk=None)
            local = urlsplit(url)
            self.assertEqual(server.server_address, ("127.0.0.1", local.port))
            self.assertEqual(local.hostname, "127.0.0.1")
            self.assertRegex(local.path, r"^/[a-zA-Z0-9_-]+/$")
            thread = Thread(target=server.serve_forever, kwargs={"poll_interval": .01}, daemon=True)
            thread.start()

            def request(path, status, headers=None):
                connection = HTTPConnection("127.0.0.1", local.port, timeout=3)
                try:
                    connection.request("GET", path, headers=headers or {})
                    response = connection.getresponse()
                    self.assertEqual(response.status, status)
                    if status in (200, 204, 503):
                        mime = "text/html" if path == local.path else "application/json"
                        self.assertEqual(response.headers.get_content_type(), mime)
                        if status == 200 and mime == "application/json":
                            self.assertEqual(response.getheader("X-Preview-Ms"), "10000")
                        self.assertEqual(response.getheader("Cache-Control"), "no-store")
                        self.assertEqual(response.getheader("Referrer-Policy"), "no-referrer")
                        self.assertEqual(response.getheader("Cross-Origin-Resource-Policy"), "same-origin")
                        self.assertEqual(response.getheader("X-Frame-Options"), "DENY")
                    return response.read()
                finally:
                    connection.close()

            try:
                path = local.path + "frame"
                self.assertEqual(request(local.path, 200), b"page")
                self.assertEqual(request(path, 204), b"")
                frames.latest = (10000, 7, b'{"id":7}')
                self.assertEqual(json.loads(request(path, 200)), {"id": 7})
                self.assertEqual(request(path, 204, {"X-Last-Frame": "7"}), b"")
                request("/", 404)
                request("/frame", 404)
                request(local.path + "unknown", 404)
                request(path, 403, {"Host": "invalid.example"})
                frames.error = "相机断流"
                self.assertEqual(json.loads(request(path, 503)), {"error": "相机断流"})
            finally:
                server.shutdown()
                thread.join(timeout=3)
            self.assertFalse(thread.is_alive())
        self.assertEqual(server.fileno(), -1)
