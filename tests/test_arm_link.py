"""Protocol validation and a real loopback PC server. No arm or ROS imports."""
from contextlib import ExitStack, redirect_stderr
from io import StringIO
import json
import math
from queue import Queue
from threading import Event, Thread
import time
import unittest
from unittest.mock import patch

from bayhack import arm_link as wire

try:
    from websockets.sync.server import serve
except ImportError:
    serve = None


def command(seq, action="next_point", **fields):
    return dict(type="arm.command", ts=time.time_ns() // 1_000_000, seq=seq, action=action, **fields)


class WireTests(unittest.TestCase):
    def test_bad_endpoint_and_options_are_rejected_without_printing_secrets(self):
        for url in ("http://pc:8000", "ws://", "ws://pc:0", "ws://pc:90000", "ws://pc/#secret",
                    "ws://user:secret@pc", "wss://pc/a b", "ws://pc\n"):
            with self.subTest(url=url), self.assertRaises(ValueError) as error:
                wire.ArmLink(url)
            self.assertNotIn("secret", str(error.exception))
        for kw in (dict(hz=5), dict(hz=51), dict(hz=True), dict(hz=math.nan),
                   dict(device=""), dict(device="arm\n01"), dict(firmware=3)):
            with self.assertRaises(ValueError):
                wire.ArmLink("wss://pc:8000/ws/arm", **kw)

    def test_strict_text_frame_and_command_envelope(self):
        text = json.dumps(command(1))
        self.assertEqual(wire._parse(text), json.loads(text))
        for invalid in ("null", "[]", "not-json", text.encode(), text + text,
                        '{"ts":1,"type":"ping","type":"hello_ack"}',
                        '{"ts":1,"type":"hello_ack","more":NaN}',
                        '{"ts":1,"type":"hello_ack","more":1e999}',
                        '{"ts":1,"type":"arm.command","action":"stop_level"}',
                        json.dumps(command(1, "")), json.dumps(command(True)),
                        json.dumps(command(1.0)), json.dumps(command(0)), json.dumps(command(-1)),
                        json.dumps({**command(1), "ts": False}), json.dumps(command(1, []))):
            self.assertIsNone(wire._parse(invalid))

    def test_coalesce_rate_limit_freshness_and_input_validation(self):
        link = wire.ArmLink("ws://pc", hz=20)
        link._epoch = 1
        with patch.object(wire, "time", monotonic=lambda: 1.):
            for i in range(100):
                link.state((i/100.,) * 7, True)
            events, due = link._outgoing(1, 1., 0)
            self.assertEqual(len(events), 1)
            self.assertAlmostEqual(events[0]["joints"]["J1"], math.degrees(.99))
            self.assertEqual(due, 1.05)
            link.state((.1,) * 7, False)
            self.assertEqual(link._outgoing(1, 1.01, due)[0], [])
            self.assertEqual(link._outgoing(1, 1.31, due)[0], [])
            self.assertEqual(link._outgoing(1, 2., 0)[0], [])
        for bad in ((0.,)*6, (math.nan,)*7):
            with self.assertRaises(ValueError):
                link.state(bad, False)
        with self.assertRaises(ValueError):
            link.touch(1, 0)
        with self.assertRaises(ValueError):
            link.touch(1, 1, math.nan)

    def test_reserved_stop_slot_and_overflow_revoke_session(self):
        link = wire.ArmLink("ws://pc")
        with patch.object(wire, "_MAX_COMMANDS", 1):
            link._epoch = 1
            link._receive(1, command(1))
            link._receive(1, command(2))
            link._receive(1, command(3, "stop_level"))
            events, _ = link._outgoing(1, 0., 0.)
            self.assertEqual(events[0]["reason"], "queue_full")
            self.assertEqual(events[0]["command_seq"], 2)
            self.assertEqual([msg["seq"] for msg in link.drain()[1]], [1, 3])
            link._receive(1, command(4))
            link._receive(1, command(5, "stop_level"))
            with self.assertRaises(ConnectionError):
                link._receive(1, command(6, "stop_level"))
            self.assertEqual(link.drain(), (None, []))
        with patch.object(wire, "_MAX_EVENTS", 1):
            link._epoch = 2
            self.assertTrue(link.touch(2, 1))
            self.assertFalse(link.reply(2, command(7), True))
            self.assertEqual(link.drain(), (None, []))

    def test_scheduling_delays_do_not_accumulate_or_replay_a_backlog(self):
        link = wire.ArmLink("ws://pc", hz=20)
        link._epoch = 1
        due = 0.
        for now, expected in ((10., 10.05), (10.062, 10.10), (10.11, 10.15), (10.4, 10.45)):
            with patch.object(wire, "time", monotonic=lambda: now):
                link.state((.1,)*7, True)
                frames, due = link._outgoing(1, now, due)
                self.assertEqual(len(frames), 1)
                self.assertAlmostEqual(due, expected)


@unittest.skipUnless(serve, "install websockets==15.0.1 for loopback tests")
class LoopbackTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.use = stack.enter_context
        self.use(redirect_stderr(StringIO()))
        self.use(patch.object(wire, "_RETRY", .04))
        self.clients, done = Queue(), Event()

        def handler(ws):
            self.clients.put(ws)
            done.wait(8)

        server = self.use(serve(handler, "127.0.0.1", 0, ping_interval=None, close_timeout=.1))
        stack.callback(done.set)
        Thread(target=server.serve_forever, daemon=True).start()
        self.url = f"ws://127.0.0.1:{server.socket.getsockname()[1]}/ws/arm"

    def recv(self, ws):
        raw = ws.recv(timeout=2.)
        self.assertIsInstance(raw, str)
        msg = json.loads(raw)
        self.assertLess(abs(msg["ts"] - time.time()*1000), 3000)
        return msg

    def wait(self, read):
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            value = read()
            if value:
                return value
            time.sleep(.005)
        self.fail("loopback timed out")

    def connect(self, link, handshake=True):
        ws = self.clients.get(timeout=3.)
        self.assertEqual(ws.request.path, "/ws/arm")
        hello = self.recv(ws)
        self.assertEqual(hello["type"], "hello")
        self.assertEqual(hello["joints"], [f"J{i}" for i in range(1, 7)])
        self.assertEqual(hello["device"], "arm-01")
        self.assertEqual(hello["firmware"], "1.0.0")
        self.assertEqual(link.drain(), (None, []))
        if handshake:
            ws.send(json.dumps(dict(type="hello_ack", ts=1797600000010)))
            self.wait(lambda: link.drain()[0])
        return ws, hello["seq"]

    def test_full_duplex_handshake_ack_touch_and_latest_measurement(self):
        with wire.ArmLink(self.url) as link:
            ws, seq = self.connect(link, handshake=False)
            self.assertEqual(seq, 1)
            ws.send(json.dumps(command(1)))
            ws.send(json.dumps(dict(type="hello_ack", ts=1797600000010)))
            epoch = self.wait(lambda: link.drain()[0])
            self.assertEqual(epoch, 1)
            ws.send(json.dumps(command(8)).encode())
            ws.send("not JSON")
            cmd = command(2, "start_level", level_id=1, total_points=3)
            ws.send(json.dumps(cmd))
            self.assertEqual(self.wait(lambda: link.drain()[1]), [cmd])
            self.assertTrue(link.reply(epoch, cmd, True, level_id=1))
            self.assertTrue(link.touch(epoch, 1, .05))
            link.state((math.pi/2, -math.pi/4, 0., .1, .2, .3, -1.), True)
            ack, touch, state = (self.recv(ws) for _ in range(3))
            self.assertEqual([m["seq"] for m in (ack, touch, state)], [2, 3, 4])
            self.assertEqual(ack["type"], "arm.ack")
            self.assertEqual(ack["action"], "start_level")
            self.assertEqual(ack["command_seq"], 2)
            self.assertEqual(ack["level_id"], 1)
            self.assertTrue(ack["ok"])
            self.assertEqual((touch["type"], touch["point_id"], touch["value"]), ("arm.touch", 1, .05))
            self.assertEqual((state["type"], state["moving"]), ("arm.state", True))
            self.assertEqual(list(state["joints"]), list(wire.JOINTS))
            self.assertEqual(state["joints"]["J1"], 90.)
            self.assertEqual(state["joints"]["J2"], -45.)
            with self.assertRaises(TimeoutError):
                ws.recv(timeout=.08)
            self.assertTrue(link.reply(epoch, cmd, False, "example"))
        self.assertEqual(self.recv(ws)["reason"], "example")  # ACK flushed on exit.
        self.assertFalse(link._worker.is_alive())

    def test_duplicate_and_reversed_commands_get_negative_ack(self):
        link = self.use(wire.ArmLink(self.url))
        ws, _ = self.connect(link)
        for seq in (12, 12, 8):
            ws.send(json.dumps(command(seq)))
        for seq in (12, 8):
            reply = self.recv(ws)
            self.assertFalse(reply["ok"])
            self.assertEqual(reply["action"], "next_point")
            self.assertEqual(reply["command_seq"], seq)
        self.assertEqual([msg["seq"] for msg in link.drain()[1]], [12])

    def test_reconnect_discards_unread_commands_and_rejects_old_outbound_epoch(self):
        link = self.use(wire.ArmLink(self.url))
        ws, _ = self.connect(link)
        ws.send(json.dumps(command(7)))
        ws.send(json.dumps(dict(type="ping", ts=123)))
        self.assertEqual(self.recv(ws)["type"], "pong")
        ws.close()
        ws, seq = self.connect(link)
        self.assertGreater(seq, 1)
        self.assertEqual(link.drain(), (2, []))
        self.assertFalse(link.touch(1, 1))
        self.assertFalse(link.reply(1, command(7), True))
        ws.send(json.dumps(command(1)))
        self.assertEqual(self.wait(lambda: link.drain()[1])[0]["seq"], 1)
        self.assertTrue(link.touch(2, 1))
        touch = self.recv(ws)
        self.assertEqual(touch["type"], "arm.touch")
        self.assertNotIn("value", touch)

    def test_silence_timeout_even_when_sending_pings(self):
        self.use(patch.object(wire, "_HEARTBEAT", .06))
        self.use(patch.object(wire, "_SILENCE", .35))
        link = self.use(wire.ArmLink(self.url))
        ws, _ = self.connect(link)
        self.assertEqual(self.recv(ws)["type"], "ping")
        self.connect(link)
        self.assertEqual(link.drain(), (2, []))
