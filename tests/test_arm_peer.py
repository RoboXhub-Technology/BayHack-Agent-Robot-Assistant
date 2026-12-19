"""Exercise the PC fixture without ROS, hardware or a real network."""
from contextlib import redirect_stdout
from io import StringIO
import json
import threading
import unittest
from unittest.mock import Mock, patch

from bayhack import arm_peer


HELLO = dict(type="hello", device="arm-01", firmware="1.0.0", joints=arm_peer.JOINTS, ts=1)


class PeerTests(unittest.TestCase):
    def setUp(self):
        self.console = StringIO()
        capture = redirect_stdout(self.console)
        capture.__enter__()
        self.addCleanup(capture.__exit__, None, None, None)
        self.session = arm_peer.Session(2)
        self.seq = 0

    def message(self, kind, **fields):
        self.seq += 1
        return self.session.receive(dict(type=kind, seq=self.seq, ts=42, **fields))

    def ack(self, action, **fields):
        return self.message("arm.ack", action=action, ok=True, **fields)

    def test_examples_progress_once_and_end_with_ack(self):
        ack, start = self.session.receive(HELLO)
        self.assertEqual((ack["type"], start["action"]), ("hello_ack", "start_level"))
        self.assertEqual((start["level_id"], start["total_points"]), (1, 2))
        first, = self.ack("start_level")
        self.assertEqual(first["point_id"], 1)
        self.assertEqual(self.ack("next_point", status="accepted", command_seq=first["seq"]), [])
        second, = self.message("arm.touch", point_id=1, value=.5)
        self.assertEqual((second["action"], second["point_id"]), ("next_point", 2))
        self.assertIn("0.500 m", self.console.getvalue())
        self.assertEqual(self.ack("next_point"), [])
        stop, = self.message("arm.touch", point_id=2)
        self.assertEqual(stop["action"], "stop_level")
        self.assertFalse(self.session.done)
        self.assertEqual(self.ack("stop_level"), [])
        self.assertTrue(self.session.done)
        self.assertEqual(self.message("arm.touch", point_id=3), [])
        for i, outgoing in enumerate((ack, start, first, second, stop), 1):
            self.assertEqual(outgoing["seq"], i)
            self.assertGreater(outgoing["ts"], 0)
            self.assertFalse({"pose", "joints_target"}.intersection(outgoing))

    def test_mismatched_response_replays_and_early_touches_cannot_advance(self):
        _, start = self.session.receive(HELLO)
        self.assertEqual(self.ack("next_point"), [])
        self.assertEqual(self.ack("start_level", command_seq=1), [])
        self.assertEqual(self.message("arm.touch", point_id=1), [])
        first, = self.ack("start_level", command_seq=start["seq"])
        self.assertEqual(self.message("arm.touch", point_id=1), [])
        self.ack("next_point", command_seq=first["seq"])
        for point in (True, 1., 2, 0, "1"):
            self.assertEqual(self.message("arm.touch", point_id=point), [])
        self.assertEqual(self.session.receive(dict(type="arm.touch", point_id=1, seq=1, ts=42)), [])
        self.assertEqual(self.session.completed, 0)
        second, = self.message("arm.touch", point_id=1)
        self.ack("next_point", command_seq=second["seq"])
        self.assertEqual(self.message("arm.touch", point_id=1), [])
        self.assertEqual(self.session.completed, 1)

    def test_rejection_pauses_commands_without_disabling_heartbeat(self):
        self.session.receive(HELLO)
        self.assertEqual(self.message("arm.ack", action="start_level", ok=False, reason="busy"), [])
        self.assertTrue(self.session.failed)
        self.assertIn("busy", self.console.getvalue())
        self.assertEqual(self.ack("start_level"), [])
        self.assertEqual(self.message("arm.touch", point_id=1), [])
        pong, = self.message("ping")
        self.assertEqual(pong["type"], "pong")

    def test_session_resets_on_reconnect_and_state_is_in_degrees(self):
        self.session.receive(dict(HELLO, seq=1))
        self.seq = 1
        self.message("arm.state", joints=dict.fromkeys(arm_peer.JOINTS, 12.5))
        self.assertIn("12.5", self.console.getvalue())
        with self.assertRaises(ValueError):
            self.message("arm.state", joints={"J1": 10})
        fresh = arm_peer.Session()
        self.assertEqual(fresh.receive(HELLO)[0]["seq"], 1)
        self.assertEqual(fresh.completed, 0)

    def test_no_progress_before_valid_handshake(self):
        for invalid in ([], {}, dict(HELLO, seq=False), dict(HELLO, ts=1.5),
                        dict(HELLO, joints=["J2"]), dict(HELLO, type="arm.touch")):
            with self.assertRaises(ValueError):
                self.session.receive(invalid)
        for points in (0, -1, True):
            with self.assertRaises(ValueError):
                arm_peer.Session(points)

    def test_state_only_responds_without_sending_commands(self):
        self.session = arm_peer.Session(state_only=True)
        hello, = self.session.receive(HELLO)
        self.assertEqual(hello["type"], "hello_ack")
        self.assertEqual(self.message("arm.state", joints=dict.fromkeys(arm_peer.JOINTS, -14.3)), [])
        self.assertIn("-14.3", self.console.getvalue())
        self.assertEqual(self.message("arm.touch", point_id=1), [])
        self.assertEqual(self.message("ping")[0]["type"], "pong")
        self.assertIsNone(self.session.pending)

    def test_peer_emits_heartbeat_then_times_out_with_no_data(self):
        ws = Mock()
        ws.recv.side_effect = [json.dumps(HELLO), TimeoutError()]
        with patch.object(arm_peer.time, "monotonic", side_effect=[0, 0, 0, 0, 0, 4, 30]):
            arm_peer._exchange(ws, self.session, threading.Event())
        frames = [json.loads(c.args[0]) for c in ws.send.call_args_list]
        self.assertEqual([msg["type"] for msg in frames], ["hello_ack", "arm.command", "ping"])
        ws.close.assert_called_once_with(1001, "idle timeout")

    def test_bad_text_or_binary_frames_close_before_command(self):
        for invalid in (b"{}", "{", '{"ts":1,"ts":2}'):
            ws = Mock()
            ws.recv.return_value = invalid
            arm_peer._exchange(ws, self.session, threading.Event())
            ws.send.assert_not_called()
            ws.close.assert_called_once_with(1007, "invalid arm message")
