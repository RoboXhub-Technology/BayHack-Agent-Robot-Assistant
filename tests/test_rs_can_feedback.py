"""Offline protocol vectors and a receive-only SocketCAN double."""
from dataclasses import FrozenInstanceError
import math
import struct
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from bayhack import rs_can_feedback as can


STATUS = 0x828003FD  # EFF, type 2, mode 2, J3, host FD
SAMPLE = bytes.fromhex("7ffe 8000 7fff 0122")


class DecodeTests(unittest.TestCase):
    def test_signed_position_matches_negative_bin_seen_at_rest(self):
        x = can.decode(STATUS, SAMPLE, 7.5)
        self.assertEqual((x.motor_id, x.mode, x.faults, x.at), (3, 2, (), 7.5))
        self.assertEqual(x.position, -.0003834952076431364)
        self.assertAlmostEqual(x.velocity, .00152587890625)
        self.assertEqual(x.torque, 0.)
        self.assertEqual(x.temperature, 29.)
        with self.assertRaises(FrozenInstanceError):
            x.velocity = 0.

    def test_ranges_follow_physical_motor_assignments(self):
        for i in range(1, 8):
            with self.subTest(motor=i):
                x = can.decode(0x828000FD | i << 8, bytes.fromhex("fffe 0000 fffe 0191"), 0.)
                self.assertEqual(x.motor_id, i)
                self.assertAlmostEqual(x.position, 4 * math.pi, places=6)
                self.assertEqual(x.velocity, -50 if i <= 3 else -33)
                self.assertEqual(x.torque, 36 if i <= 3 else 14)
                self.assertEqual(x.temperature, 40.1)

    def test_active_report_is_telemetry_and_version_reply_is_not(self):
        # Captured MotorBridge v0.6.1 test vector, motor.rs:1292-1304.
        data = bytes.fromhex("80037fc77fff0122")
        x = can.decode(0x980002FD, data, 1.)
        self.assertEqual(x, can.decode(0x820002FD, data, 1.))
        self.assertEqual((x.mode, x.motor_id, x.torque, x.temperature), (0, 2, 0., 29.))
        self.assertIsNone(can.decode(STATUS, bytes.fromhex("00c4560003012907"), 1.))

    def test_ignore_unrelated_traffic_without_refreshing_state(self):
        for ident in (0x028003FD, 0xC28003FD, 0x818003FD, 0x828003FE, 0x828000FD, 0x828008FD):
            with self.subTest(ident=hex(ident)):
                self.assertIsNone(can.decode(ident, SAMPLE, 1.))

    def test_status_bits_propagate_instead_of_masking_faults(self):
        for i, name in enumerate(("undervoltage", "overcurrent", "overtemperature",
                                  "magnetic_encoder_fault", "stall", "uncalibrated")):
            x = can.decode(STATUS | 1 << (16 + i), SAMPLE, 2.)
            self.assertEqual((x.mode, x.faults), (2, (name,)))
        self.assertEqual(can.decode(0x984503FD, SAMPLE, 2.).faults, ("undervoltage", "overtemperature"))

    def test_type_21_only_reports_fault_or_warning_and_never_telemetry(self):
        self.assertIsNone(can.decode(0x950003FD, bytes(8), 3.))
        for fault, warning, name in ((1, 0, "overtemperature"), (1 << 14, 0, "stall_overload"),
                                     (0, 1, "overtemperature_warning"), (0, 2, "未知"), (1 << 31, 0, "未知")):
            with self.subTest(fault=fault, warning=warning), self.assertRaisesRegex(ValueError, "电机 3 .*"+name):
                can.decode(0x950003FD, struct.pack("<II", fault, warning), 3.)

    def test_malformed_status_invalid_mode_and_error_frames_fail(self):
        for ident in (-1, 2**32, True, 0x82C003FD, 0x20000040):
            with self.subTest(ident=ident), self.assertRaises(ValueError):
                can.decode(ident, SAMPLE, 1.)
        for data in (b"", bytes(7), bytes(9), "12345678"):
            with self.subTest(data=data), self.assertRaises(ValueError):
                can.decode(STATUS, data, 1.)
        for stamp in (-1, math.nan, math.inf, None, False):
            with self.subTest(stamp=stamp), self.assertRaises(ValueError):
                can.decode(STATUS, SAMPLE, stamp)


class SocketTests(unittest.TestCase):
    def setUp(self):
        self.sock = Mock(spec_set=["setsockopt", "settimeout", "bind", "recvmsg", "close"])
        self.socket = SimpleNamespace(AF_CAN=29, SOCK_RAW=3, CAN_RAW=1, SOL_CAN_RAW=101,
                                      CAN_RAW_FILTER=1, CAN_RAW_ERR_FILTER=2, SOL_SOCKET=1,
                                      MSG_DONTROUTE=4, MSG_CTRUNC=8, MSG_TRUNC=32,
                                      CMSG_SPACE=lambda n: 16 + (n+7)//8*8, timeout=TimeoutError,
                                      socket=Mock(return_value=self.sock))
        self.mono, self.wall = 5_000_000_000, 1_700_000_000_000_000_000
        clock = SimpleNamespace(monotonic_ns=lambda: self.mono, time_ns=lambda: self.wall)
        patches = patch.multiple(can, socket=self.socket, sys=SimpleNamespace(platform="linux"), time=clock)
        patches.start()
        self.addCleanup(patches.stop)
        self.reader = can.PassiveCAN("can2")
        self.frame = struct.pack("=IB3x8s", STATUS, 8, SAMPLE)

    def ts(self, stamp):
        return (1, can._TIMESTAMPNS, struct.pack("=qq", *divmod(stamp, 10**9)))

    def tick(self, ns):
        self.wall += ns
        self.mono += ns

    def test_only_receive_filters_and_ancillary_options_with_kernel_clock(self):
        with self.reader as reader:
            self.socket.socket.assert_called_once_with(29, 3, 1)
            self.sock.bind.assert_called_once_with(("can2",))
            setup = {(level, option): value for (level, option, value), _ in self.sock.setsockopt.call_args_list}
            filters = list(struct.iter_unpack("=II", setup.pop((101, 1))))
            self.assertEqual(setup, {(101, 2): 0x1FFFFFFF, (1, can._TIMESTAMPNS): 1, (1, can._RXQ_OVFL): 1})
            self.assertEqual(len(filters), 21)
            for ident in (STATUS, STATUS | 0x3F0000, 0x980002FD, 0x950007FD):
                self.assertEqual(sum(ident & mask == value for value, mask in filters), 1)
            for ident in (0x028003FD, 0xC28003FD, 0x82800301, 0x828008FD, 0x818003FD):
                self.assertFalse(any(ident & mask == value for value, mask in filters))
            self.tick(20_000_000)
            self.sock.recvmsg.return_value = (self.frame, [self.ts(self.wall-7_000_000)], 0, ("can2",))
            self.assertEqual(reader.read(.01), can.decode(STATUS, SAMPLE, 5.013))
            self.sock.recvmsg.assert_called_once_with(16, 56)
        self.sock.close.assert_called_once_with()
        with self.assertRaises(ValueError):
            self.reader.read(.1)

    def test_no_fallback_to_previous_reading_on_empty_queue_or_ignored_frame(self):
        with self.reader as reader:
            self.tick(1_000_000)
            empty_report = struct.pack("=IB3x8s", 0x950003FD, 8, bytes(8))
            self.sock.recvmsg.side_effect = [(self.frame, [self.ts(self.wall)], 0, ("can2",)),
                                             TimeoutError(), BlockingIOError(),
                                             (empty_report, [self.ts(self.wall)], 0, ("can2",))]
            self.assertIsNotNone(reader.read(.1))
            for timeout in (.01, 0., .1):
                self.assertIsNone(reader.read(timeout))

    def test_mode_verification_excludes_type_24_active_reports(self):
        with can.PassiveCAN("can2", status_only=True):
            setup = {(level, option): value for (level, option, value), _ in self.sock.setsockopt.call_args_list}
            filters = list(struct.iter_unpack("=II", setup[(101, 1)]))
            self.assertEqual(len(filters), 14)
            for ident in (STATUS, STATUS | 0x3F0000, 0x950007FD):
                self.assertEqual(sum(ident & mask == value for value, mask in filters), 1)
            for ident in (0x980002FD, 0x984503FD):
                self.assertFalse(any(ident & mask == value for value, mask in filters))

    def test_socket_setup_failures_release_the_listener(self):
        for name in ("setsockopt", "bind"):
            with self.subTest(name=name):
                fn = getattr(self.sock, name)
                fn.side_effect = OSError("test")
                with self.assertRaises(OSError), self.reader:
                    self.fail("socket setup did not stop")
                self.sock.close.assert_called_once_with()
                fn.side_effect = None
                self.sock.reset_mock()

    def test_only_linux_socketcan_channels_and_valid_timeouts(self):
        for channel in ("", "any", "can", "can-1", "vcan0", "can0\n", None):
            with self.assertRaises(ValueError):
                can.PassiveCAN(channel)
        with patch.object(can.sys, "platform", "win32"), self.assertRaises(OSError), self.reader:
            self.fail("Windows should not open a CAN socket")
        self.socket.socket.assert_not_called()
        with self.reader as reader:
            for timeout in (-1., math.inf, math.nan, True, None):
                with self.assertRaises(ValueError):
                    reader.read(timeout)
            self.sock.recvmsg.assert_not_called()

    def test_reject_loopback_other_interfaces_truncation_and_invalid_dlc(self):
        short = struct.pack("=IB3x8s", STATUS, 7, SAMPLE)
        with self.reader as reader:
            for frame, flags, address in [(self.frame, f, ("can2",)) for f in (4, 8, 32, 0x800)] + [
                (self.frame, 0, ("can0",)), (short, 0, ("can2",)), (self.frame[:-1], 0, ("can2",))
            ]:
                self.sock.recvmsg.return_value = (frame, [self.ts(self.wall)], flags, address)
                with self.subTest(flags=flags, address=address), self.assertRaises(ValueError):
                    reader.read(.01)

    def test_reject_queue_drops_and_bad_ancillary_data(self):
        with self.reader as reader:
            ts = self.ts(self.wall)
            for info in ([], [ts, ts], [(1, can._TIMESTAMPNS, b"")],
                         [(1, can._TIMESTAMPNS, struct.pack("=qq", 1, 10**9))],
                         [ts, (1, can._RXQ_OVFL, b"")], [ts, (1, can._RXQ_OVFL, struct.pack("=I", 1))]):
                self.sock.recvmsg.return_value = (self.frame, info, 0, ("can2",))
                with self.subTest(info=info), self.assertRaises(ValueError):
                    reader.read(.01)

    def test_reject_future_stale_repeated_reverse_and_clock_steps(self):
        with self.reader as reader:
            self.tick(200_000_000)
            def receive(age):
                self.sock.recvmsg.return_value = (self.frame, [self.ts(self.wall-age)], 0, ("can2",))
                return reader.read(.01)
            for age in (-1, 100_000_001, 200_000_001):
                with self.subTest(age=age), self.assertRaises(ValueError):
                    receive(age)
            self.assertIsNotNone(receive(20_000_000))
            for age in (20_000_000, 21_000_000):
                with self.subTest(age=age), self.assertRaises(ValueError):
                    receive(age)
            self.wall += 5_000_000
            with self.assertRaisesRegex(ValueError, "时钟"):
                receive(0)

    def test_scheduler_pause_rechecks_clocks_only_once_without_replacing_frame(self):
        with self.reader as reader:
            self.tick(10_000_000)
            self.sock.recvmsg.return_value = (self.frame, [self.ts(self.wall-5_000_000)], 0, ("can2",))
            delayed = [self.mono-3_000_000, self.mono]
            with patch.object(can.time, "monotonic_ns", side_effect=delayed+[self.mono]*2):
                self.assertAlmostEqual(reader.read(.1).at, 5.005)
            self.sock.recvmsg.assert_called_once()
            with patch.object(can.time, "monotonic_ns", side_effect=delayed*2):
                with self.assertRaisesRegex(ValueError, "无法对齐"):
                    reader.read(.1)
            self.assertEqual(self.sock.recvmsg.call_count, 2)
