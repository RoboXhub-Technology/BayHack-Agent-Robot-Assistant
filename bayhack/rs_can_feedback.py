"""Passive SocketCAN telemetry for the Seeed B601-RS. No SDK or drive commands.

Seeed-Projects/reBotArm_control_py@8e185f1 config/rebotarm_rs.yaml assigns
IDs 1..3 to RS-06 and 4..7 to RS-00, all with host 0xFD. MotorBridge v0.6.1
motor_vendors/robstride/src/{motor,protocol}.rs specify the ranges, frame
routing, firmware reply signature and bit layout. No zero offsets are applied.
"""
from ctypes import c_float
from dataclasses import dataclass
import math
import re
import socket
import struct
import sys
import time


@dataclass(frozen=True)
class Feedback:
    motor_id: int
    at: float  # CLOCK_MONOTONIC seconds at kernel reception
    position: float  # rad
    velocity: float  # rad/s
    torque: float  # N m
    temperature: float  # degrees C
    mode: int
    faults: tuple[str, ...]


_EFF, _RTR, _ERR = 0x80000000, 0x40000000, 0x20000000
_STATUS, _FAULT, _ACTIVE = 2, 21, 24
_TYPES = (_STATUS, _FAULT, _ACTIVE)
_HOST = 0xFD
_MOTORS = range(1, 8)
_FAULT_BITS = ("undervoltage", "overcurrent", "overtemperature",
               "magnetic_encoder_fault", "stall", "uncalibrated")
_REPORT_BITS = {
    0: "overtemperature", 1: "driver_fault", 2: "undervoltage", 3: "overvoltage",
    4: "phase_b_overcurrent", 5: "phase_c_overcurrent", 7: "encoder_uncalibrated",
    8: "hardware_id_fault", 9: "position_init_fault", 14: "stall_overload",
    16: "phase_a_overcurrent",
}
_P_MAX = c_float(4 * math.pi).value
POSITION_STEP_RAD = _P_MAX / 0x7FFF
TORQUE_SCALE_NM = (36.,) * 3 + (14.,) * 4


def _scaled(raw, limit):
    # Match the SDK's f32 arithmetic, including the bins adjacent to zero.
    ratio = c_float(raw / 0x7FFF).value
    return c_float(c_float(ratio - 1.).value * limit).value


def decode(can_id: int, data: bytes, at: float) -> Feedback | None:
    """Decode a Linux can_id and its payload. The caller must handle mode/faults.

    Type 21 has no telemetry. Reject even unknown nonzero fault/warning bits
    rather than fabricating a position sample or updating motor freshness.
    """
    if type(can_id) is not int or not 0 <= can_id <= 0xFFFFFFFF:
        raise ValueError("CAN 帧 ID 无效")
    if can_id & _ERR:
        raise ValueError(f"收到 CAN 总线错误帧 0x{can_id:08X}")
    kind, motor = (can_id >> 24) & 31, (can_id >> 8) & 255
    if (can_id & (_EFF | _RTR) != _EFF or kind not in _TYPES
            or motor not in _MOTORS or can_id & 255 != _HOST):
        return None
    if type(at) not in (int, float) or not math.isfinite(at) or at < 0:
        raise ValueError("CAN 接收时间无效")
    if not isinstance(data, bytes) or len(data) != 8:
        raise ValueError(f"电机 {motor} CAN 反馈长度无效")
    if kind == _FAULT:
        fault, warning = struct.unpack("<II", data)
        if fault or warning:
            reasons = [name for bit, name in _REPORT_BITS.items() if fault & (1 << bit)]
            if warning & 1:
                reasons.append("overtemperature_warning")
            raise ValueError(f"电机 {motor} 故障报告 fault=0x{fault:08X} warning=0x{warning:08X} "
                             + ", ".join(reasons or ["未知故障或告警位"]))
        return None
    if kind == _STATUS and data.startswith(b"\x00\xc4\x56"):  # firmware version reply
        return None
    mode = (can_id >> 22) & 3
    if mode == 3:
        raise ValueError(f"电机 {motor} 模式码异常 {mode}")
    bits = (can_id >> 16) & 63
    faults = tuple(name for i, name in enumerate(_FAULT_BITS) if bits & (1 << i)) if bits else ()
    pos, vel, torque, temp = struct.unpack(">4H", data)
    vmax, tmax = (50. if motor <= 3 else 33.), TORQUE_SCALE_NM[motor-1]
    return Feedback(motor, at, _scaled(pos, _P_MAX), _scaled(vel, vmax),
                    _scaled(torque, tmax), temp / 10., mode, faults)


# Linux UAPI on 64-bit Jetson. Python 3.10 does not expose all socket options.
_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
_RXQ_OVFL = getattr(socket, "SO_RXQ_OVFL", 40)
_MSG_CONFIRM = getattr(socket, "MSG_CONFIRM", 0x800)
_SOL_CAN_RAW = getattr(socket, "SOL_CAN_RAW", 101)
_CAN_RAW_FILTER = getattr(socket, "CAN_RAW_FILTER", 1)
_CAN_RAW_ERR_FILTER = getattr(socket, "CAN_RAW_ERR_FILTER", 2)
_FRAME = struct.Struct("=IB3x8s")  # classical struct can_frame
_TIMESPEC = struct.Struct("=qq")
_DROPS = struct.Struct("=I")
# Match extended data frames by type, motor and host. Mode/fault bits vary.
_FILTERS = b"".join(struct.pack("=II", _EFF | kind << 24 | motor << 8 | _HOST,
                                _EFF | _RTR | 0x1F00FFFF)
                    for kind in _TYPES for motor in _MOTORS)
_MODE_FILTERS = b"".join(struct.pack("=II", _EFF | kind << 24 | motor << 8 | _HOST,
                                    _EFF | _RTR | 0x1F00FFFF)
                        for kind in (_STATUS, _FAULT) for motor in _MOTORS)
_NS = 1_000_000_000
_MAX_AGE_NS = 100_000_000
_CLOCK_MARGIN_NS = 1_000_000


def _timestamp_ns(ancillary):
    stamp = None
    for level, kind, value in ancillary:
        if level != socket.SOL_SOCKET:
            continue
        if kind == _TIMESTAMPNS:
            if stamp is not None or len(value) != _TIMESPEC.size:
                raise ValueError("CAN 内核时间戳重复或格式异常")
            sec, ns = _TIMESPEC.unpack(value)
            if sec <= 0 or not 0 <= ns < _NS:
                raise ValueError("CAN 内核时间戳无效")
            stamp = sec * _NS + ns
        elif kind == _RXQ_OVFL:
            if len(value) != _DROPS.size:
                raise ValueError("CAN 丢帧计数格式异常")
            count, = _DROPS.unpack(value)
            if count:
                raise ValueError(f"CAN 接收队列已丢失 {count} 帧")
    if stamp is None:
        raise ValueError("缺少 CAN 内核接收时间戳")
    return stamp


def _clock_pair():
    # A scheduler pause can fall between clock reads. Repeat only that
    # measurement once, never the CAN frame or an actual clock-step failure.
    for _ in range(2):
        before = time.monotonic_ns()
        wall = time.time_ns()
        after = time.monotonic_ns()
        if after < before:
            raise ValueError("单调时钟倒退")
        if after - before <= _CLOCK_MARGIN_NS:
            return wall, wall - (before + after) // 2
    raise ValueError("无法对齐 CAN 内核时间与单调时钟")


class PassiveCAN:
    """Consume only kernel-stamped, nonlocal CAN frames from one interface."""

    def __init__(self, channel, *, status_only=False):
        if not isinstance(channel, str) or not re.fullmatch(r"can[0-9]+", channel):
            raise ValueError("需要实际 SocketCAN 通道")
        self.channel = channel
        self.status_only = status_only
        self._socket = None

    def __enter__(self):
        if self._socket is not None:
            raise ValueError("CAN 监听已打开")
        if (sys.platform != "linux" or struct.calcsize("P") != 8
                or not hasattr(socket, "AF_CAN")):
            raise OSError("需要 64 位 Linux SocketCAN")
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            sock.setsockopt(_SOL_CAN_RAW, _CAN_RAW_FILTER,
                            _MODE_FILTERS if self.status_only else _FILTERS)
            sock.setsockopt(_SOL_CAN_RAW, _CAN_RAW_ERR_FILTER, 0x1FFFFFFF)
            sock.setsockopt(socket.SOL_SOCKET, _TIMESTAMPNS, 1)
            sock.setsockopt(socket.SOL_SOCKET, _RXQ_OVFL, 1)
            self._space = socket.CMSG_SPACE(_TIMESPEC.size) + socket.CMSG_SPACE(_DROPS.size)
            # SO_TIMESTAMPNS uses CLOCK_REALTIME. Freeze the conversion at
            # bind and reject clock steps rather than re-dating queued frames.
            self._last, self._offset = _clock_pair()
            self._per_motor = {}
            sock.bind((self.channel,))
        except BaseException:
            sock.close()
            raise
        self._socket = sock
        return self

    def __exit__(self, *_):
        sock, self._socket = self._socket, None
        if sock is not None:
            sock.close()

    def read(self, timeout: float) -> Feedback | None:
        """One datagram at most. Timeouts and non-sample replies yield None."""
        sock = self._socket
        if sock is None:
            raise ValueError("CAN 监听尚未打开")
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout < 0:
            raise ValueError("CAN 监听超时参数无效")
        sock.settimeout(timeout)
        try:
            frame, ancillary, flags, address = sock.recvmsg(_FRAME.size, self._space)
        except (socket.timeout, BlockingIOError):
            return None
        if address != (self.channel,) or flags & (socket.MSG_DONTROUTE | _MSG_CONFIRM):
            raise ValueError("CAN 接收来源异常或本地回环")
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC) or len(frame) != _FRAME.size:
            raise ValueError("CAN 帧或附带信息被截断")
        stamp = _timestamp_ns(ancillary)
        wall, offset = _clock_pair()
        if abs(offset - self._offset) > _CLOCK_MARGIN_NS:
            raise ValueError("CAN 接收期间系统时钟跳变或时钟对齐失效")
        if stamp < self._last or not 0 <= wall - stamp <= _MAX_AGE_NS:
            raise ValueError("CAN 内核接收时间倒退、超前或已过期")
        self._last = stamp
        can_id, dlc, payload = _FRAME.unpack(frame)
        if dlc != 8:
            raise ValueError(f"CAN 帧长度异常 DLC={dlc}")
        sample = decode(can_id, payload, (stamp - self._offset) / _NS)
        if sample is not None:
            if stamp == self._per_motor.get(sample.motor_id):
                raise ValueError(f"电机 {sample.motor_id} 接收时间戳重复")
            self._per_motor[sample.motor_id] = stamp
        return sample
