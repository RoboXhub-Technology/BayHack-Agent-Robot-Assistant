"""v0 arm WebSocket client. The network thread has no access to ROS or motion."""
import asyncio
from collections import deque
import json
import math
import sys
from threading import Event, Lock, Thread
import time
from urllib.parse import urlsplit

from .planning import unique_object

JOINTS = tuple(f"J{i}" for i in range(1, 7))
_HEARTBEAT = 4.0
_SILENCE = 30.0
_MAX_AGE = .30
_MAX_COMMANDS = 32
_MAX_EVENTS = 64
_RETRY = .5


def _positive(value):
    return type(value) is int and 0 < value <= 2**53 - 1


def _number(token):
    value = float(token)
    if not math.isfinite(value):
        raise ValueError("invalid number")
    return value


def _parse(raw):
    if not isinstance(raw, str):
        return None
    try:
        msg = json.loads(raw, object_pairs_hook=unique_object, parse_constant=_number,
                         parse_float=_number)
    except (ValueError, RecursionError):
        return None
    if not isinstance(msg, dict) or not _positive(msg.get("ts")):
        return None
    if "seq" in msg and not _positive(msg["seq"]):
        return None
    kind = msg.get("type")
    if kind == "arm.command":
        action = msg.get("action")
        if ("seq" in msg and isinstance(action, str) and 1 <= len(action) <= 64
                and action.isprintable() and action == action.strip()):
            return msg
    elif kind in ("hello_ack", "ping", "pong"):
        return msg
    return None


class ArmLink:
    """Poll with drain(). Epoch changes invalidate all prior requests and responses."""

    def __init__(self, url, device="arm-01", firmware="1.0.0", hz=20):
        try:
            uri = urlsplit(url)
            valid = (uri.scheme in ("ws", "wss") and uri.hostname and uri.port != 0
                     and uri.username is None and not uri.fragment and "\\" not in url
                     and not any(c.isspace() or not c.isprintable() for c in url))
        except (ValueError, TypeError, AttributeError):
            valid = False
        if not valid:
            raise ValueError("请指定不含用户凭据的 ws:// 或 wss:// 服务器地址")
        if type(hz) not in (int, float) or not 10 <= hz <= 50:
            raise ValueError("关节状态频率须在 10 至 50 Hz 之间")
        for field in (device, firmware):
            if not (isinstance(field, str) and 1 <= len(field) <= 64
                    and field.isprintable() and field.strip() == field):
                raise ValueError("设备名或版本标识无效")
        self.url = url
        self.period = 1 / hz
        self.hello = dict(type="hello", device=device, firmware=firmware, joints=JOINTS)
        self._lock = Lock()
        self._closing = Event()
        self._worker = Thread(target=self._run, name="arm-link", daemon=True)
        self._task = None
        self._failure = None
        self._generation = self._seq = 0
        self._epoch = self._latest = None
        self._commands, self._events = deque(), deque()

    def __enter__(self):
        try:
            from websockets.asyncio.client import connect
        except ImportError as exc:
            raise RuntimeError("通信模式需要在当前 Python 环境安装 websockets==15.0.1") from exc

        class DirectConnect(connect):
            # Keep telemetry and commands on the operator's configured endpoint.
            def process_redirect(self, exc):
                return exc

        self._connect = DirectConnect
        self._worker.start()
        return self

    def __exit__(self, *_):
        self._closing.set()
        self._worker.join(.4)  # Brief best-effort flush of already queued ACKs.
        task = self._task
        if self._worker.is_alive() and task is not None:
            try:
                task.get_loop().call_soon_threadsafe(task.cancel)
            except RuntimeError:  # loop closed while joining
                pass
            self._worker.join(.4)

    def _clear(self):
        # Caller holds _lock. Do not replay old commands or touches on reconnect.
        self._epoch = self._latest = None
        self._commands.clear()
        self._events.clear()

    def drain(self):
        with self._lock:
            if self._failure is not None:
                raise RuntimeError("机械臂通信线程异常退出") from self._failure
            batch = list(self._commands)
            self._commands.clear()
            return self._epoch, batch

    def _queue(self, epoch, event):
        with self._lock:
            if epoch is None or self._epoch != epoch or self._closing.is_set():
                return False
            if len(self._events) >= _MAX_EVENTS:
                self._clear()
                return False
            self._events.append(event)
            return True

    def reply(self, epoch, cmd, ok, reason="", **fields):
        ack = dict(fields, type="arm.ack", action=cmd["action"], command_seq=cmd["seq"], ok=ok)
        if reason:
            ack["reason"] = reason
        return self._queue(epoch, ack)

    def touch(self, epoch, point_id, depth_m=None):
        if not _positive(point_id):
            raise ValueError("点号须从 1 开始")
        event = dict(type="arm.touch", point_id=point_id)
        if depth_m is not None:
            if not math.isfinite(depth_m) or depth_m <= 0:
                raise ValueError("掌心深度无效")
            event["value"] = float(depth_m)
        return self._queue(epoch, event)

    def state(self, positions, moving):
        """Post a fresh seven-motor reading. Never send a commanded target as feedback."""
        q = tuple(positions)
        if len(q) != 7 or not all(math.isfinite(x) for x in q) or type(moving) is not bool:
            raise ValueError("需要实测七路电机角度和运动标志")
        with self._lock:
            if self._epoch is not None:
                self._latest = time.monotonic(), q, moving

    def _receive(self, epoch, cmd):
        with self._lock:
            if epoch != self._epoch:
                raise ConnectionError
            # One extra slot for a stop. If even that is full, revoke the
            # session immediately so the controller sees a disconnect.
            if len(self._commands) < _MAX_COMMANDS:
                self._commands.append(cmd)
                return
            if cmd["action"] == "stop_level":
                if len(self._commands) == _MAX_COMMANDS:
                    self._commands.append(cmd)
                    return
                self._clear()
                raise ConnectionError
        self.reply(epoch, cmd, False, "queue_full")

    def _outgoing(self, epoch, now, next_state):
        with self._lock:
            if epoch is not None and epoch != self._epoch:
                raise ConnectionError
            events = list(self._events)
            self._events.clear()
            if now >= next_state and self._latest and not self._closing.is_set():
                stamp, q, moving = self._latest
                self._latest = None
                if now - stamp <= _MAX_AGE:
                    events.append(dict(type="arm.state", moving=moving,
                                       joints=dict(zip(JOINTS, map(math.degrees, q)))))
                    # Preserve the cadence across small event-loop delays. If a
                    # whole period was missed, skip it instead of sending a burst.
                    due = next_state + self.period
                    next_state = due if next_state and due > now else now + self.period
            return events, next_state

    async def _send(self, ws, payload):
        self._seq += 1
        msg = dict(payload, seq=self._seq, ts=time.time_ns() // 1_000_000)
        await asyncio.wait_for(ws.send(json.dumps(msg, allow_nan=False, separators=(",", ":"))), .35)

    async def _session(self, ws):
        await self._send(ws, self.hello)
        last_rx = last_tx = time.monotonic()
        next_state = 0.
        epoch = None
        seen = 0
        while True:
            now = time.monotonic()
            if now - last_rx >= _SILENCE:
                raise TimeoutError
            closing = self._closing.is_set()
            events, next_state = self._outgoing(epoch, now, next_state)
            if not events and now - last_tx >= _HEARTBEAT:
                events.append({"type": "ping"})
            for event in events:
                await self._send(ws, event)
                last_tx = time.monotonic()
            if closing:
                return
            try:
                raw = await asyncio.wait_for(ws.recv(), .01)
            except asyncio.TimeoutError:
                continue
            msg = _parse(raw)
            if msg is None:
                continue
            kind = msg["type"]
            if epoch is None:
                if kind != "hello_ack":
                    continue
                with self._lock:
                    self._generation += 1
                    self._epoch = epoch = self._generation
                print("康复系统 WebSocket 握手成功。", flush=True, file=sys.stderr)
            elif kind == "hello_ack":
                continue
            last_rx = time.monotonic()
            if "seq" in msg:
                if msg["seq"] <= seen:
                    if kind == "arm.command":
                        self.reply(epoch, msg, False, "duplicate_or_out_of_order")
                    continue
                seen = msg["seq"]
            if kind == "arm.command":
                self._receive(epoch, msg)
            elif kind == "ping":
                await self._send(ws, {"type": "pong"})
                last_tx = time.monotonic()

    async def _network(self):
        from websockets.exceptions import WebSocketException
        self._task = asyncio.current_task()
        delay = _RETRY
        while not self._closing.is_set():
            try:
                async with self._connect(self.url, proxy=None, compression=None, max_size=8192,
                                         ping_interval=None, max_queue=8, open_timeout=3,
                                         close_timeout=.15) as ws:
                    try:
                        if not self._closing.is_set():
                            await self._session(ws)
                    finally:
                        with self._lock:
                            if self._epoch is not None:
                                delay = _RETRY
                            self._clear()
            except (OSError, asyncio.TimeoutError, WebSocketException) as exc:
                if not self._closing.is_set():
                    print(f"康复系统未连接或连接中断，{type(exc).__name__}，将自动重连。", file=sys.stderr)
            if not self._closing.is_set():
                await asyncio.sleep(delay)
                delay = min(delay * 2, 5.)

    def _run(self):
        try:
            asyncio.run(self._network())
        except asyncio.CancelledError:
            pass
        except Exception as exc:
            with self._lock:
                self._failure = exc
        finally:
            with self._lock:
                self._clear()
