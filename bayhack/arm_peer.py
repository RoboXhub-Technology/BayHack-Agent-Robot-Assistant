"""PC 端 v0 联调器。仅供相机计分联调，连接后自动开始第一关。"""
import argparse
from contextlib import contextmanager
import json
import math
import threading
import time

from .planning import unique_object


JOINTS = [f"J{i}" for i in range(1, 7)]


def _positive(value):
    return type(value) is int and value > 0


def _number(value):
    return type(value) in (float, int) and math.isfinite(value)


class Session:
    """One connection, one level. A negative acknowledgement ends progression."""
    def __init__(self, points=3, *, state_only=False):
        if not _positive(points):
            raise ValueError("点数必须为正整数")
        self.points = points
        self.state_only = state_only
        self.open = self.failed = self.done = False
        self.seq = self.last_seq = self.completed = 0
        self.pending = None
        self.last_state = -math.inf

    def message(self, kind, **fields):
        self.seq += 1
        return dict(type=kind, seq=self.seq, ts=time.time_ns() // 1_000_000, **fields)

    def _command(self, action, **fields):
        command = self.message("arm.command", action=action, **fields)
        self.pending = (action, command["seq"])
        print(f"发送 {action} #{command['seq']} {fields}", flush=True)
        return command

    def receive(self, msg):
        if not isinstance(msg, dict) or not _positive(msg.get("ts")):
            raise ValueError("需要包含毫秒时间戳的 JSON 对象")
        kind, seq = msg.get("type"), msg.get("seq")
        if not self.open:
            if (kind != "hello" or msg.get("joints") != JOINTS
                    or not isinstance(msg.get("device"), str) or not msg["device"]
                    or not isinstance(msg.get("firmware"), str) or not msg["firmware"]
                    or ("seq" in msg and not _positive(seq))):
                raise ValueError("握手需要 hello、设备名、版本及 J1 至 J6")
            self.open = True
            self.last_seq = seq or 0
            print(f"已连接 {ascii(msg['device'])}，版本 {ascii(msg['firmware'])}", flush=True)
            if self.state_only:
                return [self.message("hello_ack")]
            return [self.message("hello_ack"),
                    self._command("start_level", level_id=1, total_points=self.points)]
        if not _positive(seq) or seq <= self.last_seq:
            return []
        self.last_seq = seq
        if kind == "ping":
            return [self.message("pong")]
        if kind == "arm.state":
            joints = msg.get("joints")
            if not isinstance(joints, dict) or not all(_number(joints.get(j)) for j in JOINTS):
                raise ValueError("arm.state 需要六轴实测角度")
            now = time.monotonic()
            if now - self.last_state >= 1:
                self.last_state = now
                print("J1–J6 (deg)", *(round(joints[j], 2) for j in JOINTS), flush=True)
        if self.state_only or self.failed or self.done:
            return []
        if kind == "arm.ack" and self.pending:
            action, expected = self.pending
            if msg.get("action") != action or ("command_seq" in msg and
                    (not _positive(msg["command_seq"]) or msg["command_seq"] != expected)):
                return []
            self.pending = None
            if msg.get("ok") is not True:
                self.failed = True
                print(f"{action} 未获确认，停止推进。原因 {ascii(msg.get('reason'))}", flush=True)
            elif action == "start_level":
                return [self._command("next_point", point_id=1)]
            elif action == "stop_level":
                self.done = True
                print(f"本关 {self.completed} 点完成，已收到结束确认。", flush=True)
            else:
                print(f"目标 {self.completed + 1} 已获确认，等待 arm.touch。", flush=True)
        if kind == "arm.touch" and self.pending is None:
            point = msg.get("point_id")
            if not _positive(point) or point != self.completed + 1:
                return []
            self.completed = point
            value = msg.get("value")
            depth = f"，手到相机 {value:.3f} m" if _number(value) else ""
            print(f"命中 {point}/{self.points}{depth}", flush=True)
            if point == self.points:
                return [self._command("stop_level")]
            return [self._command("next_point", point_id=point + 1)]
        return []


def _exchange(ws, session, closing):
    sent = received = time.monotonic()
    while not closing.is_set():
        now = time.monotonic()
        if now - received >= 30:
            ws.close(1001, "idle timeout")
            return
        if session.open and now - sent >= 4:
            ws.send(json.dumps(session.message("ping")))
            sent = now
        try:
            raw = ws.recv(timeout=.25)
        except TimeoutError:
            continue
        try:
            if not isinstance(raw, str):
                raise ValueError("仅支持 JSON 文本帧")
            replies = session.receive(json.loads(raw, object_pairs_hook=unique_object))
        except (ValueError, RecursionError, OverflowError) as exc:
            print(f"收到无效消息，{exc}", flush=True)
            ws.close(1007, "invalid arm message")
            return
        received = time.monotonic()
        for reply in replies:
            ws.send(json.dumps(reply, allow_nan=False))
            sent = time.monotonic()


@contextmanager
def serve_peer(host="127.0.0.1", port=8000, points=3, *, state_only=False):
    """Start a local peer in the background. Every connection gets fresh state."""
    from websockets.exceptions import ConnectionClosed
    from websockets.sync.server import serve

    if not _positive(points):
        raise ValueError("点数必须为正整数")
    busy, closing = threading.Lock(), threading.Event()

    def handle(ws):
        if ws.request.path != "/ws/arm" or not busy.acquire(blocking=False):
            ws.close(1008, "wrong path or already connected")
            return
        try:
            _exchange(ws, Session(points, state_only=state_only), closing)
        except ConnectionClosed:
            pass
        finally:
            busy.release()

    with serve(handle, host, port, origins=[None], max_size=16384,
               compression=None, open_timeout=3, close_timeout=1) as server:
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            yield server
        finally:
            closing.set()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--points", type=int, default=3)
    parser.add_argument("--state-only", action="store_true", help="只看实测关节状态，不发送关卡指令")
    args = parser.parse_args(argv)
    if not args.host or not 1 <= args.port <= 65535 or args.points <= 0:
        parser.error("请提供有效的主机地址、端口和正整数点数")
    try:
        with serve_peer(args.host, args.port, args.points, state_only=args.state_only):
            mode = "只看关节状态" if args.state_only else f"自动开始 {args.points} 点，仅供相机模式联调"
            print(f"联调服务 ws://{args.host}:{args.port}/ws/arm ，{mode}。Ctrl+C 退出。", flush=True)
            while True:
                time.sleep(.5)
    except KeyboardInterrupt:
        return 0
    except ImportError:
        parser.error("请运行 python -m pip install websockets==15.0.1")
    except OSError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
