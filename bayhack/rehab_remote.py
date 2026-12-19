"""Run one local rehab game at a time for the external WebSocket service."""

import argparse
import asyncio
from collections import OrderedDict
from dataclasses import dataclass
import json
import os
import re
import signal
import sys
import time
from uuid import uuid4

from .rehab_ws import serve


DEFAULT_WS_URL = "ws://172.20.10.5:8000/ws/arm"
IDENTIFIER = re.compile(r"[A-Za-z0-9._:-]{1,128}")
COMMAND_FIELDS = {
    "game.start": {"type", "request_id"},
    "game.stop": {"type", "request_id", "session_id"},
}
EVENT_BYTES = 4096


@dataclass
class Session:
    id: str
    process: asyncio.subprocess.Process | None = None
    stop_reason: str | None = None
    failure: dict | None = None
    restart_pose_ok: bool | None = None
    pose_seen_at: float = 0.


class Supervisor:
    def __init__(self, channel):
        self.channel = channel
        self.outbound = asyncio.Queue(maxsize=128)
        self.receipts = OrderedDict()
        self.session = None
        self.task = None
        self.closing = False
        self.lifecycle = {"type": "game.state", "phase": "idle", "estimated_ready_in_s": None}
        self.eta_deadline = None
        self.target = None
        self.measured = None

    def snapshot(self):
        lifecycle = self.lifecycle
        if self.eta_deadline is not None:
            remaining = round(self.eta_deadline - time.monotonic(), 2)
            lifecycle = {**lifecycle, "estimated_ready_in_s": remaining if remaining > 0 else None}
        return [event for event in (lifecycle, self.target, self.measured) if event is not None]

    def _publish(self, event):
        if self.outbound.full():
            self.outbound.get_nowait()
            self.outbound.task_done()
        self.outbound.put_nowait(event)

    def _phase(self, session, phase, **fields):
        self._publish_phase({"type": "game.state", "session_id": session.id, "phase": phase,
                             "estimated_ready_in_s": None, **fields})

    def _publish_phase(self, event):
        eta = event.get("estimated_ready_in_s")
        self.eta_deadline = time.monotonic() + eta if eta else None
        self.lifecycle = event
        self._publish(event)

    async def command(self, message):
        kind = message["type"]
        request = message.get("request_id")
        reply = {"type": "game.ack", "for": kind, "ok": False}
        if not isinstance(request, str) or not IDENTIFIER.fullmatch(request):
            return {**reply, "reason": "invalid_request_id"}
        reply["request_id"] = request
        if set(message) != COMMAND_FIELDS[kind]:
            return {**reply, "reason": "invalid_fields"}
        session_id = message.get("session_id")
        if kind == "game.stop" and (not isinstance(session_id, str) or not IDENTIFIER.fullmatch(session_id)):
            return {**reply, "reason": "invalid_session_id"}
        signature = (kind, session_id)
        if request in self.receipts:
            original, response = self.receipts[request]
            self.receipts.move_to_end(request)
            return response if original == signature else {**reply, "reason": "request_id_conflict"}

        reply.update(self._start() if kind == "game.start" else self._stop(session_id))
        self.receipts[request] = (signature, reply)
        if len(self.receipts) > 256:
            self.receipts.popitem(last=False)
        return reply

    def _start(self):
        if self.closing:
            return {"reason": "shutting_down"}
        if self.session is not None:
            return {"reason": "busy", "session_id": self.session.id}
        session = self.session = Session(uuid4().hex)
        self.target = self.measured = None
        self._phase(session, "starting", step="controller_starting")
        self.task = asyncio.create_task(self._run(session), name=f"rehab-{session.id}")
        return {"ok": True, "session_id": session.id}

    def _stop(self, session_id):
        session = self.session
        if session is None or session.id != session_id:
            return {"reason": "session_not_active"}
        self._request_stop(session, "remote_stop")
        return {"ok": True, "session_id": session.id}

    def _request_stop(self, session, reason):
        if session.stop_reason is None:
            session.stop_reason = reason
            self._phase(session, "stopping", reason=reason)
            self._interrupt(session.process)

    @staticmethod
    def _interrupt(process):
        if process is not None and process.returncode is None:
            try:
                process.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass

    def _receive_event(self, session, event):
        kind = event["type"]
        if kind == "worker.exit":
            session.failure = {key: event[key] for key in ("reason", "detail") if key in event}
            return
        if kind == "state":
            pose_ok = event.pop("restart_pose_ok", None)
            session.restart_pose_ok = pose_ok if event["status"] == "idle" else None
            session.pose_seen_at = time.monotonic()
            self.measured = event
        else:
            event = {**event, "session_id": session.id}
            if kind == "arm.target":
                self.target = event
            elif kind == "game.state" and session.stop_reason is None:
                self._publish_phase(event)
                return
            else:
                return
        self._publish(event)

    async def _run_worker(self, session):
        if session.stop_reason is not None:
            return None
        loop = asyncio.get_running_loop()
        reader = asyncio.StreamReader(limit=EVENT_BYTES)
        read_fd, write_fd = os.pipe()
        with os.fdopen(read_fd, "rb", buffering=0) as pipe:
            transport = None
            try:
                try:
                    os.set_blocking(write_fd, False)
                    transport, _ = await loop.connect_read_pipe(lambda: asyncio.StreamReaderProtocol(reader), pipe)
                    session.process = await asyncio.create_subprocess_exec(
                        sys.executable, "-m", "bayhack.rehab_remote", "--worker", "--channel", self.channel,
                        "--event-fd", str(write_fd), pass_fds=(write_fd,), start_new_session=True)
                finally:
                    os.close(write_fd)
                if session.stop_reason is not None:
                    self._interrupt(session.process)
                async for line in reader:
                    self._receive_event(session, json.loads(line))
                return await session.process.wait()
            finally:
                if transport is not None:
                    transport.close()

    async def _run(self, session):
        try:
            returncode = await self._run_worker(session)
        except Exception as exc:
            self._interrupt(session.process)
            returncode = await session.process.wait() if session.process is not None else None
            session.failure = {"reason": "worker_error", "detail": str(exc)[:400]}

        if session.failure and session.failure["reason"] != "local_stop":
            result = session.failure
        elif returncode in (None, 0, 130, -signal.SIGINT):
            result = {**(session.failure or {}), "reason": session.stop_reason or "local_exit"}
        else:
            result = {"reason": "worker_error"}
        if returncode is not None:
            result["returncode"] = returncode
        result["restart_pose_ok"] = (session.restart_pose_ok
                                     if time.monotonic() - session.pose_seen_at <= 2. else None)
        self._phase(session, "ended", **result)
        self.session = None

    async def close(self):
        self.closing = True
        if self.session is not None:
            self._request_stop(self.session, "supervisor_shutdown")
        if self.task is not None:
            await self.task


def _worker(argv):
    parser = argparse.ArgumentParser()
    parser.add_argument("--event-fd", required=True, type=int)
    parser.add_argument("--channel", required=True)
    args = parser.parse_args(argv)
    os.set_inheritable(args.event_fd, False)

    def report(event):
        try:
            data = (json.dumps(event, allow_nan=False, separators=(",", ":")) + "\n").encode()
            if len(data) <= EVENT_BYTES:
                os.write(args.event_fd, data)
        except (OSError, ValueError, TypeError):
            pass

    try:
        from .rehab import MODEL, main as play
        from .rs_connection import connect_or_start

        if not MODEL.is_file():
            raise ValueError("缺少手部模型。请先运行 bash scripts/jetson.sh hand-setup")
        connect_or_start(args.channel, log=lambda message: print(message, flush=True))
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"控制器启动失败：{exc}", file=sys.stderr, flush=True)
        report({"type": "worker.exit", "reason": "controller_start_failed", "detail": str(exc)[:400]})
        return 1

    report({"type": "game.state", "phase": "starting", "step": "controller_ready", "estimated_ready_in_s": None})
    return play(["--autonomous", "--channel", args.channel], report=report)


async def _run_service(args):
    loop = asyncio.get_running_loop()
    shutdown = asyncio.Event()
    shutdown_signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    for signum in shutdown_signals:
        loop.add_signal_handler(signum, shutdown.set)
    supervisor = Supervisor(args.channel)
    link = asyncio.create_task(serve(args.url, device_id=args.device_id, cafile=args.ca_file,
                                     on_message=supervisor.command, snapshot=supervisor.snapshot,
                                     outbound=supervisor.outbound))
    closing = asyncio.create_task(shutdown.wait())
    try:
        done, _ = await asyncio.wait((link, closing), return_when=asyncio.FIRST_COMPLETED)
        if link in done:
            await link
    finally:
        try:
            await supervisor.close()
            if not link.done():
                try:
                    await asyncio.wait_for(supervisor.outbound.join(), timeout=1.)
                except asyncio.TimeoutError:
                    pass
        finally:
            closing.cancel()
            link.cancel()
            await asyncio.gather(closing, link, return_exceptions=True)
            for signum in shutdown_signals:
                loop.remove_signal_handler(signum)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "--worker":
        return _worker(argv[1:])
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--url", default=DEFAULT_WS_URL, help="外部服务的 WebSocket 地址，默认 %(default)s")
    parser.add_argument("--device-id", default="arm-01")
    parser.add_argument("--ca-file", help="验证外部服务证书的内部 CA")
    parser.add_argument("--channel", default="can2", help="官方控制器的 SocketCAN 通道")
    parser.add_argument("--allow-remote", action="store_true", help="由现场操作员允许本次远程启动")
    args = parser.parse_args(argv)
    if sys.platform != "linux" or not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("请从 Jetson 桌面会话运行")
    if not args.allow_remote:
        parser.error("现场允许远程启动后，请加 --allow-remote")
    if not IDENTIFIER.fullmatch(args.device_id) or not re.fullmatch(r"can[0-9]+", args.channel):
        parser.error("设备编号或 CAN 通道格式无效")
    # Earlier setup instructions used the TLS scheme for this plaintext demo endpoint.
    if args.ca_file is None and args.url == DEFAULT_WS_URL.replace("ws://", "wss://", 1):
        args.url = DEFAULT_WS_URL
        print(f"热点演示地址使用明文连接，已将旧命令改为 {args.url}", file=sys.stderr, flush=True)
    try:
        asyncio.run(_run_service(args))
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"远程训练连接中止：{exc}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
