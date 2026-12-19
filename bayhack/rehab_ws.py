"""Authenticated arm-ws-v1 transport for the Jetson rehab supervisor."""

import asyncio
import ipaddress
import json
import logging
import math
import re
import ssl
import sys
import time
from urllib.parse import urlsplit

from .planning import unique_object


PROTOCOL = "arm-ws-v1"
_COMMANDS = ("game.start", "game.stop")
_HANDSHAKE_TIMEOUT = 5
_HEARTBEAT_SECONDS = 15
_RECONNECT_SECONDS = 2


class HandshakeError(ConnectionError):
    """The peer did not complete the expected protocol handshake."""


def _connection_options(url, token, cafile):
    try:
        uri = urlsplit(url)
        valid = (uri.scheme in ("ws", "wss") and uri.hostname and uri.port != 0
                 and uri.username is None and not uri.fragment and "\\" not in url
                 and all(character.isprintable() and not character.isspace() for character in url))
    except (ValueError, TypeError, AttributeError):
        valid = False
    if not valid:
        raise ValueError("请指定不含用户凭据的 WebSocket 地址")
    if not isinstance(token, str) or not re.fullmatch(r"[A-Za-z0-9._~+/-]+=*", token):
        raise ValueError("请在 BAYHACK_ARM_WS_TOKEN 中设置有效的 Bearer 令牌")
    options = {"additional_headers": {"Authorization": f"Bearer {token}"}}
    if uri.scheme == "wss":
        options["ssl"] = ssl.create_default_context(cafile=cafile)
    else:
        if cafile is not None:
            raise ValueError("CA 证书仅用于 wss://")
        if uri.hostname == "localhost":
            # Keep the actual connection on loopback even if name resolution is changed.
            options["host"] = "127.0.0.1"
        else:
            try:
                loopback = ipaddress.ip_address(uri.hostname).is_loopback
            except ValueError:
                loopback = False
            if not loopback:
                raise ValueError("远程康复服务须使用 wss://。ws:// 仅支持本机回环地址")
    return options


def _finite_number(token):
    value = float(token)
    if not math.isfinite(value):
        raise ValueError("Non-finite number")
    return value


def _decode(raw):
    if not isinstance(raw, str):
        return None
    try:
        message = json.loads(raw, object_pairs_hook=unique_object, parse_float=_finite_number,
                             parse_constant=_finite_number)
    except (ValueError, RecursionError):
        return None
    return message if isinstance(message, dict) and isinstance(message.get("type"), str) else None


async def _send(ws, payload):
    frame = json.dumps(payload, allow_nan=False, ensure_ascii=False, separators=(",", ":"))
    await ws.send(frame)


async def _handshake_frame(ws):
    receive = asyncio.create_task(ws.recv())
    try:
        done, _ = await asyncio.wait((receive,), timeout=_HANDSHAKE_TIMEOUT)
        if not done:
            raise asyncio.TimeoutError
        return _decode(receive.result())
    finally:
        receive.cancel()
        await asyncio.gather(receive, return_exceptions=True)


async def _handshake(ws, device_id):
    welcome = await _handshake_frame(ws)
    if not welcome or welcome.get("type") != "welcome" or welcome.get("protocol") != PROTOCOL:
        raise HandshakeError("未收到有效的 arm-ws-v1 welcome")
    await _send(ws, dict(type="hello", protocol=PROTOCOL, device_id=device_id,
                         model="reBot Arm B601-RS", axes=6))
    ack = await _handshake_frame(ws)
    if (not ack or ack.get("type") != "ack" or ack.get("for") != "hello"
            or ack.get("protocol", PROTOCOL) != PROTOCOL):
        raise HandshakeError("未收到有效的 hello 确认")


async def _response(message, on_message):
    if message is None:
        return dict(type="error", code="invalid_message", message="expected a JSON text object with a type")
    kind = message["type"]
    if kind == "ping":
        return dict(type="pong", timestamp=time.time())
    if kind == "pong":
        return None
    if kind in _COMMANDS:
        return await on_message(message)
    return dict(type="error", code="unknown_type", message="unsupported message type")


async def _receive(ws, on_message, send_lock):
    reported_error = False
    async for raw in ws:
        message = _decode(raw)
        if message is not None and message["type"] == "error":
            if not reported_error:
                print("外部服务返回协议错误。请核对服务端是否已支持康复消息。", file=sys.stderr, flush=True)
                reported_error = True
            continue
        # Send the command ACK before events enqueued by its handler.
        async with send_lock:
            response = await _response(message, on_message)
            if response is not None:
                await _send(ws, response)


async def _publish(ws, outbound, send_lock):
    while True:
        payload = await outbound.get()
        try:
            async with send_lock:
                await _send(ws, payload)
        finally:
            outbound.task_done()


async def _session(ws, device_id, on_message, snapshot, outbound):
    await _handshake(ws, device_id)
    # Reconnect represents the latest state of the existing session. Older queued
    # events may have been delivered before disconnect or superseded while offline.
    while not outbound.empty():
        outbound.get_nowait()
        outbound.task_done()
    for payload in tuple(snapshot()):
        await _send(ws, payload)
    print("康复 WebSocket 已连接。", file=sys.stderr, flush=True)
    send_lock = asyncio.Lock()
    tasks = (asyncio.create_task(_receive(ws, on_message, send_lock)),
             asyncio.create_task(_publish(ws, outbound, send_lock)))
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            task.result()
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)


async def serve(url, *, device_id, token, cafile=None, on_message, snapshot, outbound):
    """Run the link until cancelled. The supervisor owns commands and state."""
    try:
        from websockets.asyncio.client import connect
        from websockets.exceptions import WebSocketException
    except ImportError as exc:
        raise RuntimeError("康复通信需要安装 websockets==15.0.1") from exc

    class DirectConnect(connect):
        def process_redirect(self, exc):
            # Keep the Bearer token and command link on the configured endpoint.
            return exc

    options = _connection_options(url, token, cafile)
    # Websockets can log the Authorization header at DEBUG level.
    logger = logging.Logger(__name__, logging.INFO)
    while True:
        try:
            async with DirectConnect(url, proxy=None, compression=None, max_size=8192, max_queue=8,
                                     open_timeout=5, close_timeout=1, ping_interval=_HEARTBEAT_SECONDS,
                                     ping_timeout=10, logger=logger, **options) as ws:
                await _session(ws, device_id, on_message, snapshot, outbound)
        except HandshakeError as exc:
            print(f"康复 WebSocket 握手失败，{exc}。2 秒后重连。", file=sys.stderr, flush=True)
        except (OSError, asyncio.TimeoutError, WebSocketException) as exc:
            print(f"康复 WebSocket 连接中断，{type(exc).__name__}。2 秒后重连。", file=sys.stderr, flush=True)
        else:
            print("康复 WebSocket 已断开。2 秒后重连。", file=sys.stderr, flush=True)
        await asyncio.sleep(_RECONNECT_SECONDS)
