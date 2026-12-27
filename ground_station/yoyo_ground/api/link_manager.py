import asyncio
import base64
import json
import logging
import struct
from typing import Any, Optional

from fastapi import HTTPException, WebSocket

from ..device import devices
from ..device.board import (
    BoardClient,
    BoardError,
    BoardRefusal,
    HandshakeError,
    LinkLostError,
    RequestTimeout,
)
from .decoders import decode_calib_progress, decode_event
from ..device.link import UsbSerialTransport
from ..wire.protocol import (
    ENUM_LAYOUT_ID,
    PROTOCOL_VERSION,
    EventCode,
    command_name,
    event_name,
    refusal_name,
)

log = logging.getLogger(__name__)


def _safe_loop() -> Optional[asyncio.AbstractEventLoop]:
    """The running loop, or None when called off-loop."""
    try:
        return asyncio.get_running_loop()
    except RuntimeError:
        return None


class LinkManager:
    """Manage transport, client, websockets"""

    def __init__(self) -> None:
        self.state: dict[str, Any] = {
            "state": "disconnected",  # disconnected | connecting | connected | error
            "port": None,
            "error": None,
            "local": {"protocol_version": PROTOCOL_VERSION, "enum_layout_id": ENUM_LAYOUT_ID},
            "peer": None,
        }
        self.client: Optional[BoardClient] = None
        self._clients: set[WebSocket] = set()
        self._lock = asyncio.Lock()

    async def connect(self, port: Optional[str]) -> None:
        async with self._lock:
            if self.client is not None:
                raise HTTPException(409, "Already connected")
            if port is None:
                ports = [console.port for console in devices.list_consoles()]
                listed = ", ".join(ports) if ports else "none"
                if len(ports) != 1:
                    raise HTTPException(
                        400,
                        f"Found {len(ports)} Yoyo boards ({listed}). Pick one",
                    )
                port = ports[0]
            self.state.update(state="connecting", port=port, error=None)
            transport = UsbSerialTransport(port=port)
            client = BoardClient(
                transport,
                on_event=self._on_board_event,
                on_telemetry=self._on_telemetry,
            )
            client.on_lost = lambda: asyncio.get_running_loop().create_task(self._lost(client))
            try:
                await client.connect()
            except HandshakeError as exc:
                self.state.update(state="error", error=f"Handshake: {exc}", peer=None)
                await self.broadcast_link()
                raise HTTPException(409, str(exc)) from exc
            except (LinkLostError, OSError, BoardError) as exc:
                self.state.update(state="error", error=str(exc), peer=None)
                await self.broadcast_link()
                raise HTTPException(502, f"Connect failed: {exc}") from exc
            self.client = client
            self.state.update(state="connected", error=None, peer=client.peer)
            await self.broadcast_link()

    async def _lost(self, client: BoardClient, error: str = "link lost") -> None:
        if self.client is not client:
            return
        self.client = None
        try:
            await client.disconnect()
        except Exception:
            log.debug("Errors while closing a lost link", exc_info=True)
        self.state.update(state="error", error=error, peer=None)
        await self.broadcast_link()

    async def disconnect(self) -> None:
        async with self._lock:
            client, self.client = self.client, None
        if client is not None:
            try:
                await client.disconnect()
            except Exception:
                log.exception("Errors while closing the link")
        self.state.update(state="disconnected", port=None, error=None, peer=None)
        await self.broadcast_link()

    async def run(self, code: int, payload: bytes = b"", timeout: float = 5.0) -> bytes:
        """Run one board command, mapping board errors to HTTP errors."""
        client = self.client
        if client is None or not client.connected:
            raise HTTPException(503, "Link is down")
        try:
            return await client.request(code, payload, timeout=timeout)
        except BoardRefusal as exc:
            raise HTTPException(
                409, {"refusal": exc.code, "name": exc.name, "detail": command_name(code)}
            ) from exc
        except RequestTimeout as exc:
            raise HTTPException(504, str(exc)) from exc
        except HandshakeError as exc:
            # The link stays up, so a ground board can still be queried
            raise HTTPException(409, str(exc)) from exc
        except LinkLostError as exc:
            # The client is dropped so that Connect works again
            await self._lost(client, str(exc))
            raise HTTPException(502, str(exc)) from exc
        except BoardError as exc:
            # One command failed, and the link itself is fine
            raise HTTPException(502, str(exc)) from exc
        finally:
            # A request can link or unlink the flight board
            if self.client is client and self.state["peer"] != client.peer:
                self.state.update(peer=client.peer)
                await self.broadcast_link()

    def _on_board_event(self, frame) -> None:
        message = {
            "kind": "event",
            "code": frame.code,
            "name": event_name(frame.code),
            "payload_b64": base64.b64encode(frame.payload).decode("ascii"),
        }
        message.update(decode_event(frame.code, frame.payload))
        if frame.code == EventCode.CALIB_PROGRESS:
            message = {"kind": "calib.progress", **decode_calib_progress(frame.payload)}
        if frame.code == EventCode.DEFERRED_COMPLETE and len(frame.payload) >= 3:
            code, status = struct.unpack("<HB", frame.payload[:3])
            message["completed_command"] = command_name(code)
            if status == 0:
                message["status"] = "ok"
                # Only the commands that save the config image carry its sequence
                if len(frame.payload) >= 7:
                    (message["sequence"],) = struct.unpack("<I", frame.payload[3:7])
            elif status != 0 and len(frame.payload) >= 5:
                (refusal,) = struct.unpack("<H", frame.payload[3:5])
                message["status"] = "refused"
                message["refusal"] = refusal
                message["refusal_name"] = refusal_name(refusal)
        loop = _safe_loop()
        if loop is not None:
            loop.create_task(self.broadcast(message))

    def _on_telemetry(self, frame) -> None:
        loop = _safe_loop()
        if loop is None:
            return
        loop.create_task(
            self.broadcast(
                {
                    "kind": "telemetry",
                    "payload_b64": base64.b64encode(frame.payload).decode("ascii"),
                }
            )
        )

    async def broadcast(self, message: dict[str, Any]) -> None:
        data = json.dumps(message)
        dead: set[WebSocket] = set()
        for ws in list(self._clients):
            try:
                await ws.send_text(data)
            except Exception:
                dead.add(ws)
        self._clients -= dead

    async def broadcast_link(self) -> None:
        await self.broadcast({"kind": "link", **self.state})

    def ws_add(self, ws: WebSocket) -> None:
        self._clients.add(ws)

    def ws_remove(self, ws: WebSocket) -> None:
        self._clients.discard(ws)
