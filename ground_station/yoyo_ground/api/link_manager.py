import asyncio
import base64
import json
import logging
import math
import struct
from typing import Any, Callable, Optional

from fastapi import HTTPException, WebSocket

from ..device import devices
from ..device.board import (
    Accepted,
    BoardClient,
    BoardError,
    BoardRefusal,
    HandshakeError,
    LinkLostError,
    RequestTimeout,
)
from .decoders import decode_calib_progress, decode_event
from ..device.link import UsbSerialTransport
from ..wire import catalogue, corrections, derived
from ..wire.protocol import (
    ENUM_LAYOUT_ID,
    PROTOCOL_VERSION,
    CommandCode,
    EventCode,
    command_name,
    event_name,
    refusal_name,
)

log = logging.getLogger(__name__)

# Commands that change the calibration records, or start or end a procedure that does
CALIBRATION_COMMANDS = frozenset(
    {
        CommandCode.CALIB_START,
        CommandCode.CALIB_FINISH,
        CommandCode.CALIB_ABORT,
        CommandCode.CALIB_UNITY,
        CommandCode.CALIB_FORGET,
        CommandCode.CONFIG_SET,
    }
)
RUNNER_RUNNING = 1  # calib.progress state byte


def _finite(value: Any) -> Any:
    """The same message with NaN and infinity replaced by None, which JSON can carry"""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {key: _finite(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite(item) for item in value]
    return value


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
            # The board's active subscription, and why the backend last stopped one
            "stream": {"sources": [], "error": None},
        }
        self.client: Optional[BoardClient] = None
        self._clients: set[WebSocket] = set()
        self._lock = asyncio.Lock()
        self.corrections = corrections.CorrectionCache()
        self.derived = derived.DerivedFilters()
        self._fin_angle: Optional[corrections.FinAngle] = None
        self._fin_angle_gen = -1
        self._telemetry_seq = 0
        self._catalogue_hash: Optional[int] = None  # last seen flightlog catalogue hash
        self._calibrating = False  # records are about to change, so none are fetched
        self.on_bulk: Optional[Callable[[Any], None]] = None

    def _on_bulk(self, frame) -> None:
        if self.on_bulk is not None:
            self.on_bulk(frame)

    def stream_stopped(self, reason: str) -> None:
        """The board has dropped the subscription by itself"""
        if not self.state["stream"]["sources"]:
            return
        self.state["stream"].update(sources=[], error=reason)
        loop = _safe_loop()
        if loop is not None:
            loop.create_task(self.broadcast_link())

    def _clear_stream(self) -> None:
        """A link drop or a new handshake clears the subscription: it does not survive"""
        self.state["stream"].update(sources=[], error=None)
        self._catalogue_hash = None
        self._calibrating = False
        self.corrections.clear()
        # Filter state belongs to one subscription.
        self.derived.reset()

    def _on_linked(self) -> None:
        # HELLO carries no board identity, so every handshake is treated as a different board
        self._clear_stream()
        loop = _safe_loop()
        if loop is not None:
            loop.create_task(self.broadcast_link())

    async def subscribe(self, sources: list[int]) -> dict[str, Any]:
        """stream.subscribe: validate the sources, send the u32 bitmask [TL-1].

        An empty list stops the stream (mask 0). The board's refusals map
        through run()'s error mapping."""
        try:
            mask = catalogue.source_mask(sources)
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc
        await self.run(CommandCode.STREAM_SUBSCRIBE, struct.pack("<I", mask))
        active = sorted(set(sources))
        self.state["stream"].update(sources=active, error=None)
        await self.broadcast_link()
        if active:
            # Corrections are fetched out of band: decoding never waits on
            # config.get, and uses nominal units until they arrive
            asyncio.get_running_loop().create_task(self._refresh_corrections())
        return {
            "sources": active,
            "catalogue_hash": (
                f"{self._catalogue_hash:08x}" if self._catalogue_hash is not None else None
            ),
        }

    async def _refresh_corrections(self) -> None:
        """Fetch the calibration records the active sources need.

        Runs as its own task; each request serialises with other board
        traffic through the request lock. A record the board does not have
        (config.get refuses with bad_param) stays nominal."""
        if self.client is None or self._calibrating or not self.state["stream"]["sources"]:
            return
        generation = self.corrections.generation
        for record_id in corrections.needed_ids(self.state["stream"]["sources"]):
            try:
                payload = await self.run(
                    CommandCode.CONFIG_GET, struct.pack("<H", record_id), timeout=5.0
                )
            except HTTPException as exc:
                log.info("Calibration record %d unavailable: %s", record_id, exc.detail)
                continue
            except Exception:
                log.debug("Calibration record %d fetch failed", record_id, exc_info=True)
                continue
            # The cache was marked dirty while this was being read
            if self.corrections.generation != generation:
                return
            self.corrections.store(record_id, payload)

    def _refresh_later(self) -> None:
        loop = _safe_loop()
        if loop is not None and self.state["stream"]["sources"]:
            loop.create_task(self._refresh_corrections())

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
            client.on_linked = self._on_linked
            client.on_bulk = self._on_bulk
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
        self._clear_stream()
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
        self._clear_stream()
        await self.broadcast_link()

    async def run(self, code: int, payload: bytes = b"", timeout: float = 5.0) -> bytes:
        """Run one board command, mapping board errors to HTTP errors."""
        client = self.client
        if client is None or not client.connected:
            raise HTTPException(503, "Link is down")
        calibration = code in CALIBRATION_COMMANDS
        if calibration:
            # Dirty before the request goes out, as the board may act on it even if the answer is lost
            self.corrections.clear()
        result = None
        try:
            result = await client.request(code, payload, timeout=timeout)
            if code == CommandCode.CALIB_START:
                self._calibrating = True
            elif code in (CommandCode.CALIB_FINISH, CommandCode.CALIB_ABORT):
                self._calibrating = False
            return result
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
            # An accepted command has not saved yet: its completion EVENT refreshes
            if calibration and result is not Accepted:
                self._refresh_later()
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
            # A procedure can also end and save by itself
            if self._calibrating and frame.payload and frame.payload[0] != RUNNER_RUNNING:
                self._calibrating = False
                self.corrections.clear()
                self._refresh_later()
        if frame.code == EventCode.DEFERRED_COMPLETE and len(frame.payload) >= 3:
            code, status = struct.unpack("<HB", frame.payload[:3])
            # The save has finished, and anything read while it was pending may be old
            if code in CALIBRATION_COMMANDS:
                self.corrections.clear()
                self._refresh_later()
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
        decoded = catalogue.decode(frame.payload)
        self._catalogue_hash = decoded.catalogue_hash
        # Records carry no length, so under another layout none of them can be trusted
        if decoded.catalogue_hash != catalogue.CATALOGUE_HASH:
            self._on_mismatch(loop)
            return
        for note in decoded.errors:
            log.warning("Telemetry frame: %s", note)
        corrections.apply(decoded.records, self.corrections)

        servo_map = self.corrections.get(corrections.RECORD_SERVO_MAP)
        if servo_map is None:
            servo_map = corrections.UNITY_SERVO_MAP

        if (self._fin_angle is None or self._fin_angle_gen != self.corrections.generation or self._fin_angle.servo_map is not servo_map):
            self._fin_angle = corrections.FinAngle(servo_map)
            self._fin_angle_gen = self.corrections.generation
        for record in decoded.records:
            if record["type"] == 9:  # ServoSample - convert it back into fin angle before presenting
                record["fin_deg"] = self._fin_angle.update(record["feedback"])

        derived_entries = self.derived.process(decoded.records)
        self._telemetry_seq += 1
        loop.create_task(
            self.broadcast(
                {
                    "kind": "telemetry",
                    "seq": self._telemetry_seq,
                    "catalogue_hash": f"{decoded.catalogue_hash:08x}",
                    "boot_us": decoded.boot_us,
                    "calibrated": corrections.frame_calibrated(decoded.records, self.corrections),
                    "uncalibrated": corrections.uncalibrated_types(decoded.records, self.corrections),
                    "records": decoded.records,
                    "derived": derived_entries,
                }
            )
        )

    def _on_mismatch(self, loop: asyncio.AbstractEventLoop) -> None:
        if not self.state["stream"]["sources"]:
            return
        reason = (
            f"Stream stopped: the board's record catalogue is {self._catalogue_hash:08x} and this "
            f"ground station decodes {catalogue.CATALOGUE_HASH:08x}"
        )
        log.warning(reason)
        # Cleared before the board is told, so frames already on their way do not stop it again
        self.state["stream"].update(sources=[], error=reason)
        loop.create_task(self._stop_stream())

    async def _stop_stream(self) -> None:
        await self.broadcast_link()
        try:
            await self.run(CommandCode.STREAM_SUBSCRIBE, struct.pack("<I", 0))
        except HTTPException as exc:
            log.warning("stream.subscribe failed: %s", exc.detail)

    async def broadcast(self, message: dict[str, Any]) -> None:
        try:
            data = json.dumps(message, allow_nan=False)
        except ValueError:
            data = json.dumps(_finite(message))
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
