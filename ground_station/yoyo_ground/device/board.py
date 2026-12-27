"""BoardClient data layer"""

import asyncio
import logging
import struct
from typing import Callable, Optional

from .link import UsbSerialTransport
from ..wire.protocol import (
    ENUM_LAYOUT_ID,
    GROUND_CODE_BIT,
    PROTOCOL_VERSION,
    CommandCode,
    EventCode,
    Frame,
    MessageType,
    RefusalCode,
    ResponseStatus,
    Role,
    command_name,
    encode_frame,
    refusal_name,
)

# HELLO/HELLO_ACK carry no command code
HELLO_CODE = 0


def _hello_refusal_error(payload: bytes) -> "HandshakeError":
    """Turn the firmware's refused-HELLO RESPONSE payload into a HandshakeError.

    A version/layout mismatch sends RESPONSE (status refused + u16 bad_version)
    and drops the link; there is no bad HELLO_ACK to compare against."""
    if len(payload) >= 3 and payload[0] == int(ResponseStatus.REFUSED):
        (code,) = struct.unpack("<H", payload[1:3])
        return HandshakeError(
            f"board refused the handshake: {refusal_name(code)} ({code})", code
        )
    return HandshakeError("board refused the handshake")


log = logging.getLogger(__name__)

_HELLO_FMT = "<IIB"  # protocol version u32, enum-layout id u32, role u8


class BoardError(Exception):
    """Base class for board-side errors."""


class LinkLostError(BoardError):
    """The transport failed or the board dropped the link."""


class HandshakeError(BoardError):
    """HELLO/HELLO_ACK did not match exactly."""

    def __init__(self, message: str, code: Optional[int] = None) -> None:
        super().__init__(message)
        self.code = code  # RefusalCode, if the HELLO was refused


class RequestTimeout(BoardError):
    """No response within the timeout. Ids are never reused."""


class BoardRefusal(BoardError):
    """The board refused a command with a numeric RefusalCode."""

    def __init__(self, code: int) -> None:
        super().__init__(refusal_name(code))
        self.code = code
        self.name = refusal_name(code)


class DeferredRefusal(BoardError):
    """A deferred completion EVENT reported a refusal instead of success."""

    def __init__(self, code: int, refusal: int) -> None:
        super().__init__(
            f"{command_name(code)} completed with {refusal_name(refusal)} ({refusal})"
        )
        self.code = code
        self.refusal = refusal
        self.name = refusal_name(refusal)


class BoardInternalError(BoardError):
    """The board answered with the ERROR status."""


class Accepted:
    """Marker returned for slow operations: the request was queued and
    the completion EVENT decides the outcome. Treat as not done."""


class BoardClient:
    def __init__(
        self,
        transport: UsbSerialTransport,
        on_event: Optional[Callable[[Frame], None]] = None,
        on_telemetry: Optional[Callable[[Frame], None]] = None,
        on_lost: Optional[Callable[[], None]] = None,
    ) -> None:
        self.transport = transport
        self.on_event = on_event
        self.on_telemetry = on_telemetry
        self.on_lost = on_lost
        self.on_linked: Optional[Callable[[], None]] = None  # after every successful handshake
        self.on_bulk: Optional[Callable[[Frame], None]] = None  # BULK_DATA and BULK_CTRL
        self._hello_id: Optional[int] = None
        self._connected = False
        self.peer: Optional[dict] = None  # HELLO_ACK contents, None while no flight board is linked
        self._last_id = 0
        self._pending: Optional[asyncio.Future] = None
        self._pending_code: Optional[int] = None
        self._pending_id: Optional[int] = None
        self._hello_reply: Optional[asyncio.Future] = None
        # Deferred ops answered with ACCEPTED: completion EVENTs resolve these
        self._deferred: dict[int, asyncio.Future] = {}  # command code -> future
        self._request_lock = asyncio.Lock()

    @property
    def connected(self) -> bool:
        return self._connected

    def has_room(self) -> bool:
        """Transport capacity poll, for stream rate back-pressure."""
        return self.transport.has_room()

    # --- lifecycle ---

    async def connect(self, handshake_timeout: float = 5.0) -> None:
        """Open the transport and run the exact-match handshake.

        An unpaired ground board connects with no peer."""
        if self._connected:
            raise BoardError("already connected")
        self.transport.on_frame = self._on_frame
        await self.transport.open()
        try:
            await self._link(handshake_timeout)
        except BoardRefusal:
            log.info("Connected to a ground board with no paired flight board")
        except BaseException:
            await self.transport.close()
            raise
        else:
            log.info("Handshake ok; board reports %s", self.peer)
        self._connected = True

    async def disconnect(self) -> None:
        self._connected = False
        self.peer = None
        await self.transport.close()

    async def _link(self, timeout: float) -> None:
        """Handshake with the flight board. BoardRefusal if a ground board has none paired."""
        try:
            self.peer = await self._handshake(timeout)
        except HandshakeError as exc:
            if exc.code != RefusalCode.NO_PEER:
                raise
            self.peer = None
            raise BoardRefusal(exc.code) from None
        if self.on_linked is not None:
            self.on_linked()

    async def _handshake(self, timeout: float) -> dict:
        loop = asyncio.get_running_loop()
        self._hello_reply = loop.create_future()
        payload = struct.pack(
            _HELLO_FMT, PROTOCOL_VERSION, ENUM_LAYOUT_ID, int(Role.FLIGHT_BOARD)
        )
        self._hello_id = self._next_id()
        frame = encode_frame(MessageType.HELLO, self._hello_id, HELLO_CODE, payload)
        if not self.transport.push(frame):
            raise LinkLostError("transport full at handshake")
        try:
            ack = await asyncio.wait_for(self._hello_reply, timeout)
        except asyncio.TimeoutError:
            raise RequestTimeout("no HELLO_ACK within the handshake timeout") from None
        version, layout, role = struct.unpack(_HELLO_FMT, ack.payload)
        if version != PROTOCOL_VERSION or layout != ENUM_LAYOUT_ID:
            raise HandshakeError(
                f"protocol mismatch: board speaks version {version}, "
                f"layout {layout}; this station is version {PROTOCOL_VERSION}, "
                f"layout {ENUM_LAYOUT_ID} (expected {refusal_name(RefusalCode.BAD_VERSION)})"
            )
        return {"version": version, "enum_layout_id": layout, "role": int(role)}

    def _next_id(self) -> int:
        self._last_id = (self._last_id + 1) & 0xFFFF
        return self._last_id

    # --- request/response ---

    async def request(
        self,
        code: int,
        payload: bytes = b"",
        timeout: float = 5.0,
        deferred_timeout: float = 15.0,
    ) -> bytes:
        """Send one REQUEST and await its RESPONSE.

        Returns the response payload after the status byte for OK. Raises
        BoardRefusal for refusals, RequestTimeout on silence, LinkLostError if
        the transport dies. Slow commands answer Accepted here; their completion
        arrives later as an EVENT - await wait_deferred(code) for it.
        """
        if not self._connected:
            raise LinkLostError("link is down")
        async with self._request_lock:  # One outstanding request per direction
            # Version and layout must be checked before the first flight command
            if self.peer is None and not code & GROUND_CODE_BIT:
                await self._link(timeout)
            status, rest = await self._exchange(code, payload, timeout)
            # The board rebooted or left the ground states since the handshake
            if status == ResponseStatus.REFUSED and rest[:2] == struct.pack("<H", RefusalCode.NOT_LINKED):
                await self._link(timeout)
                status, rest = await self._exchange(code, payload, timeout)
            # Pairing was lost, and the next flight board may differ
            if status == ResponseStatus.REFUSED and rest[:2] == struct.pack("<H", RefusalCode.NO_PEER):
                self.peer = None
        if status == ResponseStatus.REFUSED:
            (refusal,) = struct.unpack("<H", rest[:2])
            raise BoardRefusal(refusal)
        if status == ResponseStatus.ERROR:
            raise BoardInternalError(f"board reported an internal error for {code:#06x}")
        if status == ResponseStatus.ACCEPTED:
            return Accepted
        return rest

    async def _exchange(self, code: int, payload: bytes, timeout: float) -> tuple:
        """One REQUEST and its RESPONSE, as (status, rest). Hold the request lock."""
        if self._pending is not None:
            raise BoardError("a request is already outstanding")
        future: asyncio.Future = asyncio.get_running_loop().create_future()
        req_id = self._next_id()
        self._pending, self._pending_code, self._pending_id = future, code, req_id
        try:
            if not self.transport.push(encode_frame(MessageType.REQUEST, req_id, code, payload)):
                raise LinkLostError("transport full; frame dropped")
            return await asyncio.wait_for(future, timeout)
        except asyncio.TimeoutError:
            # Do not resend the same id: the firmware dedups by seq.
            raise RequestTimeout(f"no response to {code:#06x} within {timeout} s") from None
        finally:
            self._pending = self._pending_code = self._pending_id = None

    async def wait_deferred(self, code: int, timeout: float | None = None) -> None:
        """Wait for the completion EVENT of an accepted slow operation."""
        future = self._deferred.get(code)
        if future is None:
            return  # Already completed
        try:
            await asyncio.wait_for(future, timeout)
        except asyncio.TimeoutError:
            self._deferred.pop(code, None)
            raise RequestTimeout(f"no completion event for {code:#06x}") from None

    # --- frame reception ---

    def _on_frame(self, frame: Optional[Frame]) -> None:
        if frame is None:
            self._fail_pending(LinkLostError("transport link lost"))
            self._connected = False
            if self.on_lost is not None:
                self.on_lost()
            return
        if frame.type == MessageType.HELLO_ACK:
            if self._hello_reply is not None and not self._hello_reply.done():
                self._hello_reply.set_result(frame)
            return
        if frame.type == MessageType.RESPONSE:
            if self._hello_reply is not None and not self._hello_reply.done() and frame.id == self._hello_id:
                # A version/layout mismatch answers a RESPONSE frame (refused +
                # u16 bad_version), not a HELLO_ACK
                self._hello_reply.set_exception(_hello_refusal_error(frame.payload))
                return
            self._on_response(frame)
            return
        if frame.type == MessageType.EVENT:
            self._on_event(frame)
            return
        if frame.type == MessageType.TELEMETRY:
            if self.on_telemetry is not None:
                self.on_telemetry(frame)
            return
        if frame.type in (MessageType.BULK_DATA, MessageType.BULK_CTRL):
            if self.on_bulk is not None:
                self.on_bulk(frame)
            return
        log.debug("Ignoring unsolicited %s frame (code %#06x)", frame.type.name, frame.code)

    def _on_response(self, frame: Frame) -> None:
        # Loss recovery uses the sequence number: a response whose id does not
        # match the outstanding request is dropped.
        if self._pending is None or frame.id != self._pending_id:
            log.debug("Dropping response id %d (outstanding: %s)", frame.id, self._pending_id)
            return
        if len(frame.payload) < 1:
            log.warning("Response without a status byte; dropping")
            self._fail_pending(BoardInternalError("response without status byte"))
            return
        status = ResponseStatus(frame.payload[0])
        if status == ResponseStatus.ACCEPTED:
            # Made here: the completion EVENT can arrive before request() resumes
            self._deferred[self._pending_code] = asyncio.get_running_loop().create_future()
        if not self._pending.done():
            self._pending.set_result((status, frame.payload[1:]))

    def _on_event(self, frame: Frame) -> None:
        if frame.code == EventCode.DEFERRED_COMPLETE and len(frame.payload) >= 3:
            # u16 command code, u8 status, then u32 sequence (ok) or u16
            # refusal code (refused)
            code, status = struct.unpack("<HB", frame.payload[:3])
            future = self._deferred.pop(code, None)
            if future is not None and not future.done():
                if status == 0:
                    future.set_result(None)
                elif len(frame.payload) >= 5:
                    (refusal,) = struct.unpack("<H", frame.payload[3:5])
                    future.set_exception(DeferredRefusal(code, refusal))
        if self.on_event is not None:
            self.on_event(frame)

    def _fail_pending(self, error: BoardError) -> None:
        for future in list(self._deferred.values()):
            if not future.done():
                future.set_exception(error)
        self._deferred.clear()
        if self._pending is not None and not self._pending.done():
            self._pending.set_exception(error)


# Convenience builders for the commands the server exposes.
# Payload layouts mirror the parameter notes in gnd_frame.h


def payload_status_get() -> bytes:
    return b""


def payload_calib_start(procedure_id: int) -> bytes:
    return struct.pack("<B", procedure_id)


def payload_calib_record(record_id: int) -> bytes:
    return struct.pack("<H", record_id)


def payload_fsm_jump(target_state_id: int) -> bytes:
    return struct.pack("<B", target_state_id)


def payload_config_set(record_id: int, version: int, source: int, data: bytes) -> bytes:
    return struct.pack("<HBBH", record_id, version, source, len(data)) + data


def payload_pyro_test_mode(enter: bool) -> bytes:
    return struct.pack("<B", 0 if enter else 1)


def payload_pyro_fire(charge_id: int, token: bytes) -> bytes:
    return struct.pack("<B", charge_id) + token


def payload_log_wipe(token: bytes) -> bytes:
    return token
