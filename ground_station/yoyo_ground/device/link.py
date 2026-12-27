"""USB-CDC link to a board"""

import asyncio
import logging
from typing import Callable, Optional

import serial

from ..wire import cobs, protocol
from ..wire.protocol import Frame, FrameError

log = logging.getLogger(__name__)

OnFrame = Callable[[Frame], None]


class UsbSerialTransport:
    """USB-CDC transport over pyserial"""

    READ_TIMEOUT_S = 0.05
    TX_QUEUE_MAX = 64  # Frames buffered for transmission
    WRITE_TIMEOUT_S = 2.0

    # Worst frame is header + MAX_PAYLOAD + CRC raw bytes.
    # COBS/R adds at most one code/break byte per full 254-byte group plus a single delimiter
    RX_BUFFER_MAX = (
        protocol.HEADER_BYTES
        + protocol.MAX_PAYLOAD
        + protocol.CRC_BYTES
        + (protocol.HEADER_BYTES + protocol.MAX_PAYLOAD + protocol.CRC_BYTES) // 254
        + 1
    )

    def __init__(self, port: str, baudrate: int = 115200) -> None:
        self.on_frame: Optional[OnFrame] = None
        self.port = port
        self.baudrate = baudrate
        self._serial = None  # serial.Serial, set in open()
        self._reader_task: Optional[asyncio.Task] = None
        self._writer_task: Optional[asyncio.Task] = None
        self._tx: Optional[asyncio.Queue] = None
        self._rx = bytearray()  # COBS blocks not yet complete, reader-thread local
        self._closing = False

    async def open(self) -> None:
        """Open the link. Raises OSError/serial errors on failure."""
        self._closing = False
        self._rx = bytearray()
        self._tx = asyncio.Queue(maxsize=self.TX_QUEUE_MAX)
        self._serial = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=self.READ_TIMEOUT_S,
            write_timeout=self.WRITE_TIMEOUT_S,
        )
        loop = asyncio.get_running_loop()
        self._reader_task = loop.create_task(self._read_loop())
        self._writer_task = loop.create_task(self._write_loop())
        log.info("USB link opened on %s", self.port)

    async def close(self) -> None:
        """Close the link and stop all background work."""
        self._closing = True
        for task in (self._reader_task, self._writer_task):
            if task is not None:
                task.cancel()
        for task in (self._reader_task, self._writer_task):
            if task is not None:
                try:
                    await task
                except (asyncio.CancelledError, Exception):
                    pass
        self._reader_task = self._writer_task = None
        if self._serial is not None and self._serial.is_open:
            self._serial.close()
        self._serial = None
        log.info("USB link closed")

    def push(self, frame: bytes) -> bool:
        """Queue one whole encoded frame. False if the queue was full and dropped it."""
        assert self._tx is not None, "transport not open"
        try:
            self._tx.put_nowait(frame)
            return True
        except asyncio.QueueFull:
            log.warning("TX queue full; dropped a %d B frame", len(frame))
            return False

    def has_room(self) -> bool:
        """True while at least one more whole frame can be queued."""
        return self._tx is not None and not self._tx.full()

    def _deliver(self, frame: Frame) -> None:
        if self.on_frame is not None:
            self.on_frame(frame)

    async def _read_loop(self) -> None:
        loop = asyncio.get_running_loop()
        while not self._closing:
            try:
                chunk = await loop.run_in_executor(None, self._serial.read, 256)
            except Exception:
                if not self._closing:
                    log.exception("USB read failed; link down")
                    loop.call_soon_threadsafe(self._link_lost)
                return
            if not chunk:
                continue  # Read timeout. Loop again
            self._rx.extend(chunk)
            for block in cobs.split_blocks(self._rx):
                try:
                    payload = cobs.decode(block)
                    frame = protocol.decode_frame(payload)
                except (cobs.CobsError, FrameError, ValueError) as exc:
                    log.warning("Discarding a bad frame: %s", exc)
                    continue
                loop.call_soon_threadsafe(self._deliver, frame)
            if len(self._rx) > self.RX_BUFFER_MAX:
                log.warning(
                    "RX buffer overflow (%d B, max %d); dropping partial-frame data",
                    len(self._rx),
                    self.RX_BUFFER_MAX,
                )
                self._rx.clear()

    async def _write_loop(self) -> None:
        loop = asyncio.get_running_loop()
        assert self._tx is not None
        while not self._closing:
            frame = await self._tx.get()
            wire = cobs.encode(frame) + b"\x00"  # COBS(payload) + 0x00 delimiter
            try:
                written = await loop.run_in_executor(None, self._serial.write, wire)
                if written < len(wire):
                    log.warning("USB write truncated: %d of %d B", written, len(wire))
            except Exception:
                if not self._closing:
                    log.exception("USB write failed; link down")
                    loop.call_soon_threadsafe(self._link_lost)
                return

    def _link_lost(self) -> None:
        # Called on the event loop after the reader/writer failed
        if self.on_frame is not None:
            self.on_frame(None)  # None marks link loss
