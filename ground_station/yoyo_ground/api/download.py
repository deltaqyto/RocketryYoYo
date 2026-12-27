"""The log download job. It belongs to the backend, so it carries on without a browser"""

import asyncio
import logging
import struct
import time
import zlib
from pathlib import Path
from typing import Any, Optional

from fastapi import HTTPException

from ..wire.protocol import CommandCode, MessageType, RefusalCode, encode_frame

log = logging.getLogger(__name__)

PAGE_BYTES = 256
USB_CHUNK_BYTES = 496  # Most log bytes the board returns in one log.read response
USB_BUSY_RETRIES = 50  # The flash refuses reads while it programs or erases
RETRY_S = 2.0
SILENCE_S = 12.0  # Past the 10 s after which the ground board gives a session up
PROGRESS_S = 0.5

ACTIVE_STATES = ("running", "waiting")

CLOSE_COMPLETE = 0
_DATA = struct.Struct("<HI")  # session, offset
_CLOSE = struct.Struct("<HBI")  # session, reason, end of the delivered bytes


class Interrupted(Exception):
    """Worth retrying"""


class Failed(Exception):
    """Cannot continue"""


def _refusal(exc: HTTPException) -> Optional[int]:
    return exc.detail.get("refusal") if isinstance(exc.detail, dict) else None


class DownloadJob:
    def __init__(self, manager, directory: Path) -> None:
        self.manager = manager
        self.directory = directory
        self.state = "idle"
        self.received = 0
        self.total: Optional[int] = None
        self.bytes_per_second = 0.0
        self.error: Optional[str] = None
        self.file_id: Optional[str] = None
        self._task: Optional[asyncio.Task] = None
        self._frames: asyncio.Queue = asyncio.Queue()
        self._session = 0
        self._port: Optional[str] = None
        self._reported = (0.0, 0)  # time and byte count of the last progress message

    @property
    def active(self) -> bool:
        return self.state in ACTIVE_STATES

    @property
    def partial(self) -> Path:
        return self.directory / "download.part"

    def snapshot(self) -> dict[str, Any]:
        return {
            "state": self.state,
            "received": self.received,
            "total": self.total,
            "bytes_per_second": self.bytes_per_second,
            "error": self.error,
            "file_id": self.file_id,
        }

    def on_bulk(self, frame) -> None:
        if self.active:
            self._frames.put_nowait(frame)

    async def start(self) -> dict[str, Any]:
        """Start, or resume the partial file of an earlier download"""
        if self.active:
            return self.snapshot()
        if self.manager.state["state"] != "connected":
            raise HTTPException(503, "Link is down")
        self.directory.mkdir(parents=True, exist_ok=True)
        self._port = self.manager.state["port"]
        self.received = self._whole_pages()
        self.total, self.error, self.file_id, self.bytes_per_second = None, None, None, 0.0
        self.state = "running"
        self._task = asyncio.get_running_loop().create_task(self._run())
        await self._report()
        return self.snapshot()

    async def cancel(self) -> dict[str, Any]:
        """Stop from any state, keeping the partial file"""
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        if self.active:
            self.state = "cancelled"
            self.bytes_per_second = 0.0
            await self._report()
        return self.snapshot()

    def _whole_pages(self) -> int:
        """Truncate the partial file to whole pages and return its length"""
        if not self.partial.exists():
            return 0
        length = self.partial.stat().st_size // PAGE_BYTES * PAGE_BYTES
        with self.partial.open("r+b") as file:
            file.truncate(length)
        return length

    def _last_page_crc(self) -> int:
        with self.partial.open("rb") as file:
            file.seek(self.received - PAGE_BYTES)
            return zlib.crc32(file.read(PAGE_BYTES))

    def _set_aside(self) -> None:
        """Keep a partial file that no longer matches the board's log under its own name"""
        if self.partial.exists() and self.partial.stat().st_size:
            self.partial.replace(self.directory / f"yoyo_{time.strftime('%Y%m%d_%H%M%S')}_partial.DMP")
        self.received = 0

    def _mismatch(self) -> None:
        """The board's log is not the one in the partial file"""
        # A file left over from before this job started is no reason to fail it
        fresh = self.total is None
        self._set_aside()
        if not fresh:
            raise Failed("log changed")
        raise Interrupted("starting again, as the earlier partial file is from another log")

    def _append(self, data: bytes) -> None:
        with self.partial.open("ab" if self.received else "wb") as file:
            file.write(data)
        self.received += len(data)

    async def _run(self) -> None:
        try:
            while True:
                try:
                    await self._attempt()
                    break
                except Interrupted as exc:
                    await self._wait(str(exc))
                except HTTPException as exc:
                    if _refusal(exc) == RefusalCode.NOT_SUPPORTED:
                        raise Failed("the board's firmware cannot send its log this way") from exc
                    detail = exc.detail.get("name") if isinstance(exc.detail, dict) else exc.detail
                    await self._wait(str(detail))
            self._finish()
        except Failed as exc:
            self.state, self.error = "failed", str(exc)
        except Exception as exc:
            log.exception("Log download failed")
            self.state, self.error = "failed", str(exc)
        self.bytes_per_second = 0.0
        await self._report()

    async def _wait(self, reason: str) -> None:
        self.state, self.error, self.bytes_per_second = "waiting", reason, 0.0
        self.received = self._whole_pages()
        await self._report()
        await asyncio.sleep(RETRY_S)
        await self._reconnect()

    async def _reconnect(self) -> None:
        """Reopen a lost port. A disconnect by the user is left alone until they connect again"""
        if self.manager.state["state"] != "error":
            return
        for port in (self._port, None):
            try:
                await self.manager.connect(port)
                return
            except HTTPException as exc:
                log.debug("Reconnect to %s failed: %s", port, exc.detail)

    async def _attempt(self) -> None:
        if self.manager.state["state"] != "connected":
            raise Interrupted("link is down")
        self._port = self.manager.state["port"]
        try:
            await self.manager.run(CommandCode.GROUND_STATUS)
        except HTTPException as exc:
            # Only a ground board answers ground commands
            if _refusal(exc) != RefusalCode.NOT_SUPPORTED:
                raise
            await self._over_usb()
        else:
            await self._over_radio()

    def _finish(self) -> None:
        name = f"yoyo_{time.strftime('%Y%m%d_%H%M%S')}"
        if not self.partial.exists():
            self.partial.write_bytes(b"")
        self.partial.replace(self.directory / f"{name}.DMP")
        self.state, self.error, self.file_id = "done", None, name

    # --- over the ground board ---

    async def _over_radio(self) -> None:
        self._session = (self._session + 1) & 0xFFFF
        offset = self.received
        self._frames = asyncio.Queue()
        try:
            response = await self.manager.run(
                CommandCode.BULK_SESSION_OPEN, struct.pack("<HII", self._session, offset, self.total or 0)
            )
        except HTTPException as exc:
            # The range asked for is past the end of the log
            if _refusal(exc) == RefusalCode.BAD_PARAM:
                self._mismatch()
            raise
        if len(response) < 12:
            raise Interrupted("short bulk.open response")
        _, end, page_crc = struct.unpack("<III", response[:12])
        if offset and page_crc != self._last_page_crc():
            self._abort()
            self._mismatch()
        self.total = end
        self.state, self.error = "running", None
        self.manager.stream_stopped("Stream stopped for the log download")
        await self._report()
        try:
            await self._receive()
        except BaseException:
            self._abort()
            raise

    async def _receive(self) -> None:
        heard = time.monotonic()
        client = self.manager.client
        while True:
            try:
                frame = await asyncio.wait_for(self._frames.get(), PROGRESS_S)
            except asyncio.TimeoutError:
                if self.manager.client is not client:
                    raise Interrupted("link is down")
                if time.monotonic() - heard > SILENCE_S:
                    raise Interrupted("the ground board stopped sending")
                continue
            heard = time.monotonic()
            if frame.type == MessageType.BULK_DATA and len(frame.payload) > _DATA.size:
                session, offset = _DATA.unpack_from(frame.payload)
                if session != self._session:
                    continue
                if offset != self.received:
                    raise Interrupted("a block went missing on USB")
                self._append(frame.payload[_DATA.size :])
                await self._progress()
            elif frame.type == MessageType.BULK_CTRL and len(frame.payload) >= _CLOSE.size:
                session, reason, _ = _CLOSE.unpack_from(frame.payload)
                if session != self._session:
                    continue
                if reason == CLOSE_COMPLETE and self.received == self.total:
                    return
                raise Interrupted("the radio link went quiet")

    def _abort(self) -> None:
        client = self.manager.client
        if client is not None and client.connected:
            client.transport.push(
                encode_frame(MessageType.BULK_CTRL, 0, CommandCode.BULK_SESSION_ABORT, struct.pack("<H", self._session))
            )

    # --- flight board on USB ---

    async def _read(self, offset: int) -> tuple[int, bytes]:
        """(end of the log, bytes at offset)"""
        request = struct.pack("<IH", offset, USB_CHUNK_BYTES)
        for _ in range(USB_BUSY_RETRIES):
            try:
                payload = await self.manager.run(CommandCode.LOG_READ, request)
            except HTTPException as exc:
                if _refusal(exc) != RefusalCode.BUSY:
                    raise
                await asyncio.sleep(0.02)
                continue
            if len(payload) < 8:
                raise Interrupted("short log.read response")
            at, end = struct.unpack("<II", payload[:8])
            if at != offset:
                raise Interrupted("log.read answered another offset")
            return end, payload[8:]
        raise Interrupted("the flash stayed busy")

    async def _over_usb(self) -> None:
        if self.received:
            end, page = await self._read(self.received - PAGE_BYTES)
            if (
                end < self.received
                or zlib.crc32(page[:PAGE_BYTES]) != self._last_page_crc()
                or (self.total is not None and end < self.total)
            ):
                self._mismatch()
        while self.total is None or self.received < self.total:
            end, chunk = await self._read(self.received)
            if self.total is None:
                self.total = end
            elif end < self.total:
                self._mismatch()
            chunk = chunk[: self.total - self.received]
            if not chunk:
                if self.received >= self.total:
                    break
                raise Interrupted("log.read made no progress")
            self.state, self.error = "running", None
            self._append(chunk)
            await self._progress()

    # --- reporting ---

    async def _progress(self) -> None:
        then, count = self._reported
        now = time.monotonic()
        if now - then >= PROGRESS_S:
            self.bytes_per_second = max(0.0, (self.received - count) / (now - then)) if then else 0.0
            await self._report()

    async def _report(self) -> None:
        self._reported = (time.monotonic(), self.received)
        await self.manager.broadcast({"kind": "bulk_progress", **self.snapshot()})
