"""REST endpoints"""

import asyncio
import base64
import struct
from typing import Any, Optional

from fastapi import FastAPI, HTTPException, Response

from ..device import devices, flashing
from ..device.board import Accepted
from .decoders import NO_DRIVER, decode_calib_progress, fault_names, fsm_state_name
from .link_manager import LinkManager
from ..wire import protocol
from ..wire.protocol import (
    DEVICE_STATUS_NAMES,
    STATUS_SUBSYSTEMS,
    CommandCode,
    RefusalCode,
)
from .schemas import (
    SOURCE_TAGS,
    CalibRecordBody,
    CalibStartBody,
    ConfigSetBody,
    ConnectBody,
    FlashBody,
    FsmJumpBody,
    LogWipeBody,
    PadTemperatureBody,
    PyroFireBody,
    PyroTestModeBody,
)

LOG_CHUNK_BYTES = 496  # Most log bytes the board returns in one log.read response
LOG_BUSY_RETRIES = 50  # The flash refuses reads while it programs or erases
INPUT_PAD_TEMPERATURE = 0  # calib.input id


def sanitize_token(text: str, limit: int) -> bytes:
    """Clean tokens for transmission"""
    return text.strip().lower().encode("ascii", "ignore")[:limit]


def register_routes(app: FastAPI, manager: LinkManager, flasher: "flashing.FlashManager",
                    probing: asyncio.Lock) -> None:
    def b64(data: bytes) -> str:
        return base64.b64encode(data).decode("ascii")

    # --- link state ---

    @app.get("/api/link/state")
    async def link_state() -> dict[str, Any]:
        return manager.state

    @app.post("/api/link/connect")
    async def link_connect(body: ConnectBody) -> dict[str, Any]:
        async with probing:
            if flasher.busy:
                raise HTTPException(409, "a build or flash is running")
            await manager.connect(body.port)
        return manager.state

    @app.post("/api/link/disconnect")
    async def link_disconnect() -> dict[str, Any]:
        await manager.disconnect()
        return manager.state

    # --- boards and flashing ---

    async def connected_role() -> Optional[str]:
        """The role of the board on the link. A HELLO_ACK comes from the flight board even through a ground board, so ask."""
        try:
            await manager.run(CommandCode.GROUND_STATUS)
        except HTTPException as exc:
            refused = isinstance(exc.detail, dict) and exc.detail.get("refusal") == RefusalCode.NOT_SUPPORTED
            return "flight" if refused else None
        return "ground"

    @app.get("/api/boards")
    async def boards() -> dict[str, Any]:
        dfu_util = devices.find_dfu_util()
        out: dict[str, Any] = {"busy": flasher.busy, "dfu_util": dfu_util is not None, "consoles": [], "dfu": []}
        async with probing:
            # A running job owns the ports
            if flasher.busy:
                return out
            for console in await asyncio.to_thread(devices.list_consoles):
                connected = manager.client is not None and manager.state["port"] == console.port
                if connected:
                    role = await connected_role()
                else:
                    role = await asyncio.to_thread(devices.probe_role, console.port)
                out["consoles"].append(
                    {"port": console.port, "serial": console.serial, "role": role, "connected": connected}
                )
            if dfu_util is not None:
                found = await asyncio.to_thread(devices.list_dfu, dfu_util)
                out["dfu"] = [{"serial": d.serial, "path": d.path} for d in found]
        return out

    @app.get("/api/flash/job")
    async def flash_job() -> Optional[dict[str, Any]]:
        return flasher.job.snapshot() if flasher.job is not None else None

    @app.post("/api/flash/start")
    async def flash_start(body: FlashBody) -> dict[str, Any]:
        if (body.build_role is None) == (body.file_b64 is None):
            raise HTTPException(400, "pass exactly one of build_role and file_b64")
        if body.build_role is not None and body.build_role not in flashing.ROLES:
            raise HTTPException(400, f"build_role must be one of {list(flashing.ROLES)}")

        data = None
        if body.file_b64 is not None:
            if body.target is None:
                raise HTTPException(400, "a file needs a board to flash it to")
            try:
                data = base64.b64decode(body.file_b64, validate=True)
                flashing.check_image(data)
            except flashing.FlashError as exc:
                raise HTTPException(400, str(exc)) from exc
            except ValueError as exc:
                raise HTTPException(400, f"file_b64 is not valid base64: {exc}") from exc

        target = None
        if body.target is not None:
            if body.target.kind not in ("console", "dfu") or (body.target.kind == "console" and not body.target.port):
                raise HTTPException(400, "target must be a console with a port, or a DFU device")
            target = flashing.Target(body.target.kind, body.target.port, body.target.serial, body.target.path)

        async with probing:
            if flasher.busy:
                raise HTTPException(409, "a build or flash is already running")
            # The job needs the port to itself
            if target is not None and target.kind == "console" and manager.state["port"] == target.port:
                await manager.disconnect()
            flasher.start(flashing.FlashJob(target, body.build_role, data, body.override))
        return flasher.job.snapshot()

    # --- command catalog (decoded ground-station-side) ---

    @app.get("/api/commands")
    async def commands() -> list[dict[str, Any]]:
        groups = {
            "status": ["status.get"],
            "calib": [
                "calib.procedures",
                "calib.start",
                "calib.finish",
                "calib.abort",
                "calib.unity",
                "calib.forget",
                "calib.progress",
                "calib.input",
            ],
            "diag": ["diag.enter"],
            "fsm": ["fsm.state", "fsm.jump"],
            "log": ["log.read", "log.wipe"],
            "config": ["config.get", "config.set"],
            "stream": ["stream.subscribe"],
            "pyro": ["pyro.test.mode", "pyro.fire", "pyro.reset"],
            "ground": ["ground.status", "ground.link_stats"],
        }
        code_by_name = {name: code for code, name in protocol.COMMAND_NAMES.items()}
        catalog = []
        for group, names in groups.items():
            for name in names:
                code = code_by_name[name]
                catalog.append(
                    {
                        "name": name,
                        "group": group,
                        "code": code,
                    }
                )
        return catalog

    # --- status / fsm / diag ---

    @app.get("/api/status")
    async def status() -> dict[str, Any]:
        # Response: u32 fault mask, then 14 u8 DeviceStatus in STATUS_SUBSYSTEMS order
        payload = await manager.run(CommandCode.STATUS_GET)
        out: dict[str, Any] = {"payload_b64": b64(payload)}
        if len(payload) >= 4:
            (faults,) = struct.unpack("<I", payload[:4])
            out["faults"] = faults
            out["fault_names"] = fault_names(faults)
        if len(payload) >= 4 + len(STATUS_SUBSYSTEMS):
            statuses = payload[4 : 4 + len(STATUS_SUBSYSTEMS)]
            out["subsystems"] = {
                name: DEVICE_STATUS_NAMES.get(value, f"status_{value}")
                for name, value in zip(STATUS_SUBSYSTEMS, statuses)
            }
            for name in NO_DRIVER:
                out["subsystems"][name] = "fault" if name in out["fault_names"] else "ok"
        return out

    @app.get("/api/ground/status")
    async def ground_status() -> dict[str, Any]:
        status = await manager.run(CommandCode.GROUND_STATUS)
        stats = await manager.run(CommandCode.GROUND_LINK_STATS)
        out: dict[str, Any] = {}
        if len(status) >= 2:
            out["paired"] = bool(status[0])
            out["radio"] = DEVICE_STATUS_NAMES.get(status[1], f"status_{status[1]}")
        if len(stats) >= 24:
            names = ("streamed", "delivered", "failed", "received", "lost", "retransmits")
            out.update(zip(names, struct.unpack("<6I", stats[:24])))
        return out

    @app.get("/api/fsm/state")
    async def fsm_state() -> dict[str, Any]:
        # Response: one u8 state id (FSM_STATE_NAMES maps it to the fsm::name() string)
        payload = await manager.run(CommandCode.FSM_STATE)
        state_id = struct.unpack("<B", payload[:1])[0] if len(payload) >= 1 else None
        return {
            "state_id": state_id,
            "name": fsm_state_name(state_id) if state_id is not None else None,
            "payload_b64": b64(payload),
        }

    @app.post("/api/fsm/jump")
    async def fsm_jump(body: FsmJumpBody) -> dict[str, Any]:
        await manager.run(CommandCode.FSM_JUMP, struct.pack("<B", body.target))
        return {"ok": True}

    @app.post("/api/diag/enter")
    async def diag_enter() -> dict[str, Any]:
        await manager.run(CommandCode.DIAG_ENTER)
        return {"ok": True}

    # --- calibration ---

    @app.get("/api/calib/procedures")
    async def calib_procedures() -> dict[str, Any]:
        # Response: u8 count + count u8 procedure ids
        payload = await manager.run(CommandCode.CALIB_PROCEDURES)
        procedures = list(payload[1 : 1 + payload[0]]) if payload else []
        return {"payload_b64": b64(payload), "procedures": procedures}

    @app.get("/api/calib/progress")
    async def calib_progress() -> dict[str, Any]:
        # Response: u8 runner state, u16 progress, u16 goal, f32 residual (9 B)
        payload = await manager.run(CommandCode.CALIB_PROGRESS)
        return decode_calib_progress(payload)

    @app.post("/api/calib/start")
    async def calib_start(body: CalibStartBody) -> dict[str, Any]:
        await manager.run(CommandCode.CALIB_START, struct.pack("<B", body.procedure))
        return {"ok": True}

    @app.post("/api/calib/finish")
    async def calib_finish() -> dict[str, Any]:
        await manager.run(CommandCode.CALIB_FINISH)
        return {"ok": True}

    @app.post("/api/calib/abort")
    async def calib_abort() -> dict[str, Any]:
        await manager.run(CommandCode.CALIB_ABORT)
        return {"ok": True}

    async def run_record_command(code: int, record: int) -> dict[str, Any]:
        result = await manager.run(code, struct.pack("<H", record))
        if result is Accepted:
            # Flash save: the completion EVENT decides
            return {"accepted": True, "detail": "wait for the deferred.complete event"}
        return {"accepted": False, "payload_b64": b64(result)}

    @app.post("/api/calib/unity")
    async def calib_unity(body: CalibRecordBody) -> dict[str, Any]:
        return await run_record_command(CommandCode.CALIB_UNITY, body.record)

    @app.post("/api/calib/forget")
    async def calib_forget(body: CalibRecordBody) -> dict[str, Any]:
        return await run_record_command(CommandCode.CALIB_FORGET, body.record)

    @app.post("/api/calib/input")
    async def calib_input(body: PadTemperatureBody) -> dict[str, Any]:
        payload = struct.pack("<B", INPUT_PAD_TEMPERATURE)
        if body.celsius is not None:
            payload += struct.pack("<f", body.celsius)
        await manager.run(CommandCode.CALIB_INPUT, payload)
        return {"ok": True}

    # --- config ---

    @app.get("/api/config/records/{record_id}")
    async def config_get(record_id: int) -> dict[str, Any]:
        payload = await manager.run(CommandCode.CONFIG_GET, struct.pack("<H", record_id))
        # Response: id u16, version u8, source u8, len u16, crc u32, bytes
        out: dict[str, Any] = {"payload_b64": b64(payload)}
        if len(payload) >= 10:
            rid, version, source, length, crc = struct.unpack("<HBBHI", payload[:10])
            out.update(
                {
                    "record_id": rid,
                    "version": version,
                    "length": length,
                    "source": source,
                    "crc": crc,
                }
            )
            if len(payload) >= 10 + length:
                out["data_b64"] = b64(payload[10 : 10 + length])
        return out

    @app.put("/api/config/records/{record_id}")
    async def config_set(record_id: int, body: ConfigSetBody) -> dict[str, Any]:
        if body.source not in SOURCE_TAGS:
            raise HTTPException(400, f"source must be one of {sorted(SOURCE_TAGS)}")
        try:
            data = base64.b64decode(body.bytes_b64, validate=True)
        except Exception as exc:
            raise HTTPException(400, f"bytes_b64 is not valid base64: {exc}") from exc
        # Bound before encoding: header + data must fit the frame payload limit
        if len(data) + struct.calcsize("<HBBH") > protocol.MAX_PAYLOAD:
            raise HTTPException(
                413,
                f"config data of {len(data)} B exceeds the frame payload bound "
                f"(at most {protocol.MAX_PAYLOAD - struct.calcsize('<HBBH')} B)",
            )
        try:
            payload = struct.pack(
                "<HBBH", record_id, body.version, SOURCE_TAGS[body.source], len(data)
            )
        except struct.error as exc:
            raise HTTPException(400, f"record id or version out of range: {exc}") from exc
        payload += data
        result = await manager.run(CommandCode.CONFIG_SET, payload, timeout=5.0)
        if result is Accepted:
            # Slow op: flash commit ~500 ms
            return {"accepted": True, "detail": "wait for the deferred.complete event"}
        return {"accepted": False, "payload_b64": b64(result)}

    # --- log ---

    @app.post("/api/log/wipe")
    async def log_wipe(body: LogWipeBody) -> dict[str, Any]:
        # The token goes to the flight unit as typed
        result = await manager.run(
            CommandCode.LOG_WIPE, sanitize_token(body.token, protocol.MAX_PAYLOAD)
        )
        if result is Accepted:
            # Stepped erase: the completion EVENT decides
            return {"accepted": True, "detail": "wait for the deferred.complete event"}
        return {"accepted": False, "payload_b64": b64(result)}

    async def read_log_chunk(offset: int) -> bytes:
        request = struct.pack("<IH", offset, LOG_CHUNK_BYTES)
        for _ in range(LOG_BUSY_RETRIES):
            try:
                return await manager.run(CommandCode.LOG_READ, request)
            except HTTPException as exc:
                busy = isinstance(exc.detail, dict) and exc.detail.get("refusal") == RefusalCode.BUSY
                if not busy:
                    raise
                await asyncio.sleep(0.02)
        raise HTTPException(504, "the flash stayed busy")

    @app.get("/api/log/download")
    async def log_download() -> Response:
        # The log as its raw flash pages, up to where it ended when the download began
        data = bytearray()
        total: Optional[int] = None
        while total is None or len(data) < total:
            payload = await read_log_chunk(len(data))
            if len(payload) < 8:
                raise HTTPException(502, "short log.read response")
            offset, end = struct.unpack("<II", payload[:8])
            total = end if total is None else total
            chunk = payload[8:]
            if offset != len(data) or (not chunk and len(data) < total):
                raise HTTPException(502, "log.read made no progress")
            data.extend(chunk[: total - len(data)])
        return Response(
            bytes(data),
            media_type="application/octet-stream",
            headers={"Content-Disposition": 'attachment; filename="yoyo_log.DMP"'},
        )

    # --- stream ---

    @app.post("/api/stream/subscribe")
    async def stream_subscribe() -> dict[str, Any]:
        await manager.run(CommandCode.STREAM_SUBSCRIBE)
        return {"ok": True}

    # --- pyro ---

    @app.post("/api/pyro/test-mode")
    async def pyro_test_mode(body: PyroTestModeBody) -> dict[str, Any]:
        await manager.run(CommandCode.PYRO_TEST_MODE, struct.pack("<B", 0 if body.enter else 1))
        return {"ok": True}

    @app.post("/api/pyro/fire")
    async def pyro_fire(body: PyroFireBody) -> dict[str, Any]:
        # Wire payload: u8 charge id + the token, which only the flight unit validates
        await manager.run(
            CommandCode.PYRO_FIRE,
            struct.pack("<B", body.charge) + sanitize_token(body.token, protocol.MAX_PAYLOAD - 1),
        )
        # pyro.fire answers ok/refused immediately, fired event follows
        return {"ok": True}

    @app.post("/api/pyro/reset")
    async def pyro_reset() -> dict[str, Any]:
        await manager.run(CommandCode.PYRO_RESET)
        return {"ok": True}
