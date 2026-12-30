"""Wire protocol: enums, frame codec and name tables.
This is largely a mirror of gnd_frame.h on the firmware-side
"""

import struct
import zlib
from dataclasses import dataclass
from enum import IntEnum

PROTOCOL_VERSION = 1

MAGIC = 0x59  # ASCII 'Y'
MAX_PAYLOAD = 512
GROUND_CODE_BIT = 0x8000

# Header: magic u8, type u8, id u16, code u16, length u16; all little-endian
_HEADER_FMT = "<BBHHH"
HEADER_BYTES = struct.calcsize(_HEADER_FMT)
CRC_BYTES = 4
CRC_FMT = "<I"


class MessageType(IntEnum):
    HELLO = 0x01
    HELLO_ACK = 0x02
    REQUEST = 0x03
    RESPONSE = 0x04
    EVENT = 0x05
    TELEMETRY = 0x06
    BULK_CTRL = 0x07
    BULK_DATA = 0x08


class Role(IntEnum):
    FLIGHT_BOARD = 0
    GROUND_BOARD_ADMIN = 1


class CommandCode(IntEnum):
    """Command catalog, mirrored from gnd_frame.h"""

    # Flight-board commands
    STATUS_GET = 0x0001  # status.get
    CALIB_PROCEDURES = 0x0101  # calib.procedures
    CALIB_START = 0x0102  # calib.start: u8 procedure id
    CALIB_FINISH = 0x0103  # calib.finish
    CALIB_ABORT = 0x0104  # calib.abort
    CALIB_UNITY = 0x0105  # calib.unity: u16 record id, 0 = all
    CALIB_FORGET = 0x0106  # calib.forget: u16 record id
    CALIB_PROGRESS = 0x0107  # calib.progress
    CALIB_INPUT = 0x0108  # calib.input: u8 input id, then f32 to set it or nothing to clear it
    DIAG_ENTER = 0x0201  # diag.enter
    FSM_STATE = 0x0301  # fsm.state
    FSM_JUMP = 0x0302  # fsm.jump: u8 target state id
    LOG_READ = 0x0401  # log.read: u32 offset, u16 length
    LOG_WIPE = 0x0402  # log.wipe: confirm token
    CONFIG_GET = 0x0501  # config.get: u16 record id
    CONFIG_SET = 0x0502  # config.set: record id, version, source, bytes
    STREAM_SUBSCRIBE = 0x0601  # stream.subscribe
    PYRO_TEST_MODE = 0x0701  # pyro.test.mode: u8 0 = enter, 1 = exit
    PYRO_FIRE = 0x0702  # pyro.fire: u8 charge id + confirm token bytes
    PYRO_RESET = 0x0703  # pyro.reset
    DFU_ENTER = 0x0801  # dfu.enter: USB only, answered without a HELLO

    # Ground-board commands
    GROUND_STATUS = 0x8001
    GROUND_LINK_STATS = 0x8002
    GROUND_DFU_ENTER = 0x8003  # ground.dfu_enter

    # Bulk session control
    BULK_SESSION_OPEN = 0x1000
    BULK_SESSION_CLOSE = 0x1001
    BULK_SESSION_ABORT = 0x1002


class EventCode(IntEnum):
    """EVENT frame classes"""

    FAULT_CHANGED = 0x0001
    FSM_TRANSITION = 0x0002
    PYRO_EVENT = 0x0003
    BULK_PROGRESS = 0x0004
    DEFERRED_COMPLETE = 0x0005  # Payload: code of the command that was accepted
    CALIB_PROGRESS = 0x0006  # Payload as the calib.progress response detail


class RefusalCode(IntEnum):
    """Request refusal reason"""

    BAD_VERSION = 1
    STATE_NOT_PERMITTED = 2
    BAD_TOKEN = 3
    BAD_PARAM = 4
    NOT_SUPPORTED = 5
    RUNNER_REFUSED = 6
    BUSY = 7
    ALREADY_FIRED = 8
    NOT_LINKED = 9  # Send HELLO and repeat the request
    NO_PEER = 10  # Ground board only - no paired device


class ResponseStatus(IntEnum):
    """First payload byte of a RESPONSE frame"""

    OK = 0
    REFUSED = 1  # u16 RefusalCode follows
    ACCEPTED = 2  # Slow operation queued
    ERROR = 3


def _enum_layout_id() -> int:
    """Mirrors gnd::kEnumLayoutId for second level version check"""
    return sum(
        int(list(table)[-1]) + 1
        for table in (MessageType, Role, CommandCode, EventCode, RefusalCode, ResponseStatus)
    )


ENUM_LAYOUT_ID = _enum_layout_id()


# --- Name tables ---

COMMAND_NAMES: dict[int, str] = {
    CommandCode.STATUS_GET: "status.get",
    CommandCode.CALIB_PROCEDURES: "calib.procedures",
    CommandCode.CALIB_START: "calib.start",
    CommandCode.CALIB_FINISH: "calib.finish",
    CommandCode.CALIB_ABORT: "calib.abort",
    CommandCode.CALIB_UNITY: "calib.unity",
    CommandCode.CALIB_FORGET: "calib.forget",
    CommandCode.CALIB_PROGRESS: "calib.progress",
    CommandCode.CALIB_INPUT: "calib.input",
    CommandCode.DIAG_ENTER: "diag.enter",
    CommandCode.FSM_STATE: "fsm.state",
    CommandCode.FSM_JUMP: "fsm.jump",
    CommandCode.LOG_READ: "log.read",
    CommandCode.LOG_WIPE: "log.wipe",
    CommandCode.CONFIG_GET: "config.get",
    CommandCode.CONFIG_SET: "config.set",
    CommandCode.STREAM_SUBSCRIBE: "stream.subscribe",
    CommandCode.PYRO_TEST_MODE: "pyro.test.mode",
    CommandCode.PYRO_FIRE: "pyro.fire",
    CommandCode.PYRO_RESET: "pyro.reset",
    CommandCode.DFU_ENTER: "dfu.enter",
    CommandCode.GROUND_STATUS: "ground.status",
    CommandCode.GROUND_LINK_STATS: "ground.link_stats",
    CommandCode.GROUND_DFU_ENTER: "ground.dfu_enter",
}

EVENT_NAMES: dict[int, str] = {
    EventCode.FAULT_CHANGED: "fault.changed",
    EventCode.FSM_TRANSITION: "fsm.transition",
    EventCode.PYRO_EVENT: "pyro.event",
    EventCode.BULK_PROGRESS: "bulk.progress",
    EventCode.DEFERRED_COMPLETE: "deferred.complete",
    EventCode.CALIB_PROGRESS: "calib.progress",
}

REFUSAL_NAMES: dict[int, str] = {
    RefusalCode.BAD_VERSION: "bad_version",
    RefusalCode.STATE_NOT_PERMITTED: "state_not_permitted",
    RefusalCode.BAD_TOKEN: "bad_token",
    RefusalCode.BAD_PARAM: "bad_param",
    RefusalCode.NOT_SUPPORTED: "not_supported",
    RefusalCode.RUNNER_REFUSED: "runner_refused",
    RefusalCode.BUSY: "busy",
    RefusalCode.ALREADY_FIRED: "already_fired",
    RefusalCode.NOT_LINKED: "not_linked",
    RefusalCode.NO_PEER: "no_peer",
}

# fsm.transition event cause
ENTRY_CAUSE_NAMES: dict[int, str] = {
    0: "start",
    1: "exit",
    2: "forced"
}

# pyro.event charge ids
CHARGE_NAMES: tuple[str, ...] = (
    "drogue", "main",
    "yoyo_1a", "yoyo_1b"
)

# fsm.state response
FSM_STATE_NAMES: dict[int, str] = {
    0: "pad_calibration",
    1: "armed",
    2: "boost",
    3: "burnout",
    4: "coast",
    5: "apogee",
    6: "drogue_descent",
    7: "main",
    8: "main_descent",
    9: "landed",
    10: "error",
    11: "diagnostics",
    12: "pyro_test",
}

# status.get response
STATUS_SUBSYSTEMS: tuple[str, ...] = (
    "clock",
    "i2c",
    "spi",
    "adc",
    "imu",
    "mag",
    "barometer",
    "gps",
    "voltage_sense",
    "flash",
    "sd_card",
    "servo",
    "pyro",
    "radio",
)

# DeviceStatus codes
DEVICE_STATUS_NAMES: dict[int, str] = {
    0: "ok",
    1: "not_attached",
    2: "bad_configuration",
    3: "clock_stopped",
    4: "no_response",
    5: "wrong_device",
    6: "self_test_failed",
    7: "bus_error",
    8: "stalled",
    9: "timing_lost",
    10: "overrun",
}

# calib.progress runner states
RUNNER_STATE_NAMES: dict[int, str] = {
    0: "idle",
    1: "running",
    2: "saved",
    3: "in_use",
    4: "partial",
    5: "failed",
}


def command_name(code: int) -> str:
    """Documentation alias for a command code"""
    return COMMAND_NAMES.get(code, f"cmd_0x{code:04x}")


def event_name(code: int) -> str:
    return EVENT_NAMES.get(code, f"event_0x{code:04x}")


def refusal_name(code: int) -> str:
    return REFUSAL_NAMES.get(code, f"refusal_0x{code:04x}")


@dataclass(frozen=True)
class Frame:
    type: MessageType
    id: int
    code: int
    payload: bytes


class FrameError(ValueError):
    """Malformed frame"""


def encode_frame(type: MessageType, id: int, code: int, payload: bytes = b"") -> bytes:
    """Encode a whole frame"""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload {len(payload)} B exceeds the {MAX_PAYLOAD} B bound")
    header = struct.pack(_HEADER_FMT, MAGIC, int(type), id, code, len(payload))
    body = header + payload
    crc = zlib.crc32(body) & 0xFFFFFFFF
    return body + struct.pack(CRC_FMT, crc)


def decode_frame(data: bytes) -> Frame:
    """Decode one whole frame. Raise FrameError on malformed data"""
    if len(data) < HEADER_BYTES + CRC_BYTES:
        raise FrameError("frame too short")
    if data[0] != MAGIC:
        raise FrameError(f"bad magic 0x{data[0]:02x}")
    magic, type_, id_, code, length = struct.unpack(_HEADER_FMT, data[:HEADER_BYTES])
    if length > MAX_PAYLOAD:
        raise FrameError(f"payload length {length} exceeds {MAX_PAYLOAD}")
    if len(data) != HEADER_BYTES + length + CRC_BYTES:
        raise FrameError("frame length does not match the header")
    body = data[: HEADER_BYTES + length]
    want = zlib.crc32(body) & 0xFFFFFFFF  # crc field itself excluded
    (got,) = struct.unpack(CRC_FMT, data[HEADER_BYTES + length :])
    if want != got:
        raise FrameError(f"CRC mismatch: computed 0x{want:08x}, got 0x{got:08x}")
    return Frame(
        type=MessageType(type_),
        id=id_,
        code=code,
        payload=data[HEADER_BYTES : HEADER_BYTES + length],
    )
