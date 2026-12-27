"""Attach and manage Yoyo boards"""

import random
import re
import shutil
import struct
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import serial
from serial.tools import list_ports

from ..wire import cobs, protocol
from ..wire.protocol import CommandCode, MessageType, RefusalCode, ResponseStatus

# The boards enumerate as the pid.codes test pair
CONSOLE_VID = 0x1209
CONSOLE_PID = 0x0001

# STM32 system bootloader
DFU_ID = "0483:df11"

REPO_ROOT = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class Console:
    port: str
    serial: Optional[str]  # Chip UID in hex, None if the OS did not report one


@dataclass(frozen=True)
class DfuDevice:
    serial: Optional[str]  # The bootloader's serial
    path: Optional[str]


def list_consoles() -> list[Console]:
    return [
        Console(p.device, p.serial_number)
        for p in list_ports.comports()
        if p.vid == CONSOLE_VID and p.pid == CONSOLE_PID
    ]


def find_dfu_util() -> Optional[str]:
    local = REPO_ROOT / "tools" / "dfu-util" / "dfu-util.exe"
    if local.is_file():
        return str(local)
    return shutil.which("dfu-util")


def _dfu_field(line: str, name: str) -> Optional[str]:
    match = re.search(r'\b%s=(?:"([^"]*)"|([^,\s]*))' % name, line)
    if not match:
        return None
    value = match.group(1) if match.group(1) is not None else match.group(2)
    return value if value and value != "UNKNOWN" else None


def parse_dfu_list(text: str) -> list[DfuDevice]:
    """Devices in the output of `dfu-util -l`."""
    found: dict[str, DfuDevice] = {}
    for line in text.splitlines():
        if "Found DFU" not in line or f"[{DFU_ID}]" not in line:
            continue
        serial = _dfu_field(line, "serial")
        path = _dfu_field(line, "path")
        # One line is printed per alt setting, so a device is keyed on what those lines share
        key = serial or path or _dfu_field(line, "devnum") or line
        found.setdefault(key, DfuDevice(serial, path))
    return list(found.values())


def list_dfu(dfu_util: str) -> list[DfuDevice]:
    result = subprocess.run([dfu_util, "-l"], capture_output=True, text=True, errors="replace", timeout=20)
    return parse_dfu_list(result.stdout)


def request_once(port: str, code: CommandCode, timeout: float = 1.5) -> Optional[bytes]:
    """Send one REQUEST with no HELLO. Returns the RESPONSE payload, or None if nothing answered."""
    request_id = random.randint(1, 0xFFFF)
    frame = protocol.encode_frame(MessageType.REQUEST, request_id, code)
    received = bytearray()
    with serial.Serial(port, 115200, timeout=0.05, write_timeout=1.0) as link:
        link.reset_input_buffer()
        # The leading delimiter discards any partial frame the board is holding
        link.write(b"\x00" + cobs.encode(frame) + b"\x00")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            received.extend(link.read(256))
            for block in cobs.split_blocks(received):
                try:
                    reply = protocol.decode_frame(cobs.decode(block))
                except (cobs.CobsError, ValueError):
                    continue
                if reply.type == MessageType.RESPONSE and reply.id == request_id and reply.code == code:
                    return reply.payload
    return None


def refusal_of(payload: bytes) -> Optional[int]:
    """The refusal code of a RESPONSE payload, or None if it was not refused."""
    if len(payload) >= 3 and payload[0] == ResponseStatus.REFUSED:
        return struct.unpack("<H", payload[1:3])[0]
    return None


def probe_role(port: str) -> Optional[str]:
    """'flight', 'ground', or None if the board does not answer the ground protocol."""
    try:
        payload = request_once(port, CommandCode.GROUND_STATUS)
    except OSError:
        return None
    if not payload:
        return None
    if payload[0] == ResponseStatus.OK:
        return "ground"
    # A flight board refuses every ground-board code
    if refusal_of(payload) == RefusalCode.NOT_SUPPORTED:
        return "flight"
    return None
