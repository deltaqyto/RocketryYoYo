"""Build and flash jobs, run one at a time on a worker thread."""

import os
import struct
import subprocess
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

from . import devices
from ..wire import protocol
from ..wire.protocol import CommandCode, RefusalCode, ResponseStatus

ROLES = ("flight", "ground")

# Followed in the image by the role and a NUL
ROLE_MARKER = b"YOYO_IMAGE_ROLE="

FLASH_BASE = 0x08000000
FLASH_BYTES = 1024 * 1024

# Locations of role builds
BUILD_OUTPUTS = {
    "flight": devices.REPO_ROOT / "build" / "tools" / "mx.bin",
    "ground": devices.REPO_ROOT / "build" / "tools-ground" / "mx.bin",
}

DFU_WAIT_S = 15.0
CONSOLE_WAIT_S = 25.0
LOG_LINES = 400

BOOT_SWITCH_HELP = "Slide the boot switch left, press reset, refresh the board list and pick the DFU device."


class FlashError(Exception):
    """A failure with a message meant for the operator"""


@dataclass(frozen=True)
class Target:
    kind: str  # "console" or "dfu"
    port: Optional[str] = None
    serial: Optional[str] = None
    path: Optional[str] = None


def image_role(data: bytes) -> Optional[str]:
    """Search image data for role string"""
    for role in ROLES:
        if ROLE_MARKER + role.encode("ascii") + b"\x00" in data:
            return role
    return None


def check_image(data: bytes) -> None:
    """Sanity check the file could be a STM32F405 flash image, by checking the stack pointer and reset vector."""
    if not 8 <= len(data) <= FLASH_BYTES:
        raise FlashError(f"This image does not fit the flash (image is {len(data)} B)")
    stack, reset = struct.unpack("<II", data[:8])
    in_ram = 0x20000000 < stack <= 0x20020000 or 0x10000000 < stack <= 0x10010000
    if not in_ram or not FLASH_BASE <= reset < FLASH_BASE + FLASH_BYTES:
        raise FlashError("This firmware .bin is not linked to run from the start of flash")


def role_problem(image: Optional[str], board: Optional[str]) -> Optional[str]:
    """Check if image matches the board role, return message if there is an issue"""
    if image is None:
        return "The image does not say which board it was built for"
    if board is None:
        return f"The board's role cannot be read, so it may not be a {image} board"
    if image != board:
        return f"This is {image} software and the board is a {board} board"
    return None


def request_dfu(port: str, board_role: str) -> None:
    """Ask a running board to reboot into its bootloader. Raises FlashError if it will not."""
    code = CommandCode.GROUND_DFU_ENTER if board_role == "ground" else CommandCode.DFU_ENTER
    payload = devices.request_once(port, code)
    if not payload:
        raise FlashError(f"The board did not answer the reboot request. {BOOT_SWITCH_HELP}")
    if payload[0] != ResponseStatus.OK:
        refusal = devices.refusal_of(payload)
        if refusal == RefusalCode.STATE_NOT_PERMITTED:
            raise FlashError("The board is in a flight state and cannot be rebooted remotely")
        if refusal in (RefusalCode.NOT_SUPPORTED, RefusalCode.NOT_LINKED):
            raise FlashError(f"This firmware has no reboot command. {BOOT_SWITCH_HELP}")
        raise FlashError(f"The board refused to reboot: {protocol.refusal_name(refusal or 0)}")


class FlashJob:
    def __init__(self, target: Optional[Target], build_role: Optional[str], data: Optional[bytes], override: bool) -> None:
        self.target = target
        self.build_role = build_role
        self.data = data
        self.override = override
        self.running = True
        self.ok = False
        self.stage = "starting"
        self.message = ""
        self.needs_override = False
        self._log: list[str] = []
        self._lock = threading.Lock()

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "running": self.running,
                "ok": self.ok,
                "stage": self.stage,
                "message": self.message,
                "needs_override": self.needs_override,
                "log": list(self._log),
            }

    def log(self, line: str) -> None:
        with self._lock:
            self._log.append(line)
            del self._log[:-LOG_LINES]

    def run(self) -> None:
        try:
            self.message = self._run()
            self.ok = True
        except FlashError as exc:
            self.message = str(exc)
        except Exception as exc:  # The job thread must always report an end
            self.message = f"unexpected error: {exc!r}"
        self.log(self.message)
        self.running = False

    def _stage(self, stage: str) -> None:
        self.stage = stage
        self.log(f"==> {stage}")

    def _run(self) -> str:
        if self.build_role is not None:
            # Checked before the build as well, so a refusal does not wait for one
            if self.target is not None:
                self._check_board(self.build_role)
            data = self._build(self.build_role)
        else:
            data = self.data or b""

        check_image(data)
        role = image_role(data)
        if self.build_role is not None and role != self.build_role:
            raise FlashError(f"The build did not produce a {self.build_role} image")

        if self.target is None:
            return "Built."

        board_role = self._check_board(role)

        dfu_util = devices.find_dfu_util()
        if dfu_util is None:
            raise FlashError("dfu-util is not installed. Run tools\\install.bat")

        known_consoles = {c.serial for c in devices.list_consoles()}
        if self.target.kind == "console":
            device = self._reboot(dfu_util, board_role)
        else:
            device = self._find_dfu(dfu_util)

        self._write(dfu_util, device, data)
        return self._await_console(known_consoles)

    def _check_board(self, role: Optional[str]) -> Optional[str]:
        """Read the target's role and enforce the override. Returns the role."""
        board_role = None
        if self.target.kind == "console":
            self._stage("Checking the board")
            board_role = devices.probe_role(self.target.port)
            if board_role is None:
                raise FlashError(f"The board on {self.target.port} does not answer the ground protocol. {BOOT_SWITCH_HELP}")

        problem = role_problem(role, board_role)
        if problem is not None:
            if not self.override:
                self.needs_override = True
                raise FlashError(f"Not flashed: {problem}. Tick the override to flash it anyway")
            self.log(f"Override: {problem}")
        return board_role

    def _build(self, role: str) -> bytes:
        if os.name != "nt":
            raise FlashError("Building from the ground station needs Windows")
        self._stage(f"Building {role} firmware")
        script = devices.REPO_ROOT / "tools" / "scripts" / "yoyo.ps1"
        command = [
            "powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass",
            "-File", str(script), "-Action", "Build", "-Role", role.capitalize(),
        ]
        if self._stream(command)[0] != 0:
            raise FlashError("Failed build, see log for reason")
        return Path(BUILD_OUTPUTS[role]).read_bytes()

    def _stream(self, command: list[str]) -> tuple[int, str]:
        """Run a program, logging its output as it arrives. Returns the exit code and the output."""
        process = subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            errors="replace",
        )
        output = []
        for line in process.stdout:
            line = line.rstrip()
            output.append(line)
            self.log(line)
        return process.wait(), "\n".join(output)

    def _reboot(self, dfu_util: str, board_role: str) -> devices.DfuDevice:
        self._stage("Rebooting into the bootloader")
        before = set(devices.list_dfu(dfu_util))
        request_dfu(self.target.port, board_role)

        deadline = time.monotonic() + DFU_WAIT_S
        while time.monotonic() < deadline:
            appeared = [d for d in devices.list_dfu(dfu_util) if d not in before]
            if len(appeared) == 1:
                return appeared[0]
            if len(appeared) > 1:
                raise FlashError("Several boards entered DFU at once. Please pick one from the list")
            time.sleep(0.5)
        raise FlashError("The board did not appear in DFU. Retry or follow manual flashing procedures")

    def _find_dfu(self, dfu_util: str) -> devices.DfuDevice:
        wanted = devices.DfuDevice(self.target.serial, self.target.path)
        if wanted not in devices.list_dfu(dfu_util):
            raise FlashError("DFU device is no longer attached. Refresh and reselect a board")
        return wanted

    def _write(self, dfu_util: str, device: devices.DfuDevice, data: bytes) -> None:
        self._stage("Writing the firmware")
        # Always name the device, so another board entering DFU meanwhile cannot be written
        if device.serial:
            select = ["-S", device.serial]
        elif device.path:
            select = ["-p", device.path]
        else:
            raise FlashError("The DFU device reports neither a serial nor a path")

        handle, name = tempfile.mkstemp(suffix=".bin")
        try:
            with os.fdopen(handle, "wb") as image:
                image.write(data)
            command = [dfu_util, "-d", devices.DFU_ID, *select, "-a", "0", "-s", "0x08000000:leave", "-D", name]
            _, output = self._stream(command)
        finally:
            os.unlink(name)
        # The leave request often reports an error after a good download, so the download line decides
        if "File downloaded successfully" not in output:
            raise FlashError("Flash failed during download. Follow manual flashing procedures")

    def _await_console(self, known: set) -> str:
        self._stage("Waiting for the board to restart")
        deadline = time.monotonic() + CONSOLE_WAIT_S
        while time.monotonic() < deadline:
            for console in devices.list_consoles():
                # A board picked by its DFU serial is recognised as the console that was not there before
                wanted = console.serial == self.target.serial if self.target.kind == "console" else console.serial not in known
                if wanted:
                    return f"Flashed. The board is back on {console.port}."
            time.sleep(0.25)
        return "Firmware written, but the board has not come back. Check the boot switch is on the right side, then press reset on the board."


class FlashManager:
    def __init__(self) -> None:
        self.job: Optional[FlashJob] = None

    @property
    def busy(self) -> bool:
        return self.job is not None and self.job.running

    def start(self, job: FlashJob) -> None:
        """Call from one thread only. Raises FlashError while another job is running."""
        if self.busy:
            raise FlashError("a build or flash is already running")
        self.job = job
        threading.Thread(target=job.run, name="flash", daemon=True).start()
