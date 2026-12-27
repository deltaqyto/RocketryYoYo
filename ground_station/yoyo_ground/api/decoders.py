"""Wire-format decoders shared by the REST endpoints and the WS event stream."""

import base64
import struct
from typing import Any

from ..wire.protocol import (
    CHARGE_NAMES,
    ENTRY_CAUSE_NAMES,
    FSM_STATE_NAMES,
    RUNNER_STATE_NAMES,
    EventCode,
)

# Bit order of the fault mask (hardware::faultBit)
FAULT_BITS: dict[int, str] = {
    0: "clock", 1: "i2c", 2: "spi", 3: "adc",
    5: "imu", 6: "mag", 7: "barometer", 8: "gps",
    10: "voltage_sense",
    15: "flash", 16: "sd_card",
    20: "servo", 21: "pyro", 22: "radio",
}

# Subsystems with no driver status of their own
NO_DRIVER = ("clock", "i2c", "spi", "adc")


def fault_names(mask: int) -> list[str]:
    return [FAULT_BITS.get(bit, f"bit_{bit}") for bit in range(32) if mask & (1 << bit)]


def fsm_state_name(state_id: int) -> str:
    return FSM_STATE_NAMES.get(state_id, f"state_{state_id}")


def decode_event(code: int, payload: bytes) -> dict[str, Any]:
    """Fields of the fixed-layout events"""
    if code == EventCode.FAULT_CHANGED and len(payload) >= 4:
        (mask,) = struct.unpack("<I", payload[:4])
        return {"faults": mask, "detail": ", ".join(fault_names(mask)) or "no faults"}
    if code == EventCode.FSM_TRANSITION and len(payload) >= 12:
        ticks, state, previous, cause, exit_code = struct.unpack("<QBBBB", payload[:12])
        return {
            "time_ticks": ticks,
            "state_id": state,
            "state": fsm_state_name(state),
            "previous": fsm_state_name(previous),
            "cause": ENTRY_CAUSE_NAMES.get(cause, f"cause_{cause}"),
            "exit_code": exit_code,
            "detail": f"{fsm_state_name(previous)} -> {fsm_state_name(state)} "
            f"({ENTRY_CAUSE_NAMES.get(cause, cause)}, code {exit_code})",
        }
    if code == EventCode.PYRO_EVENT and len(payload) >= 10:
        ticks, kind, charge = struct.unpack("<QBB", payload[:10])
        if kind != 0:
            return {"time_ticks": ticks, "detail": "all charges reset"}
        name = CHARGE_NAMES[charge] if charge < len(CHARGE_NAMES) else f"charge_{charge}"
        return {"time_ticks": ticks, "charge": charge, "detail": f"fired {name}"}
    return {}


def decode_calib_progress(payload: bytes) -> dict[str, Any]:
    """Decode one calib.progress response"""
    out: dict[str, Any] = {"payload_b64": base64.b64encode(payload).decode("ascii")}
    if len(payload) >= 9:
        state, progress, goal, residual = struct.unpack("<BHHf", payload[:9])
        out.update(
            {
                "runner_state": state,
                "runner_state_name": RUNNER_STATE_NAMES.get(state, f"state_{state}"),
                "progress": progress,
                "goal": goal,
                "residual": residual,
            }
        )
    return out
