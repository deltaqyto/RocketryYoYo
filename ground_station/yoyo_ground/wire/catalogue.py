"""Flightlog record catalogue and TELEMETRY frame decoder.

Mirrors Core/Storage/log_records.h (packed little-endian structs) and the
TELEMETRY frame payload layout pinned in protocol-draft.md sections 7 and 9.1:

    u32 catalogue_hash, u64 us_since_boot at pack time, then records
    back to back: {u8 type, u64 time_ticks, packed struct}.

The clock is a fixed 12 MHz (clock::kTicksPerUs, Core/Drivers/clock.h:19),
so ticks convert exactly to microseconds.

Layer-1 static unit scales live below, mirrored from the driver headers with
source-naming comments; they are kept in sync by review, not generated.
"""

import struct
from dataclasses import dataclass, field
from typing import Any, Callable

TICKS_PER_US = 12  # clock::kTicksPerUs, Core/Drivers/clock.h:19

# The flightlog::kCatalogueHash these tables were written against: the leading 32 bits of the
# SHA-256 of log_records.h with LF line endings. Update it together with the tables
CATALOGUE_HASH = 0xF17EDED4

# --- Streamable sources (protocol-draft.md section 9.1 stream.subscribe) ---

# flightlog::Record ids that stream.subscribe accepts
STREAMABLE_SOURCES = frozenset({4, 5, 6, 7, 8, 9, 10, 15, 16})


# --- Static unit scales (layer 1), mirrored from the driver headers ---

# Core/Drivers/imu.h:25-29 - ICM-45686 locked to 32 g / 4000 dps full scale
IMU_ACCEL_RANGE_MPS2 = 313.81
IMU_GYRO_RANGE_RPS = 69.81
IMU_COUNTS_PER_RANGE = 32768
IMU_ACCEL_SCALE = IMU_ACCEL_RANGE_MPS2 / IMU_COUNTS_PER_RANGE  # m/s^2 per count
IMU_GYRO_SCALE = IMU_GYRO_RANGE_RPS / IMU_COUNTS_PER_RANGE  # rad/s per count
# Core/Drivers/imu.cpp:100-101 - datasheet linear temperature conversion
IMU_TEMP_COUNTS_PER_C = 128.0
IMU_TEMP_ZERO_C = 25.0
IMU_INCREMENT_SAMPLES = 4  # sensing::kImuIncrementSamples, Core/Sensing/sensing.h

# Core/Drivers/magnetometer.h:25 - 8 gauss full scale; magnetometer.cpp:50 -
# zero field at midway (kNullCounts); logged counts are already centred on it
MAG_RANGE_T = 0.0008
MAG_NULL_COUNTS = 32768
MAG_COUNTS_TO_UT = MAG_RANGE_T * 1e6 / MAG_NULL_COUNTS  # uT per count

# Core/Drivers/adc.h:17-20 - 12-bit converter, 3.3 V reference
ADC_FULL_SCALE = (1 << 12) - 1
ADC_REFERENCE_V = 3.3


def adc_volts(counts: float) -> float:
    """adc::volts(), Core/Drivers/adc.h:50"""
    return counts * ADC_REFERENCE_V / ADC_FULL_SCALE


# Core/Drivers/voltage_sense.h:17-24 - nominal divider gain; the logged
# average_voltage_counts is a window mean in 1/kAverageScale counts
VSENSE_GAIN = 3.0
VSENSE_OFFSET_V = 0.0
VSENSE_AVERAGE_SCALE = 16

# Core/Drivers/servo.h:28-31 - INA180A1 gain 20 V/V on a 10 mR shunt
SERVO_CURRENT_GAIN = 20.0
SERVO_SHUNT_OHMS = 0.01

# Core/Drivers/barometer.h:41-46 - Sample is already SI on the wire:
# pressure in Pa, temperature in 1/100 deg C
BARO_TEMP_PER_COUNT = 1.0 / 100.0

# Core/Drivers/gps.h:34-51 - Sample is already SI on the wire:
# 1e-7 deg positions, mm heights, mm/s velocities
GPS_DEG_SCALE = 1e-7
GPS_MM_TO_M = 1e-3
GPS_MMS_TO_MPS = 1e-3


@dataclass(frozen=True)
class RecordSpec:
    """One flightlog record layout, as log_records.h writes it"""

    type: int
    name: str
    fmt: str  # packed payload struct format, little-endian, no padding
    streamable: bool


# Payload layouts mirror the packed structs in Core/Storage/log_records.h.
# Only the streamable sensor records are decoded here; the rest are listed so
# the catalogue pins their sizes (payloadBytes()) for the phase 3 log viewer.
RECORDS: dict[int, RecordSpec] = {
    1: RecordSpec(1, "Session", "<IIB", False),
    2: RecordSpec(2, "DeviceChange", "<BB", False),
    3: RecordSpec(3, "ImuSample", "<I7h", False),
    4: RecordSpec(4, "MagSample", "<I3h", True),
    5: RecordSpec(5, "BaroSample", "<Iii", True),
    6: RecordSpec(6, "GpsSolution", "<QII6i3IBB", True),
    7: RecordSpec(7, "PpsEdge", "<III", True),
    8: RecordSpec(8, "BatterySample", "<IHH", True),
    9: RecordSpec(9, "ServoSample", "<IHH", True),
    10: RecordSpec(10, "ImuIncrement", "<I7i", True),
    11: RecordSpec(11, "StateEntry", "<BBBB", False),
    12: RecordSpec(12, "PyroEvent", "<BB", False),
    13: RecordSpec(13, "CalibrationChunk", "<HBBHH48s", False),
    14: RecordSpec(14, "CalibrationRun", "<6fB", False),
    15: RecordSpec(15, "TimeFit", "<BBff", True),
    16: RecordSpec(16, "FinCommand", "<If", True),
}


def payload_size(record_type: int) -> int:
    """payloadBytes() from log_records.h; 0 for a type outside the catalogue"""
    spec = RECORDS.get(record_type)
    return struct.calcsize(spec.fmt) if spec else 0


def source_mask(sources: "Any") -> int:
    """Streamable record-type ids to the u32 subscribe bitmask [TL-1].

    ValueError for anything outside the streamable set (the firmware refuses
    unknown bits with bad_param)."""
    mask = 0
    for source in sources:
        if source not in STREAMABLE_SOURCES:
            raise ValueError(f"record type {source} is not a streamable source")
        mask |= 1 << source
    return mask


def mask_sources(mask: int) -> list[int]:
    """Inverse of source_mask(): the streamable types a bitmask selects"""
    return [t for t in sorted(STREAMABLE_SOURCES) if mask & (1 << t)]


# --- Decoders: one packed struct -> SI fields ---


def _decode_mag(unpacked: tuple) -> dict[str, Any]:
    _id, fx, fy, fz = unpacked
    return {"field_ut": [fx * MAG_COUNTS_TO_UT, fy * MAG_COUNTS_TO_UT, fz * MAG_COUNTS_TO_UT]}


def _decode_baro(unpacked: tuple) -> dict[str, Any]:
    _id, pressure_pa, temperature = unpacked
    return {"pressure_pa": float(pressure_pa), "temperature_c": temperature * BARO_TEMP_PER_COUNT}


def _decode_gps(unpacked: tuple) -> dict[str, Any]:
    (
        epoch_ticks, _id, itow_ms, latitude, longitude, height_msl,
        vel_north, vel_east, vel_down,
        h_accuracy, v_accuracy, time_accuracy_ns, satellites, fix_type,
    ) = unpacked
    return {
        "epoch_ticks": epoch_ticks,
        "itow_ms": itow_ms,
        "latitude_deg": latitude * GPS_DEG_SCALE,
        "longitude_deg": longitude * GPS_DEG_SCALE,
        "height_m": height_msl * GPS_MM_TO_M,
        "velocity_north_mps": vel_north * GPS_MMS_TO_MPS,
        "velocity_east_mps": vel_east * GPS_MMS_TO_MPS,
        "velocity_down_mps": vel_down * GPS_MMS_TO_MPS,
        "horizontal_accuracy_m": h_accuracy * GPS_MM_TO_M,
        "vertical_accuracy_m": v_accuracy * GPS_MM_TO_M,
        "time_accuracy_ns": time_accuracy_ns,
        "satellites": satellites,
        "fix_type": fix_type,
    }


def _decode_pps(unpacked: tuple) -> dict[str, Any]:
    edge_id, itow_ms, accuracy_ns = unpacked
    return {"edge_id": edge_id, "itow_ms": itow_ms, "accuracy_ns": accuracy_ns}


def _decode_battery(unpacked: tuple) -> dict[str, Any]:
    _id, voltage_counts, average_voltage_counts = unpacked
    # Layer 1 uses the nominal divider gain; a measured Battery record
    # replaces it at layer 2 (wire/corrections.py)
    return {
        "voltage_v": adc_volts(voltage_counts) * VSENSE_GAIN + VSENSE_OFFSET_V,
        "average_voltage_v": adc_volts(average_voltage_counts / VSENSE_AVERAGE_SCALE) * VSENSE_GAIN
        + VSENSE_OFFSET_V,
    }


def _decode_servo(unpacked: tuple) -> dict[str, Any]:
    _id, current_counts, feedback_counts = unpacked
    current_a = adc_volts(current_counts) / (SERVO_CURRENT_GAIN * SERVO_SHUNT_OHMS)
    return {"current_a": current_a, "feedback": feedback_counts / ADC_FULL_SCALE}


def _decode_imu_increment(unpacked: tuple) -> dict[str, Any]:
    _id, *summed = unpacked
    # The record sums the counts, so SI values are of the mean sample
    ax, ay, az, gx, gy, gz, temperature = (value / IMU_INCREMENT_SAMPLES for value in summed)
    return {
        "accel_mps2": [ax * IMU_ACCEL_SCALE, ay * IMU_ACCEL_SCALE, az * IMU_ACCEL_SCALE],
        "gyro_rps": [gx * IMU_GYRO_SCALE, gy * IMU_GYRO_SCALE, gz * IMU_GYRO_SCALE],
        "temp_c": temperature / IMU_TEMP_COUNTS_PER_C + IMU_TEMP_ZERO_C,
    }


def _decode_time_fit(unpacked: tuple) -> dict[str, Any]:
    valid, edges, rate_ppm, residual_ns = unpacked
    return {"valid": bool(valid), "edges": edges, "rate_ppm": rate_ppm, "residual_ns": residual_ns}


def _decode_fin_command(unpacked: tuple) -> dict[str, Any]:
    _id, angle_deg = unpacked
    # The roll program interface speaks fin degrees already, so no servo-map correction applies
    return {"angle_deg": angle_deg}


_DECODERS: dict[int, Callable[[tuple], dict[str, Any]]] = {
    4: _decode_mag,
    5: _decode_baro,
    6: _decode_gps,
    7: _decode_pps,
    8: _decode_battery,
    9: _decode_servo,
    10: _decode_imu_increment,
    15: _decode_time_fit,
    16: _decode_fin_command,
}


def to_si(record_type: int, unpacked: tuple) -> dict[str, Any]:
    """Nominal SI fields of an unpacked sensor record. Raises KeyError for a type without any"""
    return _DECODERS[record_type](unpacked)


@dataclass
class DecodedFrame:
    """One decoded TELEMETRY frame payload"""

    catalogue_hash: int
    boot_us: int
    records: list[dict[str, Any]] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)  # truncation/unknown notes, never fatal


def decode(payload: bytes) -> DecodedFrame:
    """Decode a TELEMETRY frame payload.

    Never raises on record trouble: truncated or unknown records end parsing
    and are noted in errors, so the WS fan-out keeps running. The frame
    header itself (12 B) is required; a shorter payload decodes to nothing."""
    if len(payload) < 12:
        return DecodedFrame(0, 0, [], [f"payload {len(payload)} B is shorter than the 12 B frame header"])
    catalogue_hash, boot_us = struct.unpack_from("<IQ", payload, 0)
    records: list[dict[str, Any]] = []
    errors: list[str] = []
    pos = 12
    while pos < len(payload):
        if pos + 9 > len(payload):
            errors.append(f"truncated record header at offset {pos}")
            break
        record_type = payload[pos]
        (t_ticks,) = struct.unpack_from("<Q", payload, pos + 1)
        start = pos
        pos += 9
        spec = RECORDS.get(record_type)
        if spec is None:
            errors.append(f"unknown record type {record_type} at offset {start}")
            break
        size = struct.calcsize(spec.fmt)
        if pos + size > len(payload):
            errors.append(f"truncated {spec.name} record (type {record_type}) at offset {start}")
            break
        decoder = _DECODERS.get(record_type)
        if decoder is None:
            # Layouts are known but event/state/calibration records never
            # stream; seeing one means the board and this decoder disagree
            errors.append(f"record type {record_type} ({spec.name}) is not streamable, offset {start}")
            break
        fields = decoder(struct.unpack_from(spec.fmt, payload, pos))
        pos += size
        records.append({"type": record_type, "t_ticks": t_ticks, "t_us": t_ticks / TICKS_PER_US, **fields})
    return DecodedFrame(catalogue_hash, boot_us, records, errors)