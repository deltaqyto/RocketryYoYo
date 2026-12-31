"""Layer-2 corrections: measured per-board calibration records.

Mirrors Core/Sensing/sensor_calibration.h and the application order the
drivers use (the same form the estimator sees via calibration::correct()):

- accel   = align * (scale * (raw - bias))            Imu::correctAccel, imu.cpp:341
- gyro    = align * (scale * (raw - bias - drift))    Imu::correctGyro, imu.cpp:345
- field   = align * (scale * (raw - bias))            Magnetometer::reading, magnetometer.cpp:257
- battery = gain * pin_volts + offset_v               VoltageSense::correct, voltage_sense.cpp:154
- servo current minus the no-current zero, clamped - Servo::reading, servo.cpp:218
- servo fin angle from the feedback fraction, with direction hysteresis - fincontrol and calibration::servoAngle, Core/Actuation/fin_control.cpp

Records are config records (config::RecordId, Core/Storage/config_types.h),
fetched through config.get and cached by (record id, version) with a CRC
check matching config::RecordHeader (Core/Storage/config_access.cpp slotCrc:
CRC-32 over the 12-byte RecordHeader with its crc field zeroed, then the
figures). A missing, stale, wrong-version or CRC-failed record means nominal
units only - decoding never waits on a fetch.
"""

import logging
import struct
import zlib
from dataclasses import dataclass
from typing import Any, Iterable, Optional

from .catalogue import VSENSE_GAIN, VSENSE_OFFSET_V

log = logging.getLogger(__name__)

# config::RecordId, Core/Storage/config_types.h:11-x
RECORD_ACCEL = 1
RECORD_GYRO_THERMAL = 2
RECORD_GYRO_SCALE = 3
RECORD_FIELD = 4
RECORD_BATTERY = 5
RECORD_SERVO_MAP = 6  # servo map over feedback fractions, with the fin-per-servo linkage ratio
RECORD_IMU_ALIGNMENT = 7
RECORD_FIELD_ALIGNMENT = 8
RECORD_SERVO_CURRENT_ZERO = 9
RECORD_PAD_RUN = 10
RECORD_SERVO_DEFAULT = 11  # servo commanded position applied at arming

# config::Source: kMissing=0, kMeasured=1, kUnity=2, kStale=3. A stale record was measured on an earlier power-up
SOURCE_MEASURED = 1
SOURCE_UNITY = 2
USABLE_SOURCES = (SOURCE_MEASURED, SOURCE_UNITY)

# flightlog record type -> the calibration records that correct a decoded value
SENSOR_RECORDS: dict[int, tuple[int, ...]] = {
    4: (RECORD_FIELD, RECORD_FIELD_ALIGNMENT),  # MagSample
    8: (RECORD_BATTERY,),  # BatterySample
    9: (RECORD_SERVO_CURRENT_ZERO,),  # ServoSample current, fin angles also need the servo map
    10: (RECORD_ACCEL, RECORD_GYRO_THERMAL, RECORD_GYRO_SCALE, RECORD_IMU_ALIGNMENT),
}
RECONSTRUCTED_RECORDS: dict[int, tuple[int, ...]] = {
    9: (RECORD_SERVO_MAP,)  # ServoSample fin_deg
}


def needed_ids(sources: Iterable[int]) -> list[int]:
    """Calibration record ids the given stream sources need, sorted"""
    ids: set[int] = set()
    for source in sources:
        ids.update(SENSOR_RECORDS.get(source, ()))
        ids.update(RECONSTRUCTED_RECORDS.get(source, ()))
    return sorted(ids)


# --- Record payloads (packed, little-endian, no padding) ---


@dataclass(frozen=True)
class Axes:
    """calibration::Axes: bias Vec3 and scale Mat3 (row-major, 9 floats)"""

    bias: tuple
    scale: tuple


@dataclass(frozen=True)
class Drift:
    """calibration::Drift: linear bias vs temperature"""

    reference_c: float
    slope_per_c: tuple


@dataclass(frozen=True)
class GyroThermal:
    bias: tuple
    drift: Drift


@dataclass(frozen=True)
class BatteryCalibration:
    """calibration::Battery: Vbat = gain * pin volts + offset_v"""

    gain: float
    offset_v: float


_SERVO_MAP_POINTS = 17  # calibration::ServoMap::kPoints


@dataclass(frozen=True)
class ServoMap:
    """potentiometer fraction vs servo angle in degrees, bidirectional"""

    angle_deg: tuple  # servo angles at the kPoints curve points
    midline: tuple
    half_width: tuple
    direction_deadband: float
    fin_per_servo_deg: float  # fin degrees per servo degree through the linkage
    fin_offset_deg: float  # fin degrees at zero servo degrees


_SERVO_POSITION_AT_MIN_PULSE = 180.0  # servo::kPositionAtMinPulse

UNITY_SERVO_MAP = ServoMap(
    tuple(i / (_SERVO_MAP_POINTS - 1) * _SERVO_POSITION_AT_MIN_PULSE for i in range(_SERVO_MAP_POINTS)),
    tuple(i / (_SERVO_MAP_POINTS - 1) for i in range(_SERVO_MAP_POINTS)),
    (0.0,) * _SERVO_MAP_POINTS,
    0.02,  # calibration::ServoMap::direction_deadband default
    1.0,  # calibration::ServoMap::fin_per_servo_deg default
    0.0,  # calibration::ServoMap::fin_offset_deg default
)


def _vec3(data: bytes, offset: int) -> tuple:
    return struct.unpack_from("<3f", data, offset)


def _mat3(data: bytes, offset: int) -> tuple:
    return tuple(tuple(struct.unpack_from("<3f", data, offset + 4 * row)) for row in range(3))


def _parse_accel(data: bytes) -> Axes:
    return Axes(_vec3(data, 0), _mat3(data, 12))


def _parse_gyro_thermal(data: bytes) -> GyroThermal:
    return GyroThermal(_vec3(data, 0), Drift(struct.unpack_from("<f", data, 12)[0], _vec3(data, 16)))


def _parse_gyro_scale(data: bytes) -> tuple:
    return _mat3(data, 0)


def _parse_battery(data: bytes) -> BatteryCalibration:
    gain, offset_v = struct.unpack_from("<2f", data, 0)
    return BatteryCalibration(gain, offset_v)


def _parse_servo_map(data: bytes) -> ServoMap:
    values = struct.unpack_from(f"<{3 * _SERVO_MAP_POINTS + 3}f", data, 0)
    points = _SERVO_MAP_POINTS
    return ServoMap(
        values[:points],
        values[points : 2 * points],
        values[2 * points : 3 * points],
        values[-3],
        values[-2],
        values[-1],
    )


def _parse_matrix(data: bytes) -> tuple:
    return _mat3(data, 0)


@dataclass(frozen=True)
class RecordSpec:
    name: str
    version: int
    size: int
    parse: Any


# Sizes follow the packed structs in sensor_calibration.h: Vec3 is 12 B, Mat3 is 36 B, Drift is 16 B
RECORD_SPECS: dict[int, RecordSpec] = {
    RECORD_ACCEL: RecordSpec("Accel", 1, 48, _parse_accel),
    RECORD_GYRO_THERMAL: RecordSpec("GyroThermal", 1, 28, _parse_gyro_thermal),
    RECORD_GYRO_SCALE: RecordSpec("GyroScale", 1, 36, _parse_gyro_scale),
    RECORD_FIELD: RecordSpec("Field", 1, 48, _parse_accel),
    RECORD_BATTERY: RecordSpec("Battery", 1, 8, _parse_battery),
    RECORD_IMU_ALIGNMENT: RecordSpec("ImuAlignment", 1, 36, _parse_matrix),
    RECORD_FIELD_ALIGNMENT: RecordSpec("FieldAlignment", 1, 36, _parse_matrix),
    RECORD_SERVO_MAP: RecordSpec("ServoMap", 2, 4 * (3 * _SERVO_MAP_POINTS + 3), _parse_servo_map),
    RECORD_SERVO_CURRENT_ZERO: RecordSpec("ServoCurrentZero", 1, 4, lambda d: struct.unpack_from("<f", d, 0)[0]),
    RECORD_SERVO_DEFAULT: RecordSpec("ServoDefault", 1, 4, lambda d: struct.unpack_from("<f", d, 0)[0]),
}


# --- Application helpers, mirroring calibration:: and the driver corrections ---


def mat3_mul(matrix: tuple, vector: tuple) -> tuple:
    """Row-major Mat3 times Vec3"""
    return tuple(
        sum(matrix[row][col] * vector[col] for col in range(3)) for row in range(3)
    )


def correct_axes(axes: Axes, raw: tuple) -> tuple:
    """calibration::correct(): scale * (raw - bias)"""
    return mat3_mul(axes.scale, tuple(r - b for r, b in zip(raw, axes.bias)))


def drift_at(drift: Drift, temperature_c: float) -> tuple:
    """calibration::driftAt(): slope_per_c * (temperature_c - reference_c)"""
    return tuple(s * (temperature_c - drift.reference_c) for s in drift.slope_per_c)


# half_width is signed, so the sides of one curve point bracket its midline
_RISING_SIDE = -1.0  # calibration::servoAngle kRisingSide
_FALLING_SIDE = 1.0  # calibration::servoAngle kFallingSide


def _curve_at(servo_map: ServoMap, point: int, side: float) -> float:
    """Potentiometer fraction at a point"""
    return servo_map.midline[point] + side * servo_map.half_width[point]


def _span_of(servo_map: ServoMap, fraction: float, side: float) -> int:
    """Get nearest span (first point provided)"""
    points = len(servo_map.angle_deg)
    # The potentiometer can run either way against the angle
    ascending = _curve_at(servo_map, points - 1, side) >= _curve_at(servo_map, 0, side)

    point = 0
    while point < points - 2:
        nxt = _curve_at(servo_map, point + 1, side)
        if (fraction <= nxt) if ascending else (fraction >= nxt):
            break
        point += 1
    return point


def _position_in(servo_map: ServoMap, point: int, fraction: float, side: float) -> float:
    """0 to 1. 0 if the span has no width"""
    start = _curve_at(servo_map, point, side)
    width = _curve_at(servo_map, point + 1, side) - start
    if width == 0.0:
        return 0.0
    position = (fraction - start) / width
    if position < 0.0:
        return 0.0
    return 1.0 if position > 1.0 else position


def servo_angle(servo_map: ServoMap, fraction: float, rising: bool) -> float:
    """calibration::servoAngle(): servo angle in degrees for a feedback fraction on one side of the hysteresis"""
    side = _RISING_SIDE if rising else _FALLING_SIDE
    point = _span_of(servo_map, fraction, side)
    position = _position_in(servo_map, point, fraction, side)
    return servo_map.angle_deg[point] + position * (servo_map.angle_deg[point + 1] - servo_map.angle_deg[point])


# --- The cache ---


class CorrectionCache:
    """Calibration records, keyed by record id, holding (version, source, value).

    store() parses and CRC-verifies a config.get response; get() only returns
    values whose version matches this decoder and whose source is measured or
    unity. Decoding reads the cache synchronously and never blocks on a fetch.
    """

    def __init__(self) -> None:
        self._records: dict[int, tuple[int, int, Any]] = {}
        self.generation = 0  # moves on every clear(), so an older fetch can be told apart

    def store(self, record_id: int, response: bytes) -> bool:
        """Parse one config.get response and cache it if usable.

        Returns False for a CRC mismatch, an unknown or wrong-version record,
        a wrong length, or a source that leaves the record nominal (missing,
        stale)."""
        # Whatever was cached is out of date, usable answer or not
        self._records.pop(record_id, None)
        if len(response) < 10:
            return False
        rid, version, source, length, crc = struct.unpack_from("<HBBHI", response, 0)
        if rid != record_id:
            log.warning("config.get answered record %d, asked for %d", rid, record_id)
            return False
        data = response[10 : 10 + length]
        if len(data) != length:
            return False
        # config::RecordHeader is 12 B (id, version, source, bytes, reserved,
        # crc) with crc zeroed; the wire header omits reserved
        header = struct.pack("<HBBHHI", rid, version, source, length, 0, 0)
        if (zlib.crc32(header + data) & 0xFFFFFFFF) != crc:
            log.warning("Calibration record %d failed its CRC; staying nominal", record_id)
            return False
        return self.store_figures(record_id, version, source, data)

    def store_figures(self, record_id: int, version: int, source: int, data: bytes) -> bool:
        """Cache one record's figures. False, dropping any cached one, if it is unusable"""
        self._records.pop(record_id, None)
        length = len(data)
        spec = RECORD_SPECS.get(record_id)
        if spec is None or version != spec.version or length != spec.size:
            log.warning(
                "Calibration record %d version %d or length %d does not match this decoder",
                record_id, version, length,
            )
            return False
        if source not in USABLE_SOURCES:
            return False  # missing or stale: nominal units only
        self._records[record_id] = (version, source, spec.parse(data))
        log.info("Calibration record %d (%s) v%d cached", record_id, spec.name, version)
        return True

    def get(self, record_id: int) -> Optional[Any]:
        entry = self._records.get(record_id)
        if entry is None:
            return None
        version, _source, value = entry
        spec = RECORD_SPECS.get(record_id)
        if spec is not None and version != spec.version:
            return None
        return value

    def complete(self, record_ids: Iterable[int]) -> bool:
        """Every listed record is cached and applicable"""
        return all(self.get(record_id) is not None for record_id in record_ids)

    def clear(self) -> None:
        self._records.clear()
        self.generation += 1


class FinAngle:
    """Reconstructs fin angles from logged servo feedback fractions"""

    def __init__(self, servo_map: ServoMap) -> None:
        self.servo_map = servo_map
        # Rising until travel has moved through one band the other way
        self.rising = True
        # Fraction travel was last confirmed at
        self.anchor: Optional[float] = None

    def update(self, fraction: float) -> float:
        if self.anchor is None:
            self.anchor = fraction
        deadband = self.servo_map.direction_deadband
        movement = fraction - self.anchor
        if movement >= deadband:
            self.rising = True
            self.anchor = fraction
        elif movement <= -deadband:
            self.rising = False
            self.anchor = fraction
        angle = servo_angle(self.servo_map, fraction, self.rising) * self.servo_map.fin_per_servo_deg
        return angle + self.servo_map.fin_offset_deg


# --- Applying corrections to decoded records ---


def apply(records: list[dict[str, Any]], cache: CorrectionCache) -> None:
    """Apply layer-2 corrections to decoded records in place.

    A record whose corrections are not fully cached stays at its nominal
    layer-1 values."""
    for record in records:
        record_type = record["type"]
        if record_type == 4:  # MagSample
            if cache.complete(SENSOR_RECORDS[4]):
                axes = cache.get(RECORD_FIELD)
                align = cache.get(RECORD_FIELD_ALIGNMENT)
                tesla = [ut * 1e-6 for ut in record["field_ut"]]
                corrected = mat3_mul(align, correct_axes(axes, tesla))
                record["field_ut"] = [t * 1e6 for t in corrected]
        elif record_type == 8:  # BatterySample
            battery = cache.get(RECORD_BATTERY)
            if battery is not None:
                # Layer 1 used the nominal divider gain (VSENSE_GAIN, offset 0),
                # so the pin volts come back exactly; Vbat = gain * pin + offset
                pin = (record["voltage_v"] - VSENSE_OFFSET_V) / VSENSE_GAIN
                record["voltage_v"] = battery.gain * pin + battery.offset_v
                pin_avg = (record["average_voltage_v"] - VSENSE_OFFSET_V) / VSENSE_GAIN
                record["average_voltage_v"] = battery.gain * pin_avg + battery.offset_v
        elif record_type == 9:  # ServoSample
            zero_a = cache.get(RECORD_SERVO_CURRENT_ZERO)
            if zero_a is not None:
                # Servo::reading: subtract the no-current zero, clamp >= 0
                record["current_a"] = max(0.0, record["current_a"] - zero_a)
        elif record_type == 10:  # ImuIncrement
            if cache.complete(SENSOR_RECORDS[10]):
                accel_corr = cache.get(RECORD_ACCEL)
                thermal = cache.get(RECORD_GYRO_THERMAL)
                gyro_scale = cache.get(RECORD_GYRO_SCALE)
                align = cache.get(RECORD_IMU_ALIGNMENT)
                accel = mat3_mul(align, correct_axes(accel_corr, tuple(record["accel_mps2"])))
                temp_c = record["temp_c"]
                bias = tuple(b + d for b, d in zip(thermal.bias, drift_at(thermal.drift, temp_c)))
                gyro = mat3_mul(
                    align, mat3_mul(gyro_scale, tuple(g - b for g, b in zip(record["gyro_rps"], bias)))
                )
                record["accel_mps2"] = list(accel)
                record["gyro_rps"] = list(gyro)


def uncalibrated_types(records: list[dict[str, Any]], cache: CorrectionCache) -> list[int]:
    """Correctable record types in the frame that are left at nominal units"""
    return sorted(
        record_type
        for record_type in {r["type"] for r in records}
        if record_type in SENSOR_RECORDS and not cache.complete(SENSOR_RECORDS[record_type])
    )


def frame_calibrated(records: list[dict[str, Any]], cache: CorrectionCache) -> bool:
    """The WS message's calibrated badge.

    True when every correctable record in the frame had all of its
    corrections applied; a frame with only uncorrectable types (baro, GPS,
    PPS, time fit) is vacuously calibrated. No records at all is False."""
    if not records:
        return False
    return all(
        cache.complete(SENSOR_RECORDS[record_type])
        for record_type in {r["type"] for r in records}
        if record_type in SENSOR_RECORDS
    )
