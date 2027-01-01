"""Flight log decoder: raw flash pages to runs of samples and events.

Mirrors Core/Storage/log_store.h: 256 B pages, each a PageHeader then whole records. A record is its type byte, its u16 id, an i32 tick offset from the page's base_ticks, then its packet
"""

import struct
import zlib
from dataclasses import dataclass, field
from typing import Any, Optional

from . import catalogue, corrections, derived
from .protocol import CHARGE_NAMES, DEVICE_STATUS_NAMES, ENTRY_CAUSE_NAMES, FSM_STATE_NAMES

PAGE_BYTES = 256
_PAGE_HEADER = struct.Struct("<QIHH")  # base_ticks, crc, used, dropped
_RECORD_HEADER = struct.Struct("<BHi")  # type, id, tick offset

SESSION = 1
DEVICE_CHANGE = 2
IMU_SAMPLE = 3
IMU_INCREMENT = 10
STATE_ENTRY = 11
PYRO_EVENT = 12
CALIBRATION_CHUNK = 13
CALIBRATION_RUN = 14

# hardware::Subsystem, Core/Drivers/hardware.h
SUBSYSTEM_NAMES = {
    0x11: "clock", 0x12: "i2c", 0x13: "spi", 0x14: "adc",
    0x21: "imu", 0x22: "mag", 0x23: "barometer", 0x24: "gps",
    0x31: "voltage_sense",
    0x41: "flash", 0x42: "sd_card",
    0x51: "servo", 0x52: "pyro", 0x53: "radio",
}


def _axes(prefix: str, unit: str = "") -> list[str]:
    return [f"{prefix}_{axis}{unit}" for axis in "xyz"]


@dataclass(frozen=True)
class Sensor:
    """Column layout of one sensor's samples"""

    name: str
    raw: tuple[str, ...]  # stored integers, in record order after the record's own id
    si: tuple[tuple[str, int], ...]  # (catalogue field, axes), 0 for a scalar
    corrected: tuple[str, ...] = ()  # the si fields that calibration changes


_IMU_RAW = tuple(_axes("accel") + _axes("gyro") + ["temperature"])
_IMU_SI = (("accel_mps2", 3), ("gyro_rps", 3), ("temp_c", 0))

SENSORS: dict[int, Sensor] = {
    IMU_SAMPLE: Sensor("imu_sample", _IMU_RAW, _IMU_SI, ("accel_mps2", "gyro_rps")),
    4: Sensor("mag", tuple(_axes("field")), (("field_ut", 3),), ("field_ut",)),
    5: Sensor("baro", ("pressure", "temperature"), (("pressure_pa", 0), ("temperature_c", 0))),
    6: Sensor(
        "gps",
        ("epoch_ticks", "itow_ms", "latitude", "longitude", "height_msl", "velocity_north", "velocity_east", "velocity_down",
         "horizontal_accuracy", "vertical_accuracy", "time_accuracy_ns", "satellites", "fix_type"),
        (("latitude_deg", 0), ("longitude_deg", 0), ("height_m", 0), ("velocity_north_mps", 0), ("velocity_east_mps", 0),
         ("velocity_down_mps", 0), ("horizontal_accuracy_m", 0), ("vertical_accuracy_m", 0), ("satellites", 0), ("fix_type", 0)),
    ),
    7: Sensor("pps", ("itow_ms", "accuracy_ns"), (("itow_ms", 0), ("accuracy_ns", 0))),
    8: Sensor(
        "battery", ("voltage_counts", "average_voltage_counts"), (("voltage_v", 0), ("average_voltage_v", 0)),
        ("voltage_v", "average_voltage_v"),
    ),
    9: Sensor("servo", ("motor_current_counts", "feedback_counts"), (("current_a", 0), ("feedback", 0)), ("current_a",)),
    IMU_INCREMENT: Sensor("imu", _IMU_RAW, _IMU_SI, ("accel_mps2", "gyro_rps")),
    15: Sensor("time_fit", ("valid", "edges", "rate_ppm", "residual_ns"), (("valid", 0), ("edges", 0), ("rate_ppm", 0), ("residual_ns", 0))),
    16: Sensor("fin_command", ("angle_deg",), (("angle_deg", 0),)),
}


@dataclass
class Table:
    """One sensor's samples: each row is (ticks, *values) matching columns"""

    columns: list[str]
    rows: list[tuple]


@dataclass
class Run:
    """Everything from one Session record to the next"""

    catalogue_hash: Optional[int] = None
    commit: Optional[int] = None
    dirty: bool = False
    error: Optional[str] = None  # why the run is refused
    tables: dict[str, Table] = field(default_factory=dict)
    events: list[tuple[int, str, str]] = field(default_factory=list)  # ticks, kind, detail
    start_ticks: int = 0
    end_ticks: int = 0


@dataclass
class Log:
    runs: list[Run]
    skipped_pages: int


def _records(data: bytes):
    """Yield (type, ticks, payload, page dropped count) in page order, and None for each skipped page"""
    for at in range(0, len(data), PAGE_BYTES):
        page = data[at : at + PAGE_BYTES]
        # Erased pages are unwritten space, not damage
        if page.count(0xFF) == len(page):
            continue
        if len(page) < PAGE_BYTES:
            yield None
            continue
        base_ticks, crc, used, dropped = _PAGE_HEADER.unpack_from(page)
        if used > PAGE_BYTES - _PAGE_HEADER.size or zlib.crc32(page[:8] + bytes(4) + page[12:]) != crc:
            yield None
            continue
        pos = _PAGE_HEADER.size
        end = pos + used
        if dropped:
            yield (None, base_ticks, dropped.to_bytes(2, "little"))
        while pos + _RECORD_HEADER.size <= end:
            record_type, _id, offset = _RECORD_HEADER.unpack_from(page, pos)
            pos += _RECORD_HEADER.size
            size = catalogue.payload_size(record_type)
            if size == 0 or pos + size > end:
                break
            yield (record_type, base_ticks + offset, page[pos : pos + size])
            pos += size


def _sample(record_type: int, payload: bytes) -> tuple[list, dict[str, Any]]:
    """(raw values, nominal SI fields) of one sensor record"""
    unpacked = struct.unpack(catalogue.RECORDS[record_type].fmt, payload)
    if record_type == IMU_SAMPLE:
        # One sample is a sum of one, where an increment is a sum of several
        scaled = (unpacked[0], *(value * catalogue.IMU_INCREMENT_SAMPLES for value in unpacked[1:]))
        return list(unpacked[1:]), catalogue.to_si(IMU_INCREMENT, scaled)
    if record_type == 6:
        # The record id sits after epoch_ticks
        return [unpacked[0], *unpacked[2:]], catalogue.to_si(record_type, unpacked)
    if record_type == 15:  # TimeFit carries no id
        return list(unpacked), catalogue.to_si(record_type, unpacked)
    return list(unpacked[1:]), catalogue.to_si(record_type, unpacked)


def _flatten(fields: dict[str, Any], spec: tuple[tuple[str, int], ...]) -> list:
    out: list = []
    for name, axes in spec:
        if axes:
            out.extend(fields[name])
        else:
            out.append(fields[name])
    return out


def _column_names(spec: tuple[tuple[str, int], ...], suffix: str = "") -> list[str]:
    out = []
    for name, axes in spec:
        if axes:
            stem, unit = name.rsplit("_", 1)
            out.extend(f"{stem}_{axis}_{unit}{suffix}" for axis in "xyz")
        else:
            out.append(name + suffix)
    return out


def _calibration(chunks: list[bytes]) -> corrections.CorrectionCache:
    """The run's own calibration records, reassembled from their chunks"""
    figures: dict[int, bytearray] = {}
    covered: dict[int, set[int]] = {}
    meta: dict[int, tuple[int, int, int]] = {}
    for payload in chunks:
        record, version, source, offset, record_bytes, data = struct.unpack(catalogue.RECORDS[CALIBRATION_CHUNK].fmt, payload)
        if offset == 0 or record not in figures or len(figures[record]) != record_bytes:
            figures[record] = bytearray(record_bytes)
            covered[record] = set()
        take = max(0, min(len(data), record_bytes - offset))
        figures[record][offset : offset + take] = data[:take]
        covered[record].update(range(offset, offset + take))
        meta[record] = (version, source, record_bytes)
    cache = corrections.CorrectionCache()
    for record, (version, source, record_bytes) in meta.items():
        # A record with a chunk missing stays nominal
        if len(covered[record]) == record_bytes and source in corrections.USABLE_SOURCES:
            cache.store_figures(record, version, source, bytes(figures[record]))
    return cache


def _needs(record_type: int) -> tuple[int, ...]:
    """Calibration record ids for a sensor record type"""
    return corrections.SENSOR_RECORDS.get(IMU_INCREMENT if record_type == IMU_SAMPLE else record_type, ())


def _event(record_type: int, payload: bytes) -> Optional[tuple[str, str]]:
    if record_type == DEVICE_CHANGE:
        subsystem, status = payload
        return "device", f"{SUBSYSTEM_NAMES.get(subsystem, subsystem)}: {DEVICE_STATUS_NAMES.get(status, status)}"
    if record_type == STATE_ENTRY:
        state, previous, cause, code = payload
        return "state", (
            f"{FSM_STATE_NAMES.get(previous, previous)} -> {FSM_STATE_NAMES.get(state, state)} "
            f"({ENTRY_CAUSE_NAMES.get(cause, cause)}, code {code})"
        )
    if record_type == PYRO_EVENT:
        kind, charge = payload
        if kind != 0:
            return "pyro", "reset"
        return "pyro", f"fired {CHARGE_NAMES[charge] if charge < len(CHARGE_NAMES) else charge}"
    if record_type == CALIBRATION_RUN:
        gx, gy, gz, gyro_c, pressure, temperature, supplied = struct.unpack(catalogue.RECORDS[CALIBRATION_RUN].fmt, payload)
        return "pad_run", (
            f"gyro zero [{gx:.6g}, {gy:.6g}, {gz:.6g}] rad/s at {gyro_c:.2f} C, pad {pressure:.0f} Pa, "
            f"{temperature:.2f} C ({'supplied' if supplied else 'barometer'})"
        )
    return None


def _build(run: Run, records: list[tuple[int, int, bytes]]) -> Run:
    """Fill a run's tables and events from its records"""
    if run.catalogue_hash is None:
        run.error = "No session record, so the layout of these records is unknown"
    elif run.catalogue_hash != catalogue.CATALOGUE_HASH:
        run.error = (
            f"Written by commit {run.commit:08x} with record catalogue {run.catalogue_hash:08x}; "
            f"this ground station decodes {catalogue.CATALOGUE_HASH:08x}"
        )
    if run.error or not records:
        return run

    records.sort(key=lambda item: item[1])
    run.start_ticks, run.end_ticks = records[0][1], records[-1][1]
    cache = _calibration([payload for kind, _, payload in records if kind == CALIBRATION_CHUNK])

    servo_map = cache.get(corrections.RECORD_SERVO_MAP)
    fin_angle = corrections.FinAngle(servo_map) if servo_map is not None else None
    filters = derived.DerivedFilters()

    for record_type, ticks, payload in records:
        sensor = SENSORS.get(record_type)
        if record_type is None:
            run.events.append((ticks, "dropped", f"{int.from_bytes(payload, 'little')} records dropped"))
        elif sensor is not None:
            raw, si = _sample(record_type, payload)
            table = run.tables.get(sensor.name)
            corrected_spec = tuple(item for item in sensor.si if item[0] in sensor.corrected)
            servo = record_type == 9  # Only include it on this specific table
            if table is None:
                columns = [*(f"raw_{name}" for name in sensor.raw), *_column_names(sensor.si), *_column_names(corrected_spec, "_cal")]
                if servo:
                    columns.append("fin_deg")
                table = run.tables[sensor.name] = Table(columns, [])
            values = [*raw, *_flatten(si, sensor.si)]
            source_type = IMU_INCREMENT if record_type == IMU_SAMPLE else record_type
            # A decoded-shaped record for the derived filters below, corrected in place when the calibration is complete
            record = {**si, "type": source_type, "t_us": ticks / catalogue.TICKS_PER_US}
            needed = _needs(record_type)
            if needed:
                if cache.complete(needed):
                    corrections.apply([record], cache)
                    values.extend(_flatten(record, corrected_spec))
                else:
                    values.extend([None] * len(_column_names(corrected_spec)))
            if servo:
                fin_deg = fin_angle.update(si["feedback"]) if fin_angle is not None else None
                record["fin_deg"] = fin_deg
                values.append(fin_deg)
            table.rows.append((ticks, *values))
            # ImuSample rows join the type-10 tables because they carry the same channels as an increment
            for window, field_averages in filters.feed(record).items():
                name = f"derived_{source_type}_{window}s"
                derived_table = run.tables.get(name)
                if derived_table is None:
                    derived_table = run.tables[name] = Table(list(field_averages), [])
                derived_table.rows.append((ticks, *(field_averages[col] for col in derived_table.columns)))
        else:
            event = _event(record_type, payload)
            if event is not None:
                run.events.append((ticks, *event))
    return run


def decode(data: bytes) -> Log:
    """Decode a log. A run starts at each Session record, in page order"""
    runs: list[Run] = []
    skipped = 0
    run = Run()
    records: list[tuple] = []
    for item in _records(data):
        if item is None:
            skipped += 1
            continue
        record_type, ticks, payload = item
        if record_type == SESSION:
            # A dropped-record marker alone does not make a run
            if run.catalogue_hash is not None or any(kind is not None for kind, _, _ in records):
                runs.append(_build(run, records))
            catalogue_hash, commit, dirty = struct.unpack(catalogue.RECORDS[SESSION].fmt, payload)
            run, records = Run(catalogue_hash, commit, bool(dirty)), []
        records.append(item)
    if records:
        runs.append(_build(run, records))
    return Log(runs, skipped)
