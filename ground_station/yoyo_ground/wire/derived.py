"""Ground-station derived datastreams"""

import math
from collections import deque
from typing import Any

# The moving-average spans, in seconds
WINDOWS_S = (1, 5, 15)

# Record bookkeeping that is not a measured channel
_META_KEYS = frozenset({"type", "t_ticks", "t_us"})


def _axis_names(name: str) -> list[str]:
    """The three per-axis names of a vector channel: accel_mps2 becomes accel_x_mps2, accel_y_mps2 and accel_z_mps2"""
    stem, unit = name.rsplit("_", 1)
    return [f"{stem}_{axis}_{unit}" for axis in "xyz"]


def _channels(record: dict[str, Any]) -> list[tuple[str, float]]:
    """(field name, value) pairs of a decoded record: meta keys and booleans dropped, vectors expanded one entry per axis"""
    out: list[tuple[str, float]] = []
    for key, value in record.items():
        if key in _META_KEYS or isinstance(value, bool):
            continue
        if isinstance(value, (list, tuple)):
            out.extend((name, float(item)) for name, item in zip(_axis_names(key), value))
        elif isinstance(value, (int, float)):
            out.append((key, float(value)))
    return out


class _Average:
    """Field samples within a window + running sum"""

    def __init__(self) -> None:
        self.samples: deque[tuple[float, float]] = deque()
        self.total = 0.0

    def add(self, t_us: float, value: float, window_s: int) -> None:
        # Eviction against the fed timestamp keeps a gap from stretching the window
        cutoff = t_us - window_s * 1_000_000
        while self.samples and self.samples[0][0] < cutoff:
            self.total -= self.samples.popleft()[1]
        self.samples.append((t_us, value))
        self.total += value

    def average(self) -> float | None:
        return self.total / len(self.samples) if self.samples else None


class DerivedFilters:
    """Windowed moving averages over decoded records, kept per (record type, field name, window)."""

    def __init__(self) -> None:
        self._buffers: dict[tuple[int, str, int], _Average] = {}

    def reset(self) -> None:
        """Drop all buffered samples"""
        self._buffers.clear()

    def feed(self, record: dict[str, Any]) -> dict[int, dict[str, float | None]]:
        """Feed one decoded record and return {window_s: {field name: average}} for every window"""
        source = record["type"]
        t_us = record["t_us"]
        windows: dict[int, dict[str, float | None]] = {window: {} for window in WINDOWS_S}
        for name, value in _channels(record):
            if not math.isfinite(value):
                # A bad reading stays out of the buffers so it cannot drag an average away
                for window in WINDOWS_S:
                    windows[window][name] = None
                continue
            for window in WINDOWS_S:
                average = self._buffers.setdefault((source, name, window), _Average())
                average.add(t_us, value, window)
                result = average.average()
                windows[window][name] = result if result is not None and math.isfinite(result) else None
        return windows

    def process(self, records: list[dict[str, Any]]) -> list[dict[str, Any]]:
        """Feed a frame's records, then one entry per (record type, window) present in it:

            {"source": int, "window_s": int, "t_us": float, "values": {field name: float or None}}
        """
        latest: dict[int, tuple[dict[int, dict[str, float | None]], float]] = {}
        for record in records:
            latest[record["type"]] = (self.feed(record), record["t_us"])
        return [
            {"source": source, "window_s": window, "t_us": t_us, "values": averages[window]}
                for source, (averages, t_us) in latest.items()
                for window in WINDOWS_S
        ]
