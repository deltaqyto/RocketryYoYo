"""CSV export of a decoded flight log"""

import csv
import heapq
import io
import zipfile
from itertools import groupby

from .flightlog import Log, Run

TICKS_PER_SECOND = 12_000_000


def _time(ticks: int) -> str:
    return f"{ticks / TICKS_PER_SECOND:.7f}"


def _csv(header: list[str], rows) -> str:
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)
    return out.getvalue()


def sensor_csv(run: Run, name: str) -> str:
    table = run.tables[name]
    return _csv(["time_s", *table.columns], ([_time(row[0]), *row[1:]] for row in table.rows))


def unified_csv(run: Run) -> str:
    names = sorted(run.tables)
    header = ["time_s", "updated"]
    offsets = {}
    width = 0
    for name in names:
        offsets[name] = width
        width += len(run.tables[name].columns)
        header.extend(f"{name}.{column}" for column in run.tables[name].columns)

    def stream(name: str):
        for row in run.tables[name].rows:
            yield row[0], name, row[1:]

    def rows():
        held = [None] * width
        for ticks, group in groupby(heapq.merge(*(stream(name) for name in names), key=lambda item: item[0]), key=lambda item: item[0]):
            updated = []
            for _, name, values in group:
                held[offsets[name] : offsets[name] + len(values)] = values
                updated.append(name)
            yield [_time(ticks), " ".join(updated), *held]

    return _csv(header, rows())


def events_csv(run: Run) -> str:
    return _csv(["time_s", "kind", "detail"], ([_time(ticks), kind, detail] for ticks, kind, detail in run.events))


def export_zip(log: Log) -> bytes:
    """Export with 1 folder per run"""
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as archive:
        for number, run in enumerate(log.runs, start=1):
            folder = f"run_{number}"
            if run.error:
                archive.writestr(f"{folder}/failed.txt", run.error + "\n")
                continue
            for name in sorted(run.tables):
                archive.writestr(f"{folder}/{name}.csv", sensor_csv(run, name))
            archive.writestr(f"{folder}/unified.csv", unified_csv(run))
            archive.writestr(f"{folder}/events.csv", events_csv(run))
    return out.getvalue()
