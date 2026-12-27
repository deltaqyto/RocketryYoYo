"""REST endpoints for the flight log: download job, stored files, decoded runs and export"""

import asyncio
import re
import time
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Request, Response
from fastapi.responses import FileResponse

from ..wire import export, flightlog
from .download import DownloadJob

MAX_UPLOAD_BYTES = 64 * 1024 * 1024
TICKS_PER_SECOND = export.TICKS_PER_SECOND


def register_log_routes(app: FastAPI, job: DownloadJob) -> None:
    directory = job.directory
    decoded: dict[str, flightlog.Log] = {}  # The last file decoded, kept so that switching runs does not decode it again

    def path_of(file_id: str) -> Path:
        path = directory / f"{file_id}.DMP"
        if not re.fullmatch(r"[A-Za-z0-9_-]+", file_id) or not path.is_file():
            raise HTTPException(404, "no such log file")
        return path

    async def load(file_id: str) -> flightlog.Log:
        path = path_of(file_id)
        if file_id not in decoded:
            data = await asyncio.to_thread(path.read_bytes)
            result = await asyncio.to_thread(flightlog.decode, data)
            decoded.clear()
            decoded[file_id] = result
        return decoded[file_id]

    def summary(file_id: str, log: flightlog.Log) -> dict[str, Any]:
        return {
            "file_id": file_id,
            "skipped_pages": log.skipped_pages,
            "runs": [
                {
                    "commit": None if run.commit is None else f"{run.commit:08x}",
                    "dirty": run.dirty,
                    "error": run.error,
                    "duration_s": (run.end_ticks - run.start_ticks) / TICKS_PER_SECOND,
                    "samples": sum(len(table.rows) for table in run.tables.values()),
                }
                for run in log.runs
            ],
        }

    @app.post("/api/log/download")
    async def download_start() -> dict[str, Any]:
        return await job.start()

    @app.get("/api/log/download")
    async def download_state() -> dict[str, Any]:
        return job.snapshot()

    @app.delete("/api/log/download")
    async def download_cancel() -> dict[str, Any]:
        return await job.cancel()

    @app.get("/api/log/files")
    async def files() -> list[str]:
        if not directory.is_dir():
            return []
        found = sorted(directory.glob("*.DMP"), key=lambda path: path.stat().st_mtime, reverse=True)
        return [path.stem for path in found]

    @app.post("/api/log/files")
    async def upload(request: Request) -> dict[str, Any]:
        data = await request.body()
        if not data or len(data) > MAX_UPLOAD_BYTES:
            raise HTTPException(400, f"a log is between 1 B and {MAX_UPLOAD_BYTES} B")
        directory.mkdir(parents=True, exist_ok=True)
        file_id = f"upload_{time.strftime('%Y%m%d_%H%M%S')}"
        await asyncio.to_thread((directory / f"{file_id}.DMP").write_bytes, data)
        decoded.pop(file_id, None)
        return summary(file_id, await load(file_id))

    @app.get("/api/log/files/{file_id}")
    async def raw(file_id: str) -> FileResponse:
        return FileResponse(path_of(file_id), media_type="application/octet-stream", filename=f"{file_id}.DMP")

    @app.get("/api/log/files/{file_id}/summary")
    async def runs(file_id: str) -> dict[str, Any]:
        return summary(file_id, await load(file_id))

    @app.get("/api/log/files/{file_id}/runs/{number}")
    async def run_data(file_id: str, number: int) -> dict[str, Any]:
        log = await load(file_id)
        if not 1 <= number <= len(log.runs):
            raise HTTPException(404, "no such run")
        run = log.runs[number - 1]
        if run.error:
            raise HTTPException(409, run.error)

        def build() -> dict[str, Any]:
            tables = {}
            for name, table in run.tables.items():
                # Columns, as the plots read one series at a time. The raw counts stay in the export
                keep = [index for index, column in enumerate(table.columns) if not column.startswith("raw_")]
                tables[name] = {
                    "time_s": [(row[0] - run.start_ticks) / TICKS_PER_SECOND for row in table.rows],
                    "columns": {table.columns[index]: [row[index + 1] for row in table.rows] for index in keep},
                }
            events = [
                {"time_s": (ticks - run.start_ticks) / TICKS_PER_SECOND, "kind": kind, "detail": detail}
                for ticks, kind, detail in run.events
            ]
            return {"tables": tables, "events": events}

        return await asyncio.to_thread(build)

    @app.get("/api/log/files/{file_id}/export")
    async def export_csv(file_id: str) -> Response:
        data = await asyncio.to_thread(export.export_zip, await load(file_id))
        return Response(
            data,
            media_type="application/zip",
            headers={"Content-Disposition": f'attachment; filename="{file_id}.zip"'},
        )
