import asyncio
import json
import logging
from pathlib import Path
from typing import Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from ..device.flashing import FlashManager
from .download import DownloadJob
from .link_manager import LinkManager
from .log_routes import register_log_routes
from .routes import register_routes

log = logging.getLogger(__name__)


def create_app(static_dir: Optional[Path] = None) -> FastAPI:
    app = FastAPI(title="Yoyo ground station", docs_url="/api/docs")
    manager = LinkManager()
    app.state.link = manager
    flasher = FlashManager()
    # Held while ports are opened, so a listing never collides with another or with a job starting
    probing = asyncio.Lock()

    job = DownloadJob(manager, Path(__file__).resolve().parents[2] / "logs")
    manager.on_bulk = job.on_bulk
    app.state.download = job

    register_routes(app, manager, flasher, probing, job)
    register_log_routes(app, job)

    # --- WebSocket event stream ---

    @app.websocket("/ws")
    async def websocket(ws: WebSocket) -> None:
        await ws.accept()
        manager.ws_add(ws)
        await ws.send_text(json.dumps({"kind": "link", **manager.state}))
        try:
            while True:
                # The frontend sends nothing on this channel
                await ws.receive_text()
        except WebSocketDisconnect:
            pass
        except Exception:
            log.debug("WebSocket error", exc_info=True)
        finally:
            manager.ws_remove(ws)

    # --- static frontend ---

    build_dir = (
        static_dir
        if static_dir is not None
        else Path(__file__).resolve().parent.parent / "webui" / "build"
    )
    if build_dir.is_dir():
        app.mount("/", StaticFiles(directory=str(build_dir), html=True), name="webui")
        log.info("Serving the built frontend from %s", build_dir)
    else:
        log.info("Built frontend not found at %s", build_dir)

    return app
