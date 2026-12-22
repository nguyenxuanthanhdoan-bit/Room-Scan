"""Loopback RoomScan demo API. Run with one uvicorn worker."""
from contextlib import asynccontextmanager
import os

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field

from .jobs import CommandFactory, JobError, JobManager, Settings


class JobRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    source_id: str = Field(min_length=1, max_length=80, pattern=r"^[A-Za-z0-9_-]+$")
    region_id: str = Field(default="full", min_length=1, max_length=80, pattern=r"^[A-Za-z0-9_-]+$")
    reflection_filter: bool = True


def create_app(settings: Settings | None = None, command_factory: CommandFactory | None = None):
    config = settings or Settings.from_env()
    manager = JobManager(config, command_factory)

    @asynccontextmanager
    async def lifespan(app):
        manager.start()
        try:
            yield
        finally:
            manager.close()

    app = FastAPI(title="RoomScan local reconstruction", version="0.2.0", lifespan=lifespan)
    app.state.manager = manager

    @app.exception_handler(JobError)
    async def handle_job_error(request: Request, error: JobError):
        return JSONResponse(status_code=error.status, content={"error": {"code": error.code, "message": error.message}})

    @app.get("/health")
    def health():
        return {"status": "ok", "service": "roomscan-backend"}

    @app.get("/api/v1/sources")
    def sources():
        return {"sources": manager.sources()}

    @app.post("/api/v1/jobs", status_code=202)
    def create_job(body: JobRequest):
        return manager.create(body.source_id, body.region_id, reflection_filter=body.reflection_filter)

    @app.get("/api/v1/jobs")
    def list_jobs():
        return {"jobs": manager.list()}

    @app.get("/api/v1/jobs/{job_id}")
    def get_job(job_id: str):
        return manager.get(job_id)

    @app.get("/api/v1/jobs/{job_id}/artifacts/{key}")
    def get_artifact(job_id: str, key: str):
        path, metadata = manager.artifact(job_id, key)
        return FileResponse(path, media_type=metadata["media_type"], filename=metadata["filename"],
                            headers={"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"})

    @app.post("/api/v1/scans/upload")
    @app.get("/api/v1/scans/{scan_id}/result")
    def legacy_unsupported(scan_id: str | None = None):
        raise HTTPException(status_code=410, detail="Luồng video RGB cũ chưa được hỗ trợ. Hãy chọn gói quét RGB-D từ danh sách nguồn.")

    if (config.web_dist / "assets").is_dir():
        app.mount("/assets", StaticFiles(directory=config.web_dist / "assets"), name="web-assets")

    @app.get("/")
    def index(view: str = ""):
        if view in ("design", "editor", "studio") and os.environ.get("AUTORODE_ROOT"):
            from formacad.app.main import web_entry
            return web_entry(view)
        index_path = config.web_dist / "index.html"
        if not index_path.is_file():
            raise HTTPException(status_code=503, detail="Chưa build giao diện. Chạy npm ci && npm run build trong web/.")
        if os.environ.get("AUTORODE_ROOT"):
            html = index_path.read_text(encoding="utf-8").replace("<html ", '<html data-studio="true" ', 1)
            return HTMLResponse(html, headers={"Cache-Control": "no-store"})
        return FileResponse(index_path, headers={"Cache-Control": "no-store"})

    if os.environ.get("AUTORODE_ROOT"):
        from .studio import install
        install(app, manager)
    return app


app = create_app()
