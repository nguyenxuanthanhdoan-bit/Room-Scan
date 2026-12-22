"""Local AutoRoDe studio: import, reconstruct and preview before changing a design."""
import asyncio
from contextlib import asynccontextmanager
import subprocess
import os
from pathlib import Path
import shutil
import sys
import tempfile
import uuid
from typing import Annotated

from fastapi import APIRouter, File, Form, HTTPException, UploadFile
from fastapi.responses import FileResponse, RedirectResponse
from pydantic import BaseModel, Field, ValidationError

from .sample_names import SAMPLE_TITLES
from .jobs import JOB_ID, ROOMSCAN, atomic_json, file_hash, now, read_json

OUTPUT = Path(os.getenv("ROOMSCAN_STUDIO_ROOT", ROOMSCAN / "outputs/T009/studio")).resolve()
ENGINE = ROOMSCAN / "engine/t008"


def available_samples():
    root = ROOMSCAN / "outputs/T008"
    return {p.stem: SAMPLE_TITLES.get(p.stem, "ARKitScenes")
            for p in sorted(root.glob("*.zip"))
            if p.is_file() and p.stem.isascii() and p.stem.isdecimal()
            }


ARTIFACTS = {
    "mesh": "mesh/surface_mesh.ply", "structure": "structure/room_structure.json",
    "shell": "structure/room_shell.obj", "outline": "structure/preview_room_structure.png",
    "scene": "objects/scene.json", "details": "objects/scene_extra.json",
    "plan": "objects/topdown.png", "boxes": "objects/detections_2d.jpg",
    "detections": "objects/detections_2d.json", "filter": "mesh/mesh.json",
    "mesh_before_reflection": "mesh/surface_mesh_before_reflection.ply",
    "reflection_report": "mesh/reflection_report.json",
}
TOOLS = {"notebook": ENGINE / "T008-Colab-single.ipynb",
         "engine": ROOMSCAN / "outputs/T009/t009-engine.zip"}

Coord = Annotated[float, Field(ge=-10000, le=10000)]


class RoomScope(BaseModel):
    run_id: str = Field(min_length=1, max_length=150)
    room_index: int = Field(ge=0, le=1000)
    outline_xy: list[tuple[Coord, Coord]] = Field(min_length=3, max_length=256)
    open_edges: list[Annotated[int, Field(ge=0)]] = Field(max_length=256)
    height_m: float = Field(gt=0, le=20)


def directory(run_id):
    if not JOB_ID.fullmatch(run_id) or not (OUTPUT / run_id / "request.json").is_file():
        raise HTTPException(404, "Không tìm thấy lượt dựng.")
    return OUTPUT / run_id


def summary(folder, full=True):
    req = read_json(folder / "request.json")
    value = read_json(folder / "progress.json")
    value.update(id=folder.name, mode=req["mode"], title=req["title"], created=req["created"],
                 clean=req["clean"], job_id=req.get("job_id"))
    if full:
        value["files"] = {key: f"/api/studio/runs/{folder.name}/files/{key}"
                          for key, name in ARTIFACTS.items() if (folder / name).is_file()
                          and value["stage"] == "done"}
        if "reflection_filter" not in value and (folder / ARTIFACTS["reflection_report"]).is_file():
            value["reflection_filter"] = read_json(folder / ARTIFACTS["reflection_report"])
    else:
        value.pop("room", None)
    return value


def failed(folder, message):
    atomic_json(folder / "progress.json", dict(stage="failed", error=message))


async def save_upload(upload, dest, suffix, limit):
    if not upload or not (upload.filename or "").lower().endswith(suffix):
        raise HTTPException(422, "Hãy chọn đúng file " + suffix)
    size = 0
    with dest.open("xb") as out:
        while data := await upload.read(1024 * 1024):
            size += len(data)
            if size > limit:
                raise HTTPException(413, f"File vượt {limit // 1_000_000} MB.")
            out.write(data)
    if not size:
        raise HTTPException(422, "File rỗng.")


async def execute(folder, gate):
    async with gate:
        proc = None
        try:
            with (folder / "run.log").open("wb") as log:
                proc = await asyncio.create_subprocess_exec(
                    sys.executable, "-u", str(ENGINE / "studio_worker.py"), str(folder),
                    stdout=log, stderr=log, cwd=ROOMSCAN)
                code = await asyncio.wait_for(proc.wait(), timeout=2700)
            if code and read_json(folder / "progress.json")["stage"] != "failed":
                failed(folder, f"Tiến trình dừng với mã {code}. Xem run.log của lượt dựng.")
        except (asyncio.TimeoutError, asyncio.CancelledError):
            if proc and proc.returncode is None:
                proc.kill()
                await proc.wait()
            failed(folder, "Hết thời gian hoặc máy chủ đã dừng.")
        except Exception as exc:
            failed(folder, str(exc)[:280])


def install(app, manager):
    from formacad.app import main as design
    router = APIRouter()
    tasks = set()
    uploading = 0
    gate = asyncio.Lock()
    base_lifespan = app.router.lifespan_context

    @asynccontextmanager
    async def lifespan(application):
        async with base_lifespan(application), design.lifespan(design.app):
            OUTPUT.mkdir(parents=True, exist_ok=True)
            for run in OUTPUT.glob("*/progress.json"):
                if JOB_ID.fullmatch(run.parent.name) and read_json(run)["stage"] not in ("done", "failed"):
                    failed(run.parent, "Lượt dựng đã bị gián đoạn. Hãy chạy lại.")
            runtime = Path(os.environ["AUTORODE_ROOT"]) / "runs"
            binary = runtime / "ollama/ollama"
            ollama = None
            if binary.is_file() and os.environ.get("OLLAMA_URL") == "http://127.0.0.1:11439":
                with (runtime / "ollama.log").open("ab") as log:
                    ollama = subprocess.Popen([str(binary), "serve"], stdout=log, stderr=log,
                                              env=dict(os.environ, OLLAMA_HOST="127.0.0.1:11439"))
            try:
                yield
            finally:
                for task in list(tasks):
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
                if ollama and ollama.poll() is None:
                    ollama.terminate()
                    try:
                        ollama.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        ollama.kill()
                        ollama.wait()

    app.router.lifespan_context = lifespan

    def has_local_mapanything():
        auto_root = os.environ.get("AUTORODE_ROOT")
        if not auto_root:
            return False
        snapshots = Path(auto_root) / "runs/hf/hub/models--facebook--map-anything-apache/snapshots"
        return next(snapshots.glob("*/model.safetensors"), None) is not None

    @router.get("/api/studio/runs")
    def history():
        runs = [summary(p.parent, False) for p in OUTPUT.glob("*/request.json")
                if JOB_ID.fullmatch(p.parent.name) and (p.parent / "progress.json").exists()]
        return {"runs": sorted(runs, key=lambda item: item["created"], reverse=True),
                "samples": available_samples(),
                "local_mapanything": has_local_mapanything()}

    @router.get("/api/studio/runs/{run_id}")
    def get_run(run_id: str):
        return summary(directory(run_id))

    @router.post("/api/studio/runs/{run_id}/project-room")
    async def project_room(run_id: str, scope: str = Form(...), retained: UploadFile | None = File(None)):
        run = directory(run_id)
        if summary(run)["stage"] != "done":
            raise HTTPException(409, "Chờ dựng xong trước khi chọn phòng.")
        try:
            request = RoomScope.model_validate_json(scope)
        except ValidationError as exc:
            raise HTTPException(422, "Biên hoặc chiều cao phòng chưa hợp lệ.") from exc
        async with gate:
            with tempfile.TemporaryDirectory(dir=OUTPUT, prefix=".projection-") as name:
                work = Path(name)
                atomic_json(work / "scope.json", request.model_dump())
                if request.room_index:
                    await save_upload(retained, work / "retained.bin", ".bin", 10_000_000)
                proc = await asyncio.create_subprocess_exec(
                    sys.executable, str(ENGINE / "project_room.py"), str(run), name, cwd=ROOMSCAN)
                try:
                    code = await asyncio.wait_for(proc.wait(), timeout=300)
                except (asyncio.TimeoutError, asyncio.CancelledError) as exc:
                    if proc.returncode is None:
                        proc.kill()
                        await proc.wait()
                    if isinstance(exc, asyncio.CancelledError):
                        raise
                    raise HTTPException(504, "Hết thời gian chiếu đồ đạc.") from exc
                if code:
                    raise HTTPException(422, "Không chiếu được dữ liệu của phòng. Kiểm tra lại lượt quét.")
                result = read_json(work / "result.json")
                if "error" in result:
                    raise HTTPException(422, result["error"])
                return result

    @router.get("/api/studio/runs/{run_id}/files/{key}")
    def result_file(run_id: str, key: str):
        folder = directory(run_id)
        if key not in summary(folder)["files"]:
            raise HTTPException(404, "Lượt này chưa có tệp tương ứng.")
        path = folder / ARTIFACTS[key]
        return FileResponse(path, filename=path.name, content_disposition_type="inline",
                            headers={"X-Content-Type-Options": "nosniff"})

    @router.get("/api/studio/tools/{key}")
    def tools(key: str):
        if key not in TOOLS or not TOOLS[key].is_file():
            raise HTTPException(404, "Thiếu tệp Colab.")
        return FileResponse(TOOLS[key], filename=TOOLS[key].name)

    @router.get("/api/v1/jobs/{job_id}/formacad")
    def preview(job_id: str):
        if manager.get(job_id)["status"] != "SUCCEEDED":
            raise HTTPException(409, "Chờ dựng mô hình xong.")
        return RedirectResponse(f"/scan/?roomscan_job={job_id}", status_code=303)

    @router.post("/api/studio/runs", status_code=202)
    async def start(mode: str = Form(...), source: str = Form(""), clean: str = Form("clean"),
                    depth_mode: str = Form("mapanything"),
                    reflection_filter: bool = Form(True),
                    redetect: bool = Form(False), views: int = Form(12, ge=3, le=40),
                    scan: UploadFile | None = File(None), predictions: UploadFile | None = File(None)):
        if mode not in ("sample", "phone", "job", "ply") or clean not in ("baseline", "edges", "clean"):
            raise HTTPException(422, "Kiểu đầu vào hoặc bộ lọc không hợp lệ.")
        if depth_mode not in ("mapanything", "stereo", "colab"):
            raise HTTPException(422, "Chế độ tính độ sâu không hợp lệ.")
        if mode == "phone":
            if predictions is not None:
                depth_mode = "colab"
            elif depth_mode == "colab":
                raise HTTPException(422, "Hãy tải kèm ZIP dự đoán Colab hoặc chọn MapAnything trên Mac / Stereo.")
        nonlocal uploading
        if len(tasks) + uploading >= 3:
            raise HTTPException(429, "Hàng đợi đã đầy. Hãy chờ một lượt hoàn thành.")
        folder = OUTPUT / uuid.uuid4().hex
        folder.mkdir()
        cfg = dict(mode=mode, source=source, clean=clean, depth_mode=depth_mode, reflection_filter=reflection_filter, redetect=redetect, views=views, created=now())
        uploading += 1
        try:
            if mode == "sample":
                samples = available_samples()
                if source not in samples:
                    raise HTTPException(404, "Không tìm thấy mẫu RGB + Pose.")
                cfg["title"] = samples[source] + " · " + source
                cfg["depth_mode"] = "mapanything" if has_local_mapanything() else "stereo"
                roi = ROOMSCAN / "outputs/T006/runs" / source
                region = next(roi.glob("roi_*_config.json"), None)
                cfg["roi"] = read_json(region) if region else None
            elif mode == "job":
                job = manager.get(source)
                mesh, _ = manager.artifact(source, "mesh_ply")
                structure_path, _ = manager.artifact(source, "room_structure")
                package = manager.settings.package_root / job["source_id"]
                job_dir = manager.settings.job_root / source
                original = read_json(job_dir / "job.json")
                if not original.get("input_manifest_sha256") or file_hash(package / "manifest.json") != original["input_manifest_sha256"]:
                    raise HTTPException(409, "Dữ liệu quét gốc đã thay đổi. Hãy dựng lại.")
                title = SAMPLE_TITLES.get(job["source_id"], job["source_id"])
                cfg.update(job_id=source, source=job["source_id"], package=str(package),
                           manifest_hash=original["input_manifest_sha256"],
                           title=f'{title} · {job["region_id"]}',
                           roi=read_json(job_dir / "roi.json") if (job_dir / "roi.json").exists() else None)
                shutil.copyfile(mesh, folder / "job.ply")
                (folder / "structure").mkdir()
                shutil.copyfile(structure_path, folder / ARTIFACTS["structure"])
                for key in ("room_shell_obj", "preview_structure"):
                    if key in job["result"]["artifacts"]:
                        path, _ = manager.artifact(source, key)
                        shutil.copyfile(path, folder / "structure" / path.name)
                for key, art_key in (("mesh_before_reflection_ply", "mesh_before_reflection"), ("reflection_report", "reflection_report")):
                    if key in job["result"]["artifacts"]:
                        (folder / "mesh").mkdir(exist_ok=True)
                        path, _ = manager.artifact(source, key)
                        shutil.copyfile(path, folder / ARTIFACTS[art_key])
            elif mode == "phone":
                await save_upload(scan, folder / "scan.zip", ".zip", 800_000_000)
                if predictions:
                    await save_upload(predictions, folder / "predictions.zip", ".zip", 1_500_000_000)
                cfg.update(title=Path(scan.filename).stem[:95], source="iphone")
            else:
                await save_upload(scan, folder / "upload.ply", ".ply", 100_000_000)
                cfg.update(title=Path(scan.filename).stem[:95], source="mesh_" + folder.name[:10])
            atomic_json(folder / "request.json", cfg)
            atomic_json(folder / "progress.json", {"stage": "queued"})
        except BaseException:
            shutil.rmtree(folder, ignore_errors=True)
            raise
        finally:
            uploading -= 1
        task = asyncio.create_task(execute(folder, gate))
        tasks.add(task)
        task.add_done_callback(tasks.discard)
        return summary(folder)

    app.include_router(router)
    app.mount("/", design.app, name="formacad")
