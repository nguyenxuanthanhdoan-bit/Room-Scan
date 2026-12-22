"""Disk-backed, single-worker reconstruction jobs for the loopback demo."""
from __future__ import annotations

import copy
from dataclasses import dataclass
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time
import traceback
from typing import Callable
import uuid

import jsonschema

from .sample_names import SAMPLE_TITLES

ROOMSCAN = Path(__file__).resolve().parents[2]
IDENTIFIER = re.compile(r"^[A-Za-z0-9_-]{1,80}$")
JOB_ID = re.compile(r"^[a-f0-9]{32}$")
STAGES = {"VALIDATING", "RECONSTRUCTING", "EXTRACTING_STRUCTURE", "EXPORTING"}
ARTIFACT_KEYS = {
    "mesh_ply", "room_structure", "mesh_manifest", "validator_report",
    "preview_structure", "preview_roi", "preview_mesh", "room_shell_obj",
    "mesh_before_reflection_ply", "reflection_report",
}


def now() -> str:
    return datetime.now(timezone.utc).isoformat()


def read_json(path: Path):
    def invalid(value):
        raise ValueError(f"Non-finite JSON constant: {value}")
    return json.loads(path.read_text(encoding="utf-8"), parse_constant=invalid)


def atomic_json(path: Path, value) -> None:
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    os.replace(temporary, path)


def file_hash(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def finite(value) -> bool:
    if isinstance(value, float):
        return math.isfinite(value)
    if isinstance(value, dict):
        return all(finite(item) for item in value.values())
    if isinstance(value, list):
        return all(finite(item) for item in value)
    return True


@dataclass(frozen=True)
class Settings:
    package_root: Path = ROOMSCAN / "outputs/T006/packages"
    job_root: Path = ROOMSCAN / "outputs/T007/jobs"
    regions_config: Path = ROOMSCAN / "backend/demo_regions.json"
    timeout_seconds: float = 300.0
    queue_limit: int = 3
    web_dist: Path = ROOMSCAN / "web/dist"
    python_executable: str = sys.executable

    def __post_init__(self):
        for key in ("package_root", "job_root", "regions_config", "web_dist"):
            object.__setattr__(self, key, Path(getattr(self, key)).expanduser().resolve())
        if not math.isfinite(self.timeout_seconds) or self.timeout_seconds <= 0:
            raise ValueError("timeout_seconds must be finite and positive")
        if not isinstance(self.queue_limit, int) or self.queue_limit < 1:
            raise ValueError("queue_limit must be positive")
        if self.job_root == self.package_root or self.job_root.is_relative_to(self.package_root):
            raise ValueError("job_root must not overwrite the package root")

    @classmethod
    def from_env(cls):
        return cls(
            package_root=Path(os.getenv("ROOMSCAN_PACKAGE_ROOT", str(cls.package_root))),
            job_root=Path(os.getenv("ROOMSCAN_JOB_ROOT", str(cls.job_root))),
            regions_config=Path(os.getenv("ROOMSCAN_REGIONS_CONFIG", str(cls.regions_config))),
            timeout_seconds=float(os.getenv("ROOMSCAN_JOB_TIMEOUT_SECONDS", "300")),
            queue_limit=int(os.getenv("ROOMSCAN_QUEUE_LIMIT", "3")),
            web_dist=Path(os.getenv("ROOMSCAN_WEB_DIST", str(cls.web_dist))),
            python_executable=os.getenv("ROOMSCAN_PYTHON", sys.executable),
        )


class JobError(Exception):
    def __init__(self, status: int, code: str, message: str):
        self.status, self.code, self.message = status, code, message
        super().__init__(message)


# Only tests inject another worker command. Requests and environment cannot set it.
CommandFactory = Callable[[dict, Path, Path, Path | None], list[str]]


class JobManager:
    def __init__(self, settings: Settings, command_factory: CommandFactory | None = None):
        self.settings = settings
        self.command_factory = command_factory or self._worker_command
        self._condition = threading.Condition(threading.RLock())
        self._jobs: dict[str, dict] = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._process: subprocess.Popen | None = None
        self._lock_file = None
        self._regions = self._load_regions()

    def _load_regions(self):
        path = self.settings.regions_config
        if not path.exists():
            return {}
        data = read_json(path)
        if not isinstance(data, dict):
            raise ValueError("Regions config must be an object keyed by source ID")
        result = {}
        for source_id, values in data.items():
            if not IDENTIFIER.fullmatch(source_id) or not isinstance(values, list):
                raise ValueError("Invalid regions config")
            result[source_id] = {}
            for item in values:
                region_id = item.get("id", "")
                if not IDENTIFIER.fullmatch(region_id) or region_id == "full":
                    raise ValueError("Invalid region ID")
                if region_id in result[source_id]:
                    raise ValueError("Duplicate region ID")
                config = Path(item["config"])
                if not config.is_absolute():
                    config = path.parent / config
                roi = read_json(config.resolve())
                self._validate_roi(roi)
                result[source_id][region_id] = {"name": str(item["name"]), "roi": roi}
        return result

    @staticmethod
    def _validate_roi(roi):
        if not isinstance(roi, dict) or roi.get("mode") != "axis_aligned_box":
            raise ValueError("Only explicit axis_aligned_box ROI is supported")
        bounds = roi.get("bounds", {})
        for axis in "xyz":
            if axis == "z" and not any(f"z_{suffix}" in bounds for suffix in ("min", "max")):
                continue
            lower, upper = bounds.get(f"{axis}_min"), bounds.get(f"{axis}_max")
            if any(not isinstance(v, (float, int)) or isinstance(v, bool) or not math.isfinite(v) for v in (lower, upper)) or lower >= upper:
                raise ValueError("ROI bounds must be finite and increasing")

    def _package(self, source_id: str) -> Path:
        if not isinstance(source_id, str) or not IDENTIFIER.fullmatch(source_id):
            raise JobError(404, "SOURCE_NOT_FOUND", "Không tìm thấy lượt quét.")
        candidate = self.settings.package_root / source_id
        resolved = candidate.resolve()
        manifest = candidate / "manifest.json"
        if candidate.is_symlink() or not resolved.is_relative_to(self.settings.package_root) or not candidate.is_dir() or not manifest.is_file() or not manifest.resolve().is_relative_to(resolved):
            raise JobError(404, "SOURCE_NOT_FOUND", "Không tìm thấy lượt quét.")
        return resolved

    def sources(self):
        result = []
        if not self.settings.package_root.is_dir():
            return result
        for path in sorted(self.settings.package_root.iterdir()):
            try:
                package = self._package(path.name)
                manifest = read_json(package / "manifest.json")
                frames = manifest.get("frames", [])
                if not isinstance(frames, list):
                    continue
                regions = [{"id": "full", "name": "Toàn bộ lượt quét"}]
                regions.extend({"id": key, "name": value["name"]} for key, value in self._regions.get(path.name, {}).items())
                result.append({"id": path.name, "name": SAMPLE_TITLES.get(path.name, f"Lượt quét {path.name}"), "frames": len(frames), "regions": regions})
            except (JobError, ValueError, OSError, TypeError, AttributeError):
                continue
        return result

    def start(self):
        self.settings.job_root.mkdir(parents=True, exist_ok=True)
        lock = (self.settings.job_root / ".worker.lock").open("a+")
        deadline = time.monotonic() + 2
        while True:
            try:
                fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except OSError as error:
                if time.monotonic() >= deadline:
                    lock.close()
                    raise RuntimeError("This job root is already owned by another RoomScan server or worker") from error
                time.sleep(.05)
        self._lock_file = lock
        try:
            with self._condition:
                for directory in self.settings.job_root.iterdir():
                    if not JOB_ID.fullmatch(directory.name) or directory.is_symlink() or not directory.is_dir():
                        continue
                    try:
                        job = read_json(directory / "job.json")
                        if job.get("id") != directory.name:
                            continue
                        if job.get("status") in ("QUEUED", "RUNNING"):
                            job.update(status="FAILED", stage="FAILED", result=None,
                                       error={"code": "INTERRUPTED", "message": "Lần xử lý bị gián đoạn khi máy chủ dừng. Hãy tạo lần xử lý mới."}, updated_at=now())
                            atomic_json(directory / "job.json", job)
                        self._jobs[job["id"]] = job
                    except (OSError, ValueError, TypeError, AttributeError):
                        continue
            self._thread = threading.Thread(target=self._work_loop, name="roomscan-worker", daemon=True)
            self._thread.start()
        except Exception:
            self._release_lock()
            raise

    def _release_lock(self):
        if self._lock_file:
            # Closing only this descriptor preserves leases inherited by a guard
            # or engine. Explicit LOCK_UN would prematurely unlock all of them.
            self._lock_file.close()
            self._lock_file = None

    @staticmethod
    def _terminate(process):
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=6)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=3)

    def close(self):
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        # The worker owns the guard. Its Event.wait wakes immediately on stop.
        # Terminating here as well can race the worker's poll/wait and cause it
        # to classify an intentional interruption as an engine or worker error.
        if self._thread:
            self._thread.join(timeout=10)
            if self._thread.is_alive():
                raise RuntimeError("Worker did not stop; retaining exclusive job-root lock")
        with self._condition:
            for job in self._jobs.values():
                if job["status"] in ("QUEUED", "RUNNING"):
                    self._change(job, status="FAILED", stage="FAILED", result=None,
                                 error={"code": "INTERRUPTED", "message": "Lần xử lý bị gián đoạn khi máy chủ dừng. Hãy tạo lần xử lý mới."})
        self._release_lock()

    def _directory(self, job_id: str):
        if not JOB_ID.fullmatch(job_id):
            raise JobError(404, "JOB_NOT_FOUND", "Không tìm thấy lần xử lý.")
        path = self.settings.job_root / job_id
        if path.is_symlink() or not path.resolve().is_relative_to(self.settings.job_root):
            raise JobError(404, "JOB_NOT_FOUND", "Không tìm thấy lần xử lý.")
        return path

    def _change(self, job, **updates):
        job.update(updates, updated_at=now())
        atomic_json(self._directory(job["id"]) / "job.json", job)

    def create(self, source_id: str, region_id: str = "full", reflection_filter: bool = True):
        package = self._package(source_id)
        roi = None
        if region_id != "full":
            region = self._regions.get(source_id, {}).get(region_id)
            if not region:
                raise JobError(422, "REGION_NOT_FOUND", "Vùng xử lý không thuộc lượt quét đã chọn.")
            roi = region["roi"]
        with self._condition:
            if self._stop.is_set() or self._thread is None:
                raise JobError(503, "WORKER_UNAVAILABLE", "Bộ xử lý chưa sẵn sàng.")
            if sum(j["status"] == "QUEUED" for j in self._jobs.values()) >= self.settings.queue_limit:
                raise JobError(429, "QUEUE_FULL", "Hàng đợi đã đầy. Hãy thử lại sau.")
            job_id = uuid.uuid4().hex
            directory = self._directory(job_id)
            directory.mkdir(exist_ok=False)
            if roi is not None:
                atomic_json(directory / "roi.json", roi)
            job = {"id": job_id, "status": "QUEUED", "stage": "QUEUED",
                   "source_id": source_id, "region_id": region_id,
                   "reflection_filter": bool(reflection_filter),
                   "created_at": now(), "updated_at": now(), "error": None, "result": None,
                   "input_manifest_sha256": file_hash(package / "manifest.json")}
            atomic_json(directory / "job.json", job)
            self._jobs[job_id] = job
            self._condition.notify_all()
            return self._public(job)

    def _public(self, job):
        result = copy.deepcopy(job)
        result.pop("input_manifest_sha256", None)
        return result

    def get(self, job_id):
        self._directory(job_id)
        with self._condition:
            if job_id not in self._jobs:
                raise JobError(404, "JOB_NOT_FOUND", "Không tìm thấy lần xử lý.")
            return self._public(self._jobs[job_id])

    def list(self):
        with self._condition:
            return [self._public(job) for job in sorted(self._jobs.values(), key=lambda j: j["created_at"], reverse=True)]

    def _worker_command(self, job, package, output, roi):
        command = [self.settings.python_executable, str(ROOMSCAN / "engine/scripts/run_reconstruction.py"),
                   "--package-dir", str(package), "--output-dir", str(output),
                   "--scene-id", job["source_id"], "--run-id", job["id"]]
        if not job.get("reflection_filter", True):
            command.append("--no-reflection-filter")
        if roi is not None:
            command.extend(["--roi-config", str(roi)])
        return command

    def _work_loop(self):
        while not self._stop.is_set():
            with self._condition:
                pending = next((j for j in self._jobs.values() if j["status"] == "QUEUED"), None)
                if pending is None:
                    self._condition.wait(timeout=0.5)
                    continue
                self._change(pending, status="RUNNING", stage="VALIDATING")
            try:
                self._run_one(pending)
            except Exception:
                directory = self._directory(pending["id"])
                with (directory / "worker.log").open("a", encoding="utf-8") as stream:
                    traceback.print_exc(file=stream)
                with self._condition:
                    self._change(pending, status="FAILED", stage="FAILED", result=None,
                                 error={"code": "WORKER_ERROR", "message": "Xử lý không thành công. Kiểm tra log của lần xử lý."})

    def _run_one(self, job):
        directory = self._directory(job["id"])
        output = directory / "output"
        output.mkdir(exist_ok=False)
        package = self._package(job["source_id"])
        if file_hash(package / "manifest.json") != job["input_manifest_sha256"]:
            raise ValueError("Input manifest changed while queued")
        roi = directory / "roi.json" if (directory / "roi.json").is_file() else None
        command = self.command_factory(job, package, output, roi)
        env = os.environ.copy()
        env.setdefault("MPLCONFIGDIR", str(self.settings.job_root / ".matplotlib"))
        env["PYTHONUNBUFFERED"] = "1"
        failure = None
        read_fd, write_fd = os.pipe()
        process = None
        try:
            lease_fd = self._lock_file.fileno()
            guarded = [self.settings.python_executable, str(ROOMSCAN / "backend/app/worker_guard.py"),
                       "--parent-fd", str(read_fd), "--lease-fd", str(lease_fd),
                       "--timeout", str(self.settings.timeout_seconds), "--", *command]
            with (directory / "worker.log").open("w", encoding="utf-8") as log:
                with self._condition:
                    if self._stop.is_set():
                        self._change(job, status="FAILED", stage="FAILED", error={"code": "INTERRUPTED", "message": "Lần xử lý bị gián đoạn."})
                        return
                    try:
                        process = subprocess.Popen(guarded, cwd=ROOMSCAN, stdout=log, stderr=subprocess.STDOUT,
                                                   env=env, start_new_session=True, pass_fds=(read_fd, lease_fd))
                    finally:
                        os.close(read_fd)
                        read_fd = None
                    self._process = process
                started = time.monotonic()
                while process.poll() is None:
                    if self._stop.is_set():
                        failure = ("INTERRUPTED", "Lần xử lý bị gián đoạn khi máy chủ dừng.")
                        self._terminate(process)
                        break
                    if time.monotonic() - started > self.settings.timeout_seconds:
                        failure = ("TIMEOUT", "Lần xử lý vượt quá thời gian cho phép. Hãy thử vùng quét nhỏ hơn.")
                        self._terminate(process)
                        break
                    try:
                        progress = read_json(output / "progress.json")
                        stage = progress.get("stage")
                        if stage in STAGES:
                            with self._condition:
                                if stage != job["stage"]:
                                    self._change(job, stage=stage)
                    except (OSError, ValueError, TypeError, AttributeError):
                        pass
                    self._stop.wait(0.1)
                if failure is None and process.returncode == 124:
                    failure = ("TIMEOUT", "Lần xử lý vượt quá thời gian cho phép. Hãy thử vùng quét nhỏ hơn.")
                if failure is None and process.returncode == 125:
                    failure = ("INTERRUPTED", "Lần xử lý bị gián đoạn.")
                if failure is None and process.returncode != 0:
                    failure = ("ENGINE_FAILED", "Dữ liệu quét không hợp lệ hoặc engine xử lý thất bại. Xem log để biết chi tiết.")
                    messages = {
                        "INVALID_PACKAGE": "Gói quét không hợp lệ. Kiểm tra dữ liệu và báo cáo validator của lần xử lý.",
                        "CAPABILITY_UNSUPPORTED": "Gói quét thiếu ảnh RGB, độ sâu hoặc tư thế camera mà bộ dựng hiện tại yêu cầu.",
                        "INVALID_ROI": "Vùng xử lý không hợp lệ. Hãy chọn lại vùng quét đã cấu hình.",
                        "INVALID_PARAMETERS": "Tham số xử lý không hợp lệ. Kiểm tra cấu hình của máy chủ.",
                        "INVALID_OUTPUT": "Kết quả dựng chưa hợp lệ. Lần xử lý này không được đánh dấu thành công.",
                    }
                    try:
                        code = read_json(output / "error.json").get("code")
                        if code in messages:
                            failure = (code, messages[code])
                    except (OSError, ValueError, TypeError, AttributeError):
                        pass
                result = None
                if failure is None:
                    try:
                        result = self._verify_result(job)
                    except Exception:
                        traceback.print_exc(file=log)
                        failure = ("INVALID_RESULT", "Engine chưa tạo đủ kết quả hợp lệ; lần xử lý không được đánh dấu thành công.")
                with self._condition:
                    if failure:
                        self._change(job, status="FAILED", stage="FAILED", result=None,
                                     error={"code": failure[0], "message": failure[1]})
                    else:
                        self._change(job, status="SUCCEEDED", stage="DONE", result=result, error=None)
        finally:
            try:
                if read_fd is not None:
                    os.close(read_fd)
            finally:
                try:
                    # EOF lets the guard reap its engine even if the wait loop
                    # or _terminate() raised before normal shutdown completed.
                    os.close(write_fd)
                finally:
                    try:
                        if process is not None:
                            try:
                                process.wait(timeout=6)
                            except subprocess.TimeoutExpired:
                                self._terminate(process)
                    except Exception:
                        # Do not start queued work if cleanup could not establish
                        # that the previous guard has exited. Its lock lease also
                        # protects a subsequent server from racing that engine.
                        self._stop.set()
                        raise
                    finally:
                        with self._condition:
                            self._process = None

    def _artifact_path(self, job_id: str, relative: str) -> Path:
        output = self._directory(job_id) / "output"
        path = Path(relative)
        if path.is_absolute() or ".." in path.parts or not path.parts:
            raise ValueError("Artifact path must be relative within output")
        resolved = (output / path).resolve()
        if not output.resolve().is_relative_to(self._directory(job_id)) or not resolved.is_relative_to(output.resolve()) or not resolved.is_file():
            raise ValueError("Artifact missing or outside job output")
        return resolved

    def _verify_result(self, job):
        manifest_path = self._artifact_path(job["id"], "result_manifest.json")
        manifest = read_json(manifest_path)
        if not finite(manifest) or manifest.get("status") != "SUCCEEDED" or manifest.get("geometry_status") not in {"COMPLETE", "PARTIAL", "INSUFFICIENT_EVIDENCE"}:
            raise ValueError("Invalid result manifest status")
        if manifest.get("run_id") != job["id"] or manifest.get("scene_id") != job["source_id"] or manifest.get("source", {}).get("manifest_sha256") != job["input_manifest_sha256"]:
            raise ValueError("Result manifest does not belong to this job/input")
        artifacts = manifest.get("artifacts", {})
        if not isinstance(artifacts, dict) or not {"mesh_ply", "room_structure", "mesh_manifest", "validator_report"}.issubset(artifacts) or not set(artifacts).issubset(ARTIFACT_KEYS):
            raise ValueError("Missing or unexpected artifacts")
        public = {}
        for key, item in artifacts.items():
            path = self._artifact_path(job["id"], item["path"])
            if path.stat().st_size <= 0 or path.stat().st_size != item["bytes"] or file_hash(path) != item["sha256"]:
                raise ValueError("Artifact size or checksum mismatch")
            public[key] = {"url": f"/api/v1/jobs/{job['id']}/artifacts/{key}", "filename": path.name,
                           "bytes": item["bytes"], "sha256": item["sha256"], "media_type": str(item["media_type"])}
        structure = read_json(self._artifact_path(job["id"], artifacts["room_structure"]["path"]))
        jsonschema.validate(structure, read_json(ROOMSCAN / "contracts/room_structure.v1.json"))
        if not finite(structure) or structure["status"] != manifest["geometry_status"] or structure["dimensions"] != manifest.get("dimensions"):
            raise ValueError("Structure and manifest disagree")
        for key in ("mesh_manifest", "validator_report"):
            if not finite(read_json(self._artifact_path(job["id"], artifacts[key]["path"]))):
                raise ValueError("Non-finite artifact JSON")
        validation = read_json(self._artifact_path(job["id"], artifacts["validator_report"]["path"]))
        if not validation.get("valid") or not validation.get("pipeline_compatible"):
            raise ValueError("Validator did not accept the package")
        shell = structure["exports"]["room_shell_obj"]
        if bool(shell) != ("room_shell_obj" in artifacts):
            raise ValueError("Shell availability mismatch")
        if "room_shell_obj" in artifacts and (not structure["footprint"]["is_closed"] or not structure["footprint"]["is_valid_polygon"] or structure["floor"]["status"] != "observed"):
            raise ValueError("Unsupported closed shell")
        if structure["footprint"]["unknown_gaps"] and structure["footprint"]["is_closed"]:
            raise ValueError("Unknown gaps cannot have a closed footprint")
        if any(structure[name]["status"] == "unknown" for name in ("floor", "ceiling")) and any(structure["dimensions"][name] is not None for name in ("room_height_m", "room_volume_m3")):
            raise ValueError("Unknown surfaces cannot produce room height or volume")
        public["result_manifest"] = {"url": f"/api/v1/jobs/{job['id']}/artifacts/result_manifest",
                                     "filename": manifest_path.name, "bytes": manifest_path.stat().st_size,
                                     "sha256": file_hash(manifest_path), "media_type": "application/json"}
        return {
            "geometry_status": manifest["geometry_status"],
            "dimensions": structure["dimensions"],
            "reflection_filter": manifest.get("reflection_filter"),
            "artifacts": public,
        }

    def artifact(self, job_id: str, key: str):
        job = self.get(job_id)
        if job["status"] != "SUCCEEDED" or not job["result"] or key not in job["result"]["artifacts"]:
            raise JobError(404, "ARTIFACT_NOT_FOUND", "Kết quả này chưa có file tương ứng.")
        try:
            if key == "result_manifest":
                path = self._artifact_path(job_id, "result_manifest.json")
            else:
                manifest = read_json(self._artifact_path(job_id, "result_manifest.json"))
                path = self._artifact_path(job_id, manifest["artifacts"][key]["path"])
            metadata = job["result"]["artifacts"][key]
            if path.stat().st_size != metadata["bytes"] or file_hash(path) != metadata["sha256"]:
                raise ValueError("Artifact changed since completion")
            return path, metadata
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise JobError(404, "ARTIFACT_NOT_FOUND", "File kết quả không còn hợp lệ hoặc đã bị thay đổi.") from error
