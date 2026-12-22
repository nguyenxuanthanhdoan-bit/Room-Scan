"""T007: validated scan package -> accepted T004 TSDF -> accepted T006 geometry."""

from argparse import Namespace
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import uuid
from typing import Any, Callable, Optional


class ReconstructionError(RuntimeError):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _assert_finite(value: Any) -> None:
    if isinstance(value, float) and not math.isfinite(value):
        raise ReconstructionError("INVALID_OUTPUT", "Output contains a non-finite number")
    if isinstance(value, dict):
        for child in value.values():
            _assert_finite(child)
    elif isinstance(value, (list, tuple)):
        for child in value:
            _assert_finite(child)


def _write_json(path: Path, value: dict) -> None:
    _assert_finite(value)
    tmp = path.with_name(f".{path.name}.{uuid.uuid4().hex}.tmp")
    try:
        tmp.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def _runtime():
    scripts = Path(__file__).resolve().parents[1] / "scripts"
    if str(scripts) not in sys.path:
        sys.path.insert(0, str(scripts))
    from scan_package_validator import validate_scan_package
    from mesh_from_scan_package import run_package_pipeline
    from roomscan_engine.layout.extractor import (
        extract_room_structure_from_mesh_or_manifest, validate_room_structure_json,
    )
    return validate_scan_package, run_package_pipeline, extract_room_structure_from_mesh_or_manifest, validate_room_structure_json


def _checked_roi(roi: Optional[dict]) -> Optional[dict]:
    if roi is None:
        return None
    if not isinstance(roi, dict) or roi.get("mode") not in ("full_scene", "axis_aligned_box"):
        raise ReconstructionError("INVALID_ROI", "ROI must explicitly specify full_scene or axis_aligned_box mode")
    if roi["mode"] == "full_scene":
        if roi.get("bounds"):
            raise ReconstructionError("INVALID_ROI", "full_scene ROI cannot silently discard spatial bounds")
        return {"mode": "full_scene"}
    bounds = roi.get("bounds")
    if not isinstance(bounds, dict):
        raise ReconstructionError("INVALID_ROI", "Box ROI requires bounds")
    cleaned = {}
    for axis in ("x", "y", "z"):
        a, b = f"{axis}_min", f"{axis}_max"
        if axis == "z" and a not in bounds and b not in bounds:
            continue
        if a not in bounds or b not in bounds:
            raise ReconstructionError("INVALID_ROI", f"ROI requires both {a} and {b}")
        lo, hi = bounds[a], bounds[b]
        if any(isinstance(x, bool) or not isinstance(x, (float, int)) or not math.isfinite(x) for x in (lo, hi)) or lo >= hi:
            raise ReconstructionError("INVALID_ROI", f"ROI {axis} bounds must be finite and increasing")
        cleaned.update({a: float(lo), b: float(hi)})
    return {"mode": "axis_aligned_box", "bounds": cleaned}


def _artifact(output: Path, relative: str, media_type: str) -> dict:
    path = (output / relative).resolve()
    if not path.is_relative_to(output) or not path.is_file() or path.stat().st_size <= 0:
        raise ReconstructionError("INVALID_OUTPUT", f"Missing or unsafe generated artifact: {relative}")
    return {"path": path.relative_to(output).as_posix(), "media_type": media_type,
            "bytes": path.stat().st_size, "sha256": _sha256(path)}


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fp:
        for block in iter(lambda: fp.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _verify_geometry(mesh_path: Path, structure: dict, shell_path: Optional[Path]) -> dict:
    import numpy as np
    import open3d as o3d
    mesh = o3d.io.read_triangle_mesh(str(mesh_path))
    vertices, triangles = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    if not len(vertices) or not len(triangles) or not np.isfinite(vertices).all():
        raise ReconstructionError("INVALID_OUTPUT", "Reconstructed mesh is empty or non-finite")
    if triangles.min() < 0 or triangles.max() >= len(vertices):
        raise ReconstructionError("INVALID_OUTPUT", "Reconstructed mesh has invalid face indices")
    if not mesh.has_vertex_colors() or not np.isfinite(np.asarray(mesh.vertex_colors)).all():
        raise ReconstructionError("INVALID_OUTPUT", "Reconstructed mesh lacks valid vertex colors")
    fp = structure["footprint"]
    if fp["unknown_gaps"] and (fp["is_closed"] or structure["dimensions"]["footprint_area_m2"] is not None or shell_path):
        raise ReconstructionError("INVALID_OUTPUT", "Unknown boundary gaps cannot produce a measured closed shell")
    if any(structure[s]["status"] == "unknown" for s in ("floor", "ceiling")):
        if any(structure["dimensions"][k] is not None for k in ("room_height_m", "room_volume_m3")):
            raise ReconstructionError("INVALID_OUTPUT", "Unknown floor/ceiling cannot produce height or volume")
    if shell_path:
        if not fp["is_closed"] or not fp["is_valid_polygon"] or structure["floor"]["status"] != "observed":
            raise ReconstructionError("INVALID_OUTPUT", "Unsupported room shell export")
        shell = o3d.io.read_triangle_mesh(str(shell_path))
        if not len(shell.vertices) or not len(shell.triangles) or not np.isfinite(np.asarray(shell.vertices)).all():
            raise ReconstructionError("INVALID_OUTPUT", "Room shell is empty or non-finite")
    return {"vertices": len(vertices), "triangles": len(triangles), "has_vertex_colors": True}


def run_reconstruction(
    package_dir: str, output_dir: str, scene_id: Optional[str] = None,
    run_id: Optional[str] = None, roi_config: Optional[dict] = None,
    progress_callback: Optional[Callable[[dict], None]] = None,
    voxel_length: float = 0.04, sdf_trunc: float = 0.12,
    depth_min: float = 0.1, depth_max: float = 5.0, max_resolution: int = 350,
    sample_points: int = 120000, seed: int = 42,
    reflection_filter: bool = True,
) -> dict:
    """Run production geometry into fresh output; missing geometry is not job failure."""
    package, output = Path(package_dir).resolve(), Path(output_dir).resolve()
    if output.is_relative_to(package) or package.is_relative_to(output):
        raise ReconstructionError("UNSAFE_OUTPUT", "Output must be separate from the input package")
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        raise ReconstructionError("OUTPUT_EXISTS", "Output must be new or empty; stale results cannot be reused")
    output.mkdir(parents=True, exist_ok=True)
    run_id = run_id or uuid.uuid4().hex
    stage = "VALIDATING"
    started_at = _now()

    def progress(name: str, status: str = "RUNNING", error=None):
        nonlocal stage
        stage = name
        record = {"run_id": run_id, "status": status, "stage": name, "updated_at": _now()}
        if error:
            record["error"] = error
        _write_json(output / "progress.json", record)
        print(f"[T007] {name}", flush=True)
        if progress_callback:
            progress_callback(record)

    try:
        progress("VALIDATING")
        roi = _checked_roi(roi_config)
        numeric = (voxel_length, sdf_trunc, depth_min, depth_max)
        if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or x <= 0 for x in numeric) or depth_min >= depth_max:
            raise ReconstructionError("INVALID_PARAMETERS", "Distances must be positive/finite and depth_min < depth_max")
        if any(isinstance(x, bool) or not isinstance(x, int) for x in (max_resolution, sample_points, seed)) or not 1 <= max_resolution <= 350 or not 1 <= sample_points <= 500000 or seed < 0:
            raise ReconstructionError("INVALID_PARAMETERS", "Resolution must be 1..350, samples 1..500000, and seed a nonnegative integer")
        validate, reconstruct, extract, validate_structure = _runtime()
        validation = validate(str(package), check_all_images=True)
        _write_json(output / "validator_report.json", validation)
        if not validation["valid"]:
            raise ReconstructionError("INVALID_PACKAGE", "Package validation failed; see validator_report.json and worker log")
        if not validation["pipeline_compatible"]:
            raise ReconstructionError("CAPABILITY_UNSUPPORTED", validation.get("compatibility_reason") or "Metric RGB-D and poses are required")
        source_manifest = json.loads((package / "manifest.json").read_text(encoding="utf-8"))
        resolved_scene = scene_id or source_manifest.get("source", {}).get("dataset_provenance", {}).get("scene_id") or source_manifest["scan_id"]
        parameters = {"voxel_length": voxel_length, "sdf_trunc": sdf_trunc,
                      "depth_min": depth_min, "depth_max": depth_max, "max_resolution": max_resolution,
                      "sample_points": sample_points, "seed": seed}
        progress("RECONSTRUCTING")
        mesh_manifest = reconstruct(Namespace(
            package_dir=str(package), output_dir=str(output / "tsdf"), voxel_length=voxel_length,
            sdf_trunc=sdf_trunc, depth_min=depth_min, depth_max=depth_max,
            max_resolution=max_resolution, compare_mesh=None,
            reflection_filter=reflection_filter,
        ))
        _assert_finite(mesh_manifest)
        progress("EXTRACTING_STRUCTURE")
        structure = extract(
            output_dir=str(output / "structure"), mesh_manifest_path=str(output / "tsdf/mesh_manifest.json"),
            scene_id=str(resolved_scene), run_id=run_id, roi_config=roi,
            sample_points=sample_points, seed=seed,
        )
        progress("EXPORTING")
        _assert_finite(structure)
        validate_structure(structure)
        shell_relative = structure["exports"]["room_shell_obj"]
        if shell_relative and Path(shell_relative).name != shell_relative:
            raise ReconstructionError("INVALID_OUTPUT", "Unexpected shell path in geometry export")
        shell_path = output / "structure" / shell_relative if shell_relative else None
        mesh_checks = _verify_geometry(output / "tsdf/surface_mesh.ply", structure, shell_path)
        if roi and structure["roi"]["mode"] != roi["mode"]:
            raise ReconstructionError("INVALID_OUTPUT", "Extractor did not apply the requested ROI")
        if structure["roi"]["total_points_before_roi"] != sample_points:
            raise ReconstructionError("INVALID_OUTPUT", "Mesh sampling differs from the recorded request")
        artifact_specs = {
            "mesh_ply": ("tsdf/surface_mesh.ply", "application/octet-stream"),
            "room_structure": ("structure/room_structure.json", "application/json"),
            "mesh_manifest": ("tsdf/mesh_manifest.json", "application/json"),
            "validator_report": ("validator_report.json", "application/json"),
            "preview_mesh": ("tsdf/preview_mesh_multi_angle.png", "image/png"),
        }
        for key, field in (("preview_structure", "preview_png"), ("preview_roi", "roi_overlay_png")):
            name = structure["exports"][field]
            if name:
                if Path(name).name != name:
                    raise ReconstructionError("INVALID_OUTPUT", "Unexpected preview path in geometry export")
                artifact_specs[key] = (f"structure/{name}", "image/png")
        if shell_relative:
            artifact_specs["room_shell_obj"] = (f"structure/{shell_relative}", "text/plain")
        if (output / "tsdf/surface_mesh_before_reflection.ply").is_file():
            artifact_specs["mesh_before_reflection_ply"] = ("tsdf/surface_mesh_before_reflection.ply", "application/octet-stream")
        if (output / "tsdf/reflection_report.json").is_file():
            artifact_specs["reflection_report"] = ("tsdf/reflection_report.json", "application/json")
        artifacts = {key: _artifact(output, path, media) for key, (path, media) in artifact_specs.items()}
        input_sha256 = _sha256(package / "manifest.json")
        result = {
            "version": "1.0.0", "task": "T007", "status": "SUCCEEDED", "run_id": run_id,
            "scene_id": str(resolved_scene), "started_at": started_at, "completed_at": _now(),
            "geometry_status": structure["status"], "dimensions": structure["dimensions"],
            "source": {"package_dir": str(package), "scan_id": source_manifest["scan_id"],
                       "type": source_manifest.get("source", {}).get("type"), "manifest_sha256": input_sha256},
            "coordinate_system": structure["coordinate_system"], "parameters": parameters,
            "roi": {"requested": roi, "applied": structure["roi"]},
            "reflection_filter": mesh_manifest.get("reflection_filter"),
            "mesh_checks": mesh_checks, "artifacts": artifacts,
        }
        _write_json(output / "result_manifest.json", result)
        progress("DONE", status="SUCCEEDED")
        return result
    except Exception as exc:
        failed_stage = stage
        code = exc.code if isinstance(exc, ReconstructionError) else "ENGINE_ERROR"
        error = {"code": code, "message": str(exc), "failed_stage": failed_stage}
        (output / "result_manifest.json").unlink(missing_ok=True)
        _write_json(output / "error.json", error)
        try:
            progress("FAILED", status="FAILED", error=error)
        except Exception:
            pass
        if isinstance(exc, ReconstructionError):
            raise
        raise ReconstructionError(code, str(exc)) from exc
