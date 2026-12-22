"""
End-to-end M3 structured room geometry extraction orchestrator.
Validates output strictly against RoomScan/contracts/room_structure.v1.json.
"""

import datetime
import json
import os
from typing import Any, Dict, List, Optional
import jsonschema
import numpy as np

from roomscan_engine.layout.footprint_builder import (
    apply_selective_manhattan_snapping,
    build_footprint,
)
from roomscan_engine.layout.geometry_utils import (
    apply_roi_filter,
    load_points_from_mesh,
)
from roomscan_engine.layout.obj_exporter import export_room_shell_obj
from roomscan_engine.layout.plane_extraction import (
    classify_and_filter_planes,
    extract_candidate_planes,
)
from roomscan_engine.layout.preview import (
    render_roi_overlay_preview,
    render_room_structure_preview,
)


DEFAULT_SCHEMA_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "..", "contracts", "room_structure.v1.json")
)


def validate_room_structure_json(
    data: Dict[str, Any], schema_path: str = DEFAULT_SCHEMA_PATH
) -> None:
    """Validates a room_structure dict against room_structure.v1.json schema."""
    with open(schema_path, "r", encoding="utf-8") as fp:
        schema = json.load(fp)
    jsonschema.validate(instance=data, schema=schema)


def extract_room_structure_from_points(
    points: np.ndarray,
    output_dir: str,
    scene_id: str,
    run_id: str,
    provenance: Dict[str, Any],
    roi_config: Optional[Dict[str, Any]] = None,
    seed: int = 42,
    distance_thresh: float = 0.04,
    num_iterations: int = 1200,
    min_plane_points: int = 250,
    max_planes: int = 60,
    cluster_eps: float = 0.28,
    min_cluster_points: int = 120,
    max_tilt_deg: float = 12.0,
    min_floor_area_m2: float = 1.2,
    min_floor_points: int = 250,
    min_ceiling_height_m: float = 1.85,
    min_ceiling_area_m2: float = 1.2,
    min_ceiling_points: int = 250,
    min_wall_height_m: float = 0.70,
    min_wall_top_above_floor_m: float = 1.05,
    min_wall_length_m: float = 0.60,
    min_wall_area_m2: float = 0.45,
    min_wall_points: int = 200,
    wall_merge_angle_deg: float = 8.0,
    wall_merge_offset_m: float = 0.16,
    wall_merge_gap_m: float = 1.60,
    enable_manhattan_snap: bool = True,
    snap_tolerance_deg: float = 6.0,
    max_corner_gap_m: float = 1.25,
    min_corner_angle_deg: float = 15.0,
    max_wall_support_gap_m: float = 0.30,
    render_previews: bool = True,
    schema_path: str = DEFAULT_SCHEMA_PATH,
) -> Dict[str, Any]:
    """
    Production geometry extractor operating directly on Nx3 points in World Z-up (meters).
    Called by both the real-scene CLI and synthetic verification fixtures.
    """
    os.makedirs(output_dir, exist_ok=True)
    pts_in, _, pts_excluded, _, roi_info = apply_roi_filter(points, None, roi_config)

    diagnostics_errors: List[str] = []
    if len(pts_in) < max(300, min_plane_points):
        diagnostics_errors.append(
            f"Insufficient points inside ROI ({len(pts_in)} points < {max(300, min_plane_points)} minimum)."
        )
        structure = {
            "version": "1.0.0",
            "scene_id": scene_id,
            "run_id": run_id,
            "status": "INSUFFICIENT_EVIDENCE",
            "status_reason": diagnostics_errors[0],
            "scope_disclaimer": (
                "COMPLETE status only indicates sufficient baseline planar geometry within the selected ROI; "
                "it does not verify full-surface completeness or construction-grade tolerances."
            ),
            "provenance": provenance,
            "coordinate_system": {
                "world_frame": "right_handed_z_up_gravity_aligned",
                "floor_plane_axes": "X/Y",
                "up_axis": "+Z",
                "unit": "meters",
            },
            "roi": roi_info,
            "algorithm": {
                "method": "seeded_ransac_dbscan_svd_footprint_v1",
                "seed": int(seed),
                "parameters": {
                    "distance_thresh": distance_thresh,
                    "min_plane_points": min_plane_points,
                    "enable_manhattan_snap": enable_manhattan_snap,
                },
            },
            "floor": {
                "status": "unknown", "plane_equation": None, "normal": None,
                "elevation_z_m": None, "support_points": 0, "residual_rmse_m": None,
                "coverage_ratio": None, "observed_polygon_xy": None,
                "rejection_notes": diagnostics_errors[0],
            },
            "ceiling": {
                "status": "unknown", "plane_equation": None, "normal": None,
                "elevation_z_m": None, "support_points": 0, "residual_rmse_m": None,
                "coverage_ratio": None, "observed_polygon_xy": None,
                "rejection_notes": diagnostics_errors[0],
            },
            "walls": [],
            "rejected_candidates": [],
            "footprint": {
                "is_closed": False, "closure_status": "UNKNOWN",
                "vertices_xy": [], "segments": [], "unknown_gaps": [],
                "is_valid_polygon": False, "self_intersections": 0, "area_m2": None,
            },
            "dimensions": {
                "floor_elevation_z_m": None, "ceiling_elevation_z_m": None,
                "room_height_m": None, "footprint_area_m2": None,
                "room_volume_m3": None, "notes": [diagnostics_errors[0]],
            },
            "manhattan_snapping": {
                "enabled": enable_manhattan_snap, "dominant_axis_angle_deg": None,
                "snapped_wall_count": 0, "max_adjustment_deg": None, "mean_adjustment_deg": None,
            },
            "exports": {"room_shell_obj": None, "preview_png": None, "roi_overlay_png": None},
            "diagnostics": {
                "errors": diagnostics_errors,
                "warnings": [],
                "confidence_formula_notes": "No calibrated probability assigned; deterministic support counts and RMSE reported per surface.",
            },
        }
        out_json = os.path.join(output_dir, "room_structure.json")
        validate_room_structure_json(structure, schema_path=schema_path)
        with open(out_json, "w", encoding="utf-8") as fp:
            json.dump(structure, fp, indent=2)
        stale_shell = os.path.join(output_dir, "room_shell.obj")
        if os.path.isfile(stale_shell):
            os.remove(stale_shell)
        return structure

    # 1. Extract planar patches
    candidates, _ = extract_candidate_planes(
        pts_in,
        seed=seed,
        distance_thresh=distance_thresh,
        num_iterations=num_iterations,
        min_plane_points=min_plane_points,
        max_planes=max_planes,
        cluster_eps=cluster_eps,
        min_cluster_points=min_cluster_points,
    )

    # 2. Classify floor, ceiling, walls, rejected furniture candidates
    classified = classify_and_filter_planes(
        candidates,
        total_roi_points=len(pts_in),
        max_tilt_deg=max_tilt_deg,
        min_floor_area_m2=min_floor_area_m2,
        min_floor_points=min_floor_points,
        min_ceiling_height_m=min_ceiling_height_m,
        min_ceiling_area_m2=min_ceiling_area_m2,
        min_ceiling_points=min_ceiling_points,
        min_wall_height_m=min_wall_height_m,
        min_wall_top_above_floor_m=min_wall_top_above_floor_m,
        min_wall_length_m=min_wall_length_m,
        min_wall_area_m2=min_wall_area_m2,
        min_wall_points=min_wall_points,
        wall_merge_angle_deg=wall_merge_angle_deg,
        wall_merge_offset_m=wall_merge_offset_m,
        wall_merge_gap_m=wall_merge_gap_m,
    )

    # 3. Selective Manhattan snapping
    snapped_walls, snap_summary = apply_selective_manhattan_snapping(
        classified["walls"],
        enabled=enable_manhattan_snap,
        snap_tolerance_deg=snap_tolerance_deg,
    )

    # 4. Build footprint & structural dimensions
    fp_res = build_footprint(
        walls=snapped_walls,
        floor_info=classified["floor"],
        ceiling_info=classified["ceiling"],
        max_corner_gap_m=max_corner_gap_m,
        min_corner_angle_deg=min_corner_angle_deg,
        max_wall_support_gap_m=max_wall_support_gap_m,
    )

    ordered_walls = fp_res["walls_ordered"]

    # Clean serializable wall dicts (drop internal numpy arrays)
    serializable_walls = []
    for w in ordered_walls:
        floor_z_val = classified["floor"].get("elevation_z_m")
        ceil_z_val = classified["ceiling"].get("elevation_z_m")
        if floor_z_val is not None and ceil_z_val is not None and (ceil_z_val - floor_z_val) > 0:
            v_cov = min(1.0, float(w["height_span_m"]) / float(ceil_z_val - floor_z_val))
        else:
            v_cov = None

        serializable_walls.append({
            "wall_id": w["wall_id"],
            "plane_equation": [round(float(x), 6) for x in w["plane_equation"]],
            "normal_xy": [round(float(x), 6) for x in w["normal_xy"]],
            "normal_3d": [round(float(x), 6) for x in w["normal_3d"]],
            "support_points": int(w["support_points"]),
            "residual_rmse_m": round(float(w["residual_rmse_m"]), 6),
            "z_min_m": round(float(w["z_min_m"]), 4),
            "z_max_m": round(float(w["z_max_m"]), 4),
            "height_span_m": round(float(w["height_span_m"]), 4),
            "extent_segment_xy": np.round(w["observed_segment_xy"], 4).tolist(),
            "extent_length_m": round(float(w["s_max"] - w["s_min"]), 4),
            "observed_intervals_xy": np.round(w["observed_intervals_xy"], 6).tolist(),
            "observed_segment_xy": np.round(max(
                w["observed_intervals_xy"],
                key=lambda seg: np.linalg.norm(np.asarray(seg[1]) - seg[0]),
            ), 6).tolist() if w["observed_intervals_xy"] else None,
            "observed_length_m": round(sum(b - a for a, b in w["support_intervals_s"]), 6),
            "vertical_coverage_ratio": round(float(v_cov), 4) if v_cov is not None else None,
            "snapping": w["snapping"],
        })

    # Clean floor/ceiling dicts
    def _clean_horiz(h: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "status": h["status"],
            "plane_equation": [round(float(x), 6) for x in h["plane_equation"]] if h["plane_equation"] else None,
            "normal": [round(float(x), 6) for x in h["normal"]] if h["normal"] else None,
            "elevation_z_m": round(float(h["elevation_z_m"]), 4) if h["elevation_z_m"] is not None else None,
            "support_points": int(h["support_points"]),
            "residual_rmse_m": round(float(h["residual_rmse_m"]), 6) if h["residual_rmse_m"] is not None else None,
            "coverage_ratio": round(float(h["coverage_ratio"]), 4) if h["coverage_ratio"] is not None else None,
            "observed_polygon_xy": h["observed_polygon_xy"],
            "rejection_notes": h.get("rejection_notes"),
            "boundary_context": h.get("boundary_context"),
        }

    structure: Dict[str, Any] = {
        "version": "1.0.0",
        "scene_id": scene_id,
        "run_id": run_id,
        "status": fp_res["status"],
        "status_reason": fp_res["status_reason"],
        "scope_disclaimer": (
            "COMPLETE status only indicates sufficient baseline planar geometry within the selected ROI; "
            "it does not verify full-surface completeness or construction-grade tolerances."
        ),
        "provenance": provenance,
        "coordinate_system": {
            "world_frame": "right_handed_z_up_gravity_aligned",
            "floor_plane_axes": "X/Y",
            "up_axis": "+Z",
            "unit": "meters",
        },
        "roi": roi_info,
        "algorithm": {
            "method": "seeded_ransac_dbscan_svd_footprint_v2",
            "seed": int(seed),
            "parameters": {
                "distance_thresh": distance_thresh,
                "num_iterations": num_iterations,
                "min_plane_points": min_plane_points,
                "max_planes": max_planes,
                "cluster_eps": cluster_eps,
                "min_cluster_points": min_cluster_points,
                "max_tilt_deg": max_tilt_deg,
                "min_floor_area_m2": min_floor_area_m2,
                "min_ceiling_height_m": min_ceiling_height_m,
                "min_wall_height_m": min_wall_height_m,
                "min_wall_top_above_floor_m": min_wall_top_above_floor_m,
                "min_wall_length_m": min_wall_length_m,
                "min_wall_area_m2": min_wall_area_m2,
                "wall_merge_angle_deg": wall_merge_angle_deg,
                "wall_merge_offset_m": wall_merge_offset_m,
                "wall_merge_gap_m": wall_merge_gap_m,
                "enable_manhattan_snap": enable_manhattan_snap,
                "snap_tolerance_deg": snap_tolerance_deg,
                "max_corner_gap_m": max_corner_gap_m,
                "min_corner_angle_deg": min_corner_angle_deg,
                "max_wall_support_gap_m": max_wall_support_gap_m,
            },
        },
        "floor": _clean_horiz(classified["floor"]),
        "ceiling": _clean_horiz(classified["ceiling"]),
        "walls": serializable_walls,
        "rejected_candidates": classified["rejected_candidates"],
        "footprint": fp_res["footprint"],
        "dimensions": fp_res["dimensions"],
        "manhattan_snapping": snap_summary,
        "exports": {
            "room_shell_obj": None,
            "preview_png": None,
            "roi_overlay_png": None,
        },
        "diagnostics": {
            "errors": diagnostics_errors,
            "warnings": fp_res["warnings"],
            "confidence_formula_notes": (
                "No calibrated probability score is assigned; each surface reports raw geometric "
                "support_points, residual_rmse_m, horizontal sample-fraction coverage_ratio, "
                "wall vertical_coverage_ratio, disjoint observed_intervals_xy, and snapping adjustment_deg. "
                "Projected intervals establish boundary support, not per-pixel wall or opening completeness."
            ),
        },
    }

    # 5. Export OBJ shell ONLY if closed valid footprint and observed floor
    if structure["footprint"]["is_closed"] and structure["footprint"]["is_valid_polygon"]:
        obj_path = os.path.join(output_dir, "room_shell.obj")
        export_room_shell_obj(structure, obj_path)
        structure["exports"]["room_shell_obj"] = os.path.basename(obj_path)
    else:
        stale_shell = os.path.join(output_dir, "room_shell.obj")
        if os.path.isfile(stale_shell):
            os.remove(stale_shell)

    # 6. Previews
    if render_previews:
        prev_path = os.path.join(output_dir, "preview_room_structure.png")
        render_room_structure_preview(
            points_roi=pts_in,
            floor_idx=classified["floor_point_indices"],
            ceiling_idx=classified["ceiling_point_indices"],
            walls=ordered_walls,
            structure=structure,
            output_png_path=prev_path,
            seed=seed,
        )
        structure["exports"]["preview_png"] = os.path.basename(prev_path)

        roi_path = os.path.join(output_dir, "preview_roi_overlay.png")
        render_roi_overlay_preview(
            points_in=pts_in,
            points_excluded=pts_excluded,
            roi_info=roi_info,
            scene_id=scene_id,
            output_png_path=roi_path,
        )
        structure["exports"]["roi_overlay_png"] = os.path.basename(roi_path)

    # 7. Validate JSON against room_structure.v1.json and write
    validate_room_structure_json(structure, schema_path=schema_path)
    out_json = os.path.join(output_dir, "room_structure.json")
    with open(out_json, "w", encoding="utf-8") as fp:
        json.dump(structure, fp, indent=2)

    return structure


def extract_room_structure_from_mesh_or_manifest(
    output_dir: str,
    mesh_path: Optional[str] = None,
    mesh_manifest_path: Optional[str] = None,
    scene_id: Optional[str] = None,
    run_id: str = "run_01",
    roi_config: Optional[Dict[str, Any]] = None,
    sample_points: int = 120000,
    seed: int = 42,
    **kwargs,
) -> Dict[str, Any]:
    """
    Loads reconstructed mesh (.ply) and optional mesh_manifest.json (linking back to T004 package),
    samples points deterministically, and executes extract_room_structure_from_points.
    """
    pkg_dir = None
    scan_id = None
    source_type = "reconstructed_mesh"

    if mesh_manifest_path:
        m_abs = os.path.abspath(mesh_manifest_path)
        with open(m_abs, "r", encoding="utf-8") as fp:
            m_data = json.load(fp)
        pkg_meta = m_data.get("package_metadata", {})
        pkg_dir = m_data.get("package_directory") or m_data.get("package_dir")
        scan_id = pkg_meta.get("scan_id") or m_data.get("scan_id")
        source_type = pkg_meta.get("source_type") or m_data.get("source_type", "dataset_adapter")
        if not mesh_path:
            cleaned_ply = (
                m_data.get("mesh_metrics", {}).get("cleaned_mesh_file")
                or m_data.get("exports", {}).get("cleaned_mesh_ply")
            )
            if cleaned_ply:
                mesh_path = os.path.normpath(os.path.join(os.path.dirname(m_abs), cleaned_ply))

    if not mesh_path or not os.path.isfile(mesh_path):
        raise FileNotFoundError(f"Reconstructed mesh file not found: {mesh_path}")

    mesh_abs = os.path.abspath(mesh_path)
    if not scene_id:
        scene_id = scan_id or os.path.basename(os.path.dirname(mesh_abs))

    pts, _, sample_meta = load_points_from_mesh(mesh_abs, sample_points=sample_points, seed=seed)

    provenance = {
        "package_dir": pkg_dir,
        "scan_id": scan_id,
        "source_type": source_type,
        "mesh_manifest_path": os.path.abspath(mesh_manifest_path) if mesh_manifest_path else None,
        "mesh_path": mesh_abs,
        "mesh_sampling": sample_meta,
        "generated_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
    }

    return extract_room_structure_from_points(
        points=pts,
        output_dir=output_dir,
        scene_id=scene_id,
        run_id=run_id,
        provenance=provenance,
        roi_config=roi_config,
        seed=seed,
        **kwargs,
    )
