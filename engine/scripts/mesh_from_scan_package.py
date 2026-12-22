#!/usr/bin/env python3
"""
RoomScan AI — Surface Mesh Reconstruction from Scan Package (T004)
================================================================================
Imports a standardized, self-contained RoomScan capture package (v1.0) and
reconstructs a 3D surface mesh using the verified TSDF Volume Integration engine.

Key Properties:
- Standalone importer: operates strictly on the package directory (no dependence on ARKitScenes).
- Strict validation: runs scan_package_validator first; rejects missing sensors without mocking.
- 100% Pixel Auto-bounds & Clipping Check: zero subsampling, exact bounding box and point counts.
- Resolution Budget: pre-allocation clamping to avoid OOM.
- Produces identical geometric quality to baseline T003.

Usage:
  python3 engine/scripts/mesh_from_scan_package.py \
    --package-dir outputs/T004/sample_package \
    --output-dir outputs/T004/baseline \
    --voxel-length 0.04 \
    --sdf-trunc 0.12 \
    --compare-mesh data/sample_room/ground_truth_mesh.ply
"""

import os
import sys
import json
import time
import argparse
import datetime
import resource
import tempfile
import shutil
import cv2
import open3d as o3d
import numpy as np
from typing import Dict, Any, List, Tuple, Optional

# Ensure scripts dir and engine root are in sys.path
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ENGINE_ROOT = os.path.dirname(SCRIPT_DIR)
for _p in (SCRIPT_DIR, ENGINE_ROOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from scan_package_validator import validate_scan_package, load_manifest
from roomscan_engine.reconstruction.reflection_filter import (
    detect_and_filter_reflections_pre_tsdf,
    cleanup_mesh_components_post_tsdf,
)
from mesh_sample import (
    create_tsdf_volume,
    extract_and_verify_mesh,
    generate_mesh_previews,
    compute_canonical_auto_bounds,
    integrate_canonical_tsdf_volume
)
from arkit_utils import evaluate_mesh_against_reference


# ==============================================================================
# 1. Package Frame Generator & Canonical Pipelines
# ==============================================================================

def _package_frame_generator(package_dir: str, frames: List[Dict[str, Any]]):
    """
    Generator streaming frames from a scan package into the canonical pipeline.
    Resolves relative paths against package_dir.
    """
    for f in frames:
        fid = f["frame_id"]
        rgb_rel = f.get("rgb_path")
        depth_rel = f.get("depth_path")
        rgb_full = os.path.normpath(os.path.join(package_dir, rgb_rel)) if rgb_rel else None
        depth_full = os.path.normpath(os.path.join(package_dir, depth_rel)) if depth_rel else None

        yield {
            "frame_id": fid,
            "timestamp": float(f["timestamp"]),
            "depth_path": depth_full,
            "rgb_path": rgb_full,
            "intrinsics": f.get("intrinsics"),
            "pose_c2w": f.get("pose_c2w"),
            "sensor_sync": f.get("sensor_sync")
        }


def compute_package_auto_bounds(
    package_dir: str,
    manifest: Dict[str, Any],
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    sdf_trunc: float = 0.12,
    voxel_length: float = 0.04,
    max_resolution: int = 350,
    skip_invalid: bool = False
) -> Tuple[List[float], float, float, Dict[str, Any]]:
    """
    Computes exact 3D bounding box by scanning 100% of valid depth pixels across all package frames
    using the shared canonical auto-bounds pipeline.
    """
    return compute_canonical_auto_bounds(
        frames_stream=_package_frame_generator(package_dir, manifest["frames"]),
        depth_min=depth_min,
        depth_max=depth_max,
        sdf_trunc=sdf_trunc,
        voxel_length=voxel_length,
        max_resolution=max_resolution,
        skip_invalid=skip_invalid
    )


def integrate_package_mesh(
    volume,
    package_dir: str,
    manifest: Dict[str, Any],
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    depth_scale: float = 1000.0,
    volume_origin: Optional[List[float]] = None,
    volume_length: Optional[float] = None,
    skip_invalid: bool = False
) -> Dict[str, Any]:
    """
    Integrates frames from a scan package into a TSDF volume using the shared canonical pipeline.
    Performs 100% pixel clipping check against [origin, origin + length].
    """
    if abs(depth_scale - 1000.0) > 1e-3:
        raise ValueError(f"Contract requires depth_scale=1000.0 (uint16 mm), got {depth_scale}")

    return integrate_canonical_tsdf_volume(
        frames_stream=_package_frame_generator(package_dir, manifest["frames"]),
        volume=volume,
        depth_min=depth_min,
        depth_max=depth_max,
        skip_invalid=skip_invalid,
        volume_origin=volume_origin,
        volume_length=volume_length
    )


# ==============================================================================
# 3. Main Reconstruction Pipeline
# ==============================================================================

def run_package_pipeline(args) -> Dict[str, Any]:
    """Runs complete surface mesh reconstruction on a scan package."""
    t0_all = time.time()

    package_dir = os.path.abspath(args.package_dir)
    output_dir = os.path.abspath(args.output_dir)
    os.makedirs(output_dir, exist_ok=True)

    print("================================================================================")
    print("RoomScan AI — Scan Package Mesh Reconstruction (T004)")
    print("================================================================================")
    print(f"Package Directory:    {package_dir}")
    print(f"Output Directory:     {output_dir}")
    print(f"Voxel Length:         {args.voxel_length:.3f} m ({args.voxel_length * 100:.1f} cm)")
    print(f"SDF Truncation:       {args.sdf_trunc:.3f} m ({args.sdf_trunc * 100:.1f} cm)")
    print(f"Depth Limits:         [{args.depth_min:.2f} m, {args.depth_max:.2f} m]")
    print("--------------------------------------------------------------------------------")

    # Step 1: Validate package
    print("Step 1: Running Scan Package Validator...")
    val_report_path = os.path.join(output_dir, "validator_report.json")
    val_report = validate_scan_package(package_dir, check_all_images=False)

    with open(val_report_path, "w", encoding="utf-8") as fp:
        json.dump(val_report, fp, indent=2)

    if not val_report["valid"]:
        print(f"✖ Package validation failed with {len(val_report['errors'])} errors:")
        for e in val_report["errors"]:
            print(f"  ✖ {e}")
        raise ValueError(f"Package validation failed. See report at: {val_report_path}")

    if not val_report["pipeline_compatible"]:
        print(f"✖ Incompatible package: {val_report['compatibility_reason']}")
        raise RuntimeError(val_report["compatibility_reason"])

    print("✔ Package validated successfully. Compatibility: COMPATIBLE.")

    manifest, _ = load_manifest(package_dir)
    frames = manifest["frames"]
    print(f"Loaded package '{manifest.get('scan_id')}' with {len(frames)} frames.")

    # Calculate effective depth range: intersection of package valid bounds and CLI filter (R3)
    depth_spec = manifest.get("depth_specification", {})
    pkg_depth_min = float(depth_spec.get("min_valid_depth_m", 0.1))
    pkg_depth_max = float(depth_spec.get("max_valid_depth_m", 5.0))
    cli_depth_min = float(args.depth_min)
    cli_depth_max = float(args.depth_max)

    if not (np.isfinite(cli_depth_min) and np.isfinite(cli_depth_max) and cli_depth_min > 0 and cli_depth_min < cli_depth_max):
        raise ValueError(f"Invalid CLI depth limits: min={cli_depth_min}m, max={cli_depth_max}m (must be 0 < min < max)")

    eff_depth_min = max(pkg_depth_min, cli_depth_min)
    eff_depth_max = min(pkg_depth_max, cli_depth_max)

    if eff_depth_min >= eff_depth_max:
        raise ValueError(
            f"Empty depth range intersection: package valid range [{pkg_depth_min:.2f}m, {pkg_depth_max:.2f}m] and "
            f"CLI filter range [{cli_depth_min:.2f}m, {cli_depth_max:.2f}m] do not overlap "
            f"(effective min {eff_depth_min:.2f}m >= max {eff_depth_max:.2f}m)."
        )

    print(f"Depth Limits (Package):   [{pkg_depth_min:.2f} m, {pkg_depth_max:.2f} m]")
    print(f"Depth Limits (CLI):       [{cli_depth_min:.2f} m, {cli_depth_max:.2f} m]")
    print(f"Depth Limits (Effective): [{eff_depth_min:.2f} m, {eff_depth_max:.2f} m]")

    use_reflection_filter = bool(getattr(args, "reflection_filter", True))
    reflection_report: Dict[str, Any] = {
        "enabled": use_reflection_filter,
        "applied": False,
        "wall_planes_detected": 0,
        "confirmed_mirrors": [],
        "suspicious_planes": [],
        "removed_pixels_pre_tsdf": 0,
        "components_before": 0,
        "components_after": 0,
        "removed_components": [],
        "removed_triangles_post_tsdf": 0,
        "removed_vertices_post_tsdf": 0,
        "warnings": [],
    }
    filtered_temp_dir = None
    active_package_dir = package_dir
    active_manifest = manifest

    if use_reflection_filter:
        print("Step 1b: Running geometric reflection filter (pre-TSDF)...")
        filtered_depths, stage_a_report = detect_and_filter_reflections_pre_tsdf(
            frames=frames,
            depth_loader=lambda i, f: cv2.imread(
                os.path.normpath(os.path.join(package_dir, f["depth_path"])),
                cv2.IMREAD_UNCHANGED,
            ).astype(np.float32) / 1000.0,
            rgb_loader=lambda i, f: cv2.cvtColor(
                cv2.imread(os.path.normpath(os.path.join(package_dir, f["rgb_path"]))),
                cv2.COLOR_BGR2RGB,
            ),
            depth_min=eff_depth_min,
            depth_max=eff_depth_max,
            is_predicted_depth=False,
        )
        reflection_report.update(stage_a_report)
        if stage_a_report.get("removed_pixels_pre_tsdf", 0) > 0:
            filtered_temp_dir = tempfile.mkdtemp(prefix="roomscan_rf_lidar_")
            os.makedirs(os.path.join(filtered_temp_dir, "depth"), exist_ok=True)
            active_manifest = json.loads(json.dumps(manifest))
            for idx_f, (f_item, d_filt) in enumerate(zip(active_manifest["frames"], filtered_depths)):
                f_item["rgb_path"] = os.path.normpath(os.path.join(package_dir, f_item["rgb_path"]))
                out_d_path = os.path.join(filtered_temp_dir, "depth", f"{idx_f:06d}.png")
                d_mm = np.where((d_filt >= eff_depth_min) & (d_filt <= eff_depth_max), d_filt * 1000.0, 0.0).round().astype(np.uint16)
                cv2.imwrite(out_d_path, d_mm)
                f_item["depth_path"] = out_d_path
            active_package_dir = filtered_temp_dir
            print(f"  ✔ Pre-TSDF reflection filter removed {stage_a_report['removed_pixels_pre_tsdf']:,} mirror pixels.")

    try:
        # Step 2: Auto-bounds computation
        t0_prepass = time.time()
        print("Step 2: Computing 100% pixel auto-bounds prepass...")
        origin, volume_length, actual_voxel_length, bounds_stats = compute_package_auto_bounds(
            package_dir=active_package_dir,
            manifest=active_manifest,
            depth_min=eff_depth_min,
            depth_max=eff_depth_max,
            sdf_trunc=args.sdf_trunc,
            voxel_length=args.voxel_length,
            max_resolution=args.max_resolution
        )
        t_prepass = time.time() - t0_prepass
        print(f"Auto-bounds computed in {t_prepass:.2f}s (scanned {bounds_stats['total_valid_pixels_scanned']:,} points):")
        print(f"  Origin:             [{origin[0]:.2f}, {origin[1]:.2f}, {origin[2]:.2f}] m")
        print(f"  Volume Length:      {volume_length:.2f} m")
        print(f"  Grid Resolution:    {bounds_stats['grid_resolution']} ({bounds_stats['voxel_count']:,} voxels, ~{bounds_stats['estimated_voxel_ram_mb']:.1f} MB RAM)")

        # Step 3: Create TSDF volume
        volume, vol_meta = create_tsdf_volume(
            algorithm="uniform_tsdf",
            voxel_length=actual_voxel_length,
            sdf_trunc=args.sdf_trunc,
            origin=origin,
            volume_length=volume_length,
            max_resolution=args.max_resolution
        )

        # Step 4: Integrate frames stream
        t0_int = time.time()
        print("Step 4: Integrating frames into TSDF volume...")
        int_stats = integrate_package_mesh(
            volume=volume,
            package_dir=active_package_dir,
            manifest=active_manifest,
            depth_min=eff_depth_min,
            depth_max=eff_depth_max,
            depth_scale=1000.0,
            volume_origin=origin,
            volume_length=volume_length
        )
        t_int = time.time() - t0_int
        print(f"Integrated {int_stats['integrated_frames_count']}/{len(frames)} frames in {t_int:.2f}s.")
        print(f"Points evaluated: {int_stats['total_points_checked']:,} | Points clipped: {int_stats['total_points_clipped']:,} ({int_stats['clipping_ratio']*100:.2f}%) | Status: {int_stats['volume_clipping_status']}")
    finally:
        if filtered_temp_dir:
            shutil.rmtree(filtered_temp_dir, ignore_errors=True)

    # Step 5: Extract and verify surface mesh
    t0_mesh = time.time()
    print("Step 5: Extracting surface triangle mesh via Marching Cubes...")
    mesh_data = extract_and_verify_mesh(volume)
    t_mesh = time.time() - t0_mesh

    raw_mesh = mesh_data["raw_mesh"]
    cleaned_mesh = mesh_data["cleaned_mesh"]
    camera_centers = np.array([np.array(f["pose_c2w"], dtype=np.float64)[:3, 3] for f in frames])

    if use_reflection_filter:
        cleaned_mesh, reflection_report = cleanup_mesh_components_post_tsdf(
            cleaned_mesh,
            camera_centers=camera_centers,
            reflection_report=reflection_report,
            is_predicted_depth=False,
        )
        if reflection_report.get("removed_triangles_post_tsdf", 0) > 0:
            tc_new, ct_new, _ = cleaned_mesh.cluster_connected_triangles()
            ct_new = np.asarray(ct_new)
            verts_new = np.asarray(cleaned_mesh.vertices)
            tris_new = np.asarray(cleaned_mesh.triangles)
            areas_new = cleaned_mesh.get_surface_area() if len(tris_new) else 0.0
            mesh_data["cleaned_mesh"] = cleaned_mesh
            mesh_data["cleaned_vertex_count"] = int(len(verts_new))
            mesh_data["cleaned_triangle_count"] = int(len(tris_new))
            mesh_data["connected_components_count"] = int(len(ct_new))
            mesh_data["largest_component_triangles"] = int(ct_new.max()) if len(ct_new) else 0
            mesh_data["largest_component_triangle_ratio"] = float(ct_new.max() / len(tris_new)) if len(tris_new) and len(ct_new) else 0.0
            if len(verts_new):
                mesh_data["bounding_box"] = {"min": verts_new.min(0).tolist(), "max": verts_new.max(0).tolist()}

        # When reflection filter changed the reconstruction, save unfiltered baseline for UI before/after comparison
        if reflection_report.get("applied"):
            orig_u, vlen_u, vl_u, _ = compute_package_auto_bounds(
                package_dir=package_dir,
                manifest=manifest,
                depth_min=eff_depth_min,
                depth_max=eff_depth_max,
                sdf_trunc=args.sdf_trunc,
                voxel_length=args.voxel_length,
                max_resolution=args.max_resolution,
            )
            vol_u, _ = create_tsdf_volume(
                algorithm="uniform_tsdf",
                voxel_length=vl_u,
                sdf_trunc=args.sdf_trunc,
                origin=orig_u,
                volume_length=vlen_u,
                max_resolution=args.max_resolution,
            )
            integrate_package_mesh(
                volume=vol_u,
                package_dir=package_dir,
                manifest=manifest,
                depth_min=eff_depth_min,
                depth_max=eff_depth_max,
                depth_scale=1000.0,
                volume_origin=orig_u,
                volume_length=vlen_u,
            )
            before_mesh = extract_and_verify_mesh(vol_u)["cleaned_mesh"]
            before_ply_path = os.path.join(output_dir, "surface_mesh_before_reflection.ply")
            o3d.io.write_triangle_mesh(before_ply_path, before_mesh, write_vertex_normals=True, write_vertex_colors=True)
            reflection_report["before_mesh_vertex_count"] = int(len(before_mesh.vertices))
            reflection_report["before_mesh_triangle_count"] = int(len(before_mesh.triangles))

    # Persist concise reflection_report.json
    public_reflection_report = {k: v for k, v in reflection_report.items() if k != "wall_planes"}
    with open(os.path.join(output_dir, "reflection_report.json"), "w", encoding="utf-8") as fp:
        json.dump(public_reflection_report, fp, ensure_ascii=False, indent=2)

    print(f"Mesh extracted: {mesh_data['raw_vertex_count']:,} vertices, {mesh_data['raw_triangle_count']:,} triangles.")
    print(f"Degenerate triangles removed: {mesh_data['degenerate_triangles_removed']}, Unreferenced vertices removed: {mesh_data['unreferenced_vertices_removed']}")
    print(f"Largest component: {mesh_data['largest_component_triangles']:,} triangles ({mesh_data['largest_component_triangle_ratio']*100:.1f}% of total)")

    # Save PLY files
    raw_ply_path = os.path.join(output_dir, "surface_mesh_raw.ply")
    cleaned_ply_path = os.path.join(output_dir, "surface_mesh.ply")
    o3d.io.write_triangle_mesh(raw_ply_path, raw_mesh, write_vertex_normals=True, write_vertex_colors=True)
    o3d.io.write_triangle_mesh(cleaned_ply_path, cleaned_mesh, write_vertex_normals=True, write_vertex_colors=True)
    raw_size_mb = os.path.getsize(raw_ply_path) / (1024 * 1024)
    cleaned_size_mb = os.path.getsize(cleaned_ply_path) / (1024 * 1024)
    print(f"Exported raw mesh PLY:     {raw_ply_path} ({raw_size_mb:.2f} MB)")
    print(f"Exported cleaned mesh PLY: {cleaned_ply_path} ({cleaned_size_mb:.2f} MB)")

    # Step 6: Reference mesh comparison if requested
    ref_stats = None
    if args.compare_mesh:
        ref_mesh_path = os.path.abspath(args.compare_mesh)
        print(f"Comparing reconstructed surface mesh with reference mesh {ref_mesh_path}...")
        ref_stats = evaluate_mesh_against_reference(
            query_points_world=np.asarray(cleaned_mesh.vertices),
            ref_mesh_path=ref_mesh_path,
            sample_size=10000,
            seed=42
        )
        print(f"Reference mesh comparison: Median = {ref_stats['median_distance_cm']:.2f} cm, Mean = {ref_stats['mean_distance_cm']:.2f} cm, P90 = {ref_stats['p90_distance_cm']:.2f} cm")

    # Step 7: Multi-angle previews
    t0_preview = time.time()
    preview_path = os.path.join(output_dir, "preview_mesh_multi_angle.png")
    camera_centers = np.array([np.array(f["pose_c2w"], dtype=np.float64)[:3, 3] for f in frames])
    generate_mesh_previews(cleaned_mesh, camera_centers, preview_path)
    t_preview = time.time() - t0_preview
    print(f"Multi-angle previews saved to {preview_path} ({t_preview:.2f}s)")

    # Measure peak RSS
    rusage = resource.getrusage(resource.RUSAGE_SELF)
    peak_rss_mb = rusage.ru_maxrss / (1024.0 * 1024.0) if sys.platform == "darwin" else rusage.ru_maxrss / 1024.0
    total_time = time.time() - t0_all

    # Step 8: Build and save manifest
    manifest_out = {
        "task": "T004",
        "description": "Surface mesh reconstruction from standardized RoomScan capture package (v1.0)",
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "package_directory": package_dir,
        "output_directory": output_dir,
        "package_metadata": {
            "scan_id": manifest.get("scan_id"),
            "profile": manifest.get("profile"),
            "source_type": manifest.get("source", {}).get("type"),
            "capabilities": manifest.get("capabilities", {})
        },
        "environment": {
            "python_version": sys.version,
            "open3d_version": o3d.__version__,
            "numpy_version": np.__version__,
            "opencv_version": cv2.__version__,
            "peak_process_rss_mb": peak_rss_mb
        },
        "spatial_bounding_and_volume": bounds_stats,
        "algorithm_configuration": vol_meta,
        "input_parameters": {
            "voxel_length_m": args.voxel_length,
            "actual_voxel_length_m": actual_voxel_length,
            "sdf_trunc_m": args.sdf_trunc,
            "cli_depth_min_m": cli_depth_min,
            "cli_depth_max_m": cli_depth_max,
            "package_min_valid_depth_m": pkg_depth_min,
            "package_max_valid_depth_m": pkg_depth_max,
            "effective_depth_min_m": eff_depth_min,
            "effective_depth_max_m": eff_depth_max,
            "effective_depth_range_m": [eff_depth_min, eff_depth_max],
            "depth_scale": 1000.0,
            "max_resolution": args.max_resolution
        },
        "scene_summary": {
            "package_frames_count": len(frames),
            "integrated_frames_count": int_stats["integrated_frames_count"],
            "total_valid_pixels_integrated": int_stats["total_valid_pixels"],
            "total_points_checked": int_stats["total_points_checked"],
            "total_points_clipped": int_stats["total_points_clipped"],
            "clipping_ratio": int_stats["clipping_ratio"],
            "volume_clipping_status": int_stats["volume_clipping_status"],
            "temporal_range_sec": [frames[0]["timestamp"], frames[-1]["timestamp"]],
            "temporal_duration_sec": frames[-1]["timestamp"] - frames[0]["timestamp"]
        },
        "mesh_metrics": {
            "raw_mesh_file": "surface_mesh_raw.ply",
            "cleaned_mesh_file": "surface_mesh.ply",
            "raw_file_size_mb": raw_size_mb,
            "cleaned_file_size_mb": cleaned_size_mb,
            "raw_vertex_count": mesh_data["raw_vertex_count"],
            "raw_triangle_count": mesh_data["raw_triangle_count"],
            "cleaned_vertex_count": mesh_data["cleaned_vertex_count"],
            "cleaned_triangle_count": mesh_data["cleaned_triangle_count"],
            "geometry_identical": mesh_data["geometry_identical"],
            "degenerate_triangles_removed": mesh_data["degenerate_triangles_removed"],
            "unreferenced_vertices_removed": mesh_data["unreferenced_vertices_removed"],
            "has_vertex_colors": mesh_data["has_vertex_colors"],
            "has_vertex_normals": mesh_data["has_vertex_normals"],
            "connected_components_count": mesh_data["connected_components_count"],
            "largest_component_triangles": mesh_data["largest_component_triangles"],
            "largest_component_triangle_ratio": mesh_data["largest_component_triangle_ratio"],
            "positive_area_triangles_count": mesh_data["positive_area_triangles_count"],
            "positive_area_triangles_ratio": mesh_data["positive_area_triangles_ratio"],
            "bounding_box_world_meters": mesh_data.get("bounding_box", {})
        },
        "reference_mesh_comparison": ref_stats,
        "reflection_filter": public_reflection_report,
        "timings_seconds": {
            "prepass_sec": t_prepass,
            "integration_sec": t_int,
            "mesh_extraction_sec": t_mesh,
            "preview_render_sec": t_preview,
            "total_workflow_sec": total_time
        }
    }

    manifest_path = os.path.join(output_dir, "mesh_manifest.json")
    with open(manifest_path, "w", encoding="utf-8") as fp:
        json.dump(manifest_out, fp, indent=2)

    print(f"Saved mesh manifest to {manifest_path}")
    print(f"Total workflow completed in {total_time:.2f}s (Peak RSS: {peak_rss_mb:.1f} MB).")
    print("================================================================================")
    return manifest_out


# ==============================================================================
# Standalone Unit Test Suite
# ==============================================================================

def run_tests() -> None:
    """Runs comprehensive unit tests for mesh_from_scan_package."""
    import tempfile
    import shutil
    import subprocess

    print("=== [Unit Tests T004] Running Scan Package Importer Test Suite ===")

    td = tempfile.mkdtemp(prefix="test_pkg_importer_")
    try:
        # Create minimal synthetic package
        os.makedirs(os.path.join(td, "rgb"), exist_ok=True)
        os.makedirs(os.path.join(td, "depth"), exist_ok=True)

        # Write 2 frames observing a synthetic wall at Z=2.0m
        # Camera 1 at origin [0, 0, 0] looking along +Z
        # Camera 2 at [0.5, 0, 0] looking along +Z
        depth_img = np.full((20, 20), 2000, dtype=np.uint16)
        color_img = np.full((20, 20, 3), 200, dtype=np.uint8)

        cv2.imwrite(os.path.join(td, "rgb", "f0.png"), color_img)
        cv2.imwrite(os.path.join(td, "depth", "f0.png"), depth_img)
        cv2.imwrite(os.path.join(td, "rgb", "f1.png"), color_img)
        cv2.imwrite(os.path.join(td, "depth", "f1.png"), depth_img)

        synth_manifest = {
            "version": "1.0.0",
            "scan_id": "synth_test_001",
            "created_at": "2026-11-18T12:00:00Z",
            "profile": "synchronized_rgbd_pose_v1",
            "source": {
                "type": "dataset_adapter",
                "dataset_provenance": {
                    "dataset_name": "SyntheticPlane",
                    "scene_id": "plane_room",
                    "split": "Training",
                    "reference_mesh_used_as_input": False
                }
            },
            "capabilities": {
                "has_rgb": True,
                "has_depth": True,
                "has_pose": True,
                "has_imu": False,
                "has_video": False
            },
            "synchronization": {
                "clock_type": "monotonic",
                "max_allowed_timestamp_diff_sec": 0.05
            },
            "coordinate_system": {
                "world_frame": "right_handed_z_up_gravity_aligned",
                "camera_frame": "pinhole_opencv_x_right_y_down_z_forward",
                "pose_convention": "camera_to_world_4x4_rigid"
            },
            "units": {
                "spatial_coordinates": "meters",
                "depth_values": "millimeters",
                "timestamps": "seconds"
            },
            "depth_specification": {
                "depth_type": "axial_z",
                "depth_format": "uint16_mm",
                "depth_scale": 1000.0,
                "invalid_depth_value": 0,
                "min_valid_depth_m": 0.1,
                "max_valid_depth_m": 5.0,
                "depth_registration": "aligned_to_rgb"
            },
            "frames": [
                {
                    "frame_id": "f0",
                    "timestamp": 1.0,
                    "rgb_path": "rgb/f0.png",
                    "depth_path": "depth/f0.png",
                    "intrinsics": {"width": 20, "height": 20, "fx": 20.0, "fy": 20.0, "cx": 10.0, "cy": 10.0},
                    "pose_c2w": [
                        [1.0, 0.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0]
                    ],
                    "tracking_quality": "normal",
                    "sensor_sync": {
                        "depth_delta_sec": 0.0,
                        "pose_delta_sec": 0.0,
                        "intrinsics_delta_sec": 0.0,
                        "max_delta_sec": 0.0
                    }
                },
                {
                    "frame_id": "f1",
                    "timestamp": 1.1,
                    "rgb_path": "rgb/f1.png",
                    "depth_path": "depth/f1.png",
                    "intrinsics": {"width": 20, "height": 20, "fx": 20.0, "fy": 20.0, "cx": 10.0, "cy": 10.0},
                    "pose_c2w": [
                        [1.0, 0.0, 0.0, 0.5],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0]
                    ],
                    "tracking_quality": "normal",
                    "sensor_sync": {
                        "depth_delta_sec": 0.0,
                        "pose_delta_sec": 0.0,
                        "intrinsics_delta_sec": 0.0,
                        "max_delta_sec": 0.0
                    }
                }
            ]
        }

        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(synth_manifest, fp)

        # Suite 1: Synthetic Planar Fixture via Scan Package
        print("[Test 1/5] Testing synthetic planar fixture via scan package...")
        orig, vlen, vl_act, bstats = compute_package_auto_bounds(td, synth_manifest, voxel_length=0.04)
        vol, _ = create_tsdf_volume("uniform_tsdf", voxel_length=vl_act, sdf_trunc=0.12, origin=orig, volume_length=vlen)
        int_res = integrate_package_mesh(vol, td, synth_manifest, volume_origin=orig, volume_length=vlen)
        assert int_res["volume_clipping_status"] == "unclipped"
        assert int_res["total_points_clipped"] == 0

        m_data = extract_and_verify_mesh(vol)
        assert m_data["cleaned_vertex_count"] > 0
        v_pts = np.asarray(m_data["cleaned_mesh"].vertices)
        # Wall is at Z = 2.0m
        z_errs = np.abs(v_pts[:, 2] - 2.0)
        mean_err_mm = float(np.mean(z_errs)) * 1000.0
        assert mean_err_mm < 10.0, f"Expected mean error < 10mm, got {mean_err_mm:.2f}mm"
        print(f"✔ Test 1 PASSED: Package reconstructed synthetic plane at Z=2.0m with mean error={mean_err_mm:.2f}mm.")

        # Suite 2: Package Portability Test (Moving package directory)
        print("\n[Test 2/5] Testing package portability across file locations...")
        td_moved = tempfile.mkdtemp(prefix="test_pkg_moved_")
        shutil.rmtree(td_moved)  # Copy full directory tree
        shutil.copytree(td, td_moved)

        # Run validator and importer on moved package
        rep_moved = validate_scan_package(td_moved)
        assert rep_moved["valid"] is True
        assert rep_moved["pipeline_compatible"] is True

        orig_m, vlen_m, vl_m, _ = compute_package_auto_bounds(td_moved, synth_manifest, voxel_length=0.04)
        assert np.allclose(orig, orig_m)
        assert np.isclose(vlen, vlen_m)
        print("✔ Test 2 PASSED: Package remains 100% functional and identical after moving/renaming directory.")
        shutil.rmtree(td_moved, ignore_errors=True)

        # Suite 3: Path Traversal & Missing File Security Protection
        print("\n[Test 3/5] Testing path traversal and missing file rejection in validator & importer...")
        malicious_manifest = json.loads(json.dumps(synth_manifest))
        malicious_manifest["frames"][0]["depth_path"] = "../../../etc/passwd"
        td_mal = tempfile.mkdtemp(prefix="test_pkg_mal_")
        shutil.copytree(td, td_mal, dirs_exist_ok=True)
        with open(os.path.join(td_mal, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(malicious_manifest, fp)

        rep_mal = validate_scan_package(td_mal)
        assert rep_mal["valid"] is False, "Validator must reject path traversal attempt"
        shutil.rmtree(td_mal, ignore_errors=True)

        # Test declared capability but missing real file
        td_missing = tempfile.mkdtemp(prefix="test_pkg_missing_")
        shutil.copytree(td, td_missing, dirs_exist_ok=True)
        os.remove(os.path.join(td_missing, "depth", "f0.png"))
        rep_missing = validate_scan_package(td_missing)
        assert rep_missing["valid"] is False, "Validator must reject package when declared depth file does not exist"
        shutil.rmtree(td_missing, ignore_errors=True)
        print("✔ Test 3 PASSED: Path traversal attack and missing data files strictly blocked.")

        # Suite 4: Missing Sensor Capability Rejection (Zero mocking)
        print("\n[Test 4/5] Testing missing sensor rejection without synthetic mock data...")
        no_depth_manifest = json.loads(json.dumps(synth_manifest))
        no_depth_manifest["capabilities"]["has_depth"] = False
        del no_depth_manifest["frames"][0]["depth_path"]
        del no_depth_manifest["frames"][1]["depth_path"]
        td_nodepth = tempfile.mkdtemp(prefix="test_pkg_nodepth_")
        shutil.copytree(td, td_nodepth, dirs_exist_ok=True)
        with open(os.path.join(td_nodepth, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(no_depth_manifest, fp)

        rep_nodepth = validate_scan_package(td_nodepth)
        assert rep_nodepth["valid"] is True, "Package without depth should pass schema if depth_path omitted"
        assert rep_nodepth["pipeline_compatible"] is False
        assert rep_nodepth["compatibility_status"] == "CAPABILITY_UNSUPPORTED"

        # Verify importer pipeline halts and produces no mesh
        class MockArgs:
            package_dir = td_nodepth
            output_dir = os.path.join(td_nodepth, "out")
            voxel_length = 0.04
            sdf_trunc = 0.12
            depth_min = 0.1
            depth_max = 5.0
            max_resolution = 350
            compare_mesh = None

        pipeline_halted = False
        try:
            run_package_pipeline(MockArgs())
        except RuntimeError as e:
            pipeline_halted = True
            assert "CAPABILITY_UNSUPPORTED" in str(e) or "has_depth=false" in str(e).lower()
        assert pipeline_halted, "Pipeline must halt with RuntimeError when sensor capabilities are missing"
        assert not os.path.exists(os.path.join(td_nodepth, "out", "surface_mesh.ply")), "No mesh must be generated"

        shutil.rmtree(td_nodepth, ignore_errors=True)
        print("✔ Test 4 PASSED: Missing depth sensor correctly halted as CAPABILITY_UNSUPPORTED without mock output.")

        # Suite 5: Rotated & Translated Pose Geometric Fixture via Real Importer
        print("\n[Test 5/5] Testing rotated & translated pose geometric fixture through real importer...")
        td_rot = tempfile.mkdtemp(prefix="test_pkg_rot_")
        os.makedirs(os.path.join(td_rot, "rgb"), exist_ok=True)
        os.makedirs(os.path.join(td_rot, "depth"), exist_ok=True)

        # Wall in world coordinates at analytical plane X_world = 3.0 m.
        # Camera 1 at [1.0, 2.0, 0.0] rotated 90 degrees CCW around Y:
        # Camera optical axis (+Z_cam) points towards +X_world.
        # Axial distance to wall = 2.0 m (2000 mm).
        # Camera 2 at [1.0, 2.3, 0.0] with same rotation.
        rot_y_90 = [
            [0.0, 0.0, 1.0, 1.0],
            [0.0, 1.0, 0.0, 2.0],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ]
        rot_y_90_f1 = [
            [0.0, 0.0, 1.0, 1.0],
            [0.0, 1.0, 0.0, 2.3],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ]

        # Resolution 40x40, fx=fy=40, cx=cy=20
        depth_rot = np.full((40, 40), 2000, dtype=np.uint16)
        color_rot = np.full((40, 40, 3), 180, dtype=np.uint8)
        cv2.imwrite(os.path.join(td_rot, "rgb", "f0.png"), color_rot)
        cv2.imwrite(os.path.join(td_rot, "depth", "f0.png"), depth_rot)
        cv2.imwrite(os.path.join(td_rot, "rgb", "f1.png"), color_rot)
        cv2.imwrite(os.path.join(td_rot, "depth", "f1.png"), depth_rot)

        rot_manifest = {
            "version": "1.0.0",
            "scan_id": "synth_rot_test_001",
            "created_at": "2026-11-18T12:00:00Z",
            "profile": "synchronized_rgbd_pose_v1",
            "source": {
                "type": "dataset_adapter",
                "dataset_provenance": {
                    "dataset_name": "SyntheticPlane",
                    "scene_id": "plane_room_rot",
                    "split": "Training",
                    "reference_mesh_used_as_input": False
                }
            },
            "capabilities": {
                "has_rgb": True,
                "has_depth": True,
                "has_pose": True,
                "has_imu": False,
                "has_video": False
            },
            "synchronization": {
                "clock_type": "monotonic",
                "max_allowed_timestamp_diff_sec": 0.05
            },
            "coordinate_system": {
                "world_frame": "right_handed_z_up_gravity_aligned",
                "camera_frame": "pinhole_opencv_x_right_y_down_z_forward",
                "pose_convention": "camera_to_world_4x4_rigid"
            },
            "units": {
                "spatial_coordinates": "meters",
                "depth_values": "millimeters",
                "timestamps": "seconds"
            },
            "depth_specification": {
                "depth_type": "axial_z",
                "depth_format": "uint16_mm",
                "depth_scale": 1000.0,
                "invalid_depth_value": 0,
                "min_valid_depth_m": 0.1,
                "max_valid_depth_m": 5.0,
                "depth_registration": "aligned_to_rgb"
            },
            "frames": [
                {
                    "frame_id": "f0",
                    "timestamp": 1.0,
                    "rgb_path": "rgb/f0.png",
                    "depth_path": "depth/f0.png",
                    "intrinsics": {"width": 40, "height": 40, "fx": 40.0, "fy": 40.0, "cx": 20.0, "cy": 20.0},
                    "pose_c2w": rot_y_90,
                    "tracking_quality": "normal",
                    "sensor_sync": {
                        "depth_delta_sec": 0.0,
                        "pose_delta_sec": 0.0,
                        "intrinsics_delta_sec": 0.0,
                        "max_delta_sec": 0.0
                    }
                },
                {
                    "frame_id": "f1",
                    "timestamp": 1.1,
                    "rgb_path": "rgb/f1.png",
                    "depth_path": "depth/f1.png",
                    "intrinsics": {"width": 40, "height": 40, "fx": 40.0, "fy": 40.0, "cx": 20.0, "cy": 20.0},
                    "pose_c2w": rot_y_90_f1,
                    "tracking_quality": "normal",
                    "sensor_sync": {
                        "depth_delta_sec": 0.0,
                        "pose_delta_sec": 0.0,
                        "intrinsics_delta_sec": 0.0,
                        "max_delta_sec": 0.0
                    }
                }
            ]
        }

        with open(os.path.join(td_rot, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(rot_manifest, fp)

        # Validate package
        rep_rot = validate_scan_package(td_rot)
        assert rep_rot["valid"] is True, f"Validation errors: {rep_rot['errors']}"
        assert rep_rot["pipeline_compatible"] is True

        # Run through real importer pipeline
        orig_r, vlen_r, vl_act_r, bstats_r = compute_package_auto_bounds(td_rot, rot_manifest, voxel_length=0.04)
        vol_r, _ = create_tsdf_volume("uniform_tsdf", voxel_length=vl_act_r, sdf_trunc=0.12, origin=orig_r, volume_length=vlen_r)
        int_res_r = integrate_package_mesh(vol_r, td_rot, rot_manifest, volume_origin=orig_r, volume_length=vlen_r)
        assert int_res_r["volume_clipping_status"] == "unclipped"
        assert int_res_r["total_points_clipped"] == 0

        m_data_r = extract_and_verify_mesh(vol_r)
        assert m_data_r["cleaned_vertex_count"] > 0
        v_pts_r = np.asarray(m_data_r["cleaned_mesh"].vertices)

        # Analytical ground truth: all points must lie on plane X = 3.0 m
        x_errs = np.abs(v_pts_r[:, 0] - 3.0)
        mean_x_err_mm = float(np.mean(x_errs)) * 1000.0
        max_x_err_mm = float(np.max(x_errs)) * 1000.0
        assert mean_x_err_mm < 5.0, f"Expected mean error < 5mm, got {mean_x_err_mm:.2f}mm"
        assert max_x_err_mm < 15.0, f"Expected max error < 15mm, got {max_x_err_mm:.2f}mm"

        # Check that Y and Z coordinates span around the rotated camera's view
        assert np.min(v_pts_r[:, 1]) < 2.0 < np.max(v_pts_r[:, 1])
        assert np.min(v_pts_r[:, 2]) < 0.0 < np.max(v_pts_r[:, 2])

        shutil.rmtree(td_rot, ignore_errors=True)
        print(f"✔ Test 5 PASSED: Real importer verified rotated & translated camera pose on analytical world plane X=3.0m (mean error = {mean_x_err_mm:.2f} mm, max error = {max_x_err_mm:.2f} mm).")

        # Suite 6: Effective Depth Range Intersection (Package narrower than CLI) (R3)
        print("\n[Test 6/7] Testing effective depth range intersection (package narrower than CLI)...")
        td_narrow = tempfile.mkdtemp(prefix="test_pkg_narrow_")
        shutil.copytree(td, td_narrow, dirs_exist_ok=True)
        narrow_manifest = json.loads(json.dumps(synth_manifest))
        narrow_manifest["depth_specification"]["min_valid_depth_m"] = 1.2
        narrow_manifest["depth_specification"]["max_valid_depth_m"] = 2.8
        with open(os.path.join(td_narrow, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(narrow_manifest, fp)

        class NarrowArgs:
            package_dir = td_narrow
            output_dir = os.path.join(td_narrow, "out")
            voxel_length = 0.04
            sdf_trunc = 0.12
            depth_min = 0.1
            depth_max = 5.0
            max_resolution = 350
            compare_mesh = None

        m_out = run_package_pipeline(NarrowArgs())
        assert m_out["input_parameters"]["effective_depth_min_m"] == 1.2
        assert m_out["input_parameters"]["effective_depth_max_m"] == 2.8
        assert m_out["input_parameters"]["effective_depth_range_m"] == [1.2, 2.8]
        shutil.rmtree(td_narrow, ignore_errors=True)
        print("✔ Test 6 PASSED: Effective depth range computed as exact intersection [1.2m, 2.8m] and recorded in manifest.")

        # Suite 7: Empty Depth Range Intersection Rejection (R3)
        print("\n[Test 7/7] Testing empty depth range intersection rejection...")
        td_empty = tempfile.mkdtemp(prefix="test_pkg_empty_")
        shutil.copytree(td, td_empty, dirs_exist_ok=True)
        empty_manifest = json.loads(json.dumps(synth_manifest))
        empty_manifest["depth_specification"]["min_valid_depth_m"] = 4.0
        empty_manifest["depth_specification"]["max_valid_depth_m"] = 5.0
        with open(os.path.join(td_empty, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(empty_manifest, fp)

        class DisjointArgs:
            package_dir = td_empty
            output_dir = os.path.join(td_empty, "out")
            voxel_length = 0.04
            sdf_trunc = 0.12
            depth_min = 0.1
            depth_max = 3.0
            max_resolution = 350
            compare_mesh = None

        empty_rejected = False
        try:
            run_package_pipeline(DisjointArgs())
        except ValueError as e:
            empty_rejected = True
            assert "Empty depth range intersection" in str(e)
        assert empty_rejected, "Pipeline must reject disjoint/empty depth range intersection"
        assert not os.path.exists(os.path.join(td_empty, "out", "surface_mesh.ply"))
        shutil.rmtree(td_empty, ignore_errors=True)
        print("✔ Test 7 PASSED: Empty depth range intersection strictly rejected with clear diagnosis.")

        print("\n=== [Unit Tests T004] ALL 7 IMPORTER TEST SUITES PASSED! ===")

    finally:
        shutil.rmtree(td, ignore_errors=True)


def main():
    parser = argparse.ArgumentParser(description="RoomScan AI — Scan Package Mesh Reconstruction (T004)")
    parser.add_argument("--package-dir", type=str, help="Path to the standardized scan package directory")
    parser.add_argument("--output-dir", type=str, help="Directory to save reconstruction outputs")
    parser.add_argument("--voxel-length", type=float, default=0.04, help="Target voxel size in meters (default: 0.04m)")
    parser.add_argument("--sdf-trunc", type=float, default=0.12, help="SDF truncation distance in meters (default: 0.12m)")
    parser.add_argument("--depth-min", type=float, default=0.1, help="Minimum valid depth in meters (default: 0.1m)")
    parser.add_argument("--depth-max", type=float, default=5.0, help="Maximum valid depth in meters (default: 5.0m)")
    parser.add_argument("--max-resolution", type=int, default=350, help="Maximum voxel grid resolution limit (default: 350)")
    parser.add_argument("--compare-mesh", type=str, default=None, help="Optional path to reference mesh PLY for geometric comparison")
    parser.add_argument("--reflection-filter", action=argparse.BooleanOptionalAction, default=True, help="Enable geometric reflection filtering")
    parser.add_argument("--run-tests", action="store_true", help="Run standalone test suites and exit")

    args = parser.parse_args()

    if args.run_tests:
        run_tests()
        sys.exit(0)

    if not args.package_dir or not args.output_dir:
        parser.print_help()
        sys.exit(1)

    run_package_pipeline(args)


if __name__ == "__main__":
    main()
