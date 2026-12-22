#!/usr/bin/env python3
"""
RoomScan AI — M3 Structured Room Geometry Extraction CLI (T006)
================================================================================
Extracts floor, ceiling (when observed), structural vertical walls, rejected
furniture planes, 2D X/Y footprint, and room_shell.obj from a T004-reconstructed
TSDF mesh (and its mesh_manifest.json) or directly from a T004 scan package.

Usage:
  python3 engine/scripts/extract_room_structure.py \
    --mesh-manifest outputs/T006/runs/41069042/tsdf/mesh_manifest.json \
    --output-dir outputs/T006/runs/41069042/baseline \
    --scene-id 41069042 \
    --run-id full_scene
"""

import argparse
import json
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ENGINE_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
if ENGINE_ROOT not in sys.path:
    sys.path.insert(0, ENGINE_ROOT)
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from roomscan_engine.layout.extractor import extract_room_structure_from_mesh_or_manifest


def _parse_roi_args(roi_config_path: str, roi_box: str):
    if roi_config_path:
        with open(roi_config_path, "r", encoding="utf-8") as fp:
            return json.load(fp)
    if roi_box:
        parts = [float(x.strip()) for x in roi_box.split(",")]
        if len(parts) not in (4, 6):
            raise ValueError("--roi-box expects 4 or 6 comma-separated floats: xmin,xmax,ymin,ymax[,zmin,zmax]")
        bounds = {
            "x_min": parts[0],
            "x_max": parts[1],
            "y_min": parts[2],
            "y_max": parts[3],
        }
        if len(parts) == 6:
            bounds["z_min"] = parts[4]
            bounds["z_max"] = parts[5]
        return {"mode": "axis_aligned_box", "bounds": bounds}
    return None


def main():
    parser = argparse.ArgumentParser(description="RoomScan AI — M3 Room Structure Extraction CLI (T006)")
    parser.add_argument("--mesh", type=str, default=None, help="Path to reconstructed mesh (.ply/.obj)")
    parser.add_argument("--mesh-manifest", type=str, default=None, help="Path to mesh_manifest.json produced by T004 importer")
    parser.add_argument("--output-dir", type=str, required=True, help="Output directory for room_structure.json, OBJ, previews")
    parser.add_argument("--scene-id", type=str, default=None, help="Scene identifier")
    parser.add_argument("--run-id", type=str, default="baseline_01", help="Run identifier")
    parser.add_argument("--roi-config", type=str, default=None, help="Path to reproducible ROI JSON config")
    parser.add_argument("--roi-box", type=str, default=None, help="Inline ROI box: xmin,xmax,ymin,ymax[,zmin,zmax]")
    parser.add_argument("--sample-points", type=int, default=120000, help="Deterministic mesh surface samples (default 120000)")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic PRNG seed (default 42)")
    parser.add_argument("--distance-thresh", type=float, default=0.04, help="RANSAC plane inlier threshold in meters (default 0.04)")
    parser.add_argument("--min-wall-height", type=float, default=0.70, help="Min wall vertical span in meters (default 0.70)")
    parser.add_argument("--min-wall-length", type=float, default=0.60, help="Min wall horizontal span in meters (default 0.60)")
    parser.add_argument("--max-corner-gap", type=float, default=1.25, help="Max gap (m) to extrapolate adjacent walls to corner (default 1.25)")
    parser.add_argument("--max-wall-support-gap", type=float, default=0.30, help="Max projected sample spacing within observed wall support (m); larger holes stay unknown")
    parser.add_argument("--snap-tolerance-deg", type=float, default=6.0, help="Selective Manhattan snap tolerance in degrees (default 6.0)")
    parser.add_argument("--no-snap", action="store_true", help="Disable selective Manhattan snapping")

    args = parser.parse_args()
    if not args.mesh and not args.mesh_manifest:
        parser.error("Must provide --mesh or --mesh-manifest")

    roi_config = _parse_roi_args(args.roi_config, args.roi_box)

    print("=" * 80)
    print("RoomScan AI — M3 Room Structure Extraction (T006)")
    print("=" * 80)
    res = extract_room_structure_from_mesh_or_manifest(
        output_dir=os.path.abspath(args.output_dir),
        mesh_path=args.mesh,
        mesh_manifest_path=args.mesh_manifest,
        scene_id=args.scene_id,
        run_id=args.run_id,
        roi_config=roi_config,
        sample_points=args.sample_points,
        seed=args.seed,
        distance_thresh=args.distance_thresh,
        min_wall_height_m=args.min_wall_height,
        min_wall_length_m=args.min_wall_length,
        max_corner_gap_m=args.max_corner_gap,
        max_wall_support_gap_m=args.max_wall_support_gap,
        snap_tolerance_deg=args.snap_tolerance_deg,
        enable_manhattan_snap=not args.no_snap,
    )

    dims = res["dimensions"]
    fp = res["footprint"]
    print(f"Scene:            {res['scene_id']} (Run: {res['run_id']})")
    print(f"Status:           {res['status']} — {res['status_reason']}")
    print(f"Floor:            {res['floor']['status']} (z={dims['floor_elevation_z_m']})")
    print(f"Ceiling:          {res['ceiling']['status']} (z={dims['ceiling_elevation_z_m']})")
    print(f"Walls detected:   {len(res['walls'])} | Rejected candidates: {len(res['rejected_candidates'])}")
    print(f"Footprint:        {fp['closure_status']} | Valid={fp['is_valid_polygon']} | Area={dims['footprint_area_m2']} m2")
    print(f"Height / Volume:  {dims['room_height_m']} m / {dims['room_volume_m3']} m3")
    print(f"Outputs written:  {os.path.abspath(args.output_dir)}")
    print("=" * 80)


if __name__ == "__main__":
    main()
