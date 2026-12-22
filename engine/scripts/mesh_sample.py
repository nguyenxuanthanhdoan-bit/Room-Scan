#!/usr/bin/env python3
"""
mesh_sample.py - RoomScan AI Surface Mesh Reconstruction CLI (T003 - Rev 3)

Reconstructs a colored 3D surface triangle mesh from RGB-D video frames and camera trajectory
using Open3D TSDF Volume Integration with strict geometric verification, auto-bounds, and bounded memory:
1. Audits scene modalities with 1:1 synchronized valid files and timestamps across all modalities.
2. Selects frames distributed evenly across the full duration of the sequence.
3. Spatial scene bounding: Scans 100% of valid depth pixels in a fast prepass using exact CLI tolerance
   and strict/skip-invalid policy to determine the true unclipped 3D bounding box with safety margins.
4. Budget enforcement: Enforces max_resolution limit across both auto-bounds and explicit ROI prior to allocation.
5. Stream integration: Integrates frames one-by-one directly into the TSDF volume (zero large raw point buffers).
6. Strict contract enforcement: Enforces 1:1 RGB-D resolution match, masks depth outside [depth_min, depth_max],
   and halts/skips when 0 valid pixels remain in range.
7. 100% clipping verification: Evaluates every single valid 3D point against volume bounds to verify unclipped/cropped status.
8. Strictly verifies extrinsics convention: Passes World-to-Camera matrix (T_w2c = inv(T_c2w)) to Open3D integrate().
9. Depth scale conversion (depth_scale=1000.0) converts uint16 mm depth to meters.
10. Extracts surface triangle mesh via Marching Cubes, validates triangle indices, vertex colors, and positive areas.
11. Exports both raw mesh (surface_mesh_raw.ply) and cleaned mesh (surface_mesh.ply).
12. Produces non-overlapping multi-angle surface previews (Poly3DCollection) with equal aspect ratio and trajectory overlay.
13. Comprehensive unit test suite with 9 suites including production planar fixture, pixel (1,1) outlier fixture,
    prepass tolerance sync, resolution budget clamping, shifted scene auto-bounds, and end-to-end CLI execution.
"""

import os
import sys
import json
import time
import argparse
import tempfile
import resource
import subprocess
from typing import Dict, Any, Tuple, Optional, List
import numpy as np
from PIL import Image
import cv2
import open3d as o3d
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# Ensure local scripts directory is importable
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arkit_utils import (
    extract_frame_stem,
    load_trajectory,
    audit_scene,
    find_matching_frame,
    backproject_frame,
    compare_with_reference_mesh,
    evaluate_mesh_against_reference,
    select_frames_to_fuse
)


OPEN3D_UNIFORM_TSDF_DOC = "https://www.open3d.org/docs/release/python_api/open3d.pipelines.integration.UniformTSDFVolume.html"
OPEN3D_SCALABLE_TSDF_DOC = "https://www.open3d.org/docs/release/python_api/open3d.pipelines.integration.ScalableTSDFVolume.html"


def parse_args():
    parser = argparse.ArgumentParser(
        description="Reconstruct a colored 3D surface triangle mesh from RGB-D frames and camera poses using TSDF integration."
    )
    parser.add_argument(
        "--scene-dir",
        type=str,
        default="data/sample_room/42445173/42445173_frames",
        help="Path to the scene directory containing lowres_wide, lowres_depth, lowres_wide_intrinsics, and lowres_wide.traj"
    )
    parser.add_argument(
        "--output-dir",
        type=str,
        default="outputs/T003/rev3",
        help="Path to output directory for mesh artifacts (default: outputs/T003/rev3)"
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        default=150,
        help="Maximum number of frames to integrate, distributed across the entire duration (default: 150)"
    )
    parser.add_argument(
        "--frame-stride",
        type=int,
        default=None,
        help="Optional stride to select every N-th frame. If specified with --max-frames, limits to max-frames."
    )
    parser.add_argument(
        "--voxel-length",
        type=float,
        default=0.04,
        help="TSDF voxel length in meters (default: 0.04m = 4cm)"
    )
    parser.add_argument(
        "--sdf-trunc",
        type=float,
        default=0.12,
        help="TSDF truncation distance in meters (default: 0.12m = 3 * voxel_length)"
    )
    parser.add_argument(
        "--depth-min",
        type=float,
        default=0.1,
        help="Minimum valid depth in meters (default: 0.1m)"
    )
    parser.add_argument(
        "--depth-max",
        type=float,
        default=5.0,
        help="Maximum valid depth in meters (default: 5.0m for indoor room boundaries)"
    )
    parser.add_argument(
        "--max-timestamp-diff",
        type=float,
        default=0.05,
        help="Maximum allowed timestamp difference in seconds for trajectory matching (default: 0.05s = 50ms)"
    )
    parser.add_argument(
        "--algorithm",
        type=str,
        choices=["uniform_tsdf", "scalable_tsdf"],
        default="uniform_tsdf",
        help="TSDF Volume algorithm: 'uniform_tsdf' (default, bounded RAM, stable grid) or 'scalable_tsdf'"
    )
    parser.add_argument(
        "--auto-bounds",
        action="store_true",
        default=True,
        help="Automatically compute scene bounding box and origin from selected frames to prevent clipping (default: True)"
    )
    parser.add_argument(
        "--no-auto-bounds",
        action="store_false",
        dest="auto_bounds",
        help="Disable auto-bounds and use explicit --volume-length and --origin"
    )
    parser.add_argument(
        "--volume-length",
        type=float,
        default=None,
        help="Explicit length of uniform TSDF bounding cube in meters (optional, overrides auto-bounds)"
    )
    parser.add_argument(
        "--origin",
        type=float,
        nargs=3,
        default=None,
        help="Explicit origin [X, Y, Z] of uniform TSDF cube in world coordinates (optional, overrides auto-bounds)"
    )
    parser.add_argument(
        "--max-resolution",
        type=int,
        default=350,
        help="Maximum grid resolution per dimension for UniformTSDFVolume to bound RAM usage (default: 350)"
    )
    parser.add_argument(
        "--compare-mesh",
        type=str,
        nargs="?",
        const="data/sample_room/ground_truth_mesh.ply",
        default=None,
        help="Compare reconstructed surface mesh with reference mesh (default: data/sample_room/ground_truth_mesh.ply)"
    )
    parser.add_argument(
        "--skip-invalid",
        action="store_true",
        help="Skip invalid frames and log them in manifest rather than halting strictly on the first error."
    )
    parser.add_argument(
        "--run-tests",
        action="store_true",
        help="Execute the comprehensive verification unit test suite and exit."
    )
    return parser.parse_args()


def validate_cli_args(args) -> None:
    """
    Validates CLI arguments strictly prior to processing the scene.
    Rejects invalid types, non-positive counts, negative thresholds, and NaN values.
    """
    if args.voxel_length is None or not np.isfinite(args.voxel_length) or args.voxel_length <= 0.0:
        raise ValueError(f"Invalid voxel_length: must be a finite positive number, got {args.voxel_length}")

    if args.sdf_trunc is None or not np.isfinite(args.sdf_trunc) or args.sdf_trunc <= 0.0:
        raise ValueError(f"Invalid sdf_trunc: must be a finite positive number, got {args.sdf_trunc}")

    if args.max_frames is not None:
        if args.max_frames <= 0 or not float(args.max_frames).is_integer():
            raise ValueError(f"Invalid max_frames: must be a positive integer, got {args.max_frames}")

    if args.frame_stride is not None:
        if args.frame_stride <= 0 or not float(args.frame_stride).is_integer():
            raise ValueError(f"Invalid frame_stride: must be a positive integer, got {args.frame_stride}")

    if args.depth_min is None or not np.isfinite(args.depth_min) or args.depth_min <= 0.0:
        raise ValueError(f"Invalid depth_min: must be a finite positive number, got {args.depth_min}")

    if args.depth_max is None or not np.isfinite(args.depth_max) or args.depth_max <= args.depth_min:
        raise ValueError(f"Invalid depth_max: must be a finite number greater than depth_min ({args.depth_min}), got {args.depth_max}")

    if args.max_timestamp_diff is None or not np.isfinite(args.max_timestamp_diff) or args.max_timestamp_diff < 0.0:
        raise ValueError(f"Invalid max_timestamp_diff: must be a finite non-negative number, got {args.max_timestamp_diff}")

    if args.volume_length is not None:
        if not np.isfinite(args.volume_length) or args.volume_length <= 0.0:
            raise ValueError(f"Invalid volume_length: must be a finite positive number, got {args.volume_length}")

    if args.origin is not None:
        if len(args.origin) != 3 or not all(np.isfinite(args.origin)):
            raise ValueError(f"Invalid origin: must be 3 finite numbers, got {args.origin}")

    if args.max_resolution is None or args.max_resolution < 50:
        raise ValueError(f"Invalid max_resolution: must be >= 50, got {args.max_resolution}")


# ==============================================================================
# 1. Canonical Shared RGB-D Processing & Bounding Prepass (100% Pixels Scanned)
# ==============================================================================

def _resolve_frame_data(frame_item: Dict[str, Any], need_rgb: bool = False):
    """
    Standard frame data resolver for both ARKitScenes and ScanPackage formats.
    Loads and strictly validates uint16 depth, intrinsics, 4x4 pose, and RGB image.
    """
    fid = frame_item.get("frame_id", "unknown")

    # 1. Depth
    depth_raw = frame_item.get("depth_raw")
    if depth_raw is None:
        depth_path = frame_item.get("depth_path")
        if not depth_path or not os.path.exists(depth_path):
            raise ValueError(f"Frame '{fid}': depth file does not exist: {depth_path}")
        depth_raw = cv2.imread(depth_path, cv2.IMREAD_UNCHANGED)
        if depth_raw is None:
            raise ValueError(f"Frame '{fid}': failed to read depth image from {depth_path}")
    if depth_raw.ndim != 2:
        raise ValueError(f"Frame '{fid}': depth image must be 2D single-channel, got shape {depth_raw.shape}")
    if depth_raw.dtype != np.uint16:
        raise ValueError(f"Frame '{fid}': depth image must be uint16 in millimeters, got {depth_raw.dtype}")

    # 2. Intrinsics
    intr = frame_item.get("intrinsics")
    if intr is None and "intrinsics_path" in frame_item:
        with open(frame_item["intrinsics_path"], "r", encoding="utf-8") as fp:
            tokens = fp.read().strip().split()
            if len(tokens) != 6:
                raise ValueError(f"Expected 6 tokens in intrinsics file {frame_item['intrinsics_path']}, got {len(tokens)}")
            w_raw, h_raw, fx, fy, cx, cy = map(float, tokens)
            intr = (int(w_raw), int(h_raw), float(fx), float(fy), float(cx), float(cy))
    elif isinstance(intr, dict):
        intr = (int(intr["width"]), int(intr["height"]), float(intr["fx"]), float(intr["fy"]), float(intr["cx"]), float(intr["cy"]))
    elif isinstance(intr, (tuple, list)):
        intr = (int(intr[0]), int(intr[1]), float(intr[2]), float(intr[3]), float(intr[4]), float(intr[5]))
    else:
        raise ValueError(f"Frame '{fid}': missing or invalid intrinsics")

    int_w, int_h, fx, fy, cx, cy = intr
    h_d, w_d = depth_raw.shape
    if (w_d, h_d) != (int_w, int_h):
        raise ValueError(f"Resolution mismatch: depth is ({w_d}x{h_d}) but intrinsics specify ({int_w}x{int_h})")

    # 3. Pose
    pose = frame_item.get("pose_c2w")
    if pose is None:
        raise ValueError(f"Frame '{fid}': missing pose_c2w")
    T_c2w = np.array(pose, dtype=np.float64)
    if T_c2w.shape != (4, 4):
        raise ValueError(f"Frame '{fid}': pose_c2w must be 4x4 matrix, got {T_c2w.shape}")

    # 4. Color RGB (only if requested)
    color_rgb = None
    if need_rgb:
        color_rgb = frame_item.get("color_rgb")
        if color_rgb is None:
            rgb_path = frame_item.get("rgb_path")
            if not rgb_path or not os.path.exists(rgb_path):
                raise ValueError(f"Frame '{fid}': RGB file does not exist: {rgb_path}")
            color_bgr = cv2.imread(rgb_path)
            if color_bgr is None:
                raise ValueError(f"Frame '{fid}': failed to read color image from {rgb_path}")
            color_rgb = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2RGB)
        h_c, w_c = color_rgb.shape[:2]
        if (w_c, h_c) != (int_w, int_h):
            raise ValueError(f"Resolution mismatch: RGB is ({w_c}x{h_c}) but depth/intrinsics specify ({int_w}x{int_h})")

    return fid, depth_raw, color_rgb, intr, T_c2w


def compute_canonical_auto_bounds(
    frames_stream,
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    sdf_trunc: float = 0.12,
    voxel_length: float = 0.04,
    max_resolution: int = 350,
    skip_invalid: bool = False
) -> Tuple[List[float], float, float, Dict[str, Any]]:
    """
    Canonical auto-bounds algorithm: scans 100% of valid depth pixels across all frames in stream
    (zero subsampling, O(1) frame memory). Enforces resolution budget clamping prior to allocation.
    """
    min_pt = np.array([np.inf, np.inf, np.inf], dtype=np.float64)
    max_pt = np.array([-np.inf, -np.inf, -np.inf], dtype=np.float64)
    min_depth_mm = int(np.ceil(depth_min * 1000.0))
    max_depth_mm = int(np.floor(depth_max * 1000.0))
    valid_frames_count = 0
    total_valid_pixels_scanned = 0
    skipped_frames = []

    for item in frames_stream:
        fid = item.get("frame_id", "unknown")
        try:
            _, depth_raw, _, intr, T_c2w = _resolve_frame_data(item, need_rgb=False)
            int_w, int_h, fx, fy, cx, cy = intr

            valid_mask = (depth_raw >= min_depth_mm) & (depth_raw <= max_depth_mm)
            valid_count = int(np.sum(valid_mask))
            if valid_count == 0:
                raise ValueError(
                    f"Frame {fid} has 0 valid depth pixels within [{depth_min:.2f}m, {depth_max:.2f}m] "
                    f"(raw depth range in mm: [{int(depth_raw.min())}, {int(depth_raw.max())}])"
                )

            v_idx, u_idx = np.where(valid_mask)
            z_m = depth_raw[v_idx, u_idx].astype(np.float64) / 1000.0
            x_cam = (u_idx - cx) * z_m / fx
            y_cam = (v_idx - cy) * z_m / fy
            pts_cam = np.stack([x_cam, y_cam, z_m], axis=-1)

            pts_w = (pts_cam @ T_c2w[:3, :3].T) + T_c2w[:3, 3]

            min_pt = np.minimum(min_pt, pts_w.min(axis=0))
            max_pt = np.maximum(max_pt, pts_w.max(axis=0))
            valid_frames_count += 1
            total_valid_pixels_scanned += len(pts_w)

        except Exception as e:
            if not skip_invalid:
                raise RuntimeError(f"Strict auto-bounds prepass halted on frame '{fid}': {str(e)}") from e
            skipped_frames.append({"frame_id": fid, "reason": str(e)})

    if valid_frames_count == 0 or np.isinf(min_pt[0]):
        raise RuntimeError("Auto-bounds prepass could not find any valid 3D points across frames.")

    margin = max(sdf_trunc * 2.0, 0.35)
    min_bound = min_pt - margin
    max_bound = max_pt + margin
    spans = max_bound - min_bound

    vol_length = float(np.max(spans))
    vol_length = float(np.ceil(vol_length * 2.0) / 2.0)

    origin = [float(min_bound[0]), float(min_bound[1]), float(min_bound[2])]

    calc_res = int(np.ceil(vol_length / voxel_length))
    actual_voxel_length = voxel_length
    coarsened = False
    if calc_res > max_resolution:
        actual_voxel_length = float(vol_length / max_resolution)
        calc_res = max_resolution
        coarsened = True

    stats = {
        "observed_min_world_m": [float(min_pt[i]) for i in range(3)],
        "observed_max_world_m": [float(max_pt[i]) for i in range(3)],
        "observed_span_world_m": [float(max_pt[i] - min_pt[i]) for i in range(3)],
        "safety_margin_m": margin,
        "volume_length_m": vol_length,
        "origin_world_m": origin,
        "grid_resolution": calc_res,
        "requested_voxel_length_m": float(voxel_length),
        "actual_voxel_length_m": float(actual_voxel_length),
        "max_resolution_limit": max_resolution,
        "coarsened_due_to_budget": coarsened,
        "voxel_count": calc_res ** 3,
        "estimated_voxel_ram_mb": float((calc_res ** 3) * 16.0 / (1024.0 * 1024.0)),
        "total_valid_pixels_scanned": total_valid_pixels_scanned,
        "prepass_skipped_frames": skipped_frames
    }
    return origin, vol_length, actual_voxel_length, stats


def compute_auto_bounds(
    audit: Dict[str, Any],
    selected_files: List[str],
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    sdf_trunc: float = 0.12,
    voxel_length: float = 0.04,
    max_timestamp_diff: float = 0.05,
    skip_invalid: bool = False,
    max_resolution: int = 350
) -> Tuple[List[float], float, float, Dict[str, Any]]:
    """Adapter wrapping ARKitScenes frames into canonical auto-bounds."""
    def _arkit_stream():
        for f in selected_files:
            stem = extract_frame_stem(f)
            try:
                matched = find_matching_frame(audit, target_frame_id=stem, max_diff=max_timestamp_diff)
            except Exception as e:
                if not skip_invalid:
                    raise RuntimeError(f"Strict auto-bounds prepass halted on frame '{stem}': {str(e)}") from e
                continue
            yield {
                "frame_id": stem,
                "timestamp": float(matched["ref_timestamp"]),
                "depth_path": matched["depth_path"],
                "rgb_path": matched["rgb_path"],
                "intrinsics_path": matched["intr_path"],
                "pose_c2w": matched["pose_c2w"],
                "matched_info": matched
            }

    return compute_canonical_auto_bounds(
        _arkit_stream(),
        depth_min=depth_min,
        depth_max=depth_max,
        sdf_trunc=sdf_trunc,
        voxel_length=voxel_length,
        max_resolution=max_resolution,
        skip_invalid=skip_invalid
    )


def create_tsdf_volume(
    algorithm: str = "uniform_tsdf",
    voxel_length: float = 0.04,
    sdf_trunc: float = 0.12,
    volume_length: float = 12.0,
    origin: Optional[List[float]] = None,
    max_resolution: int = 350
):
    """
    Creates and configures an Open3D TSDF Volume instance.
    Enforces max_resolution budget check on BOTH auto and explicit ROI configurations.
    """
    if algorithm == "uniform_tsdf":
        calc_res = int(np.round(volume_length / voxel_length))
        actual_voxel_len = voxel_length
        coarsened = False

        # Budget resolution check prior to allocation
        if calc_res > max_resolution:
            actual_voxel_len = float(volume_length / max_resolution)
            calc_res = max_resolution
            coarsened = True

        if calc_res < 10:
            raise ValueError(f"Calculated resolution {calc_res} is too small (<10). Check volume_length and voxel_length.")

        orig_arr = np.array(origin if origin is not None else [-6.0, -2.0, -2.5], dtype=np.float64).reshape((3, 1))
        volume = o3d.pipelines.integration.UniformTSDFVolume(
            length=float(volume_length),
            resolution=calc_res,
            sdf_trunc=float(sdf_trunc),
            color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8,
            origin=orig_arr
        )
        return volume, {
            "algorithm": "UniformTSDFVolume",
            "volume_length_m": float(volume_length),
            "requested_voxel_length_m": float(voxel_length),
            "actual_voxel_length_m": float(actual_voxel_len),
            "resolution": calc_res,
            "max_resolution_limit": max_resolution,
            "coarsened_due_to_budget": coarsened,
            "voxel_count": calc_res ** 3,
            "estimated_voxel_ram_mb": float((calc_res ** 3) * 16.0 / (1024.0 * 1024.0)),
            "sdf_trunc_m": float(sdf_trunc),
            "origin": [float(orig_arr[i, 0]) for i in range(3)],
            "doc_url": OPEN3D_UNIFORM_TSDF_DOC
        }
    elif algorithm == "scalable_tsdf":
        volume = o3d.pipelines.integration.ScalableTSDFVolume(
            voxel_length=float(voxel_length),
            sdf_trunc=float(sdf_trunc),
            color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8,
            volume_unit_resolution=16,
            depth_sampling_stride=1
        )
        return volume, {
            "algorithm": "ScalableTSDFVolume",
            "voxel_length_m": float(voxel_length),
            "sdf_trunc_m": float(sdf_trunc),
            "volume_unit_resolution": 16,
            "depth_sampling_stride": 1,
            "doc_url": OPEN3D_SCALABLE_TSDF_DOC
        }
    else:
        raise ValueError(f"Unsupported TSDF algorithm: '{algorithm}'. Must be 'uniform_tsdf' or 'scalable_tsdf'")


# ==============================================================================
# 2. Frame-by-Frame Stream Integration & 100% Clipping Check
# ==============================================================================

def integrate_canonical_tsdf_volume(
    frames_stream,
    volume,
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    skip_invalid: bool = False,
    volume_origin: Optional[List[float]] = None,
    volume_length: Optional[float] = None
) -> Dict[str, Any]:
    """
    Canonical TSDF integration pipeline shared across all ingestion adapters (ARKitScenes, scan package v1).
    Enforces strict frame contracts:
    - Single-channel uint16 depth in millimeters (depth_scale=1000.0, invalid=0).
    - Masks all pixels outside [depth_min, depth_max] to 0.
    - Rejects frame if 0 valid depth pixels remain.
    - Enforces 1:1 exact resolution match between RGB, Depth, and Intrinsics (no silent resizing).
    - Evaluates 100% of all valid 3D points against volume box to report exact checked/clipped point counts.
    - Passes world-to-camera matrix T_w2c = inv(T_c2w) to Open3D integrate().
    """
    frame_manifest = []
    skipped_frames = []
    integrated_count = 0
    total_valid_pixels = 0
    total_checked_points = 0
    total_clipped_points = 0
    t0 = time.time()

    min_depth_mm = int(np.ceil(depth_min * 1000.0))
    max_depth_mm = int(np.floor(depth_max * 1000.0))

    vol_min = np.array(volume_origin, dtype=np.float64) if volume_origin is not None else None
    vol_max = (vol_min + volume_length) if (vol_min is not None and volume_length is not None) else None

    for item in frames_stream:
        fid = item.get("frame_id", "unknown")
        try:
            fid, depth_raw, color_rgb, intr, T_c2w = _resolve_frame_data(item, need_rgb=True)
            int_w, int_h, fx, fy, cx, cy = intr
            h_d, w_d = depth_raw.shape

            # 1. Apply Depth Limits Masking [depth_min, depth_max]
            valid_mask = (depth_raw >= min_depth_mm) & (depth_raw <= max_depth_mm)
            valid_pixel_count = int(np.sum(valid_mask))
            total_pixels = int(w_d * h_d)

            if valid_pixel_count == 0:
                raw_min = int(depth_raw.min())
                raw_max = int(depth_raw.max())
                raise ValueError(
                    f"Frame {fid} has 0 valid depth pixels within [{depth_min:.2f}m, {depth_max:.2f}m] "
                    f"(raw depth range in mm: [{raw_min}, {raw_max}])"
                )

            depth_masked = np.where(valid_mask, depth_raw, np.uint16(0))

            # 2. Camera Pose & Extrinsics
            R_c2w = T_c2w[:3, :3]
            det_R = np.linalg.det(R_c2w)
            if abs(det_R - 1.0) > 1e-3:
                raise ValueError(f"Invalid rotation determinant {det_R:.6f} for frame {fid}")

            # 3. Evaluate 100% of all valid 3D points against volume box
            frame_clipped = 0
            v_idx, u_idx = np.where(valid_mask)
            if vol_min is not None and vol_max is not None and len(v_idx) > 0:
                z_m = depth_masked[v_idx, u_idx].astype(np.float64) / 1000.0
                x_c = (u_idx - cx) * z_m / fx
                y_c = (v_idx - cy) * z_m / fy
                pts_c = np.stack([x_c, y_c, z_m], axis=-1)
                pts_w = (pts_c @ R_c2w.T) + T_c2w[:3, 3]

                out_mask = np.any((pts_w < vol_min) | (pts_w > vol_max), axis=1)
                frame_clipped = int(np.sum(out_mask))
                total_clipped_points += frame_clipped
                total_checked_points += len(pts_w)

            # Open3D TSDF integrate expects World-to-Camera matrix (T_w2c = inv(T_c2w))
            T_w2c = np.linalg.inv(T_c2w)

            # 4. Construct Open3D RGBDImage
            o3d_color = o3d.geometry.Image(color_rgb)
            o3d_depth = o3d.geometry.Image(depth_masked)
            rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
                o3d_color,
                o3d_depth,
                depth_scale=1000.0,
                depth_trunc=depth_max,
                convert_rgb_to_intensity=False
            )

            intrinsic_o3d = o3d.camera.PinholeCameraIntrinsic(int_w, int_h, fx, fy, cx, cy)

            # 5. Stream Integrate into TSDF volume
            volume.integrate(rgbd, intrinsic_o3d, T_w2c)
            integrated_count += 1
            total_valid_pixels += valid_pixel_count

            # Determine provenance metadata if available
            ref_ts = item.get("timestamp")
            traj_ts = None
            pose_delta_ms = None
            if "matched_info" in item:
                m_info = item["matched_info"]
                ref_ts = m_info.get("ref_timestamp", ref_ts)
                traj_ts = m_info.get("traj_timestamp")
                if "traj_delta_sec" in m_info:
                    pose_delta_ms = float(m_info["traj_delta_sec"] * 1000.0)
            elif "sensor_sync" in item and item["sensor_sync"] is not None:
                sync_info = item["sensor_sync"]
                if "pose_delta_sec" in sync_info:
                    pose_delta_ms = float(sync_info["pose_delta_sec"] * 1000.0)

            frame_manifest.append({
                "frame_id": fid,
                "rgb_file": item.get("rgb_file") or (os.path.basename(item["rgb_path"]) if "rgb_path" in item else fid),
                "ref_timestamp": ref_ts,
                "traj_timestamp": traj_ts,
                "pose_delta_ms": pose_delta_ms,
                "valid_pixels_count": valid_pixel_count,
                "valid_pixels_ratio": float(valid_pixel_count / total_pixels),
                "clipped_points_in_frame": frame_clipped,
                "camera_center_world": [float(T_c2w[0, 3]), float(T_c2w[1, 3]), float(T_c2w[2, 3])],
                "status": "integrated"
            })

        except Exception as e:
            if not skip_invalid:
                raise RuntimeError(f"Strict integration halted on frame '{fid}': {str(e)}") from e
            skipped_frames.append({
                "frame_id": fid,
                "reason": str(e),
                "status": "skipped"
            })

    integration_time = time.time() - t0
    clipping_ratio = float(total_clipped_points / total_checked_points) if total_checked_points > 0 else 0.0

    return {
        "integrated_count": integrated_count,
        "integrated_frames_count": integrated_count,
        "skipped_count": len(skipped_frames),
        "total_valid_pixels_integrated": total_valid_pixels,
        "total_valid_pixels": total_valid_pixels,
        "total_points_checked": total_checked_points,
        "total_points_clipped": total_clipped_points,
        "clipping_ratio": clipping_ratio,
        "volume_clipping_status": "unclipped" if total_clipped_points == 0 else "cropped",
        "integration_time_sec": integration_time,
        "frame_manifest": frame_manifest,
        "skipped_frames": skipped_frames
    }


def integrate_scene_mesh(
    audit: Dict[str, Any],
    selected_rgb_files: List[str],
    volume,
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    max_timestamp_diff: float = 0.05,
    skip_invalid: bool = False,
    volume_origin: Optional[List[float]] = None,
    volume_length: Optional[float] = None
) -> Dict[str, Any]:
    """
    ARKitScenes adapter wrapping integrate_canonical_tsdf_volume.
    """
    def _arkit_stream():
        for rgb_file in selected_rgb_files:
            stem = extract_frame_stem(rgb_file)
            try:
                matched = find_matching_frame(
                    audit,
                    target_frame_id=stem,
                    max_diff=max_timestamp_diff
                )
            except Exception as e:
                if not skip_invalid:
                    raise RuntimeError(f"Strict integration halted on frame '{stem}': {str(e)}") from e
                continue
            yield {
                "frame_id": stem,
                "timestamp": float(matched["ref_timestamp"]),
                "depth_path": matched["depth_path"],
                "rgb_path": matched["rgb_path"],
                "intrinsics_path": matched["intr_path"],
                "pose_c2w": matched["pose_c2w"],
                "matched_info": matched
            }

    return integrate_canonical_tsdf_volume(
        frames_stream=_arkit_stream(),
        volume=volume,
        depth_min=depth_min,
        depth_max=depth_max,
        skip_invalid=skip_invalid,
        volume_origin=volume_origin,
        volume_length=volume_length
    )


# ==============================================================================
# 3. Mesh Extraction, Geometry Verification & Cleaning
# ==============================================================================

def extract_and_verify_mesh(volume) -> Dict[str, Any]:
    """
    Extracts surface triangle mesh from TSDF volume using Marching Cubes,
    verifies triangle index bounds, checks vertex colors finite and in [0, 1],
    computes vectorized triangle areas, removes degenerate triangles, and records
    complete metrics.
    """
    t0 = time.time()
    raw_mesh = volume.extract_triangle_mesh()
    raw_mesh.compute_vertex_normals()
    extraction_time = time.time() - t0

    raw_vertices = np.asarray(raw_mesh.vertices)
    raw_triangles = np.asarray(raw_mesh.triangles)
    raw_v_count = len(raw_vertices)
    raw_t_count = len(raw_triangles)

    if raw_v_count == 0 or raw_t_count == 0:
        raise ValueError(
            f"Extracted mesh is empty! Vertices={raw_v_count}, Triangles={raw_t_count}. "
            f"Check TSDF volume parameters, depth truncation, or camera extrinsics."
        )

    # 1. Geometry verification on raw mesh
    if not np.all(np.isfinite(raw_vertices)):
        raise ValueError("Extracted mesh vertices contain non-finite numbers (NaN or Inf).")

    # 2. Verify triangle indices
    min_idx = int(raw_triangles.min())
    max_idx = int(raw_triangles.max())
    if min_idx < 0 or max_idx >= raw_v_count:
        raise ValueError(f"Triangle vertex indices out of range [0, {raw_v_count-1}]: min={min_idx}, max={max_idx}")

    # 3. Verify vertex colors
    raw_colors = np.asarray(raw_mesh.vertex_colors)
    if len(raw_colors) > 0:
        if not np.all(np.isfinite(raw_colors)):
            raise ValueError("Extracted mesh vertex colors contain non-finite numbers.")
        c_min = float(raw_colors.min())
        c_max = float(raw_colors.max())
        if c_min < 0.0 or c_max > 1.0:
            raise ValueError(f"Vertex colors out of valid range [0.0, 1.0]: min={c_min}, max={c_max}")

    # 4. Vectorized triangle areas
    tri_pts = raw_vertices[raw_triangles]
    cross_vec = np.cross(tri_pts[:, 1] - tri_pts[:, 0], tri_pts[:, 2] - tri_pts[:, 0])
    raw_areas = 0.5 * np.linalg.norm(cross_vec, axis=1)
    pos_area_mask = raw_areas > 1e-10
    pos_area_count = int(np.sum(pos_area_mask))
    if pos_area_count == 0:
        raise ValueError("Mesh contains 0 triangles with positive area!")
    pos_area_ratio = float(pos_area_count / raw_t_count)

    # 5. Cleaning: Remove degenerate triangles and unreferenced vertices
    t_clean_0 = time.time()
    cleaned_mesh = o3d.geometry.TriangleMesh(raw_mesh)
    cleaned_mesh.remove_degenerate_triangles()
    cleaned_mesh.remove_unreferenced_vertices()
    cleaning_time = time.time() - t_clean_0

    clean_vertices = np.asarray(cleaned_mesh.vertices)
    clean_triangles = np.asarray(cleaned_mesh.triangles)
    clean_v_count = len(clean_vertices)
    clean_t_count = len(clean_triangles)

    degenerate_triangles_removed = int(raw_t_count - clean_t_count)
    unreferenced_vertices_removed = int(raw_v_count - clean_v_count)
    geometry_identical = (raw_v_count == clean_v_count) and (raw_t_count == clean_t_count)

    # 6. Connected components analysis
    triangle_clusters, num_triangles, cluster_areas = cleaned_mesh.cluster_connected_triangles()
    num_components = len(num_triangles)
    largest_component_triangles = int(max(num_triangles)) if num_components > 0 else 0
    largest_component_triangle_ratio = float(largest_component_triangles / clean_t_count) if clean_t_count > 0 else 0.0

    # Bounding box
    b_min = clean_vertices.min(axis=0)
    b_max = clean_vertices.max(axis=0)
    b_spans = b_max - b_min

    bounds_info = {
        "min_x": float(b_min[0]),
        "max_x": float(b_max[0]),
        "span_x": float(b_spans[0]),
        "min_y": float(b_min[1]),
        "max_y": float(b_max[1]),
        "span_y": float(b_spans[1]),
        "min_z": float(b_min[2]),
        "max_z": float(b_max[2]),
        "span_z": float(b_spans[2])
    }

    return {
        "raw_mesh": raw_mesh,
        "cleaned_mesh": cleaned_mesh,
        "raw_vertex_count": raw_v_count,
        "raw_triangle_count": raw_t_count,
        "cleaned_vertex_count": clean_v_count,
        "cleaned_triangle_count": clean_t_count,
        "geometry_identical": geometry_identical,
        "degenerate_triangles_removed": degenerate_triangles_removed,
        "unreferenced_vertices_removed": unreferenced_vertices_removed,
        "has_vertex_colors": bool(cleaned_mesh.has_vertex_colors()),
        "has_vertex_normals": bool(cleaned_mesh.has_vertex_normals()),
        "connected_components_count": num_components,
        "largest_component_triangles": largest_component_triangles,
        "largest_component_triangle_ratio": largest_component_triangle_ratio,
        "positive_area_triangles_count": pos_area_count,
        "positive_area_triangles_ratio": pos_area_ratio,
        "bounding_box": bounds_info,
        "extraction_time_sec": extraction_time,
        "cleaning_time_sec": cleaning_time
    }


# ==============================================================================
# 4. Multi-Angle Surface Preview Generation
# ==============================================================================

def generate_mesh_previews(
    mesh: o3d.geometry.TriangleMesh,
    camera_centers: np.ndarray,
    output_png_path: str,
    target_preview_triangles: int = 25000
) -> None:
    """
    Renders multi-angle surface previews (4 perspectives) with non-overlapping labels:
    1. Perspective 1 (elev=25, azim=-45): Room interior and textured surfaces.
    2. Perspective 2 (elev=35, azim=45): Opposite angle showing openings and occlusions.
    3. Top-Down Floorplan (elev=90, azim=-90): Horizontal boundary and camera trajectory.
       (Z ticks and Z label hidden to prevent 3D collision).
    4. Side Elevation (elev=0, azim=0): Wall alignment and vertical span.
    Renders actual triangle faces with Poly3DCollection using vertex colors and shading.
    Enforces equal aspect ratio (box_aspect).
    """
    if len(mesh.triangles) > target_preview_triangles:
        preview_mesh = mesh.simplify_quadric_decimation(target_number_of_triangles=target_preview_triangles)
        preview_mesh.compute_vertex_normals()
    else:
        preview_mesh = mesh

    verts = np.asarray(preview_mesh.vertices)
    tris = np.asarray(preview_mesh.triangles)
    colors = np.asarray(preview_mesh.vertex_colors)

    if len(colors) == len(verts):
        face_colors = colors[tris].mean(axis=1)
    else:
        face_colors = np.full((len(tris), 3), 0.7)

    face_vertices = verts[tris]

    min_b = verts.min(axis=0)
    max_b = verts.max(axis=0)
    spans = [max_b[i] - min_b[i] for i in range(3)]
    spans = [max(s, 0.05) for s in spans]

    fig = plt.figure(figsize=(18, 14))

    views = [
        ("Perspective View 1 (Room Interior & Surfaces)", 25, -45, 1, True),
        ("Perspective View 2 (Opposite Angle & Occlusions)", 35, 45, 2, True),
        ("Top-Down Floorplan View (Room Boundary & Trajectory)", 90, -90, 3, False),
        ("Side Elevation View (Wall Alignment & Span)", 0, 0, 4, True)
    ]

    for title, elev, azim, plot_idx, show_z in views:
        ax = fig.add_subplot(2, 2, plot_idx, projection='3d')

        poly = Poly3DCollection(
            face_vertices,
            facecolors=face_colors,
            edgecolor='none',
            alpha=0.92,
            shade=True
        )
        ax.add_collection3d(poly)

        if len(camera_centers) > 1:
            ax.plot(
                camera_centers[:, 0],
                camera_centers[:, 1],
                camera_centers[:, 2],
                color='red',
                linewidth=1.8,
                alpha=0.85,
                label=f'Camera Path ({len(camera_centers)} poses)'
            )
            ax.scatter(
                camera_centers[0, 0], camera_centers[0, 1], camera_centers[0, 2],
                color='green', s=45, marker='o', label='Start'
            )
            ax.scatter(
                camera_centers[-1, 0], camera_centers[-1, 1], camera_centers[-1, 2],
                color='orange', s=45, marker='X', label='End'
            )

        ax.set_title(title, fontsize=11, fontweight='bold', pad=10)
        ax.set_xlabel("X (m)", fontsize=9, labelpad=6)
        ax.set_ylabel("Y (m)", fontsize=9, labelpad=6)
        ax.tick_params(labelsize=8, pad=2)

        if show_z:
            ax.set_zlabel("Z (m)", fontsize=9, labelpad=6)
        else:
            # Eliminate Z label collision in top-down view
            ax.set_zticks([])
            ax.set_zlabel("")

        ax.set_xlim([min_b[0], max_b[0]])
        ax.set_ylim([min_b[1], max_b[1]])
        ax.set_zlim([min_b[2], max_b[2]])
        ax.set_box_aspect(spans)
        ax.view_init(elev=elev, azim=azim)
        ax.legend(loc='upper right', fontsize=8, framealpha=0.8)

    plt.suptitle(
        f"RoomScan AI - Surface Mesh Reconstruction Multi-Angle Previews (T003 - Rev 3)\n"
        f"Vertices: {len(mesh.vertices):,d} | Triangles: {len(mesh.triangles):,d} | "
        f"Bounding Box: X [{min_b[0]:.2f}, {max_b[0]:.2f}] Y [{min_b[1]:.2f}, {max_b[1]:.2f}] Z [{min_b[2]:.2f}, {max_b[2]:.2f}] m",
        fontsize=13,
        fontweight='bold',
        y=0.98
    )

    plt.tight_layout(rect=[0, 0.02, 1, 0.95])
    os.makedirs(os.path.dirname(os.path.abspath(output_png_path)), exist_ok=True)
    plt.savefig(output_png_path, dpi=150)
    plt.close()


# ==============================================================================
# 5. Main Processing Pipeline
# ==============================================================================

def run_mesh_pipeline(args) -> Dict[str, Any]:
    """
    Executes end-to-end surface mesh reconstruction workflow:
    1. Audits scene modalities and validates files.
    2. Selects frames distributed evenly across total duration.
    3. Spatial bounding: Prepass scans 100% of depth pixels with exact tolerance and strict policy.
    4. Initializes TSDF Volume with budget enforcement.
    5. Integrates frames frame-by-frame with depth limits masking and 100% clipping verification.
    6. Extracts triangle mesh, validates geometry, and cleans non-destructively.
    7. Compares with reference mesh (if requested).
    8. Exports surface_mesh_raw.ply, surface_mesh.ply, preview_mesh_multi_angle.png, and mesh_manifest.json.
    """
    validate_cli_args(args)
    total_start = time.time()
    os.makedirs(args.output_dir, exist_ok=True)

    print("=" * 80)
    print("RoomScan AI - Surface Mesh Reconstruction CLI (T003 - Rev 3)")
    print("=" * 80)
    print(f"Scene Directory:      {os.path.abspath(args.scene_dir)}")
    print(f"Output Directory:     {os.path.abspath(args.output_dir)}")
    print(f"Algorithm:            {args.algorithm}")
    print(f"Voxel Length:         {args.voxel_length:.3f} m ({args.voxel_length*100:.1f} cm)")
    print(f"SDF Truncation:       {args.sdf_trunc:.3f} m ({args.sdf_trunc*100:.1f} cm)")
    print(f"Depth Limits:         [{args.depth_min:.2f} m, {args.depth_max:.2f} m] (strictly masked)")
    print(f"Max Frames:           {args.max_frames}")
    print(f"Frame Stride:         {args.frame_stride}")
    print(f"Timestamp Tolerance:  {args.max_timestamp_diff*1000:.1f} ms")
    print(f"Auto-Bounds:          {args.auto_bounds}")
    print(f"Strict Mode:          {'Disabled (--skip-invalid)' if args.skip_invalid else 'Enabled (halt on error)'}")
    print("-" * 80)

    # 1. Audit scene
    t_audit_0 = time.time()
    audit = audit_scene(args.scene_dir, max_allowed_diff=args.max_timestamp_diff)
    t_audit = time.time() - t_audit_0
    print(f"Audit completed in {t_audit:.2f}s: {audit['total_rgb_frames']} RGB, {audit['total_depth_frames']} Depth, {audit['total_trajectory_poses']} Poses.")

    if audit["errors_count"] > 0 and not args.skip_invalid:
        raise RuntimeError(f"Scene audit detected {audit['errors_count']} errors: {audit['errors'][:3]}")

    # 2. Select frames
    selected_files, selected_ts, _ = select_frames_to_fuse(
        audit["valid_rgb_files"],
        audit["valid_rgb_timestamps"],
        frame_stride=args.frame_stride,
        max_frames=args.max_frames
    )
    if len(selected_files) == 0:
        raise ValueError("No valid frames available for mesh reconstruction.")

    duration_sec = float(selected_ts[-1] - selected_ts[0]) if len(selected_ts) > 1 else 0.0
    print(f"Selected {len(selected_files)} frames spanning {duration_sec:.2f}s (ts: {selected_ts[0]:.3f}s -> {selected_ts[-1]:.3f}s)")

    # 3. Spatial Scene Bounding (Scanning 100% of valid pixels)
    if args.auto_bounds and (args.volume_length is None or args.origin is None):
        print("Computing auto-bounds scanning 100% of depth pixels across selected frames...")
        t_bound_0 = time.time()
        origin, vol_length, actual_voxel_len, bound_stats = compute_auto_bounds(
            audit,
            selected_files,
            depth_min=args.depth_min,
            depth_max=args.depth_max,
            sdf_trunc=args.sdf_trunc,
            voxel_length=args.voxel_length,
            max_timestamp_diff=args.max_timestamp_diff,
            skip_invalid=args.skip_invalid,
            max_resolution=args.max_resolution
        )
        t_bound = time.time() - t_bound_0
        print(f"Auto-bounds computed in {t_bound:.2f}s (scanned {bound_stats['total_valid_pixels_scanned']:,d} points):")
        print(f"  Origin:             [{origin[0]:.2f}, {origin[1]:.2f}, {origin[2]:.2f}] m")
        print(f"  Volume Length:      {vol_length:.2f} m")
        print(f"  Grid Resolution:    {bound_stats['grid_resolution']} ({bound_stats['voxel_count']:,d} voxels, ~{bound_stats['estimated_voxel_ram_mb']:.1f} MB RAM)")
    else:
        origin = args.origin if args.origin is not None else [-6.0, -2.0, -2.5]
        vol_length = args.volume_length if args.volume_length is not None else 12.0
        actual_voxel_len = args.voxel_length
        bound_stats = {
            "mode": "user_explicit_roi",
            "volume_length_m": vol_length,
            "origin_world_m": origin,
            "voxel_length_m": actual_voxel_len
        }
        print(f"Using explicit ROI: origin={origin}, length={vol_length}m")

    # 4. Create TSDF Volume (Enforces max_resolution budget limit on both auto & explicit)
    volume, vol_meta = create_tsdf_volume(
        algorithm=args.algorithm,
        voxel_length=actual_voxel_len,
        sdf_trunc=args.sdf_trunc,
        volume_length=vol_length,
        origin=origin,
        max_resolution=args.max_resolution
    )
    print(f"TSDF Volume configured: {vol_meta['algorithm']} (voxel_length={vol_meta['actual_voxel_length_m']:.3f}m, sdf_trunc={vol_meta['sdf_trunc_m']:.3f}m, coarsened={vol_meta['coarsened_due_to_budget']})")

    # 5. Integrate frames (with 100% clipping verification)
    print("Integrating frames stream into TSDF volume...")
    integ_res = integrate_scene_mesh(
        audit,
        selected_files,
        volume,
        depth_min=args.depth_min,
        depth_max=args.depth_max,
        max_timestamp_diff=args.max_timestamp_diff,
        skip_invalid=args.skip_invalid,
        volume_origin=origin,
        volume_length=vol_length
    )
    print(f"Integrated {integ_res['integrated_count']}/{len(selected_files)} frames in {integ_res['integration_time_sec']:.2f}s.")
    print(f"Points evaluated: {integ_res['total_points_checked']:,d} | Points clipped: {integ_res['total_points_clipped']:,d} ({integ_res['clipping_ratio']*100:.2f}%) | Status: {integ_res['volume_clipping_status']}")

    # 6. Extract and verify mesh
    print("Extracting surface triangle mesh via Marching Cubes...")
    mesh_res = extract_and_verify_mesh(volume)
    raw_mesh = mesh_res["raw_mesh"]
    cleaned_mesh = mesh_res["cleaned_mesh"]
    print(f"Mesh extracted: {mesh_res['cleaned_vertex_count']:,d} vertices, {mesh_res['cleaned_triangle_count']:,d} triangles.")
    print(f"Degenerate triangles removed: {mesh_res['degenerate_triangles_removed']}, Unreferenced vertices removed: {mesh_res['unreferenced_vertices_removed']}")
    print(f"Connected components: {mesh_res['connected_components_count']}, Largest component: {mesh_res['largest_component_triangles']:,d} triangles ({mesh_res['largest_component_triangle_ratio']*100:.1f}% of total triangles)")
    print(f"Positive-area triangles: {mesh_res['positive_area_triangles_count']:,d} ({mesh_res['positive_area_triangles_ratio']*100:.1f}%)")

    # 7. Save PLY files: both raw and cleaned
    raw_ply_path = os.path.join(args.output_dir, "surface_mesh_raw.ply")
    cleaned_ply_path = os.path.join(args.output_dir, "surface_mesh.ply")

    o3d.io.write_triangle_mesh(
        raw_ply_path,
        raw_mesh,
        write_ascii=False,
        compressed=False,
        write_vertex_normals=True,
        write_vertex_colors=True
    )
    o3d.io.write_triangle_mesh(
        cleaned_ply_path,
        cleaned_mesh,
        write_ascii=False,
        compressed=False,
        write_vertex_normals=True,
        write_vertex_colors=True
    )
    raw_size_mb = os.path.getsize(raw_ply_path) / (1024 * 1024)
    clean_size_mb = os.path.getsize(cleaned_ply_path) / (1024 * 1024)
    print(f"Exported raw mesh PLY:     {raw_ply_path} ({raw_size_mb:.2f} MB)")
    print(f"Exported cleaned mesh PLY: {cleaned_ply_path} ({clean_size_mb:.2f} MB)")

    # Read back verification
    readback_mesh = o3d.io.read_triangle_mesh(cleaned_ply_path)
    if len(readback_mesh.vertices) != mesh_res["cleaned_vertex_count"] or len(readback_mesh.triangles) != mesh_res["cleaned_triangle_count"]:
        raise ValueError(f"Read-back mesh count mismatch: expected ({mesh_res['cleaned_vertex_count']}, {mesh_res['cleaned_triangle_count']}) got ({len(readback_mesh.vertices)}, {len(readback_mesh.triangles)})")

    # 8. Optional Reference Comparison
    ref_comparison = None
    if args.compare_mesh is not None:
        if os.path.isfile(args.compare_mesh):
            print(f"Comparing reconstructed surface mesh with reference mesh {args.compare_mesh}...")
            verts_np = np.asarray(cleaned_mesh.vertices)
            ref_comparison = evaluate_mesh_against_reference(
                verts_np,
                args.compare_mesh,
                sample_size=10000,
                seed=42
            )
            med_cm = ref_comparison["median_distance_cm"]
            mean_cm = ref_comparison["mean_distance_cm"]
            p90_cm = ref_comparison["p90_distance_cm"]
            print(f"Reference mesh comparison: Median = {med_cm:.2f} cm, Mean = {mean_cm:.2f} cm, P90 = {p90_cm:.2f} cm")
        else:
            print(f"Warning: Reference mesh not found at {args.compare_mesh}; skipping comparison.")

    # 9. Multi-angle previews
    preview_png_path = os.path.join(args.output_dir, "preview_mesh_multi_angle.png")
    camera_centers = np.array([f["camera_center_world"] for f in integ_res["frame_manifest"] if "camera_center_world" in f])
    t_prev_0 = time.time()
    generate_mesh_previews(cleaned_mesh, camera_centers, preview_png_path)
    t_prev = time.time() - t_prev_0
    print(f"Multi-angle previews saved to {preview_png_path} ({t_prev:.2f}s)")

    # 10. Measure Peak RSS
    raw_rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    peak_rss_mb = float(raw_rss / (1024 * 1024)) if sys.platform == "darwin" else float(raw_rss / 1024)

    # 11. Manifest compilation
    total_time = time.time() - total_start
    manifest = {
        "task": "T003",
        "revision": "rev3",
        "description": "Surface mesh reconstruction from RGB-D frames and camera trajectory using TSDF Volume Integration",
        "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "scene_directory": os.path.abspath(args.scene_dir),
        "output_directory": os.path.abspath(args.output_dir),
        "environment": {
            "python_version": sys.version,
            "open3d_runtime_version": o3d.__version__,
            "open3d_website_doc_version": "0.19.0 (verified compatible in 0.20.0 runtime via unit tests)",
            "numpy_version": np.__version__,
            "opencv_version": cv2.__version__,
            "matplotlib_version": matplotlib.__version__,
            "peak_process_rss_mb": peak_rss_mb
        },
        "spatial_bounding_and_volume": bound_stats,
        "algorithm_configuration": vol_meta,
        "input_parameters": {
            "max_frames_requested": args.max_frames,
            "frame_stride": args.frame_stride,
            "voxel_length_m": actual_voxel_len,
            "sdf_trunc_m": args.sdf_trunc,
            "depth_min_m": args.depth_min,
            "depth_max_m": args.depth_max,
            "depth_masking_rule": "depth_min <= depth <= depth_max (pixels outside strictly masked to 0)",
            "max_timestamp_diff_sec": args.max_timestamp_diff,
            "skip_invalid": args.skip_invalid,
            "depth_scale": 1000.0,
            "extrinsic_convention": "T_w2c = inv(T_c2w) as required by Open3D integrate()"
        },
        "scene_summary": {
            "total_scene_rgb_frames": audit["total_rgb_frames"],
            "total_scene_depth_frames": audit["total_depth_frames"],
            "total_scene_trajectory_poses": audit["total_trajectory_poses"],
            "selected_frames_count": len(selected_files),
            "integrated_frames_count": integ_res["integrated_count"],
            "skipped_frames_count": integ_res["skipped_count"],
            "total_valid_pixels_integrated": integ_res["total_valid_pixels_integrated"],
            "total_points_checked": integ_res["total_points_checked"],
            "total_points_clipped": integ_res["total_points_clipped"],
            "clipping_ratio": integ_res["clipping_ratio"],
            "volume_clipping_status": integ_res["volume_clipping_status"],
            "temporal_range_sec": [float(selected_ts[0]), float(selected_ts[-1])],
            "temporal_duration_sec": duration_sec
        },
        "mesh_metrics": {
            "raw_mesh_file": os.path.basename(raw_ply_path),
            "cleaned_mesh_file": os.path.basename(cleaned_ply_path),
            "raw_file_size_mb": raw_size_mb,
            "cleaned_file_size_mb": clean_size_mb,
            "raw_vertex_count": mesh_res["raw_vertex_count"],
            "raw_triangle_count": mesh_res["raw_triangle_count"],
            "cleaned_vertex_count": mesh_res["cleaned_vertex_count"],
            "cleaned_triangle_count": mesh_res["cleaned_triangle_count"],
            "geometry_identical": mesh_res["geometry_identical"],
            "degenerate_triangles_removed": mesh_res["degenerate_triangles_removed"],
            "unreferenced_vertices_removed": mesh_res["unreferenced_vertices_removed"],
            "has_vertex_colors": mesh_res["has_vertex_colors"],
            "has_vertex_normals": mesh_res["has_vertex_normals"],
            "connected_components_count": mesh_res["connected_components_count"],
            "largest_component_triangles": mesh_res["largest_component_triangles"],
            "largest_component_triangle_ratio": mesh_res["largest_component_triangle_ratio"],
            "positive_area_triangles_count": mesh_res["positive_area_triangles_count"],
            "positive_area_triangles_ratio": mesh_res["positive_area_triangles_ratio"],
            "bounding_box_world_meters": mesh_res["bounding_box"]
        },
        "reference_mesh_comparison": ref_comparison,
        "timings_seconds": {
            "audit_sec": t_audit,
            "integration_sec": integ_res["integration_time_sec"],
            "mesh_extraction_sec": mesh_res["extraction_time_sec"],
            "mesh_cleaning_sec": mesh_res["cleaning_time_sec"],
            "preview_render_sec": t_prev,
            "total_workflow_sec": total_time
        },
        "frame_manifest": integ_res["frame_manifest"],
        "skipped_manifest": integ_res["skipped_frames"]
    }

    manifest_json_path = os.path.join(args.output_dir, "mesh_manifest.json")
    with open(manifest_json_path, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
    print(f"Saved mesh manifest to {manifest_json_path}")
    print(f"Total workflow completed in {total_time:.2f}s (Peak RSS: {peak_rss_mb:.1f} MB).")
    print("=" * 80)
    return manifest


# ==============================================================================
# 6. Comprehensive Unit Test Suite
# ==============================================================================

def run_tests() -> None:
    """
    Executes comprehensive unit test suite:
    1. Synthetic Planar Fixture: Tests production pipeline under rotation+translation.
    2. Frame Selection Temporal Distribution: Tests uniform distribution.
    3. Argument Validation & Strict Parameter Rejection.
    4. Depth Threshold & Contract Enforcement: Rejects 0 valid depth and resolution mismatch.
    5. Pixel (1, 1) Outlier Fixture & 100% Clipping Check (Codex reproduction case):
       Verifies that pixel (1, 1) at world [-3.6, -3.6, 4.0] is encompassed by auto-bounds,
       and that clipping is evaluated on 100% of points with 0 clipped points (unclipped)
       vs 1 clipped point (cropped) on explicit ROI.
    6. Prepass Synchronization & Tolerance Matching: Tests 0.08s delta with 0.10s tolerance.
    7. Resolution Budget Clamping: Tests volume_length=10m, voxel_length=0.01m clamped to max_resolution.
    8. Shifted Scene Auto-Bounds: Tests scene translated to [15, 20, 5].
    9. Subprocess End-to-End CLI Execution on synthetic scene.
    """
    print("=== [Unit Tests T003 - Rev 3] Running Surface Mesh Verification Test Suite ===")

    # --------------------------------------------------------------------------
    # Test 1: Synthetic Planar Fixture Calling Real Production Pipeline Functions
    # --------------------------------------------------------------------------
    print("\n[Test 1/9] Testing synthetic planar fixture with production pipeline (rotation + translation)...")
    w, h = 160, 120
    fx, fy = 100.0, 100.0
    cx, cy = 80.0, 60.0

    n_world = np.array([0.0, 0.0, 1.0])
    d_world = -2.0

    rot_vec = np.array([-0.087, 0.174, 0.05])
    R_c2w, _ = cv2.Rodrigues(rot_vec)
    C_world = np.array([0.3, -0.2, 0.5])
    T_c2w = np.eye(4)
    T_c2w[:3, :3] = R_c2w
    T_c2w[:3, 3] = C_world

    u_grid, v_grid = np.meshgrid(np.arange(w), np.arange(h))
    x_cam = (u_grid - cx) / fx
    y_cam = (v_grid - cy) / fy
    dirs_cam = np.stack([x_cam, y_cam, np.ones_like(x_cam)], axis=-1)
    dirs_world = dirs_cam @ R_c2w.T
    denom = dirs_world @ n_world
    t = -(C_world @ n_world + d_world) / denom

    depth_u16 = np.clip(np.round(t * 1000.0), 0, 65535).astype(np.uint16)
    color_bgr = np.full((h, w, 3), 180, dtype=np.uint8)

    voxel_len = 0.02
    sdf_trunc = 0.06

    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)

        cv2.imwrite(os.path.join(depth_dir, "plane_1.000.png"), depth_u16)
        cv2.imwrite(os.path.join(rgb_dir, "plane_1.000.png"), color_bgr)
        with open(os.path.join(intr_dir, "plane_1.000.pincam"), "w") as fp:
            fp.write(f"{w} {h} {fx} {fy} {cx} {cy}\n")

        T_w2c = np.linalg.inv(T_c2w)
        R_w2c = T_w2c[:3, :3]
        t_w2c = T_w2c[:3, 3]
        rvec_w2c, _ = cv2.Rodrigues(R_w2c)

        with open(os.path.join(td, "lowres_wide.traj"), "w") as fp:
            fp.write(f"1.000 {rvec_w2c[0,0]} {rvec_w2c[1,0]} {rvec_w2c[2,0]} {t_w2c[0]} {t_w2c[1]} {t_w2c[2]}\n")

        audit_syn = audit_scene(td)
        vol_prod, _ = create_tsdf_volume("uniform_tsdf", voxel_length=voxel_len, sdf_trunc=sdf_trunc, volume_length=4.0, origin=[-2.0, -2.0, 0.0])
        integrate_scene_mesh(audit_syn, audit_syn["valid_rgb_files"], vol_prod, depth_min=0.1, depth_max=5.0)
        mesh_res = extract_and_verify_mesh(vol_prod)

        verts = np.asarray(mesh_res["cleaned_mesh"].vertices)
        assert len(verts) > 1000, f"Expected >1000 vertices on plane, got {len(verts)}"
        dist = np.abs(verts @ n_world + d_world) / np.linalg.norm(n_world)
        mean_err = float(dist.mean())
        max_err = float(dist.max())

        assert max_err < voxel_len, f"Max error {max_err:.5f}m exceeds voxel length {voxel_len:.5f}m"
        assert mean_err < 0.002, f"Mean error {mean_err:.5f}m exceeds 2mm tolerance"

        # Control check: passing wrong pose T_c2w
        vol_wrong, _ = create_tsdf_volume("uniform_tsdf", voxel_length=voxel_len, sdf_trunc=sdf_trunc, volume_length=4.0, origin=[-2.0, -2.0, 0.0])
        rgbd_w = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(cv2.cvtColor(color_bgr, cv2.COLOR_BGR2RGB)),
            o3d.geometry.Image(depth_u16),
            depth_scale=1000.0,
            depth_trunc=5.0,
            convert_rgb_to_intensity=False
        )
        intr_w = o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)
        vol_wrong.integrate(rgbd_w, intr_w, T_c2w)
        mesh_w = vol_wrong.extract_triangle_mesh()
        verts_w = np.asarray(mesh_w.vertices)
        if len(verts_w) > 0:
            dist_w = np.abs(verts_w @ n_world + d_world)
            assert dist_w.mean() > 0.5, f"Expected wrong pose to produce large error, got {dist_w.mean():.4f}m"

    print(f"✔ Test 1 PASSED: Production pipeline verifies plane geometry under rotation+translation. Mean error={mean_err*1000:.2f}mm, Max error={max_err*1000:.2f}mm.")

    # --------------------------------------------------------------------------
    # Test 2: Frame Selection Temporal Distribution
    # --------------------------------------------------------------------------
    print("\n[Test 2/9] Testing frame selection distribution across full duration...")
    timestamps = np.array([100.0, 110.0, 120.0, 130.0, 140.0, 150.0, 160.0, 170.0, 180.0, 190.0, 200.0])
    files = [f"frame_{t:.1f}.png" for t in timestamps]

    sel_f, sel_ts, _ = select_frames_to_fuse(files, timestamps, max_frames=5)
    assert len(sel_f) == 5, f"Expected 5 frames, got {len(sel_f)}"
    assert np.isclose(sel_ts[0], 100.0)
    assert np.isclose(sel_ts[-1], 200.0)

    sel_stride_f, sel_stride_ts, _ = select_frames_to_fuse(files, timestamps, frame_stride=2, max_frames=10)
    assert len(sel_stride_f) == 6
    assert np.isclose(sel_stride_ts[0], 100.0)
    assert np.isclose(sel_stride_ts[-1], 200.0)
    print("✔ Test 2 PASSED: Frame selection distributes evenly across full duration (start to end).")

    # --------------------------------------------------------------------------
    # Test 3: Argument Validation & Strict Rejection
    # --------------------------------------------------------------------------
    print("\n[Test 3/9] Testing argument validation & strict parameter rejection...")
    class MockArgs:
        voxel_length = -0.04
        sdf_trunc = 0.12
        max_frames = 150
        frame_stride = None
        depth_min = 0.1
        depth_max = 5.0
        max_timestamp_diff = 0.05
        algorithm = "uniform_tsdf"
        volume_length = 9.0
        origin = [-3.5, -1.5, -2.5]
        max_resolution = 350

    try:
        validate_cli_args(MockArgs())
        assert False, "Should have rejected negative voxel_length"
    except ValueError as e:
        assert "voxel_length" in str(e).lower()

    MockArgs.voxel_length = 0.04
    MockArgs.depth_max = 0.05
    try:
        validate_cli_args(MockArgs())
        assert False, "Should have rejected depth_max <= depth_min"
    except ValueError as e:
        assert "depth_max" in str(e).lower()

    MockArgs.depth_max = 5.0
    MockArgs.max_timestamp_diff = -0.01
    try:
        validate_cli_args(MockArgs())
        assert False, "Should have rejected negative max_timestamp_diff"
    except ValueError as e:
        assert "max_timestamp_diff" in str(e).lower()

    print("✔ Test 3 PASSED: Strict validation rejects negative voxel lengths, invalid depth bounds, and negative tolerances.")

    # --------------------------------------------------------------------------
    # Test 4: Depth Threshold & Contract Enforcement
    # --------------------------------------------------------------------------
    print("\n[Test 4/9] Testing depth threshold masking & contract enforcement...")
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)
        traj_path = os.path.join(td, "lowres_wide.traj")

        with open(traj_path, "w") as f:
            f.write("1.0 0 0 0 0 0 0\n2.0 0 0 0 0 0 0\n")

        # Frame 1: depth is 500 mm (0.5m)
        cv2.imwrite(os.path.join(depth_dir, "s_1.000.png"), np.full((10, 10), 500, dtype=np.uint16))
        cv2.imwrite(os.path.join(rgb_dir, "s_1.000.png"), np.zeros((10, 10, 3), dtype=np.uint8))
        with open(os.path.join(intr_dir, "s_1.000.pincam"), "w") as fp:
            fp.write("10 10 10 10 5 5\n")

        # Frame 2: depth is 1500 mm (1.5m)
        cv2.imwrite(os.path.join(depth_dir, "s_2.000.png"), np.full((10, 10), 1500, dtype=np.uint16))
        cv2.imwrite(os.path.join(rgb_dir, "s_2.000.png"), np.zeros((10, 10, 3), dtype=np.uint8))
        with open(os.path.join(intr_dir, "s_2.000.pincam"), "w") as fp:
            fp.write("10 10 10 10 5 5\n")

        audit_th = audit_scene(td)
        vol_th, _ = create_tsdf_volume("uniform_tsdf", voxel_length=0.04, volume_length=3.0, origin=[-1.5, -1.5, 0.0])

        # Strict mode halts on 0 valid pixels
        try:
            integrate_scene_mesh(audit_th, ["s_1.000"], vol_th, depth_min=1.0, depth_max=5.0, skip_invalid=False)
            assert False, "Strict mode must halt when depth is entirely below depth_min"
        except RuntimeError as e:
            assert "0 valid depth pixels" in str(e).lower()

        # Skip-invalid mode skips Frame 1 and integrates Frame 2
        res_skip = integrate_scene_mesh(audit_th, ["s_1.000", "s_2.000"], vol_th, depth_min=1.0, depth_max=5.0, skip_invalid=True)
        assert res_skip["integrated_count"] == 1
        assert res_skip["skipped_count"] == 1

        # Resolution mismatch check: Depth (10x10) vs RGB (20x20)
        cv2.imwrite(os.path.join(rgb_dir, "s_2.000.png"), np.zeros((20, 20, 3), dtype=np.uint8))
        audit_mismatch = audit_scene(td)
        try:
            integrate_scene_mesh(audit_mismatch, ["s_2.000"], vol_th, depth_min=0.1, depth_max=5.0, skip_invalid=False)
            assert False, "Strict mode must reject RGB/Depth resolution mismatch"
        except RuntimeError as e:
            assert "resolution mismatch" in str(e).lower()

    print("✔ Test 4 PASSED: Depth limits masking, 0 valid pixel rejection, and strict resolution mismatch check verified.")

    # --------------------------------------------------------------------------
    # Test 5: Pixel (1, 1) Outlier Fixture & 100% Clipping Check (Codex Reproduction Case)
    # --------------------------------------------------------------------------
    print("\n[Test 5/9] Testing pixel (1, 1) outlier fixture & 100% clipping verification...")
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)

        w_px, h_px = 20, 20
        fx_px, fy_px, cx_px, cy_px = 10.0, 10.0, 10.0, 10.0
        depth_px = np.full((h_px, w_px), 1000, dtype=np.uint16)
        # Outlier at pixel (1, 1) with depth 4000 mm -> world point [-3.6, -3.6, 4.0]
        depth_px[1, 1] = 4000

        cv2.imwrite(os.path.join(depth_dir, "p11_1.000.png"), depth_px)
        cv2.imwrite(os.path.join(rgb_dir, "p11_1.000.png"), np.zeros((h_px, w_px, 3), dtype=np.uint8))
        with open(os.path.join(intr_dir, "p11_1.000.pincam"), "w") as fp:
            fp.write(f"{w_px} {h_px} {fx_px} {fy_px} {cx_px} {cy_px}\n")

        with open(os.path.join(td, "lowres_wide.traj"), "w") as fp:
            fp.write("1.000 0 0 0 0 0 0\n")

        audit_p11 = audit_scene(td)

        # 5a: Auto-bounds MUST scan 100% of pixels, including (1, 1), and encompass [-3.6, -3.6, 4.0]
        origin_auto, len_auto, vl_auto, bstats_p11 = compute_auto_bounds(
            audit_p11,
            audit_p11["valid_rgb_files"],
            depth_min=0.1,
            depth_max=5.0,
            voxel_length=0.04
        )

        assert bstats_p11["total_valid_pixels_scanned"] == 400, f"Expected 400 points scanned, got {bstats_p11['total_valid_pixels_scanned']}"
        assert bstats_p11["observed_min_world_m"][0] <= -3.6, f"Expected min X <= -3.6, got {bstats_p11['observed_min_world_m'][0]}"
        assert bstats_p11["observed_min_world_m"][1] <= -3.6, f"Expected min Y <= -3.6, got {bstats_p11['observed_min_world_m'][1]}"
        assert bstats_p11["observed_max_world_m"][2] >= 4.0, f"Expected max Z >= 4.0, got {bstats_p11['observed_max_world_m'][2]}"

        # Integration with auto-bounds must be 100% unclipped
        vol_auto, _ = create_tsdf_volume("uniform_tsdf", voxel_length=vl_auto, volume_length=len_auto, origin=origin_auto)
        res_auto = integrate_scene_mesh(
            audit_p11, audit_p11["valid_rgb_files"], vol_auto,
            depth_min=0.1, depth_max=5.0, volume_origin=origin_auto, volume_length=len_auto
        )
        assert res_auto["total_points_checked"] == 400, f"Expected 400 points checked, got {res_auto['total_points_checked']}"
        assert res_auto["total_points_clipped"] == 0, f"Expected 0 points clipped, got {res_auto['total_points_clipped']}"
        assert res_auto["volume_clipping_status"] == "unclipped"

        # 5b: Explicit cropped volume (origin [-1.35, -1.35, 0.65], length 2.5) MUST detect pixel (1, 1) as clipped!
        orig_crop = [-1.35, -1.35, 0.65]
        len_crop = 2.5
        vol_crop, _ = create_tsdf_volume("uniform_tsdf", voxel_length=0.04, volume_length=len_crop, origin=orig_crop)
        res_crop = integrate_scene_mesh(
            audit_p11, audit_p11["valid_rgb_files"], vol_crop,
            depth_min=0.1, depth_max=5.0, volume_origin=orig_crop, volume_length=len_crop
        )
        assert res_crop["total_points_checked"] == 400
        assert res_crop["total_points_clipped"] == 1, f"Expected exactly 1 clipped point (pixel 1,1), got {res_crop['total_points_clipped']}"
        assert res_crop["volume_clipping_status"] == "cropped"

    print("✔ Test 5 PASSED: 100% depth pixel prepass encompasses pixel (1, 1) [-3.6, -3.6, 4.0]; 100% clipping check verified (0 clipped in auto, 1 clipped in cropped).")

    # --------------------------------------------------------------------------
    # Test 6: Prepass Synchronization & Tolerance Matching
    # --------------------------------------------------------------------------
    print("\n[Test 6/9] Testing prepass synchronization with max_timestamp_diff...")
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)

        cv2.imwrite(os.path.join(depth_dir, "f_1.000.png"), np.full((10, 10), 1000, dtype=np.uint16))
        cv2.imwrite(os.path.join(rgb_dir, "f_1.000.png"), np.zeros((10, 10, 3), dtype=np.uint8))
        with open(os.path.join(intr_dir, "f_1.000.pincam"), "w") as fp:
            fp.write("10 10 10 10 5 5\n")

        # Trajectory pose at ts=1.080 (delta = 0.080s = 80ms)
        with open(os.path.join(td, "lowres_wide.traj"), "w") as fp:
            fp.write("1.080 0 0 0 0 0 0\n")

        audit_sync = audit_scene(td, max_allowed_diff=0.10)

        # 6a: With max_timestamp_diff=0.10s, prepass succeeds
        orig_s, len_s, _, _ = compute_auto_bounds(
            audit_sync, ["f_1.000"], depth_min=0.1, depth_max=5.0, max_timestamp_diff=0.10
        )
        assert len_s > 0

        # 6b: With max_timestamp_diff=0.05s, prepass halts in strict mode
        try:
            compute_auto_bounds(
                audit_sync, ["f_1.000"], depth_min=0.1, depth_max=5.0, max_timestamp_diff=0.05, skip_invalid=False
            )
            assert False, "Prepass must halt when trajectory delta exceeds max_timestamp_diff"
        except RuntimeError as e:
            assert "within 50.0ms" in str(e).lower() or "nearest delta" in str(e).lower()

    print("✔ Test 6 PASSED: Prepass synchronization rigorously respects active max_timestamp_diff.")

    # --------------------------------------------------------------------------
    # Test 7: Resolution Budget Clamping for Explicit ROI
    # --------------------------------------------------------------------------
    print("\n[Test 7/9] Testing resolution budget clamping for explicit ROI...")
    # Request volume_length=10.0m with voxel_length=0.01m -> resolution would be 1000 (1 billion voxels!)
    # Budget max_resolution=200 must clamp resolution to 200 and coarsen voxel_length to 0.05m
    vol_b, meta_b = create_tsdf_volume(
        algorithm="uniform_tsdf",
        voxel_length=0.01,
        volume_length=10.0,
        origin=[-5.0, -5.0, 0.0],
        max_resolution=200
    )
    assert meta_b["resolution"] == 200, f"Expected clamped resolution 200, got {meta_b['resolution']}"
    assert np.isclose(meta_b["actual_voxel_length_m"], 0.05), f"Expected coarsened voxel length 0.05, got {meta_b['actual_voxel_length_m']}"
    assert meta_b["coarsened_due_to_budget"] is True
    print(f"✔ Test 7 PASSED: Resolution budget clamped resolution from 1000 to {meta_b['resolution']} (coarsened voxel to {meta_b['actual_voxel_length_m']:.2f}m).")

    # --------------------------------------------------------------------------
    # Test 8: Shifted Scene Auto-Bounds Verification
    # --------------------------------------------------------------------------
    print("\n[Test 8/9] Testing shifted scene auto-bounds (catching hardcoded origin assumptions)...")
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)

        C_shift = np.array([15.0, 20.0, 5.0])
        n_shift = np.array([0.0, 0.0, 1.0])
        d_shift = -7.0 # plane Z = 7.0

        depth_s = np.full((40, 40), 2000, dtype=np.uint16)
        cv2.imwrite(os.path.join(depth_dir, "sh_1.000.png"), depth_s)
        cv2.imwrite(os.path.join(rgb_dir, "sh_1.000.png"), np.full((40, 40, 3), 160, dtype=np.uint8))
        with open(os.path.join(intr_dir, "sh_1.000.pincam"), "w") as fp:
            fp.write("40 40 30 30 20 20\n")

        T_w2c_s = np.eye(4)
        T_w2c_s[:3, 3] = -C_shift
        with open(os.path.join(td, "lowres_wide.traj"), "w") as fp:
            fp.write(f"1.000 0 0 0 {T_w2c_s[0,3]} {T_w2c_s[1,3]} {T_w2c_s[2,3]}\n")

        audit_shift = audit_scene(td)
        auto_origin, auto_len, actual_vl, bstats = compute_auto_bounds(
            audit_shift,
            audit_shift["valid_rgb_files"],
            depth_min=0.1,
            depth_max=5.0,
            voxel_length=0.05
        )

        assert auto_origin[0] > 10.0, f"Expected origin X > 10, got {auto_origin[0]}"
        assert auto_origin[1] > 15.0, f"Expected origin Y > 15, got {auto_origin[1]}"

        vol_shift, _ = create_tsdf_volume("uniform_tsdf", voxel_length=actual_vl, volume_length=auto_len, origin=auto_origin)
        integrate_scene_mesh(audit_shift, audit_shift["valid_rgb_files"], vol_shift, depth_min=0.1, depth_max=5.0)
        mesh_shift = extract_and_verify_mesh(vol_shift)
        verts_s = np.asarray(mesh_shift["cleaned_mesh"].vertices)
        assert len(verts_s) > 100, f"Expected >100 vertices on shifted plane, got {len(verts_s)}"
        assert np.isclose(verts_s[:, 2].mean(), 7.0, atol=0.05), f"Expected Z near 7.0, got {verts_s[:, 2].mean()}"

    print(f"✔ Test 8 PASSED: Auto-bounds dynamically computes spatial origin ({auto_origin}) for shifted scene without clipping.")

    # --------------------------------------------------------------------------
    # Test 9: Subprocess End-to-End CLI Execution
    # --------------------------------------------------------------------------
    print("\n[Test 9/9] Testing subprocess end-to-end CLI execution on synthetic scene...")
    with tempfile.TemporaryDirectory() as td:
        scene_dir = os.path.join(td, "scene")
        out_dir = os.path.join(td, "mesh_out")
        rgb_dir = os.path.join(scene_dir, "lowres_wide")
        depth_dir = os.path.join(scene_dir, "lowres_depth")
        intr_dir = os.path.join(scene_dir, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)

        traj_path = os.path.join(scene_dir, "lowres_wide.traj")
        with open(traj_path, "w") as f:
            f.write("100.0 0 0 0 0 0 0\n200.0 0 0 0 0.1 0 0\n")

        for ts in [100.0, 200.0]:
            cv2.imwrite(os.path.join(rgb_dir, f"syn_{ts:.1f}.png"), np.full((20, 20, 3), 150, dtype=np.uint8))
            cv2.imwrite(os.path.join(depth_dir, f"syn_{ts:.1f}.png"), np.ones((20, 20), dtype=np.uint16) * 1200)
            with open(os.path.join(intr_dir, f"syn_{ts:.1f}.pincam"), "w") as f:
                f.write("20 20 15 15 10 10\n")

        cmd = [
            sys.executable,
            os.path.abspath(__file__),
            "--scene-dir", scene_dir,
            "--output-dir", out_dir,
            "--max-frames", "2",
            "--voxel-length", "0.05",
            "--sdf-trunc", "0.15"
        ]

        env = dict(os.environ)
        env["MPLCONFIGDIR"] = "/private/tmp/roomscan-mpl"
        sub_res = subprocess.run(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

        assert sub_res.returncode == 0, f"CLI execution failed with code {sub_res.returncode}:\n{sub_res.stderr}\n{sub_res.stdout}"

        raw_ply = os.path.join(out_dir, "surface_mesh_raw.ply")
        clean_ply = os.path.join(out_dir, "surface_mesh.ply")
        manifest_json = os.path.join(out_dir, "mesh_manifest.json")
        preview_png = os.path.join(out_dir, "preview_mesh_multi_angle.png")

        assert os.path.isfile(raw_ply), f"Missing {raw_ply}"
        assert os.path.isfile(clean_ply), f"Missing {clean_ply}"
        assert os.path.isfile(manifest_json), f"Missing {manifest_json}"
        assert os.path.isfile(preview_png), f"Missing {preview_png}"

        with open(manifest_json, "r", encoding="utf-8") as f:
            meta = json.load(f)
        assert meta["mesh_metrics"]["cleaned_vertex_count"] > 0
        assert meta["mesh_metrics"]["cleaned_triangle_count"] > 0
        assert meta["scene_summary"]["integrated_frames_count"] == 2
        assert meta["scene_summary"]["total_points_checked"] > 0
        assert "peak_process_rss_mb" in meta["environment"]

    print("✔ Test 9 PASSED: CLI end-to-end exports raw PLY, cleaned PLY, preview, and schema-compliant manifest.")
    print("\n=== [Unit Tests T003 - Rev 3] ALL 9 TEST SUITES PASSED SUCCESSFULLY! ===")


if __name__ == "__main__":
    cli_args = parse_args()
    if cli_args.run_tests:
        run_tests()
    else:
        run_mesh_pipeline(cli_args)
