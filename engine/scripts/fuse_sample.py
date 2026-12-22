#!/usr/bin/env python3
"""
fuse_sample.py - RoomScan AI Multi-Frame Point Cloud Fusion CLI (T002 - Rev 3)

Merges multiple RGB-D frames across an ARKitScenes sequence into a unified,
downsampled world-coordinate 3D point cloud with strict memory bounding and robust error handling:
1. Audits scene modalities with 1:1 synchronized valid files and timestamps across all modalities.
2. Selects frames distributed evenly across the full sequence without index drift or timestamp mismatch.
3. Bounded batch fusion: Accumulates frames in small batches (default 10 frames), downsamples per batch,
   and merges iteratively into an accumulator voxel grid to strictly limit peak memory usage.
   Guarantees final batch flush even when the final frame is invalid or skipped.
4. Evaluates overlap between consecutive/nearby frame pairs using the active matching tolerance.
5. Generates fused_world.ply, multi-angle previews with equal aspect ratio and camera path, and fusion_manifest.json.
6. Comprehensive unit test suite exercising real pipeline execution, synthetic 2-camera world alignment,
   frame selection, overlap math, partial last batch flush, and CLI end-to-end execution with corrupted data.
"""

import os
import sys
import json
import time
import argparse
import tempfile
import subprocess
from typing import Dict, Any, Tuple, Optional, List
import numpy as np
from PIL import Image
import cv2
import open3d as o3d
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# Ensure local scripts directory is importable
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arkit_utils import (
    extract_frame_stem,
    load_trajectory,
    audit_scene,
    find_matching_frame,
    backproject_frame,
    compare_with_reference_mesh,
    select_frames_to_fuse
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Fuse multiple RGB-D frames into a unified, downsampled world-coordinate 3D point cloud."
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
        default="outputs/T002/rev3",
        help="Path to output directory for fusion artifacts (default: outputs/T002/rev3)"
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        default=150,
        help="Maximum number of frames to fuse, distributed across the entire duration (default: 150)"
    )
    parser.add_argument(
        "--frame-stride",
        type=int,
        default=None,
        help="Optional stride to select every N-th frame. If specified with --max-frames, limits to max-frames."
    )
    parser.add_argument(
        "--voxel-size",
        type=float,
        default=0.02,
        help="Voxel downsampling size in meters (default: 0.02m = 2cm). Set 0 to disable."
    )
    parser.add_argument(
        "--batch-size",
        type=int,
        default=10,
        help="Batch size (number of frames) for bounded memory accumulation and iterative downsampling (default: 10)."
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
        "--compare-mesh",
        type=str,
        nargs="?",
        const="data/sample_room/ground_truth_mesh.ply",
        default=None,
        help="Compare fused point cloud with reference mesh (default: data/sample_room/ground_truth_mesh.ply)."
    )
    parser.add_argument(
        "--skip-invalid",
        action="store_true",
        help="Skip invalid frames and log them in manifest rather than halting on the first error."
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=42,
        help="Random seed for deterministic sampling in overlap and mesh evaluations (default: 42)."
    )
    parser.add_argument(
        "--run-tests",
        action="store_true",
        help="Run comprehensive unit tests exercising real pipeline execution, synthetic 2-camera alignment, and error handling, then exit."
    )
    return parser.parse_args()


def validate_cli_args(args) -> None:
    """
    Validates CLI arguments strictly prior to processing the scene.
    Rejects invalid types, non-positive counts, negative thresholds, and NaN values.
    """
    if args.voxel_size is None or not np.isfinite(args.voxel_size) or args.voxel_size < 0.0:
        raise ValueError(f"Invalid voxel_size: must be a finite non-negative number, got {args.voxel_size}")

    if args.max_frames is not None:
        if args.max_frames <= 0 or not float(args.max_frames).is_integer():
            raise ValueError(f"Invalid max_frames: must be a positive integer, got {args.max_frames}")

    if args.frame_stride is not None:
        if args.frame_stride <= 0 or not float(args.frame_stride).is_integer():
            raise ValueError(f"Invalid frame_stride: must be a positive integer, got {args.frame_stride}")

    if args.batch_size is None or args.batch_size <= 0 or not float(args.batch_size).is_integer():
        raise ValueError(f"Invalid batch_size: must be a positive integer, got {args.batch_size}")

    if args.depth_min is None or not np.isfinite(args.depth_min) or args.depth_min <= 0.0:
        raise ValueError(f"Invalid depth_min: must be a finite positive number, got {args.depth_min}")

    if args.depth_max is None or not np.isfinite(args.depth_max) or args.depth_max <= args.depth_min:
        raise ValueError(f"Invalid depth_max: must be a finite number greater than depth_min ({args.depth_min}), got {args.depth_max}")

    if args.max_timestamp_diff is None or not np.isfinite(args.max_timestamp_diff) or args.max_timestamp_diff < 0.0:
        raise ValueError(f"Invalid max_timestamp_diff: must be a finite non-negative number, got {args.max_timestamp_diff}")


# ==============================================================================
# 1. Frame Selection Algorithm (Canonicalized in arkit_utils.py)
# ==============================================================================
# select_frames_to_fuse is imported from arkit_utils.py



# ==============================================================================
# 2. Overlap Evaluation Between Nearby Frames
# ==============================================================================

def evaluate_frame_overlaps(
    audit: Dict[str, Any],
    successful_frames: List[str],
    max_timestamp_diff: float = 0.05,
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    sample_size: int = 3000,
    seed: int = 42
) -> List[Dict[str, Any]]:
    """
    Evaluates one-way overlap (frame1 -> frame2) between at least 3 nearby frame pairs
    from beginning, middle, and end of the successfully fused sequence.
    Uses the active max_timestamp_diff matching tolerance.
    Measures nearest-neighbor Euclidean distances and ratio of points overlapping <=5cm and <=10cm.
    Conditional statistics (median, mean, RMSE) are evaluated strictly on points with distance <= 10cm.
    """
    if len(successful_frames) < 2:
        return []

    N = len(successful_frames)
    idx_pairs = []
    # Pair 1: near start
    idx_pairs.append((0, 1))
    # Pair 2: near middle
    mid = N // 2
    idx_pairs.append((mid, min(mid + 1, N - 1)))
    # Pair 3: near end
    idx_pairs.append((max(0, N - 2), N - 1))

    # Deduplicate pairs
    unique_pairs = []
    seen = set()
    for i1, i2 in idx_pairs:
        if i1 != i2 and (i1, i2) not in seen:
            seen.add((i1, i2))
            unique_pairs.append((i1, i2))

    overlap_results = []

    for i1, i2 in unique_pairs:
        stem1 = extract_frame_stem(successful_frames[i1])
        stem2 = extract_frame_stem(successful_frames[i2])

        try:
            m1 = find_matching_frame(audit, target_frame_id=stem1, max_diff=max_timestamp_diff)
            m2 = find_matching_frame(audit, target_frame_id=stem2, max_diff=max_timestamp_diff)

            bp1 = backproject_frame(m1, depth_min=depth_min, depth_max=depth_max)
            bp2 = backproject_frame(m2, depth_min=depth_min, depth_max=depth_max)

            pts1 = bp1["points_world"]
            pts2 = bp2["points_world"]

            cam_t1 = m1["pose_c2w"][:3, 3]
            cam_t2 = m2["pose_c2w"][:3, 3]
            cam_baseline_m = float(np.linalg.norm(cam_t1 - cam_t2))
            time_delta_sec = float(abs(m1["ref_timestamp"] - m2["ref_timestamp"]))

            # Build KDTree on frame 2 points
            pcd2 = o3d.geometry.PointCloud()
            pcd2.points = o3d.utility.Vector3dVector(pts2)
            kdtree2 = o3d.geometry.KDTreeFlann(pcd2)

            np.random.seed(seed)
            n_eval = min(len(pts1), sample_size)
            sample_idx = np.random.choice(len(pts1), n_eval, replace=False)

            dists = []
            for p in pts1[sample_idx]:
                _, _, d2 = kdtree2.search_knn_vector_3d(p, 1)
                dists.append(np.sqrt(d2[0]))
            dists = np.array(dists, dtype=np.float64)

            overlap_5cm = float(np.mean(dists <= 0.05))
            overlap_10cm = float(np.mean(dists <= 0.10))

            mask_overlap = dists <= 0.10
            if np.any(mask_overlap):
                med_overlap_m = float(np.median(dists[mask_overlap]))
                mean_overlap_m = float(np.mean(dists[mask_overlap]))
                rmse_overlap_m = float(np.sqrt(np.mean(dists[mask_overlap] ** 2)))
            else:
                med_overlap_m = None
                mean_overlap_m = None
                rmse_overlap_m = None

            overlap_results.append({
                "pair_frames": [stem1, stem2],
                "time_delta_sec": time_delta_sec,
                "camera_baseline_meters": cam_baseline_m,
                "samples_evaluated": n_eval,
                "overlap_ratio_within_5cm": overlap_5cm,
                "overlap_ratio_within_10cm": overlap_10cm,
                "median_distance_overlap_m": med_overlap_m,
                "mean_distance_overlap_m": mean_overlap_m,
                "rmse_overlap_m": rmse_overlap_m
            })
        except Exception as e:
            overlap_results.append({
                "pair_frames": [stem1, stem2],
                "error": str(e)
            })

    return overlap_results


# ==============================================================================
# 3. Bounded Batch Multi-Frame Fusion Pipeline
# ==============================================================================

def fuse_frames(
    audit: Dict[str, Any],
    selected_files: List[str],
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    voxel_size: float = 0.02,
    batch_size: int = 10,
    max_timestamp_diff: float = 0.05,
    skip_invalid: bool = False
) -> Dict[str, Any]:
    """
    Fuses multiple RGB-D frames into a downsampled world-coordinate point cloud.
    Limits peak memory using bounded batch accumulation:
    - Points are accumulated for at most `batch_size` frames in memory.
    - Each batch is converted to an Open3D PointCloud, optionally voxel downsampled,
      and merged into an accumulated Open3D point cloud.
    - Flushes remaining batch points after loop finishes, guaranteeing no partial batch loss.
    """
    if batch_size <= 0:
        raise ValueError(f"batch_size must be a positive integer, got {batch_size}")
    if voxel_size is None or not np.isfinite(voxel_size) or voxel_size < 0.0:
        raise ValueError(f"voxel_size must be a finite non-negative number, got {voxel_size}")

    accumulated_pcd = o3d.geometry.PointCloud()
    batch_pts_list: List[np.ndarray] = []
    batch_cols_list: List[np.ndarray] = []

    cam_centers = []
    cam_axes = []
    processed_frames = []
    skipped_frames = []
    deltas_traj = []

    total_raw_points_count = 0
    peak_raw_points_in_memory = 0
    current_batch_raw_points = 0

    def _flush_batch():
        nonlocal current_batch_raw_points, accumulated_pcd, batch_pts_list, batch_cols_list
        if len(batch_pts_list) == 0:
            return
        b_pts = np.vstack(batch_pts_list)
        b_cols = np.vstack(batch_cols_list)
        batch_pcd = o3d.geometry.PointCloud()
        batch_pcd.points = o3d.utility.Vector3dVector(b_pts)
        batch_pcd.colors = o3d.utility.Vector3dVector(b_cols)

        # Clear batch raw arrays immediately to free memory
        batch_pts_list = []
        batch_cols_list = []
        current_batch_raw_points = 0

        if voxel_size > 0.0:
            batch_pcd = batch_pcd.voxel_down_sample(voxel_size)
            accumulated_pcd += batch_pcd
            accumulated_pcd = accumulated_pcd.voxel_down_sample(voxel_size)
        else:
            accumulated_pcd += batch_pcd

    t_start = time.time()

    for idx, f_path in enumerate(selected_files):
        stem = extract_frame_stem(f_path)
        try:
            matched = find_matching_frame(
                audit,
                target_frame_id=stem,
                max_diff=max_timestamp_diff
            )
            bp = backproject_frame(
                matched,
                depth_min=depth_min,
                depth_max=depth_max
            )

            pts_w = bp["points_world"]
            cols = bp["colors"]
            n_pts = len(pts_w)

            batch_pts_list.append(pts_w)
            batch_cols_list.append(cols)
            total_raw_points_count += n_pts
            current_batch_raw_points += n_pts
            if current_batch_raw_points > peak_raw_points_in_memory:
                peak_raw_points_in_memory = current_batch_raw_points

            # Camera center and forward optical vector in world coordinates
            c2w = matched["pose_c2w"]
            cam_t = c2w[:3, 3]
            cam_fwd = c2w[:3, 2]  # Z-axis forward in optical frame
            cam_centers.append(cam_t.tolist())
            cam_axes.append(cam_fwd.tolist())

            deltas_traj.append(matched["traj_delta_sec"])
            processed_frames.append({
                "frame_id": stem,
                "timestamp": matched["ref_timestamp"],
                "valid_points": bp["valid_count"],
                "traj_delta_ms": matched["traj_delta_sec"] * 1000.0,
                "camera_position": cam_t.tolist()
            })

            # Flush batch if batch size limit is reached
            if len(batch_pts_list) >= batch_size:
                _flush_batch()

        except Exception as e:
            if skip_invalid:
                skipped_frames.append({
                    "frame_id": stem,
                    "reason": str(e)
                })
            else:
                raise RuntimeError(f"Error processing frame {stem}: {str(e)}") from e

    # ALWAYS flush remaining buffered points after the loop, regardless of whether final frame succeeded or was skipped
    _flush_batch()

    t_fusion = time.time() - t_start

    if len(accumulated_pcd.points) == 0:
        raise ValueError("Fusion produced 0 valid points (all frames failed or were skipped).")

    final_pts = np.asarray(accumulated_pcd.points)
    x_min, y_min, z_min = final_pts.min(axis=0)
    x_max, y_max, z_max = final_pts.max(axis=0)

    bounds = {
        "x": [float(x_min), float(x_max)],
        "y": [float(y_min), float(y_max)],
        "z": [float(z_min), float(z_max)],
        "dimensions_meters": [
            float(x_max - x_min),
            float(y_max - y_min),
            float(z_max - z_min)
        ]
    }

    downsampling_ratio = float(len(final_pts)) / float(total_raw_points_count) if total_raw_points_count > 0 else 0.0

    batch_notes = (
        "Bounded batch accumulation with iterative Open3D voxel grid downsampling. "
        "Each batch of frames is downsampled upon accumulation, keeping peak logical raw points in memory bounded by batch_size * frame_resolution (counts batch buffer points, not process RSS). "
        "When voxel_size=0, this limits only the raw batch buffer while accumulated_pcd grows with all output points. "
        "Iterative downsampling does not preserve original point weights, so voxel centroids and colors can vary depending on batch size and processing order."
    )

    return {
        "pcd": accumulated_pcd,
        "raw_points_count": total_raw_points_count,
        "peak_raw_points_per_batch": peak_raw_points_in_memory,
        "peak_raw_points_in_memory": peak_raw_points_in_memory,
        "fused_points_count": len(final_pts),
        "downsampling_ratio": downsampling_ratio,
        "cam_centers": np.array(cam_centers, dtype=np.float64),
        "cam_axes": np.array(cam_axes, dtype=np.float64),
        "processed_frames": processed_frames,
        "skipped_frames": skipped_frames,
        "deltas_traj": deltas_traj,
        "bounds": bounds,
        "timings_fusion_sec": t_fusion,
        "batch_size": batch_size,
        "batch_notes": batch_notes
    }


# ==============================================================================
# 4. Artifact Generation & Visualization
# ==============================================================================

def save_fusion_artifacts(
    output_dir: str,
    scene_dir: str,
    fusion_result: Dict[str, Any],
    overlap_results: List[Dict[str, Any]],
    mesh_comp: Optional[Dict[str, Any]],
    config: Dict[str, Any],
    timing_breakdown: Dict[str, float]
) -> Dict[str, str]:
    """
    Saves fused_world.ply, preview_multi_angle.png, preview_topdown.png, and fusion_manifest.json.
    Visual previews enforce equal aspect ratio ('equal') across all spatial axes.
    """
    t0_io = time.time()
    os.makedirs(output_dir, exist_ok=True)
    pcd = fusion_result["pcd"]
    pts = np.asarray(pcd.points)
    colors = np.asarray(pcd.colors)
    cam_centers = fusion_result["cam_centers"]

    # 1. Save fused_world.ply
    ply_path = os.path.join(output_dir, "fused_world.ply")
    success = o3d.io.write_point_cloud(ply_path, pcd, write_ascii=False)
    if not success or not os.path.exists(ply_path) or os.path.getsize(ply_path) == 0:
        raise IOError(f"Failed to write valid PLY point cloud: {ply_path}")

    # 2. Multi-Angle Preview (Top-down, 3D Perspective, Side Elevation)
    preview_multi_path = os.path.join(output_dir, "preview_multi_angle.png")
    fig = plt.figure(figsize=(24, 8), dpi=150)

    # Subsample points for fast plotting
    np.random.seed(config.get("seed", 42))
    n_plot = min(len(pts), 50000)
    plot_idx = np.random.choice(len(pts), n_plot, replace=False)
    sub_pts = pts[plot_idx]
    sub_cols = colors[plot_idx]

    # Subplot 1: Top-down floorplan (X vs Y)
    ax1 = fig.add_subplot(1, 3, 1)
    ax1.scatter(sub_pts[:, 0], sub_pts[:, 1], c=sub_cols, s=0.8, alpha=0.6)
    if len(cam_centers) > 0:
        ax1.plot(cam_centers[:, 0], cam_centers[:, 1], color="red", linewidth=1.5, label="Camera Trajectory", zorder=5)
        ax1.scatter(cam_centers[0, 0], cam_centers[0, 1], color="lime", s=60, marker="o", edgecolors="black", label="Start", zorder=6)
        ax1.scatter(cam_centers[-1, 0], cam_centers[-1, 1], color="magenta", s=60, marker="X", edgecolors="black", label="End", zorder=6)
    ax1.set_title("1. Observed Scene Overview: Top-Down (X vs Y)")
    ax1.set_xlabel("X (meters)")
    ax1.set_ylabel("Y (meters)")
    ax1.set_aspect("equal", adjustable="box")
    ax1.grid(True, linestyle="--", alpha=0.3)
    ax1.legend(loc="upper right", fontsize=8)

    # Subplot 2: Perspective 3D
    ax2 = fig.add_subplot(1, 3, 2, projection="3d")
    ax2.scatter(sub_pts[:, 0], sub_pts[:, 1], sub_pts[:, 2], c=sub_cols, s=0.6, alpha=0.5)
    if len(cam_centers) > 0:
        ax2.plot(cam_centers[:, 0], cam_centers[:, 1], cam_centers[:, 2], color="red", linewidth=1.5, label="Trajectory", zorder=5)
    ax2.set_title("2. Perspective 3D View")
    ax2.set_xlabel("X (m)")
    ax2.set_ylabel("Y (m)")
    ax2.set_zlabel("Z (m)")
    ax2.view_init(elev=35, azim=-60)
    ax2.legend(loc="upper right", fontsize=8)

    # Subplot 3: Side Elevation (X vs Z)
    ax3 = fig.add_subplot(1, 3, 3)
    ax3.scatter(sub_pts[:, 0], sub_pts[:, 2], c=sub_cols, s=0.8, alpha=0.6)
    if len(cam_centers) > 0:
        ax3.plot(cam_centers[:, 0], cam_centers[:, 2], color="red", linewidth=1.5, label="Camera Height", zorder=5)
    ax3.set_title("3. Side Elevation (X vs Z)")
    ax3.set_xlabel("X (meters)")
    ax3.set_ylabel("Z (meters)")
    ax3.set_aspect("equal", adjustable="box")
    ax3.grid(True, linestyle="--", alpha=0.3)
    ax3.legend(loc="upper right", fontsize=8)

    plt.tight_layout()
    plt.savefig(preview_multi_path, bbox_inches="tight")
    plt.close(fig)

    # 3. High-Resolution Top-Down Preview
    preview_topdown_path = os.path.join(output_dir, "preview_topdown.png")
    fig2 = plt.figure(figsize=(10, 10), dpi=150)
    ax_td = fig2.add_subplot(1, 1, 1)
    ax_td.scatter(sub_pts[:, 0], sub_pts[:, 1], c=sub_cols, s=1.0, alpha=0.6)
    if len(cam_centers) > 0:
        ax_td.plot(cam_centers[:, 0], cam_centers[:, 1], color="red", linewidth=1.5, label="Camera Path")
        ax_td.scatter(cam_centers[0, 0], cam_centers[0, 1], color="lime", s=70, marker="o", edgecolors="black", label="Start")
        ax_td.scatter(cam_centers[-1, 0], cam_centers[-1, 1], color="magenta", s=70, marker="X", edgecolors="black", label="End")
    ax_td.set_title("Top-Down Floorplan Preview (Equal Aspect Ratio)")
    ax_td.set_xlabel("X (meters)")
    ax_td.set_ylabel("Y (meters)")
    ax_td.set_aspect("equal", adjustable="box")
    ax_td.grid(True, linestyle="--", alpha=0.3)
    ax_td.legend(loc="upper right", fontsize=9)
    plt.tight_layout()
    plt.savefig(preview_topdown_path, bbox_inches="tight")
    plt.close(fig2)

    t_io = time.time() - t0_io
    timing_breakdown["preview_and_io_sec"] = t_io
    timing_breakdown["total_cli_sec"] = (
        timing_breakdown.get("audit_sec", 0.0) +
        timing_breakdown.get("backprojection_and_batch_voxel_sec", 0.0) +
        timing_breakdown.get("overlap_evaluation_sec", 0.0) +
        timing_breakdown.get("reference_mesh_comparison_sec", 0.0) +
        t_io
    )

    # 4. Trajectory matching stats
    deltas = fusion_result["deltas_traj"]
    if len(deltas) > 0:
        d_arr = np.array(deltas, dtype=np.float64) * 1000.0
        traj_stats = {
            "min_delta_ms": float(d_arr.min()),
            "max_delta_ms": float(d_arr.max()),
            "mean_delta_ms": float(d_arr.mean()),
            "median_delta_ms": float(np.median(d_arr))
        }
    else:
        traj_stats = {}

    # 5. Build Comprehensive Fusion Manifest
    manifest_path = os.path.join(output_dir, "fusion_manifest.json")
    manifest_data = {
        "task_id": "T002",
        "revision": "rev3",
        "status": "SUCCESS",
        "scene_directory": os.path.abspath(scene_dir),
        "configuration": {
            "max_frames": config.get("max_frames"),
            "frame_stride": config.get("frame_stride"),
            "voxel_size_meters": config.get("voxel_size"),
            "batch_size": config.get("batch_size"),
            "depth_range_limits_meters": [config.get("depth_min"), config.get("depth_max")],
            "max_timestamp_diff_sec": config.get("max_timestamp_diff"),
            "skip_invalid": config.get("skip_invalid"),
            "seed": config.get("seed"),
            "coordinate_frame": "ARKit dataset world frame (Z-upright, metric scale in meters)"
        },
        "processing_summary": {
            "total_frames_fused": len(fusion_result["processed_frames"]),
            "total_frames_skipped": len(fusion_result["skipped_frames"]),
            "raw_points_accumulated": fusion_result["raw_points_count"],
            "peak_raw_points_per_batch": fusion_result["peak_raw_points_per_batch"],
            "peak_raw_points_in_memory": fusion_result["peak_raw_points_in_memory"],
            "fused_points_after_voxel_downsampling": fusion_result["fused_points_count"],
            "downsampling_ratio": fusion_result["downsampling_ratio"],
            "batch_fusion_notes": fusion_result["batch_notes"],
            "trajectory_matching_delta_ms": traj_stats,
            "timings_seconds": timing_breakdown
        },
        "observed_points_bounding_box_meters": fusion_result["bounds"],
        "overlap_verification": {
            "direction": "one-way (frame1 -> frame2 nearest-neighbor search)",
            "sample_size": 3000,
            "thresholds_meters": [0.05, 0.10],
            "conditional_statistics_filter": "Nearest-neighbor distance <= 0.10m",
            "pairs_evaluated": overlap_results
        },
        "selected_frames": [
            {
                "frame_id": f["frame_id"],
                "timestamp": f["timestamp"],
                "valid_points": f["valid_points"],
                "traj_delta_ms": f["traj_delta_ms"]
            }
            for f in fusion_result["processed_frames"]
        ],
        "skipped_frames": fusion_result["skipped_frames"],
        "artifacts": {
            "fused_ply": os.path.relpath(ply_path, os.getcwd()) if os.path.isabs(output_dir) else ply_path,
            "preview_multi_angle": os.path.relpath(preview_multi_path, os.getcwd()) if os.path.isabs(output_dir) else preview_multi_path,
            "preview_topdown": os.path.relpath(preview_topdown_path, os.getcwd()) if os.path.isabs(output_dir) else preview_topdown_path,
            "manifest_json": "fusion_manifest.json"
        }
    }

    if mesh_comp is not None:
        manifest_data["reference_mesh_comparison"] = {
            "reference_mesh_file": os.path.basename(mesh_comp.get("mesh_path", "")),
            "reference_mesh_path": os.path.abspath(mesh_comp.get("mesh_path", "")),
            "reference_mesh_type": "ARKit reconstructed surface mesh (on-device LiDAR/VIO, NOT stationary FARO laser scanner)",
            "distance_metric": "Point-to-nearest-mesh-vertex Euclidean distance via Open3D KDTreeFlann",
            "sample_points_evaluated": mesh_comp.get("sample_points_evaluated"),
            "median_distance_m": mesh_comp.get("median_distance_m"),
            "mean_distance_m": mesh_comp.get("mean_distance_m"),
            "p90_distance_m": mesh_comp.get("p90_distance_m"),
            "p95_distance_m": mesh_comp.get("p95_distance_m"),
            "rmse_m": mesh_comp.get("rmse_m"),
            "note": "Reference mesh comparison is an auxiliary check measuring registration alignment with ARKit's surface mesh, not room dimension measurement accuracy."
        }

    with open(manifest_path, "w", encoding="utf-8") as f:
        json.dump(manifest_data, f, indent=2)

    return {
        "ply_path": ply_path,
        "preview_multi_path": preview_multi_path,
        "preview_topdown_path": preview_topdown_path,
        "manifest_path": manifest_path
    }


# ==============================================================================
# 5. Unit Tests
# ==============================================================================

def run_unit_tests():
    """
    Comprehensive test suite exercising production functions across 5 test suites:
    - Test 1: Real pipeline synthetic 2-camera fusion with rotation and translation.
              Backprojects through audit_scene and fuse_frames, verifying point matches
              known analytical world coordinates, detecting lost poses or flipped Y.
    - Test 2: Frame selection temporal distribution across full duration.
    - Test 3: Overlap evaluation calling production evaluate_frame_overlaps on known geometry.
    - Test 4: Argument validations & R2a partial last batch with final invalid frame.
    - Test 5: CLI end-to-end execution with corrupted data (R3a protection & strict vs skip policy).
    """
    print("=== [Unit Tests T002 - Rev 3] Running multi-frame fusion verification test suite ===")

    # --------------------------------------------------------------------------
    # Test 1: Synthetic 2-Camera Real Pipeline Execution (Rotation + Translation)
    # --------------------------------------------------------------------------
    print("[Test 1/5] Testing synthetic 2-camera real pipeline fusion (matching world point from 2 cameras)...")
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)
        traj_path = os.path.join(td, "lowres_wide.traj")

        intr_content = "20 20 10.0 10.0 10.0 10.0\n"
        with open(os.path.join(intr_dir, "scene_1000.000.pincam"), "w") as f:
            f.write(intr_content)
        with open(os.path.join(intr_dir, "scene_2000.000.pincam"), "w") as f:
            f.write(intr_content)

        # Frame 1: pixel (12, 14), depth=2000mm (2.0m)
        # In Camera 1 (unflipped Y): X_c = (12-10)/10 * 2.0 = 0.4, Y_c = (14-10)/10 * 2.0 = 0.8, Z_c = 2.0
        # Camera 1 pose: R_c1w = I, t_c1w = [1.0, 2.0, -0.5]
        # P_world = [0.4, 0.8, 2.0] + [1.0, 2.0, -0.5] = [1.4, 2.8, 1.5]
        d1 = np.zeros((20, 20), dtype=np.uint16)
        d1[14, 12] = 2000
        cv2.imwrite(os.path.join(depth_dir, "scene_1000.000.png"), d1)
        rgb1 = np.zeros((20, 20, 3), dtype=np.uint8)
        rgb1[14, 12] = [255, 0, 0]
        cv2.imwrite(os.path.join(rgb_dir, "scene_1000.000.png"), rgb1)

        # Frame 2: Rotation of +90 deg around Z-axis:
        # R_c2w = [[0, -1, 0], [1, 0, 0], [0, 0, 1]], t_c2w = [1.5, 3.0, 0.5]
        # P_c2 = [-0.2, 0.1, 1.0], Z_c2 = 1.0m (1000mm), u = 8, v = 11
        rz = -np.pi / 2.0
        with open(traj_path, "w") as f:
            f.write("1000.000 0.0 0.0 0.0 -1.0 -2.0 0.5\n")
            f.write(f"2000.000 0.0 0.0 {rz:.16f} -3.0 1.5 -0.5\n")

        d2 = np.zeros((20, 20), dtype=np.uint16)
        d2[11, 8] = 1000
        cv2.imwrite(os.path.join(depth_dir, "scene_2000.000.png"), d2)
        rgb2 = np.zeros((20, 20, 3), dtype=np.uint8)
        rgb2[11, 8] = [0, 255, 0]
        cv2.imwrite(os.path.join(rgb_dir, "scene_2000.000.png"), rgb2)

        # 1. Run audit_scene
        audit = audit_scene(td)
        assert audit["errors_count"] == 0, f"Expected 0 audit errors, got: {audit['errors']}"
        assert len(audit["valid_rgb_files"]) == 2

        # 2. Run fuse_frames without downsampling
        fusion_raw = fuse_frames(
            audit,
            audit["valid_rgb_files"],
            voxel_size=0.0,
            batch_size=10,
            max_timestamp_diff=0.05
        )
        pts_raw = np.asarray(fusion_raw["pcd"].points)
        assert pts_raw.shape == (2, 3), f"Expected 2 points without voxel downsampling, got {pts_raw.shape}"

        expected_Pw = np.array([1.4, 2.8, 1.5])
        assert np.allclose(pts_raw[0], expected_Pw, atol=1e-5)
        assert np.allclose(pts_raw[1], expected_Pw, atol=1e-5)
        assert np.allclose(pts_raw[0], pts_raw[1], atol=1e-5)

        # 3. Run fuse_frames with voxel downsampling
        fusion_voxel = fuse_frames(
            audit,
            audit["valid_rgb_files"],
            voxel_size=0.02,
            batch_size=10,
            max_timestamp_diff=0.05
        )
        pts_voxel = np.asarray(fusion_voxel["pcd"].points)
        assert len(pts_voxel) == 1, f"Expected exactly 1 merged point after voxel grid, got {len(pts_voxel)}"
        assert np.allclose(pts_voxel[0], expected_Pw, atol=1e-5)

        print("✔ Test 1 PASSED: Real pipeline backprojects 2 rotated/translated cameras to the exact same world point.")

    # --------------------------------------------------------------------------
    # Test 2: Frame Selection Temporal Distribution
    # --------------------------------------------------------------------------
    print("[Test 2/5] Testing frame selection distribution across full duration...")
    timestamps = np.array([100.0, 110.0, 120.0, 130.0, 140.0, 150.0, 160.0, 170.0, 180.0, 190.0, 200.0])
    files = [f"frame_{t:.1f}.png" for t in timestamps]

    # Select 5 frames
    sel_f, sel_ts, _ = select_frames_to_fuse(files, timestamps, max_frames=5)
    assert len(sel_f) == 5, f"Expected 5 frames, got {len(sel_f)}"
    assert np.isclose(sel_ts[0], 100.0)
    assert np.isclose(sel_ts[-1], 200.0)

    # Select with stride
    sel_stride_f, sel_stride_ts, _ = select_frames_to_fuse(files, timestamps, frame_stride=2, max_frames=10)
    assert len(sel_stride_f) == 6
    assert np.isclose(sel_stride_ts[0], 100.0)
    assert np.isclose(sel_stride_ts[-1], 200.0)

    print("✔ Test 2 PASSED: Frame selection distributes evenly across full duration (start to end).")

    # --------------------------------------------------------------------------
    # Test 3: Overlap Evaluation Calling Production evaluate_frame_overlaps
    # --------------------------------------------------------------------------
    print("[Test 3/5] Testing overlap evaluation logic on production function...")
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)
        traj_path = os.path.join(td, "lowres_wide.traj")

        intr_content = "20 20 10.0 10.0 10.0 10.0\n"
        with open(os.path.join(intr_dir, "scene_1000.000.pincam"), "w") as f:
            f.write(intr_content)
        with open(os.path.join(intr_dir, "scene_2000.000.pincam"), "w") as f:
            f.write(intr_content)

        # 3a: Identical point -> Distance = 0.0, overlap <= 5cm = 100%, <= 10cm = 100%
        rz = -np.pi / 2.0
        with open(traj_path, "w") as f:
            f.write("1000.000 0.0 0.0 0.0 -1.0 -2.0 0.5\n")
            f.write(f"2000.000 0.0 0.0 {rz:.16f} -3.0 1.5 -0.5\n")

        d1 = np.zeros((20, 20), dtype=np.uint16)
        d1[14, 12] = 2000
        cv2.imwrite(os.path.join(depth_dir, "scene_1000.000.png"), d1)
        rgb1 = np.zeros((20, 20, 3), dtype=np.uint8)
        rgb1[14, 12] = [255, 0, 0]
        cv2.imwrite(os.path.join(rgb_dir, "scene_1000.000.png"), rgb1)

        d2 = np.zeros((20, 20), dtype=np.uint16)
        d2[11, 8] = 1000
        cv2.imwrite(os.path.join(depth_dir, "scene_2000.000.png"), d2)
        rgb2 = np.zeros((20, 20, 3), dtype=np.uint8)
        rgb2[11, 8] = [0, 255, 0]
        cv2.imwrite(os.path.join(rgb_dir, "scene_2000.000.png"), rgb2)

        audit = audit_scene(td)
        res_overlap = evaluate_frame_overlaps(
            audit,
            ["scene_1000.000", "scene_2000.000"],
            max_timestamp_diff=0.05,
            sample_size=10,
            seed=42
        )
        assert len(res_overlap) == 1
        pair_res = res_overlap[0]
        assert np.isclose(pair_res["overlap_ratio_within_5cm"], 1.0)
        assert np.isclose(pair_res["overlap_ratio_within_10cm"], 1.0)
        assert np.isclose(pair_res["median_distance_overlap_m"], 0.0, atol=1e-5)

        # 3b: Shift frame 2 depth by 7cm along Z: t_c2w_Z = 0.57 instead of 0.5
        with open(traj_path, "w") as f:
            f.write("1000.000 0.0 0.0 0.0 -1.0 -2.0 0.5\n")
            f.write(f"2000.000 0.0 0.0 {rz:.16f} -3.0 1.5 -0.57\n")

        audit_shifted = audit_scene(td)
        res_shifted = evaluate_frame_overlaps(
            audit_shifted,
            ["scene_1000.000", "scene_2000.000"],
            max_timestamp_diff=0.05,
            sample_size=10,
            seed=42
        )
        assert len(res_shifted) == 1
        pair_shift = res_shifted[0]
        assert np.isclose(pair_shift["overlap_ratio_within_5cm"], 0.0)
        assert np.isclose(pair_shift["overlap_ratio_within_10cm"], 1.0)
        assert np.isclose(pair_shift["median_distance_overlap_m"], 0.07, atol=1e-4)

        print("✔ Test 3 PASSED: evaluate_frame_overlaps verifies exact thresholds, mask, and distances.")

    # --------------------------------------------------------------------------
    # Test 4: Argument Validation & R2a Partial Last Batch Flush
    # --------------------------------------------------------------------------
    print("[Test 4/5] Testing argument validation & R2a partial last batch with final invalid frame...")

    # 4a: Argument validation errors
    class MockArgs:
        voxel_size = -0.01
        max_frames = 10
        frame_stride = None
        batch_size = 10
        depth_min = 0.1
        depth_max = 5.0
        max_timestamp_diff = 0.05

    try:
        validate_cli_args(MockArgs())
        assert False, "Should have raised ValueError for negative voxel_size"
    except ValueError as e:
        assert "voxel_size" in str(e).lower()

    # 4b: R2a Reproduction Fixture: 3 frames (batch_size=10), final frame depth is corrupted
    # With batch_size=10, frames 1 and 2 must still flush and return 8 points!
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)
        traj_path = os.path.join(td, "lowres_wide.traj")

        with open(traj_path, "w") as f:
            f.write("1.0 0 0 0 0 0 0\n2.0 0 0 0 -10 0 0\n3.0 0 0 0 -20 0 0\n")

        for ts in [1.0, 2.0, 3.0]:
            rgb = np.zeros((2, 2, 3), dtype=np.uint8)
            cv2.imwrite(os.path.join(rgb_dir, f"s_{ts:.3f}.png"), rgb)
            d = np.ones((2, 2), dtype=np.uint16) * 1000
            cv2.imwrite(os.path.join(depth_dir, f"s_{ts:.3f}.png"), d)
            with open(os.path.join(intr_dir, f"s_{ts:.3f}.pincam"), "w") as f:
                f.write("2 2 2 2 1 1\n")

        audit_3f = audit_scene(td)

        # Corrupt depth of frame 3 after audit (e.g. invalid uint8)
        cv2.imwrite(os.path.join(depth_dir, "s_3.000.png"), np.ones((2, 2), dtype=np.uint8) * 100)

        # Calling fuse_frames with batch_size=10 and skip_invalid=True
        fusion_r2a = fuse_frames(
            audit_3f,
            audit_3f["valid_rgb_files"],
            voxel_size=0.0,
            batch_size=10,
            skip_invalid=True
        )
        assert len(fusion_r2a["processed_frames"]) == 2, f"Expected 2 processed frames, got {len(fusion_r2a['processed_frames'])}"
        assert len(fusion_r2a["skipped_frames"]) == 1, f"Expected 1 skipped frame, got {len(fusion_r2a['skipped_frames'])}"
        assert len(fusion_r2a["pcd"].points) == 8, f"Expected 8 points from frames 1 & 2, got {len(fusion_r2a['pcd'].points)}"

        print("✔ Test 4 PASSED: Partial last batch successfully flushes even when final frame is skipped.")

    # --------------------------------------------------------------------------
    # Test 5: CLI End-to-End with Corrupted Data (R3a Protection)
    # --------------------------------------------------------------------------
    print("[Test 5/5] Testing CLI end-to-end with corrupted data (R3a protection & strict vs skip policy)...")
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)
        traj_path = os.path.join(td, "lowres_wide.traj")

        with open(traj_path, "w") as f:
            f.write("1.0 0 0 0 0 0 0\n2.0 0 0 0 -10 0 0\n3.0 0 0 0 -20 0 0\n")

        # Frame 1: valid 2x2
        rgb1 = np.zeros((2, 2, 3), dtype=np.uint8)
        cv2.imwrite(os.path.join(rgb_dir, "s_1.000.png"), rgb1)
        d1 = np.ones((2, 2), dtype=np.uint16) * 1000
        cv2.imwrite(os.path.join(depth_dir, "s_1.000.png"), d1)
        with open(os.path.join(intr_dir, "s_1.000.pincam"), "w") as f:
            f.write("2 2 2 2 1 1\n")

        # Frame 2: Corrupted truncated RGB image
        with open(os.path.join(rgb_dir, "s_2.000.png"), "wb") as f:
            f.write(b"CORRUPTED_RGB_TRUNCATED")
        d2 = np.ones((2, 2), dtype=np.uint16) * 1000
        cv2.imwrite(os.path.join(depth_dir, "s_2.000.png"), d2)
        with open(os.path.join(intr_dir, "s_2.000.pincam"), "w") as f:
            f.write("2 2 2 2 1 1\n")

        # Frame 3: Invalid uint8 depth image
        rgb3 = np.zeros((2, 2, 3), dtype=np.uint8)
        cv2.imwrite(os.path.join(rgb_dir, "s_3.000.png"), rgb3)
        d3 = np.ones((2, 2), dtype=np.uint8) * 100
        cv2.imwrite(os.path.join(depth_dir, "s_3.000.png"), d3)
        with open(os.path.join(intr_dir, "s_3.000.pincam"), "w") as f:
            f.write("2 2 2 2 1 1\n")

        out_strict = os.path.join(td, "out_strict")
        out_skip = os.path.join(td, "out_skip")
        cli_script = os.path.abspath(__file__)

        # 5a: Strict mode execution -> MUST fail with exit code != 0
        p_strict = subprocess.run(
            [sys.executable, cli_script, "--scene-dir", td, "--output-dir", out_strict],
            capture_output=True,
            text=True
        )
        assert p_strict.returncode != 0, "Strict mode must fail when errors are present in scene"

        # 5b: Skip-invalid mode execution -> MUST succeed with exit code == 0
        p_skip = subprocess.run(
            [sys.executable, cli_script, "--scene-dir", td, "--output-dir", out_skip, "--skip-invalid", "--voxel-size", "0.0"],
            capture_output=True,
            text=True
        )
        assert p_skip.returncode == 0, f"Skip-invalid mode failed: {p_skip.stderr}\n{p_skip.stdout}"

        # 5c: Verify manifest and PLY outputs
        manifest_p = os.path.join(out_skip, "fusion_manifest.json")
        assert os.path.exists(manifest_p), "Manifest must exist in skip output"
        with open(manifest_p, "r") as f:
            m_data = json.load(f)

        assert m_data["status"] == "SUCCESS"
        assert m_data["processing_summary"]["total_frames_fused"] == 1, f"Expected 1 fused frame, got {m_data['processing_summary']['total_frames_fused']}"
        assert m_data["selected_frames"][0]["frame_id"] == "s_1.000"
        assert np.isclose(m_data["selected_frames"][0]["timestamp"], 1.0)
        assert len(m_data["skipped_frames"]) >= 1, "Expected skipped frames recorded in manifest"

        # Verify PLY reads back with exactly 4 points from Frame 1
        pcd_skip = o3d.io.read_point_cloud(os.path.join(out_skip, "fused_world.ply"))
        assert len(pcd_skip.points) == 4, f"Expected 4 points from Frame 1, got {len(pcd_skip.points)}"

        print("✔ Test 5 PASSED: CLI end-to-end verifies R3a alignment, strict halting, and skip-invalid execution.")

    print("\n=== [Unit Tests T002 - Rev 3] ALL 5 TEST SUITES PASSED SUCCESSFULLY! ===")


# ==============================================================================
# 6. Main CLI Execution
# ==============================================================================

def main():
    args = parse_args()

    if args.run_tests:
        run_unit_tests()
        sys.exit(0)

    validate_cli_args(args)

    print("==================================================================")
    print("   RoomScan AI - Multi-Frame Point Cloud Fusion CLI (T002 - Rev 3)")
    print(f"   Scene Directory : {args.scene_dir}")
    print(f"   Output Directory: {args.output_dir}")
    print(f"   Max Frames      : {args.max_frames} (stride: {args.frame_stride})")
    print(f"   Batch Size      : {args.batch_size} frames/batch")
    print(f"   Voxel Size      : {args.voxel_size} m ({args.voxel_size * 100.0:.1f} cm)")
    print(f"   Depth Range     : [{args.depth_min}m, {args.depth_max}m]")
    print(f"   Matching Tol    : {args.max_timestamp_diff}s ({args.max_timestamp_diff * 1000.0:.1f}ms)")
    print(f"   Skip Invalid    : {args.skip_invalid}")
    print("==================================================================\n")

    t_cli_start = time.time()

    # Step 1: Whole-scene audit
    print("[1/5] Auditing scene structure and modalities...")
    t0_audit = time.time()
    audit = audit_scene(args.scene_dir, max_allowed_diff=args.max_timestamp_diff)
    t_audit = time.time() - t0_audit

    if audit["errors_count"] > 0:
        if not args.skip_invalid:
            print(f"❌ Audit failed with {audit['errors_count']} errors. Halting in strict mode.")
            for err in audit["errors"][:5]:
                print(f"   - {err}")
            os.makedirs(args.output_dir, exist_ok=True)
            with open(os.path.join(args.output_dir, "fusion_manifest.json"), "w") as f:
                json.dump({
                    "task_id": "T002",
                    "status": "FAILED_STRICT_AUDIT",
                    "errors": audit["errors"],
                    "errors_count": audit["errors_count"]
                }, f, indent=2)
            sys.exit(1)
        else:
            print(f"⚠️ Audit found {audit['errors_count']} errors. Proceeding with --skip-invalid.")
    else:
        print(f"✔ Audit OK: {len(audit['valid_rgb_files'])} valid RGB frames available across duration [{audit['timestamp_range'][0]:.2f}s, {audit['timestamp_range'][1]:.2f}s].\n")

    # Step 2: Frame selection
    print("[2/5] Selecting frames distributed evenly across full sequence...")
    source_rgb_files = audit.get("valid_rgb_files", audit["rgb_files"])
    source_rgb_ts = audit.get("valid_rgb_timestamps", audit["rgb_timestamps"])
    selected_files, selected_ts, _ = select_frames_to_fuse(
        source_rgb_files,
        source_rgb_ts,
        frame_stride=args.frame_stride,
        max_frames=args.max_frames
    )
    if len(selected_files) == 0:
        print("❌ No valid frames selected for fusion. Exiting.")
        sys.exit(1)

    duration = selected_ts[-1] - selected_ts[0] if len(selected_ts) > 1 else 0.0
    print(f"✔ Selected {len(selected_files)} frames spanning from {selected_ts[0]:.3f}s to {selected_ts[-1]:.3f}s (Duration: {duration:.2f} seconds).\n")

    # Step 3: Bounded batch fusion
    print(f"[3/5] Fusing frames into World coordinates with bounded batch size {args.batch_size}...")
    t0_fuse = time.time()
    fusion_result = fuse_frames(
        audit,
        selected_files,
        depth_min=args.depth_min,
        depth_max=args.depth_max,
        voxel_size=args.voxel_size,
        batch_size=args.batch_size,
        max_timestamp_diff=args.max_timestamp_diff,
        skip_invalid=args.skip_invalid
    )
    t_fuse = time.time() - t0_fuse

    # If audit detected corrupted frames and skip_invalid is enabled, record them in manifest
    if args.skip_invalid and audit.get("corrupted_files"):
        audit_skipped = [
            {"frame_id": cf["frame_id"], "reason": f"Audit error in {cf['modality']}: {cf['reason']}"}
            for cf in audit.get("corrupted_files", [])
        ]
        fusion_result["skipped_frames"] = audit_skipped + fusion_result["skipped_frames"]

    bounds = fusion_result["bounds"]
    dims = bounds["dimensions_meters"]
    print(f"✔ Fused {len(fusion_result['processed_frames'])} frames in {t_fuse:.2f}s ({len(fusion_result['skipped_frames'])} skipped).")
    print(f"✔ Raw points processed: {fusion_result['raw_points_count']:,} | Peak raw points per batch: {fusion_result['peak_raw_points_per_batch']:,}")
    print(f"✔ Final points retained : {fusion_result['fused_points_count']:,} ({fusion_result['downsampling_ratio'] * 100.0:.1f}%)")
    print(f"✔ Observed Bounding Box : {dims[0]:.2f}m (X) x {dims[1]:.2f}m (Y) x {dims[2]:.2f}m (Z)\n")

    # Step 4: Overlap evaluation
    print("[4/5] Evaluating overlap between consecutive/nearby frame pairs...")
    t0_overlap = time.time()
    successful_frame_stems = [f["frame_id"] for f in fusion_result["processed_frames"]]
    overlap_results = evaluate_frame_overlaps(
        audit,
        successful_frame_stems,
        max_timestamp_diff=args.max_timestamp_diff,
        depth_min=args.depth_min,
        depth_max=args.depth_max,
        sample_size=3000,
        seed=args.seed
    )
    t_overlap = time.time() - t0_overlap

    for res in overlap_results:
        if "error" in res:
            print(f"⚠️ Pair {res['pair_frames']}: {res['error']}")
        else:
            med_str = f"{res['median_distance_overlap_m'] * 100.0:.2f} cm" if res['median_distance_overlap_m'] is not None else "N/A"
            print(f"✔ Pair {tuple(res['pair_frames'])}: dt={res['time_delta_sec']*1000.0:.1f}ms, baseline={res['camera_baseline_meters']*100.0:.1f}cm -> "
                  f"Overlap <=5cm: {res['overlap_ratio_within_5cm']*100.0:.1f}%, <=10cm: {res['overlap_ratio_within_10cm']*100.0:.1f}%, "
                  f"Median distance in overlap: {med_str}")
    print()

    # Optional: Reference mesh comparison
    mesh_comp = None
    t_mesh = 0.0
    if args.compare_mesh:
        print(f"[Optional] Comparing fused point cloud with reference mesh: {args.compare_mesh}...")
        t0_mesh = time.time()
        try:
            mesh_p = args.compare_mesh
            if not os.path.exists(mesh_p):
                print(f"⚠️ Reference mesh file not found: {mesh_p}. Skipping comparison.")
            else:
                mesh = o3d.io.read_triangle_mesh(mesh_p)
                if len(mesh.vertices) == 0:
                    print(f"⚠️ Reference mesh has 0 vertices: {mesh_p}. Skipping comparison.")
                else:
                    kdtree_mesh = o3d.geometry.KDTreeFlann(mesh)
                    fused_pts = np.asarray(fusion_result["pcd"].points)
                    np.random.seed(args.seed)
                    n_sample = min(len(fused_pts), 5000)
                    sample_idx = np.random.choice(len(fused_pts), n_sample, replace=False)

                    dists = []
                    for pt in fused_pts[sample_idx]:
                        _, _, d2 = kdtree_mesh.search_knn_vector_3d(pt, 1)
                        dists.append(np.sqrt(d2[0]))
                    dists = np.array(dists, dtype=np.float64)

                    mesh_comp = {
                        "mesh_path": mesh_p,
                        "sample_points_evaluated": n_sample,
                        "median_distance_m": float(np.median(dists)),
                        "mean_distance_m": float(np.mean(dists)),
                        "p90_distance_m": float(np.percentile(dists, 90)),
                        "p95_distance_m": float(np.percentile(dists, 95)),
                        "rmse_m": float(np.sqrt(np.mean(dists ** 2)))
                    }
                    print(f"✔ Mesh Comparison: Median distance = {mesh_comp['median_distance_m']*100.0:.2f} cm, "
                          f"Mean distance = {mesh_comp['mean_distance_m']*100.0:.2f} cm, "
                          f"P90 = {mesh_comp['p90_distance_m']*100.0:.2f} cm\n")
        except Exception as e:
            print(f"⚠️ Failed to compare with reference mesh: {str(e)}")
        t_mesh = time.time() - t0_mesh

    # Step 5: Save artifacts and previews
    print(f"[5/5] Writing output PLY, multi-angle previews, and fusion_manifest.json to: {args.output_dir}...")
    config_dict = {
        "max_frames": args.max_frames,
        "frame_stride": args.frame_stride,
        "voxel_size": args.voxel_size,
        "batch_size": args.batch_size,
        "depth_min": args.depth_min,
        "depth_max": args.depth_max,
        "max_timestamp_diff": args.max_timestamp_diff,
        "skip_invalid": args.skip_invalid,
        "seed": args.seed
    }
    timing_breakdown = {
        "audit_sec": t_audit,
        "backprojection_and_batch_voxel_sec": t_fuse,
        "overlap_evaluation_sec": t_overlap,
        "reference_mesh_comparison_sec": t_mesh,
        "preview_and_io_sec": 0.0,
        "total_cli_sec": 0.0
    }

    saved_paths = save_fusion_artifacts(
        args.output_dir,
        args.scene_dir,
        fusion_result,
        overlap_results,
        mesh_comp,
        config_dict,
        timing_breakdown
    )

    print("==================================================================")
    print(f"✅ Success! Fused point cloud and manifest saved to: {args.output_dir}")
    print(f"📄 PLY Point Cloud : {saved_paths['ply_path']}")
    print(f"📄 Fusion Manifest : {saved_paths['manifest_path']}")
    print(f"🖼 Multi-Angle View : {saved_paths['preview_multi_path']}")
    print("==================================================================")


if __name__ == "__main__":
    main()
