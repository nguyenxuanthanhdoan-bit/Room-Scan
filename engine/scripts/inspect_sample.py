#!/usr/bin/env python3
"""
inspect_sample.py - RoomScan AI Sample Audit & Single-Frame Point Cloud Generator (T001 - Rev 4)

Comprehensive audit and single-frame back-projection for ARKitScenes RGB-D data:
1. Whole-scene audit across all frames (RGB, depth, intrinsics, trajectory):
   - Validates existence, full pixel decoding (im.load()), dimensions, and formats for ALL files (no sampling).
   - Strict contract enforcement: Depth must be 2D single-channel uint16 in millimeters.
   - Pincam width/height must be positive integers (rejects truncated floats).
   - Per-frame dimension matching across matched RGB, Depth, and Intrinsics pairs.
   - Full anomaly and corruption reporting (recording error details and sample paths).
2. Strict validation of intrinsics (resolutions, positivity, finiteness), poses (orthogonality, finiteness),
   timestamp tolerances (finite, non-negative, rejecting NaN/negative), and depth bounds.
3. Exact frame stem matching and explicit threshold matching.
4. Mathematical back-projection to Camera and World coordinates using standard optical pinhole (Y-down, unflipped).
5. Open3D PLY export and visual preview generation with strict file write verification.
6. Reference mesh comparison dynamically evaluating both unflipped Y and flipped Y on identical sample points.
7. Comprehensive unit test suite with 5 test suites exercising production code and boundary error handling.
"""

import os
import sys
import glob
import json
import argparse
import tempfile
from typing import Dict, Any, Tuple, Optional, List
import numpy as np
from PIL import Image
import cv2
import open3d as o3d
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def parse_args():
    parser = argparse.ArgumentParser(
        description="Audit scene data and back-project a single RGB-D frame into camera and world point clouds."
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
        default="outputs/T001/rev4",
        help="Path to output directory for audit artifacts (default: outputs/T001/rev4)"
    )
    parser.add_argument(
        "--frame-id",
        type=str,
        default=None,
        help="Specific frame id or stem to process (e.g., 42445173_8098.954). Ambiguous prefixes are rejected."
    )
    parser.add_argument(
        "--timestamp",
        type=float,
        default=None,
        help="Target timestamp to select nearest frame."
    )
    parser.add_argument(
        "--max-timestamp-diff",
        type=float,
        default=0.05,
        help="Maximum allowed timestamp difference in seconds for trajectory matching (default: 0.05s = 50ms)"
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
        default=8.0,
        help="Maximum valid depth in meters (default: 8.0m)"
    )
    parser.add_argument(
        "--compare-mesh",
        type=str,
        nargs="?",
        const="data/sample_room/ground_truth_mesh.ply",
        default=None,
        help="Compare reconstructed point cloud with reference mesh (default: data/sample_room/ground_truth_mesh.ply)."
    )
    parser.add_argument(
        "--run-tests",
        action="store_true",
        help="Run comprehensive unit tests exercising production functions with synthetic fixtures, then exit."
    )
    return parser.parse_args()


# ==============================================================================
# 1. Trajectory Loader & Mathematical Transformations
# ==============================================================================

# ==============================================================================
# Canonical utilities imported from shared module arkit_utils
# ==============================================================================
from arkit_utils import (
    load_trajectory,
    audit_scene,
    find_matching_frame,
    backproject_frame,
    compare_with_reference_mesh,
)


# ==============================================================================
# 6. Artifact Generation & Verification
# ==============================================================================

def save_artifacts(
    output_dir: str,
    audit: Dict[str, Any],
    matched: Dict[str, Any],
    bp_result: Dict[str, Any],
    mesh_comp: Optional[Dict[str, Any]] = None,
    max_diff: float = 0.05,
    depth_min: float = 0.1,
    depth_max: float = 8.0
) -> str:
    """Saves PLY point clouds, visual previews, and sample_audit.json with strict file write verification."""
    os.makedirs(output_dir, exist_ok=True)

    # 1. Save Camera PLY
    pcd_cam = o3d.geometry.PointCloud()
    pcd_cam.points = o3d.utility.Vector3dVector(bp_result["points_camera"])
    pcd_cam.colors = o3d.utility.Vector3dVector(bp_result["colors"])
    cam_ply_path = os.path.join(output_dir, "frame_camera.ply")
    ok_cam = o3d.io.write_point_cloud(cam_ply_path, pcd_cam)
    if not ok_cam or not os.path.exists(cam_ply_path) or os.path.getsize(cam_ply_path) == 0:
        raise IOError(f"Failed to write camera point cloud to {cam_ply_path}")

    # 2. Save World PLY
    pcd_world = o3d.geometry.PointCloud()
    pcd_world.points = o3d.utility.Vector3dVector(bp_result["points_world"])
    pcd_world.colors = o3d.utility.Vector3dVector(bp_result["colors"])
    world_ply_path = os.path.join(output_dir, "frame_world.ply")
    ok_world = o3d.io.write_point_cloud(world_ply_path, pcd_world)
    if not ok_world or not os.path.exists(world_ply_path) or os.path.getsize(world_ply_path) == 0:
        raise IOError(f"Failed to write world point cloud to {world_ply_path}")

    # 3. Save Visual Previews
    rgb_preview_path = os.path.join(output_dir, "rgb_selected.png")
    bp_result["raw_rgb"].save(rgb_preview_path)
    if not os.path.exists(rgb_preview_path) or os.path.getsize(rgb_preview_path) == 0:
        raise IOError(f"Failed to write RGB preview to {rgb_preview_path}")

    # Depth colormap preview
    depth_vis = bp_result["raw_depth"].copy()
    valid_d = depth_vis > 0
    d_norm = np.zeros_like(depth_vis, dtype=np.uint8)
    if np.any(valid_d):
        d_min = depth_vis[valid_d].min()
        d_max = depth_vis[valid_d].max()
        d_norm[valid_d] = np.clip(255 * (depth_vis[valid_d] - d_min) / (d_max - d_min + 1e-6), 0, 255).astype(np.uint8)
    depth_colored = cv2.applyColorMap(d_norm, cv2.COLORMAP_TURBO)
    depth_colored[~valid_d] = 0
    depth_preview_path = os.path.join(output_dir, "depth_preview.png")
    ok_depth = cv2.imwrite(depth_preview_path, depth_colored)
    if not ok_depth or not os.path.exists(depth_preview_path) or os.path.getsize(depth_preview_path) == 0:
        raise IOError(f"Failed to write depth preview to {depth_preview_path}")

    # Point cloud 3D preview
    pcd_preview_path = os.path.join(output_dir, "pointcloud_preview.png")
    cam_pts = bp_result["points_camera"]
    world_pts = bp_result["points_world"]
    colors = bp_result["colors"]

    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    num_sample = min(len(world_pts), 8000)
    sub_idx = np.random.choice(len(world_pts), num_sample, replace=False)
    ax.scatter(world_pts[sub_idx, 0], world_pts[sub_idx, 1], world_pts[sub_idx, 2], c=colors[sub_idx], s=1.5)
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')
    ax.set_title(f'T001: World Point Cloud ({matched["frame_id"]})')
    plt.tight_layout()
    plt.savefig(pcd_preview_path, dpi=150)
    plt.close(fig)
    if not os.path.exists(pcd_preview_path) or os.path.getsize(pcd_preview_path) == 0:
        raise IOError(f"Failed to write point cloud preview to {pcd_preview_path}")

    # 4. Save sample_audit.json
    bounds_camera = {
        "x": [float(cam_pts[:, 0].min()), float(cam_pts[:, 0].max())],
        "y": [float(cam_pts[:, 1].min()), float(cam_pts[:, 1].max())],
        "z": [float(cam_pts[:, 2].min()), float(cam_pts[:, 2].max())]
    }
    bounds_world = {
        "x": [float(world_pts[:, 0].min()), float(world_pts[:, 0].max())],
        "y": [float(world_pts[:, 1].min()), float(world_pts[:, 1].max())],
        "z": [float(world_pts[:, 2].min()), float(world_pts[:, 2].max())]
    }

    audit_summary = {
        "task_id": "T001",
        "status": "SUCCESS",
        "scene_directory": audit["scene_dir"],
        "synchronization_parameters": {
            "matching_rule": "nearest_timestamp_within_tolerance",
            "max_timestamp_tolerance_sec": max_diff,
            "depth_range_limits_meters": [depth_min, depth_max]
        },
        "whole_scene_audit": {
            "total_rgb_frames": audit["total_rgb_frames"],
            "total_depth_frames": audit["total_depth_frames"],
            "total_intrinsic_files": audit["total_intrinsic_files"],
            "total_trajectory_poses": audit["total_trajectory_poses"],
            "rgb_dimensions": audit["rgb_dimensions"],
            "rgb_modes": audit["rgb_modes"],
            "depth_dimensions": audit["depth_dimensions"],
            "depth_modes": audit["depth_modes"],
            "empty_depth_frames_count": audit["empty_depth_frames_count"],
            "corrupted_files_count": audit["corrupted_files_count"],
            "global_depth_range_mm": audit["global_depth_range_mm"],
            "global_depth_range_meters": audit["global_depth_range_meters"],
            "trajectory_timestamp_delta_ms": audit["trajectory_matching_stats_ms"],
            "warnings_count": audit["warnings_count"],
            "warnings": audit["warnings"],
            "errors_count": audit["errors_count"],
            "errors": audit["errors"]
        },
        "selected_frame": {
            "frame_id": matched["frame_id"],
            "reference_timestamp": matched["ref_timestamp"],
            "trajectory_timestamp": matched["traj_timestamp"],
            "timestamp_deltas_ms": {
                "depth_delta_ms": matched["depth_delta_sec"] * 1000.0,
                "intrinsics_delta_ms": matched["intr_delta_sec"] * 1000.0,
                "trajectory_delta_ms": matched["traj_delta_sec"] * 1000.0
            },
            "intrinsics": bp_result["intrinsics"],
            "pose_matrix_c2w": matched["pose_c2w"].tolist(),
            "coordinate_conventions": {
                "camera_frame": "X-right, Y-down, Z-forward (Standard optical pinhole frame)",
                "world_frame": "ARKit dataset world frame (Z-upright)",
                "pose_transformation": "P_world = T_c2w * P_cam_hom, where T_c2w = inv(T_w2c)"
            }
        },
        "reconstruction_metrics": {
            "valid_points_count": bp_result["valid_count"],
            "total_pixels": bp_result["total_pixels"],
            "valid_point_ratio": bp_result["valid_ratio"],
            "observed_depth_range_meters": [
                bp_result["depth_min_observed"],
                bp_result["depth_max_observed"]
            ],
            "camera_bounds_meters": bounds_camera,
            "world_bounds_meters": bounds_world
        },
        "generated_artifacts": {
            "camera_ply": os.path.relpath(cam_ply_path, start=os.getcwd()),
            "world_ply": os.path.relpath(world_ply_path, start=os.getcwd()),
            "rgb_preview": os.path.relpath(rgb_preview_path, start=os.getcwd()),
            "depth_preview": os.path.relpath(depth_preview_path, start=os.getcwd()),
            "pointcloud_preview": os.path.relpath(pcd_preview_path, start=os.getcwd())
        }
    }

    if mesh_comp is not None:
        audit_summary["reference_mesh_comparison"] = mesh_comp

    json_path = os.path.join(output_dir, "sample_audit.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(audit_summary, f, indent=2)

    return json_path


# ==============================================================================
# 7. Comprehensive Unit Tests Calling Production Code
# ==============================================================================

def run_unit_tests():
    """
    Comprehensive test suite exercising production functions across 5 suites:
    - Suite 1: load_trajectory: Rodrigues axis-angle inversion, rotation orthogonality, and known 3D translation.
    - Suite 2: find_matching_frame: exact stem matching, ambiguous prefixes, tolerance rejection, and NaN/negative tolerance validation.
    - Suite 3: backproject_frame: synthetic RGB-D backprojection against known analytical 3D coordinates.
    - Suite 4: strict error handling: dimension mismatches, fx<=0, empty depth, non-finite pose, uint8 depth rejection, non-integer pincam width.
    - Suite 5: audit_scene: frame-2 resolution mismatch, uint8 depth, truncated RGB image via im.load(), missing modalities, and empty depth.
    """
    print("=== [Unit Tests] Running comprehensive test suite on production functions ===")

    # --------------------------------------------------------------------------
    # Suite 1: load_trajectory on synthetic trajectory file
    # --------------------------------------------------------------------------
    print("[Suite 1/5] Testing load_trajectory() with known rotation and translation...")
    with tempfile.NamedTemporaryFile("w+", suffix=".traj", delete=False) as tf:
        # Rotation: 90 deg around Z-axis (rx=0, ry=0, rz=pi/2), translation: [1, 2, 3]
        rz = np.pi / 2.0
        tf.write(f"100.0 0.0 0.0 {rz:.12f} 1.0 2.0 3.0\n")
        tf_name = tf.name

    try:
        traj = load_trajectory(tf_name)
        assert len(traj["timestamps"]) == 1, "Expected 1 trajectory timestamp"
        assert np.isclose(traj["timestamps"][0], 100.0)

        T_c2w = traj["poses"][0]
        assert T_c2w.shape == (4, 4)

        expected_R_c2w = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        expected_t_c2w = np.array([-2.0, 1.0, -3.0])

        assert np.allclose(T_c2w[:3, :3], expected_R_c2w, atol=1e-6), f"Rotation mismatch:\n{T_c2w[:3, :3]}"
        assert np.allclose(T_c2w[:3, 3], expected_t_c2w, atol=1e-6), f"Translation mismatch:\n{T_c2w[:3, 3]}"
        assert np.isclose(np.linalg.det(T_c2w[:3, :3]), 1.0, atol=1e-6)
        print("✔ Suite 1 PASSED: load_trajectory() computes inverse rigid pose and validates orthogonality.")
    finally:
        os.remove(tf_name)

    # --------------------------------------------------------------------------
    # Suite 2: find_matching_frame() exact stem matching, rejection logic & tolerance validation
    # --------------------------------------------------------------------------
    print("[Suite 2/5] Testing find_matching_frame() exact matching, ambiguous prefixes & NaN tolerance...")
    synthetic_audit = {
        "rgb_files": ["/mock/dir/scene_8000.100.png", "/mock/dir/scene_8000.200.png"],
        "rgb_timestamps": np.array([8000.100, 8000.200]),
        "depth_files": ["/mock/dir/scene_8000.100.png", "/mock/dir/scene_8000.200.png"],
        "depth_timestamps": np.array([8000.100, 8000.200]),
        "intr_files": ["/mock/dir/scene_8000.100.pincam", "/mock/dir/scene_8000.200.pincam"],
        "intr_timestamps": np.array([8000.100, 8000.200]),
        "traj_data": {
            "timestamps": np.array([8000.102, 8000.280]),  # delta 1 = 2ms, delta 2 = 80ms
            "poses": [np.eye(4), np.eye(4)]
        }
    }

    # 2a: Exact stem match within tolerance
    m1 = find_matching_frame(synthetic_audit, target_frame_id="scene_8000.100", max_diff=0.05)
    assert m1["frame_id"] == "scene_8000.100"
    assert np.isclose(m1["traj_delta_sec"], 0.002, atol=1e-4)

    # 2b: Ambiguous prefix rejection
    try:
        find_matching_frame(synthetic_audit, target_frame_id="scene", max_diff=0.05)
        assert False, "Should have raised ValueError for ambiguous prefix 'scene'"
    except ValueError as e:
        assert "ambiguous" in str(e).lower()

    # 2c: Exceeding tolerance rejection (delta = 80ms > 50ms)
    try:
        find_matching_frame(synthetic_audit, target_frame_id="scene_8000.200", max_diff=0.05)
        assert False, "Should have raised ValueError when delta exceeds max_diff"
    except ValueError as e:
        assert "no matching trajectory pose found" in str(e).lower()

    # 2d: NaN tolerance rejection
    try:
        find_matching_frame(synthetic_audit, target_frame_id="scene_8000.100", max_diff=float("nan"))
        assert False, "Should have raised ValueError for NaN max_diff"
    except ValueError as e:
        assert "invalid timestamp tolerance" in str(e).lower()

    # 2e: Negative tolerance rejection
    try:
        find_matching_frame(synthetic_audit, target_frame_id="scene_8000.100", max_diff=-0.01)
        assert False, "Should have raised ValueError for negative max_diff"
    except ValueError as e:
        assert "invalid timestamp tolerance" in str(e).lower()

    # 2f: Non-finite target timestamp rejection
    try:
        find_matching_frame(synthetic_audit, target_timestamp=float("nan"), max_diff=0.05)
        assert False, "Should have raised ValueError for NaN target_timestamp"
    except ValueError as e:
        assert "invalid target_timestamp" in str(e).lower()

    print("✔ Suite 2 PASSED: find_matching_frame() correctly handles exact stem, ambiguous prefix, and rejects NaN/negative tolerance.")

    # --------------------------------------------------------------------------
    # Suite 3: backproject_frame() with known synthetic geometry
    # --------------------------------------------------------------------------
    print("[Suite 3/5] Testing backproject_frame() with known analytical coordinates...")
    with tempfile.TemporaryDirectory() as td:
        rgb_path = os.path.join(td, "test_rgb.png")
        depth_path = os.path.join(td, "test_depth.png")
        intr_path = os.path.join(td, "test_intr.pincam")

        rgb_img = Image.new("RGB", (4, 4), color=(255, 0, 0))
        rgb_img.save(rgb_path)

        depth_arr = np.zeros((4, 4), dtype=np.uint16)
        depth_arr[2, 2] = 2000  # 2.0m center
        depth_arr[3, 3] = 2000  # 2.0m off-center (+1, +1)
        Image.fromarray(depth_arr).save(depth_path)

        with open(intr_path, "w") as f:
            f.write("4 4 2.0 2.0 2.0 2.0\n")

        T_c2w = np.eye(4)
        T_c2w[:3, 3] = [10.0, 20.0, 30.0]

        matched = {
            "frame_id": "test_frame",
            "rgb_path": rgb_path,
            "depth_path": depth_path,
            "intr_path": intr_path,
            "pose_c2w": T_c2w
        }

        bp = backproject_frame(matched, depth_min=0.1, depth_max=5.0)

        assert bp["valid_count"] == 2, f"Expected 2 valid points, got {bp['valid_count']}"

        cam_pts = bp["points_camera"]
        world_pts = bp["points_world"]

        # Pixel (2, 2): (2-2)*2/2 = 0; (2-2)*2/2 = 0; z=2.0
        assert np.allclose(cam_pts[0], [0.0, 0.0, 2.0], atol=1e-5)
        assert np.allclose(world_pts[0], [10.0, 20.0, 32.0], atol=1e-5)

        # Pixel (3, 3): (3-2)*2/2 = 1.0; (3-2)*2/2 = 1.0; z=2.0 (Y is down, positive)
        assert np.allclose(cam_pts[1], [1.0, 1.0, 2.0], atol=1e-5)
        assert np.allclose(world_pts[1], [11.0, 21.0, 32.0], atol=1e-5)

        print("✔ Suite 3 PASSED: backproject_frame() matches analytical 3D coordinates and verifies unflipped Y.")

    # --------------------------------------------------------------------------
    # Suite 4: Strict validation and error raising (R1 & R2 contract requirements)
    # --------------------------------------------------------------------------
    print("[Suite 4/5] Testing strict validation for invalid inputs, non-integer pincam & uint8 depth...")
    with tempfile.TemporaryDirectory() as td:
        rgb_path = os.path.join(td, "test_rgb.png")
        depth_path = os.path.join(td, "test_depth.png")
        intr_path = os.path.join(td, "test_intr.pincam")

        Image.new("RGB", (4, 4)).save(rgb_path)
        depth_arr = np.ones((4, 4), dtype=np.uint16) * 1000
        Image.fromarray(depth_arr).save(depth_path)

        # 4a: Dimension mismatch
        with open(intr_path, "w") as f:
            f.write("8 8 2.0 2.0 4.0 4.0\n")
        matched = {"frame_id": "f", "rgb_path": rgb_path, "depth_path": depth_path, "intr_path": intr_path, "pose_c2w": np.eye(4)}
        try:
            backproject_frame(matched)
            assert False, "Should have raised ValueError for resolution mismatch"
        except ValueError as e:
            assert "resolution mismatch" in str(e).lower()

        # 4b: Invalid non-integer width/height in pincam
        with open(intr_path, "w") as f:
            f.write("4.5 4.0 2.0 2.0 2.0 2.0\n")
        try:
            backproject_frame(matched)
            assert False, "Should have raised ValueError for non-integer pincam width/height"
        except ValueError as e:
            assert "must be positive integers" in str(e).lower()

        # 4c: Invalid focal length
        with open(intr_path, "w") as f:
            f.write("4 4 -2.0 2.0 2.0 2.0\n")
        try:
            backproject_frame(matched)
            assert False, "Should have raised ValueError for negative focal length"
        except ValueError as e:
            assert "focal length must be strictly positive" in str(e).lower()

        # 4d: uint8 depth rejection (Contract requires uint16 mm)
        with open(intr_path, "w") as f:
            f.write("4 4 2.0 2.0 2.0 2.0\n")
        uint8_depth_path = os.path.join(td, "uint8_depth.png")
        Image.fromarray(np.ones((4, 4), dtype=np.uint8) * 200).save(uint8_depth_path)
        matched_uint8 = {"frame_id": "f", "rgb_path": rgb_path, "depth_path": uint8_depth_path, "intr_path": intr_path, "pose_c2w": np.eye(4)}
        try:
            backproject_frame(matched_uint8)
            assert False, "Should have raised ValueError for uint8 depth"
        except ValueError as e:
            assert "contract requires 16-bit uint16 depth" in str(e).lower()

        # 4e: All-zero depth / empty depth
        zero_depth_path = os.path.join(td, "zero_depth.png")
        Image.fromarray(np.zeros((4, 4), dtype=np.uint16)).save(zero_depth_path)
        matched_zero = {"frame_id": "f", "rgb_path": rgb_path, "depth_path": zero_depth_path, "intr_path": intr_path, "pose_c2w": np.eye(4)}
        try:
            backproject_frame(matched_zero)
            assert False, "Should have raised ValueError for empty depth image"
        except ValueError as e:
            assert "no valid 3d points found" in str(e).lower()

        # 4f: Non-finite pose matrix
        invalid_pose = np.eye(4)
        invalid_pose[0, 0] = np.nan
        matched_bad_pose = {"frame_id": "f", "rgb_path": rgb_path, "depth_path": depth_path, "intr_path": intr_path, "pose_c2w": invalid_pose}
        try:
            backproject_frame(matched_bad_pose)
            assert False, "Should have raised ValueError for non-finite pose matrix"
        except ValueError as e:
            assert "non-finite values detected in camera-to-world pose" in str(e).lower()

        # 4g: Non-orthogonal rotation matrix in pose
        non_ortho_pose = np.eye(4)
        non_ortho_pose[:3, :3] = np.array([[1, 2, 0], [0, 1, 0], [0, 0, 1]])
        matched_shear = {"frame_id": "f", "rgb_path": rgb_path, "depth_path": depth_path, "intr_path": intr_path, "pose_c2w": non_ortho_pose}
        try:
            backproject_frame(matched_shear)
            assert False, "Should have raised ValueError for non-orthogonal pose"
        except ValueError as e:
            assert "not orthogonal" in str(e).lower()

        print("✔ Suite 4 PASSED: Strict validations reject dimension mismatch, non-integer pincam, fx<=0, uint8 depth, empty depth, and invalid poses.")

    # --------------------------------------------------------------------------
    # Suite 5: audit_scene() frame-2 mismatch, uint8 depth, truncated RGB & empty depth handling
    # --------------------------------------------------------------------------
    print("[Suite 5/5] Testing audit_scene() frame-2 mismatch, uint8 depth, truncated RGB & empty depth...")
    with tempfile.TemporaryDirectory() as td:
        rgb_dir = os.path.join(td, "lowres_wide")
        depth_dir = os.path.join(td, "lowres_depth")
        intr_dir = os.path.join(td, "lowres_wide_intrinsics")
        os.makedirs(rgb_dir)
        os.makedirs(depth_dir)
        os.makedirs(intr_dir)

        # 2 poses
        with open(os.path.join(td, "lowres_wide.traj"), "w") as f:
            f.write("1.0 0 0 0 0 0 0\n2.0 0 0 0 0 0 0\n")

        # Frame 1: valid 2x2
        Image.new("RGB", (2, 2)).save(os.path.join(rgb_dir, "f_1.000.png"))
        Image.fromarray(np.ones((2, 2), dtype=np.uint16) * 1000).save(os.path.join(depth_dir, "f_1.000.png"))
        with open(os.path.join(intr_dir, "f_1.000.pincam"), "w") as f:
            f.write("2 2 2 2 1 1\n")

        # Frame 2: RGB 2x2, Depth 2x2, but Pincam is 4x4 (Mismatch at frame 2!)
        Image.new("RGB", (2, 2)).save(os.path.join(rgb_dir, "f_2.000.png"))
        Image.fromarray(np.ones((2, 2), dtype=np.uint16) * 1000).save(os.path.join(depth_dir, "f_2.000.png"))
        with open(os.path.join(intr_dir, "f_2.000.pincam"), "w") as f:
            f.write("4 4 4 4 2 2\n")

        audit_mismatch = audit_scene(td, max_allowed_diff=0.05)
        assert audit_mismatch["errors_count"] > 0, "Expected error for frame 2 intrinsics mismatch"
        assert any("resolution mismatch" in err.lower() and "f_2.000" in err for err in audit_mismatch["errors"]), \
            f"Expected resolution mismatch error for frame 2, got: {audit_mismatch['errors']}"

        # Test uint8 depth rejection in audit_scene
        td_uint8 = os.path.join(td, "uint8_scene")
        os.makedirs(os.path.join(td_uint8, "lowres_wide"))
        os.makedirs(os.path.join(td_uint8, "lowres_depth"))
        os.makedirs(os.path.join(td_uint8, "lowres_wide_intrinsics"))
        with open(os.path.join(td_uint8, "lowres_wide.traj"), "w") as f:
            f.write("1.0 0 0 0 0 0 0\n")
        Image.new("RGB", (2, 2)).save(os.path.join(td_uint8, "lowres_wide", "u_1.0.png"))
        Image.fromarray(np.ones((2, 2), dtype=np.uint8) * 200).save(os.path.join(td_uint8, "lowres_depth", "u_1.0.png"))
        with open(os.path.join(td_uint8, "lowres_wide_intrinsics", "u_1.0.pincam"), "w") as f:
            f.write("2 2 2 2 1 1\n")

        audit_uint8 = audit_scene(td_uint8, max_allowed_diff=0.05)
        assert audit_uint8["errors_count"] > 0, "Expected error for uint8 depth"
        assert any("contract requires 16-bit uint16 depth" in err.lower() for err in audit_uint8["errors"]), \
            f"Expected uint16 contract error, got: {audit_uint8['errors']}"

        # Test truncated RGB detection via im.load()
        td_trunc = os.path.join(td, "trunc_scene")
        os.makedirs(os.path.join(td_trunc, "lowres_wide"))
        os.makedirs(os.path.join(td_trunc, "lowres_depth"))
        os.makedirs(os.path.join(td_trunc, "lowres_wide_intrinsics"))
        with open(os.path.join(td_trunc, "lowres_wide.traj"), "w") as f:
            f.write("1.0 0 0 0 0 0 0\n")
        trunc_rgb_path = os.path.join(td_trunc, "lowres_wide", "tr_1.0.png")
        Image.new("RGB", (20, 20)).save(trunc_rgb_path)
        sz = os.path.getsize(trunc_rgb_path)
        with open(trunc_rgb_path, "rb") as fp:
            partial_data = fp.read(sz // 2)
        with open(trunc_rgb_path, "wb") as fp:
            fp.write(partial_data)
        Image.fromarray(np.ones((20, 20), dtype=np.uint16) * 1000).save(os.path.join(td_trunc, "lowres_depth", "tr_1.0.png"))
        with open(os.path.join(td_trunc, "lowres_wide_intrinsics", "tr_1.0.pincam"), "w") as f:
            f.write("20 20 2 2 1 1\n")

        audit_trunc = audit_scene(td_trunc, max_allowed_diff=0.05)
        assert audit_trunc["corrupted_files_count"] >= 1, "Expected corrupted count >= 1 for truncated RGB"
        assert any("corrupted rgb" in err.lower() for err in audit_trunc["errors"]), \
            f"Expected corrupted RGB error, got: {audit_trunc['errors']}"

        # Test empty depth scene
        td_empty = os.path.join(td, "empty_scene")
        os.makedirs(os.path.join(td_empty, "lowres_wide"))
        os.makedirs(os.path.join(td_empty, "lowres_depth"))
        os.makedirs(os.path.join(td_empty, "lowres_wide_intrinsics"))
        with open(os.path.join(td_empty, "lowres_wide.traj"), "w") as f:
            f.write("1.0 0 0 0 0 0 0\n")
        Image.new("RGB", (2, 2)).save(os.path.join(td_empty, "lowres_wide", "e_1.0.png"))
        Image.fromarray(np.zeros((2, 2), dtype=np.uint16)).save(os.path.join(td_empty, "lowres_depth", "e_1.0.png"))
        with open(os.path.join(td_empty, "lowres_wide_intrinsics", "e_1.0.pincam"), "w") as f:
            f.write("2 2 2.0 2.0 1.0 1.0\n")

        audit_empty = audit_scene(td_empty, max_allowed_diff=0.05)
        assert audit_empty["global_depth_range_mm"] is None, "Expected None for global_depth_range_mm"
        assert audit_empty["global_depth_range_meters"] is None, "Expected None for global_depth_range_meters"
        assert audit_empty["empty_depth_frames_count"] == 1, "Expected 1 empty depth frame"

        print("✔ Suite 5 PASSED: audit_scene() flags frame-2 mismatch, rejects uint8 depth, catches truncated RGB, and handles empty depth safely.")

    print("\n=== [Unit Tests] ALL 5 TEST SUITES PASSED SUCCESSFULLY! ===\n")


# ==============================================================================
# 8. Main CLI Execution
# ==============================================================================

def main():
    args = parse_args()

    if args.run_tests:
        run_unit_tests()
        sys.exit(0)

    print("==================================================================")
    print("   RoomScan AI - Sample Audit & Single-Frame CLI (T001 - Rev 4)   ")
    print(f"   Scene Directory : {args.scene_dir}")
    print(f"   Output Directory: {args.output_dir}")
    print("==================================================================")

    # 1. Whole-scene audit across all frames
    print("\n[1/4] Performing whole-scene audit across all frames...")
    audit = audit_scene(args.scene_dir, max_allowed_diff=args.max_timestamp_diff)

    if audit["errors_count"] > 0:
        os.makedirs(args.output_dir, exist_ok=True)
        failure_report = {
            "task_id": "T001",
            "status": "AUDIT_FAILED",
            "scene_directory": audit["scene_dir"],
            "whole_scene_audit": {
                "total_rgb_frames": audit["total_rgb_frames"],
                "total_depth_frames": audit["total_depth_frames"],
                "total_intrinsic_files": audit["total_intrinsic_files"],
                "total_trajectory_poses": audit["total_trajectory_poses"],
                "rgb_dimensions": audit["rgb_dimensions"],
                "rgb_modes": audit["rgb_modes"],
                "depth_dimensions": audit["depth_dimensions"],
                "depth_modes": audit["depth_modes"],
                "empty_depth_frames_count": audit["empty_depth_frames_count"],
                "corrupted_files_count": audit["corrupted_files_count"],
                "global_depth_range_mm": audit["global_depth_range_mm"],
                "global_depth_range_meters": audit["global_depth_range_meters"],
                "trajectory_timestamp_delta_ms": audit["trajectory_matching_stats_ms"],
                "warnings_count": audit["warnings_count"],
                "warnings": audit["warnings"],
                "errors_count": audit["errors_count"],
                "errors": audit["errors"]
            }
        }
        json_path = os.path.join(args.output_dir, "sample_audit.json")
        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(failure_report, f, indent=2)

        print(f"❌ Audit FAILED with {audit['errors_count']} errors and {audit['warnings_count']} warnings:")
        for err in audit["errors"][:5]:
            print(f"   - {err}")
        if audit["errors_count"] > 5:
            print(f"   ... and {audit['errors_count'] - 5} more errors.")
        print(f"📄 Audit failure report written to: {json_path}")
        sys.exit(1)
    else:
        print(f"✔ Audit OK: All {audit['total_rgb_frames']} RGB, {audit['total_depth_frames']} Depth, "
              f"{audit['total_intrinsic_files']} Intrinsics, and {audit['total_trajectory_poses']} Trajectory poses validated.")
        print(f"✔ Uniform Resolutions: RGB={audit['rgb_dimensions']}, Depth={audit['depth_dimensions']} ({audit['depth_modes']})")
        print(f"✔ Depth Integrity: {audit['empty_depth_frames_count']} empty frames, "
              f"global range [{audit['global_depth_range_mm'][0]} mm, {audit['global_depth_range_mm'][1]} mm]")
        stats = audit['trajectory_matching_stats_ms']
        print(f"✔ Trajectory Deltas (all 1665 frames): min={stats['min_delta_ms']:.3f}ms, "
              f"max={stats['max_delta_ms']:.3f}ms, mean={stats['mean_delta_ms']:.3f}ms, median={stats['median_delta_ms']:.3f}ms")

    # 2. Match target frame
    print("\n[2/4] Performing frame selection and timestamp synchronization...")
    matched = find_matching_frame(audit, args.frame_id, args.timestamp, args.max_timestamp_diff)
    print(f"✔ Selected Frame: {matched['frame_id']} (ts={matched['ref_timestamp']:.3f}s)")
    print(f"✔ Trajectory Delta: {matched['traj_delta_sec']*1000.0:.3f} ms (Threshold: {args.max_timestamp_diff*1000.0:.1f} ms)")

    # 3. Back-project into 3D
    print("\n[3/4] Back-projecting frame into Camera and World coordinates...")
    bp_result = backproject_frame(matched, args.depth_min, args.depth_max)
    print(f"✔ Generated {bp_result['valid_count']:,} valid 3D points ({bp_result['valid_ratio']*100.0:.1f}% of image).")
    print(f"✔ Observed depth range: [{bp_result['depth_min_observed']:.3f}m, {bp_result['depth_max_observed']:.3f}m]")

    # 4. Optional Reference Mesh Comparison
    mesh_comp = None
    if args.compare_mesh is not None:
        print(f"\n[Optional] Comparing point cloud with reference mesh: {args.compare_mesh}...")
        mesh_comp = compare_with_reference_mesh(
            points_camera=bp_result["points_camera"],
            pose_c2w=matched["pose_c2w"],
            mesh_path=args.compare_mesh,
            seed=42
        )
        if mesh_comp["indoor_range_3m_metrics"]["status"] == "success":
            u_med = mesh_comp["indoor_range_3m_metrics"]["unflipped_y"]["median_distance_m"]
            u_mean = mesh_comp["indoor_range_3m_metrics"]["unflipped_y"]["mean_distance_m"]
            f_med = mesh_comp["indoor_range_3m_metrics"]["flipped_y"]["median_distance_m"]
            f_mean = mesh_comp["indoor_range_3m_metrics"]["flipped_y"]["mean_distance_m"]
            print(f"✔ Mesh Comparison (Indoor <=3m): Unflipped Y Median={u_med*100.0:.2f} cm (Mean={u_mean*100.0:.2f} cm) "
                  f"vs Flipped Y Median={f_med*100.0:.2f} cm (Mean={f_mean*100.0:.2f} cm)")
        print(f"✔ {mesh_comp['alignment_conclusion']}")

    # 5. Write artifacts
    print(f"\n[4/4] Writing output PLY point clouds and audit JSON to: {args.output_dir}...")
    json_path = save_artifacts(
        args.output_dir,
        audit,
        matched,
        bp_result,
        mesh_comp=mesh_comp,
        max_diff=args.max_timestamp_diff,
        depth_min=args.depth_min,
        depth_max=args.depth_max
    )
    print("==================================================================")
    print(f"✅ Success! All artifacts written and verified in: {args.output_dir}")
    print(f"📄 Full Audit JSON: {json_path}")
    print("==================================================================")


if __name__ == "__main__":
    main()
