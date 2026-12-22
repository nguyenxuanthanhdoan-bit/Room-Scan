#!/usr/bin/env python3
"""
RoomScan AI — Scan Package Validator (T004)
================================================================================
Validates a self-contained RoomScan capture package according to:
- contracts/scan_package.v1.json (Draft-07 JSON Schema)
- File integrity & security (path traversal protection, file existence)
- Frame timestamp strictly monotonic order (no duplicates, no decrements)
- Sensor timestamp synchronization thresholds (depth/pose delta <= max tolerance)
- Rigid camera pose validation (orthogonality R^T R = I, det(R) = +1, finite translation)
- Depth specification lock (depth_scale=1000.0, invalid_depth_value=0 for uint16_mm)
- Sensor registration & image dimensional contract
- Capability and engine pipeline compatibility enforcement (rejects missing depth/pose without mocking)

Usage:
  python3 engine/scripts/scan_package_validator.py --package-dir <dir> [--output-report <json>]
  python3 engine/scripts/scan_package_validator.py --run-tests
"""

import os
import sys
import json
import math
import argparse
import jsonschema
import numpy as np
import cv2
from typing import Dict, Any, List, Tuple, Optional


DEFAULT_SCHEMA_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "contracts",
    "scan_package.v1.json"
)


def load_manifest(package_dir: str) -> Tuple[Dict[str, Any], str]:
    """Reads manifest.json from package directory."""
    manifest_path = os.path.join(package_dir, "manifest.json")
    if not os.path.exists(manifest_path):
        raise FileNotFoundError(f"Missing required manifest.json in package directory: {package_dir}")
    try:
        with open(manifest_path, "r", encoding="utf-8") as fp:
            manifest = json.load(fp)
    except json.JSONDecodeError as e:
        raise ValueError(f"Corrupted or invalid JSON in manifest.json: {str(e)}") from e
    return manifest, manifest_path


def validate_schema(manifest: Dict[str, Any], schema_path: str = DEFAULT_SCHEMA_PATH) -> List[str]:
    """Validates manifest against Draft-07 JSON schema."""
    if not os.path.exists(schema_path):
        raise FileNotFoundError(f"Schema file not found at: {schema_path}")
    with open(schema_path, "r", encoding="utf-8") as fp:
        schema = json.load(fp)

    validator = jsonschema.Draft7Validator(schema)
    errors = []
    for err in validator.iter_errors(manifest):
        path = " -> ".join([str(p) for p in err.path]) if err.path else "root"
        errors.append(f"Schema error at [{path}]: {err.message}")
    return errors


def validate_path_safety(package_dir: str, rel_path: str, field_desc: str) -> Tuple[bool, str, str]:
    """
    Validates that rel_path is strictly relative, contains no path traversal (..),
    and resolves to an existing file strictly within package_dir.
    """
    if not rel_path or not isinstance(rel_path, str):
        return False, f"Invalid or empty path in {field_desc}: '{rel_path}'", ""

    package_dir_real = os.path.realpath(package_dir)
    if os.path.isabs(rel_path):
        return False, f"Absolute path forbidden in {field_desc}: '{rel_path}'", ""
    if ".." in rel_path.replace("\\", "/").split("/"):
        return False, f"Path traversal forbidden in {field_desc}: '{rel_path}'", ""

    full_path = os.path.normpath(os.path.join(package_dir, rel_path))
    real_path = os.path.realpath(full_path)

    # Check boundary containment
    if not (real_path == package_dir_real or real_path.startswith(package_dir_real + os.sep)):
        return False, f"Security violation: path escapes package root in {field_desc}: '{rel_path}'", ""

    if not os.path.exists(real_path):
        return False, f"Referenced file does not exist in {field_desc}: '{rel_path}' (resolved: {real_path})", ""

    return True, "", real_path


def validate_pose_matrix(pose_matrix: Any, frame_id: str) -> Tuple[bool, str]:
    """
    Validates that pose_matrix is a 4x4 rigid transformation:
    - 4x4 array of finite numbers
    - Last row is [0, 0, 0, 1]
    - Rotation matrix R is orthogonal (R^T R == I)
    - det(R) == +1.0 (rejects reflections with det = -1)
    """
    if pose_matrix is None:
        return False, f"Frame '{frame_id}': Pose matrix is null"
    try:
        pose = np.array(pose_matrix, dtype=np.float64)
    except Exception as e:
        return False, f"Frame '{frame_id}': Cannot convert pose to float64 numpy array: {str(e)}"

    if pose.shape != (4, 4):
        return False, f"Frame '{frame_id}': Pose must be 4x4 matrix, got shape {pose.shape}"

    if not np.all(np.isfinite(pose)):
        return False, f"Frame '{frame_id}': Pose contains non-finite numbers (NaN or Inf)"

    last_row_err = np.max(np.abs(pose[3, :] - np.array([0.0, 0.0, 0.0, 1.0])))
    if last_row_err > 1e-4:
        return False, f"Frame '{frame_id}': Last row of 4x4 pose must be [0, 0, 0, 1], got {pose[3, :]}"

    R = pose[:3, :3]
    I3 = np.eye(3, dtype=np.float64)
    ortho_err = np.max(np.abs(R.T @ R - I3))
    if ortho_err > 1e-3:
        return False, f"Frame '{frame_id}': Rotation matrix is not orthogonal (max |R^T R - I| = {ortho_err:.6f} > 1e-3)"

    det = float(np.linalg.det(R))
    if abs(det - 1.0) > 1e-3:
        return False, f"Frame '{frame_id}': Rotation matrix determinant must be +1.0 (got {det:.6f}, non-rigid or reflection)"

    return True, ""


def validate_scan_package(
    package_dir: str,
    schema_path: str = DEFAULT_SCHEMA_PATH,
    check_all_images: bool = True
) -> Dict[str, Any]:
    """
    Performs end-to-end validation of the scan package.
    Returns a comprehensive validation report dictionary.
    """
    errors: List[str] = []
    warnings: List[str] = []

    package_dir_abs = os.path.abspath(package_dir)
    if not os.path.isdir(package_dir_abs):
        return {
            "valid": False,
            "pipeline_compatible": False,
            "compatibility_status": "PACKAGE_NOT_FOUND",
            "compatibility_reason": f"Package directory does not exist: {package_dir_abs}",
            "package_dir": package_dir_abs,
            "errors": [f"Package directory does not exist: {package_dir_abs}"],
            "warnings": warnings,
            "summary": {}
        }

    # 1. Manifest existence & JSON decoding
    try:
        manifest, manifest_path = load_manifest(package_dir_abs)
    except Exception as e:
        return {
            "valid": False,
            "pipeline_compatible": False,
            "compatibility_status": "MANIFEST_INVALID",
            "compatibility_reason": str(e),
            "package_dir": package_dir_abs,
            "errors": [str(e)],
            "warnings": warnings,
            "summary": {}
        }

    # 2. JSON Schema validation
    schema_errors = validate_schema(manifest, schema_path=schema_path)
    errors.extend(schema_errors)
    if errors:
        return {
            "valid": False,
            "pipeline_compatible": False,
            "compatibility_status": "SCHEMA_VIOLATION",
            "compatibility_reason": f"Package manifest violates JSON schema ({len(errors)} errors)",
            "package_dir": package_dir_abs,
            "scan_id": manifest.get("scan_id", "unknown"),
            "profile": manifest.get("profile", "unknown"),
            "errors": errors,
            "warnings": warnings,
            "summary": {}
        }

    # 3. Profile support check
    profile = manifest.get("profile")
    supported_engine_profiles = ["synchronized_rgbd_pose_v1"]
    profile_supported = profile in supported_engine_profiles

    # 4. Source & Provenance checks
    source = manifest.get("source", {})
    source_type = source.get("type")
    if source_type == "dataset_adapter":
        prov = source.get("dataset_provenance")
        if not prov:
            errors.append("Dataset adapter package must include 'dataset_provenance' metadata.")
        elif prov.get("reference_mesh_used_as_input") is True:
            errors.append("Violation of provenance rule: 'reference_mesh_used_as_input' cannot be true.")
    elif source_type == "synthetic_generator":
        prov = source.get("synthetic_provenance")
        if not prov:
            errors.append("Synthetic generator package must include 'synthetic_provenance' metadata.")
        elif prov.get("is_synthetic") is not True:
            errors.append("Synthetic generator package must have 'synthetic_provenance.is_synthetic' set to true.")

    # 5. Capabilities & Engine Pipeline compatibility check
    caps = manifest.get("capabilities", {})
    has_rgb = bool(caps.get("has_rgb", False))
    has_depth = bool(caps.get("has_depth", False))
    has_pose = bool(caps.get("has_pose", False))
    has_video = bool(caps.get("has_video", False))
    has_imu = bool(caps.get("has_imu", False))

    # Check IMU declaration vs data presence
    if has_imu:
        metadata = manifest.get("metadata", {})
        imu_file = metadata.get("imu_file") or metadata.get("imu_stream")
        if not imu_file:
            errors.append("Capability 'has_imu' is declared true, but metadata lacks 'imu_file' or 'imu_stream' reference.")
        else:
            ok, msg, _ = validate_path_safety(package_dir_abs, str(imu_file), "metadata.imu_file")
            if not ok:
                errors.append(msg)

    # Check Video declaration vs data presence
    if has_video:
        video_info = manifest.get("video")
        if not video_info or "video_path" not in video_info:
            errors.append("Capability 'has_video' is declared true but manifest lacks 'video.video_path'.")
        else:
            ok, msg, _ = validate_path_safety(package_dir_abs, video_info["video_path"], "video.video_path")
            if not ok:
                errors.append(msg)

    # Depth specification check
    depth_spec = manifest.get("depth_specification", {})
    expected_depth_fmt = depth_spec.get("depth_format", "uint16_mm")
    depth_scale = depth_spec.get("depth_scale")
    invalid_val = depth_spec.get("invalid_depth_value")
    min_depth_m = float(depth_spec.get("min_valid_depth_m", 0.1))
    max_depth_m = float(depth_spec.get("max_valid_depth_m", 5.0))

    if expected_depth_fmt == "uint16_mm":
        if depth_scale != 1000.0:
            errors.append(f"Depth specification lock: depth_scale for 'uint16_mm' must be exactly 1000.0, got {depth_scale}")
        if invalid_val not in (0, 0.0):
            errors.append(f"Depth specification lock: invalid_depth_value for 'uint16_mm' must be 0, got {invalid_val}")

    if not (np.isfinite(min_depth_m) and np.isfinite(max_depth_m) and min_depth_m > 0 and min_depth_m < max_depth_m):
        errors.append(f"Invalid depth limits in depth_specification: min={min_depth_m}m, max={max_depth_m}m (must be 0 < min < max)")

    # Synchronization specification
    sync_spec = manifest.get("synchronization", {})
    max_allowed_delta = float(sync_spec.get("max_allowed_timestamp_diff_sec", 0.05))
    if not (np.isfinite(max_allowed_delta) and max_allowed_delta >= 0.0):
        errors.append(f"Invalid synchronization.max_allowed_timestamp_diff_sec: {max_allowed_delta}")

    # Determine pipeline compatibility
    pipeline_compatible = True
    compatibility_status = "COMPATIBLE"
    compatibility_reason = "Fully compatible with current 3D TSDF reconstruction engine."

    if not profile_supported:
        pipeline_compatible = False
        compatibility_status = "PROFILE_NOT_IMPLEMENTED"
        compatibility_reason = (
            f"PROFILE_NOT_IMPLEMENTED: Engine currently only supports profile 'synchronized_rgbd_pose_v1', "
            f"got profile '{profile}'."
        )
    elif not (has_rgb and has_depth and has_pose):
        pipeline_compatible = False
        compatibility_status = "CAPABILITY_UNSUPPORTED"
        missing = []
        if not has_rgb:
            missing.append("RGB frames (has_rgb=false)")
        if not has_depth:
            missing.append("Metric depth maps (has_depth=false)")
        if not has_pose:
            missing.append("6-DoF camera poses (has_pose=false)")
        compatibility_reason = (
            f"CAPABILITY_UNSUPPORTED: Current 3D reconstruction engine requires synchronized RGB, depth and camera poses. "
            f"Package lacks: {', '.join(missing)}. "
            f"Refusing to execute pipeline or mock synthetic sensor data."
        )

    # 6. Frames validation
    frames = manifest.get("frames", [])
    if len(frames) == 0:
        errors.append("Package contains 0 frames in 'frames' array.")

    seen_ids = set()
    prev_ts = -1.0

    # Sample images for deep inspection or check all
    step = 1 if check_all_images else max(1, len(frames) // 20)

    for idx, f in enumerate(frames):
        # Per-frame independent state initialization to prevent UnboundLocalError
        rgb_ok = False
        rgb_full = None
        depth_ok = False
        depth_full = None

        fid = f.get("frame_id", f"frame_{idx}")
        if not fid or fid in seen_ids:
            errors.append(f"Frame #{idx}: duplicate or empty frame_id '{fid}'")
        seen_ids.add(fid)

        # Strictly monotonic timestamp check (rejects duplicates and inverted order)
        ts = f.get("timestamp")
        if ts is None or not np.isfinite(ts) or ts < 0:
            errors.append(f"Frame '{fid}': invalid non-finite timestamp {ts}")
        else:
            if ts <= prev_ts:
                errors.append(f"Frame '{fid}': timestamp {ts:.4f}s must be strictly greater than previous frame timestamp ({prev_ts:.4f}s) - duplicate or out-of-order timestamps forbidden.")
            prev_ts = ts

        # Check sensor synchronization evidence (R2)
        sensor_sync = f.get("sensor_sync")
        if profile == "synchronized_rgbd_pose_v1" and has_depth and has_pose:
            if sensor_sync is None or not isinstance(sensor_sync, dict):
                errors.append(f"Frame '{fid}': profile '{profile}' requires 'sensor_sync' evidence dictionary for synchronized frames.")

        if sensor_sync is not None:
            if not isinstance(sensor_sync, dict):
                errors.append(f"Frame '{fid}': 'sensor_sync' must be a dictionary, got {type(sensor_sync).__name__}.")
            else:
                # Enforce evidence according to present sensors
                if has_depth and "depth_delta_sec" not in sensor_sync:
                    errors.append(f"Frame '{fid}': sensor_sync missing required field 'depth_delta_sec' for depth capability.")
                if has_pose and "pose_delta_sec" not in sensor_sync:
                    errors.append(f"Frame '{fid}': sensor_sync missing required field 'pose_delta_sec' for pose capability.")
                if "intrinsics_delta_sec" not in sensor_sync:
                    errors.append(f"Frame '{fid}': sensor_sync missing required field 'intrinsics_delta_sec'.")
                if "max_delta_sec" not in sensor_sync:
                    errors.append(f"Frame '{fid}': sensor_sync missing required field 'max_delta_sec'.")

                # Validate all numeric fields in sensor_sync: finite, non-negative, <= max_allowed_delta
                sync_delta_keys = ["depth_delta_sec", "pose_delta_sec", "intrinsics_delta_sec", "max_delta_sec"]
                for k in sync_delta_keys:
                    if k in sensor_sync:
                        val = sensor_sync[k]
                        if not isinstance(val, (int, float)) or not math.isfinite(val):
                            errors.append(f"Frame '{fid}': sensor_sync.{k} must be a finite number (got {val}).")
                        elif val < 0.0:
                            errors.append(f"Frame '{fid}': sensor_sync.{k} cannot be negative ({val}s).")
                        elif abs(val) > max_allowed_delta:
                            errors.append(f"Frame '{fid}': sensor_sync.{k} ({val*1000:.1f}ms) exceeds maximum allowed tolerance {max_allowed_delta*1000:.1f}ms.")

                # Validate timestamps and consistency with frame timestamp if provided
                depth_ts = sensor_sync.get("depth_timestamp")
                if depth_ts is not None:
                    if not isinstance(depth_ts, (int, float)) or not math.isfinite(depth_ts):
                        errors.append(f"Frame '{fid}': sensor_sync.depth_timestamp must be a finite number, got {depth_ts}.")
                    elif ts is not None and math.isfinite(ts):
                        depth_delta = sensor_sync.get("depth_delta_sec")
                        if depth_delta is not None and isinstance(depth_delta, (int, float)) and math.isfinite(depth_delta):
                            diff = abs(float(depth_ts) - float(ts))
                            if abs(diff - float(depth_delta)) > 1e-4:
                                errors.append(f"Frame '{fid}': sensor_sync.depth_timestamp ({depth_ts:.4f}s) is inconsistent with frame timestamp ({ts:.4f}s) and depth_delta_sec ({depth_delta:.4f}s).")

                pose_ts = sensor_sync.get("pose_timestamp")
                if pose_ts is not None:
                    if not isinstance(pose_ts, (int, float)) or not math.isfinite(pose_ts):
                        errors.append(f"Frame '{fid}': sensor_sync.pose_timestamp must be a finite number, got {pose_ts}.")
                    elif ts is not None and math.isfinite(ts):
                        pose_delta = sensor_sync.get("pose_delta_sec")
                        if pose_delta is not None and isinstance(pose_delta, (int, float)) and math.isfinite(pose_delta):
                            diff = abs(float(pose_ts) - float(ts))
                            if abs(diff - float(pose_delta)) > 1e-4:
                                errors.append(f"Frame '{fid}': sensor_sync.pose_timestamp ({pose_ts:.4f}s) is inconsistent with frame timestamp ({ts:.4f}s) and pose_delta_sec ({pose_delta:.4f}s).")

        # Intrinsics check
        intr = f.get("intrinsics", {})
        w, h = intr.get("width", 0), intr.get("height", 0)
        fx, fy = intr.get("fx", 0), intr.get("fy", 0)
        cx, cy = intr.get("cx", 0), intr.get("cy", 0)
        if w <= 0 or h <= 0 or fx <= 0 or fy <= 0 or cx <= 0 or cy <= 0 or cx >= w or cy >= h:
            errors.append(f"Frame '{fid}': invalid intrinsics (w={w}, h={h}, fx={fx}, fy={fy}, cx={cx}, cy={cy})")

        # Pose check: If has_pose is true, pose_c2w is mandatory and must be valid rigid
        pose_data = f.get("pose_c2w")
        if has_pose:
            if pose_data is None:
                errors.append(f"Frame '{fid}': capability has_pose=true but frame is missing 'pose_c2w'.")
            else:
                pose_ok, pose_msg = validate_pose_matrix(pose_data, fid)
                if not pose_ok:
                    errors.append(pose_msg)
        else:
            # When has_pose is false, pose_c2w is not required
            if pose_data is not None:
                warnings.append(f"Frame '{fid}': pose_c2w provided although capability has_pose is false.")

        # RGB path check
        rgb_rel = f.get("rgb_path")
        if has_rgb:
            if not rgb_rel:
                errors.append(f"Frame '{fid}': capability has_rgb=true but frame is missing 'rgb_path'.")
            else:
                rgb_ok, rgb_msg, rgb_full = validate_path_safety(package_dir_abs, rgb_rel, f"frame '{fid}' rgb_path")
                if not rgb_ok:
                    errors.append(rgb_msg)

        # Depth path check: If has_depth is true, depth_path is mandatory and file must exist
        depth_rel = f.get("depth_path")
        if has_depth:
            if not depth_rel:
                errors.append(f"Frame '{fid}': capability has_depth=true but frame is missing 'depth_path'.")
            else:
                depth_ok, depth_msg, depth_full = validate_path_safety(package_dir_abs, depth_rel, f"frame '{fid}' depth_path")
                if not depth_ok:
                    errors.append(depth_msg)

        # Deep image check for selected frames
        if idx % step == 0:
            if has_rgb and rgb_ok and rgb_full is not None and os.path.exists(rgb_full):
                img_rgb = cv2.imread(rgb_full)
                if img_rgb is None:
                    errors.append(f"Frame '{fid}': failed to read RGB image from '{rgb_rel}'")
                elif img_rgb.shape[:2] != (h, w):
                    errors.append(f"Frame '{fid}': RGB image dimensions {img_rgb.shape[:2]} do not match intrinsics ({h}, {w})")

            if has_depth and depth_ok and depth_full is not None and os.path.exists(depth_full):
                img_depth = cv2.imread(depth_full, cv2.IMREAD_UNCHANGED)
                if img_depth is None:
                    errors.append(f"Frame '{fid}': failed to read depth image from '{depth_rel}'")
                elif img_depth.ndim != 2:
                    errors.append(f"Frame '{fid}': depth image must be 2D single channel, got ndim={img_depth.ndim}")
                elif expected_depth_fmt == "uint16_mm" and img_depth.dtype != np.uint16:
                    errors.append(f"Frame '{fid}': depth dtype must be uint16 for 'uint16_mm', got {img_depth.dtype}")
                elif img_depth.shape != (h, w):
                    errors.append(f"Frame '{fid}': depth dimensions {img_depth.shape} do not match intrinsics ({h}, {w})")
                else:
                    valid_px = np.sum((img_depth >= int(min_depth_m * 1000.0)) & (img_depth <= int(max_depth_m * 1000.0)))
                    if valid_px == 0:
                        warnings.append(f"Frame '{fid}': 0 valid depth pixels found in range [{min_depth_m}m, {max_depth_m}m].")

    is_valid = len(errors) == 0

    return {
        "valid": is_valid,
        "pipeline_compatible": pipeline_compatible,
        "compatibility_status": compatibility_status,
        "compatibility_reason": compatibility_reason,
        "package_dir": package_dir_abs,
        "scan_id": manifest.get("scan_id"),
        "version": manifest.get("version"),
        "profile": manifest.get("profile"),
        "source_type": source_type,
        "capabilities": caps,
        "total_frames": len(frames),
        "errors": errors,
        "warnings": warnings,
        "summary": {
            "first_timestamp_sec": frames[0].get("timestamp") if frames else None,
            "last_timestamp_sec": frames[-1].get("timestamp") if frames else None,
            "duration_sec": (frames[-1].get("timestamp", 0) - frames[0].get("timestamp", 0)) if len(frames) > 1 else 0.0,
            "camera_resolution": f"{frames[0].get('intrinsics', {}).get('width')}x{frames[0].get('intrinsics', {}).get('height')}" if frames else None
        }
    }


# ==============================================================================
# Standalone Unit Test Suite
# ==============================================================================

def run_tests() -> None:
    """Runs comprehensive unit tests for scan_package_validator."""
    import tempfile
    import shutil

    print("=== [Unit Tests T004 - Rev 2] Running Scan Package Validator Test Suite ===")

    td = tempfile.mkdtemp(prefix="test_validator_")
    try:
        os.makedirs(os.path.join(td, "rgb"), exist_ok=True)
        os.makedirs(os.path.join(td, "depth"), exist_ok=True)

        cv2.imwrite(os.path.join(td, "rgb", "f0.png"), np.zeros((20, 20, 3), dtype=np.uint8))
        cv2.imwrite(os.path.join(td, "depth", "f0.png"), np.full((20, 20), 1000, dtype=np.uint16))
        cv2.imwrite(os.path.join(td, "rgb", "f1.png"), np.zeros((20, 20, 3), dtype=np.uint8))
        cv2.imwrite(os.path.join(td, "depth", "f1.png"), np.full((20, 20), 1200, dtype=np.uint16))

        valid_manifest = {
            "version": "1.0.0",
            "scan_id": "test_scan_001",
            "created_at": "2026-11-18T12:00:00Z",
            "profile": "synchronized_rgbd_pose_v1",
            "source": {
                "type": "dataset_adapter",
                "dataset_provenance": {
                    "dataset_name": "ARKitScenes",
                    "scene_id": "test_room",
                    "split": "Training",
                    "sensor_hardware": "Apple ARKitScenes sample",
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
            "synchronization": {
                "clock_type": "monotonic_capture_session",
                "max_allowed_timestamp_diff_sec": 0.05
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
                    "frame_id": "frame_000000",
                    "timestamp": 10.0,
                    "rgb_path": "rgb/f0.png",
                    "depth_path": "depth/f0.png",
                    "sensor_sync": {
                        "depth_timestamp": 10.001,
                        "depth_delta_sec": 0.001,
                        "pose_timestamp": 10.002,
                        "pose_delta_sec": 0.002,
                        "intrinsics_delta_sec": 0.000,
                        "max_delta_sec": 0.002
                    },
                    "intrinsics": {"width": 20, "height": 20, "fx": 10.0, "fy": 10.0, "cx": 10.0, "cy": 10.0},
                    "pose_c2w": [
                        [1.0, 0.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0]
                    ],
                    "tracking_quality": "normal"
                },
                {
                    "frame_id": "frame_000001",
                    "timestamp": 10.1,
                    "rgb_path": "rgb/f1.png",
                    "depth_path": "depth/f1.png",
                    "sensor_sync": {
                        "depth_timestamp": 10.100,
                        "depth_delta_sec": 0.000,
                        "pose_timestamp": 10.101,
                        "pose_delta_sec": 0.001,
                        "intrinsics_delta_sec": 0.000,
                        "max_delta_sec": 0.001
                    },
                    "intrinsics": {"width": 20, "height": 20, "fx": 10.0, "fy": 10.0, "cx": 10.0, "cy": 10.0},
                    "pose_c2w": [
                        [1.0, 0.0, 0.0, 0.1],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0]
                    ],
                    "tracking_quality": "normal"
                }
            ]
        }

        # Suite 1: Test valid package
        print("[Test 1/10] Testing valid package validation...")
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(valid_manifest, fp)

        rep = validate_scan_package(td)
        assert rep["valid"] is True, f"Expected valid=True, got errors: {rep['errors']}"
        assert rep["pipeline_compatible"] is True
        assert rep["total_frames"] == 2
        print("✔ Test 1 PASSED: Valid package passes with pipeline_compatible=True.")

        # Suite 2: Test path traversal rejection
        print("\n[Test 2/10] Testing path traversal security rejection...")
        traversal_manifest = json.loads(json.dumps(valid_manifest))
        traversal_manifest["frames"][0]["rgb_path"] = "../outside.png"
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(traversal_manifest, fp)
        rep = validate_scan_package(td)
        assert rep["valid"] is False
        assert any("traversal" in err.lower() or "escapes" in err.lower() or "schema" in err.lower() for err in rep["errors"])
        print("✔ Test 2 PASSED: Path traversal strictly rejected.")

        # Suite 3: Test non-rigid pose reflection rejection
        print("\n[Test 3/10] Testing non-rigid pose reflection rejection...")
        reflection_manifest = json.loads(json.dumps(valid_manifest))
        reflection_manifest["frames"][0]["pose_c2w"] = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, -1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ]
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(reflection_manifest, fp)
        rep = validate_scan_package(td)
        assert rep["valid"] is False
        assert any("determinant" in err.lower() for err in rep["errors"])
        print("✔ Test 3 PASSED: Non-rigid pose with reflection strictly rejected.")

        # Suite 4: Test duplicate timestamp rejection (R2)
        print("\n[Test 4/10] Testing duplicate timestamp rejection...")
        dup_ts_manifest = json.loads(json.dumps(valid_manifest))
        dup_ts_manifest["frames"][1]["timestamp"] = 10.0  # Duplicate timestamp
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(dup_ts_manifest, fp)
        rep = validate_scan_package(td)
        assert rep["valid"] is False
        assert any("strictly greater" in err.lower() or "duplicate" in err.lower() for err in rep["errors"])
        print("✔ Test 4 PASSED: Duplicate frame timestamp strictly rejected.")

        # Suite 5: Frame 0 has has_depth=true but missing depth_path (R1 UnboundLocalError fix)
        print("\n[Test 5/10] Testing has_depth=true with missing depth_path on frame 0...")
        missing_dp_manifest = json.loads(json.dumps(valid_manifest))
        del missing_dp_manifest["frames"][0]["depth_path"]
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(missing_dp_manifest, fp)
        rep = validate_scan_package(td)
        assert rep["valid"] is False
        assert any("depth_path" in err.lower() for err in rep["errors"])
        print("✔ Test 5 PASSED: Missing depth_path reported as data violation without UnboundLocalError.")

        # Suite 6: Declared has_depth=false without depth data (R1)
        print("\n[Test 6/10] Testing declared has_depth=false -> CAPABILITY_UNSUPPORTED...")
        no_depth_manifest = json.loads(json.dumps(valid_manifest))
        no_depth_manifest["capabilities"]["has_depth"] = False
        for f in no_depth_manifest["frames"]:
            f.pop("depth_path", None)
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(no_depth_manifest, fp)
        rep = validate_scan_package(td)
        assert rep["valid"] is True, f"Expected valid schema package, got errors: {rep['errors']}"
        assert rep["pipeline_compatible"] is False
        assert rep["compatibility_status"] == "CAPABILITY_UNSUPPORTED"
        print("✔ Test 6 PASSED: Declared has_depth=false passes schema and halts with CAPABILITY_UNSUPPORTED.")

        # Suite 7: Declared has_pose=false without pose data (R1)
        print("\n[Test 7/10] Testing declared has_pose=false -> CAPABILITY_UNSUPPORTED...")
        no_pose_manifest = json.loads(json.dumps(valid_manifest))
        no_pose_manifest["capabilities"]["has_pose"] = False
        for f in no_pose_manifest["frames"]:
            f.pop("pose_c2w", None)
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(no_pose_manifest, fp)
        rep = validate_scan_package(td)
        assert rep["valid"] is True
        assert rep["pipeline_compatible"] is False
        assert rep["compatibility_status"] == "CAPABILITY_UNSUPPORTED"
        print("✔ Test 7 PASSED: Declared has_pose=false passes schema and halts with CAPABILITY_UNSUPPORTED.")

        # Suite 8: Declared has_imu=true without IMU data (R2)
        print("\n[Test 8/10] Testing declared has_imu=true without IMU file...")
        fake_imu_manifest = json.loads(json.dumps(valid_manifest))
        fake_imu_manifest["capabilities"]["has_imu"] = True
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(fake_imu_manifest, fp)
        rep = validate_scan_package(td)
        assert rep["valid"] is False
        assert any("imu" in err.lower() for err in rep["errors"])
        print("✔ Test 8 PASSED: Declared has_imu=true without actual data strictly rejected.")

        # Suite 9: Sensor sync evidence, finite numbers, and tolerance enforcement (R2)
        print("\n[Test 9/10] Testing sensor synchronization evidence, NaN rejection, and tolerances...")
        
        # 9a: Missing sensor_sync evidence on frame
        no_sync_manifest = json.loads(json.dumps(valid_manifest))
        del no_sync_manifest["frames"][0]["sensor_sync"]
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(no_sync_manifest, fp)
        rep_no_sync = validate_scan_package(td)
        assert rep_no_sync["valid"] is False, "Validator must reject frame missing sensor_sync evidence"
        assert any("sensor_sync" in err.lower() for err in rep_no_sync["errors"])

        # 9b: Non-finite sensor sync delta (NaN)
        nan_sync_manifest = json.loads(json.dumps(valid_manifest))
        nan_sync_manifest["frames"][0]["sensor_sync"]["pose_delta_sec"] = float("nan")
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(nan_sync_manifest, fp)
        rep_nan = validate_scan_package(td)
        assert rep_nan["valid"] is False, "Validator must reject non-finite (NaN) sensor delta"
        assert any("finite" in err.lower() or "schema" in err.lower() for err in rep_nan["errors"])

        # 9c: Intrinsics delta exceeding tolerance (0.08s > 0.05s)
        intr_sync_manifest = json.loads(json.dumps(valid_manifest))
        intr_sync_manifest["frames"][0]["sensor_sync"]["intrinsics_delta_sec"] = 0.08
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(intr_sync_manifest, fp)
        rep_intr = validate_scan_package(td)
        assert rep_intr["valid"] is False, "Validator must reject intrinsics delta exceeding tolerance"
        assert any("intrinsics_delta_sec" in err.lower() and "exceeds" in err.lower() for err in rep_intr["errors"])

        # 9d: Pose delta exceeding tolerance (0.08s > 0.05s)
        unsync_manifest = json.loads(json.dumps(valid_manifest))
        unsync_manifest["frames"][0]["sensor_sync"]["pose_delta_sec"] = 0.08
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(unsync_manifest, fp)
        rep_unsync = validate_scan_package(td)
        assert rep_unsync["valid"] is False
        assert any("exceeds maximum allowed tolerance" in err.lower() for err in rep_unsync["errors"])
        print("✔ Test 9 PASSED: Sensor sync evidence, finite numbers (no NaN), intrinsics delta, and pose delta tolerances strictly enforced.")

        # Suite 10: Depth scale lock violation (R3)
        print("\n[Test 10/10] Testing depth scale lock enforcement...")
        wrong_scale_manifest = json.loads(json.dumps(valid_manifest))
        wrong_scale_manifest["depth_specification"]["depth_scale"] = 1.0  # Invalid for uint16_mm
        with open(os.path.join(td, "manifest.json"), "w", encoding="utf-8") as fp:
            json.dump(wrong_scale_manifest, fp)
        rep = validate_scan_package(td)
        assert rep["valid"] is False
        assert any("depth_scale" in err.lower() or "schema" in err.lower() for err in rep["errors"])
        print("✔ Test 10 PASSED: Depth scale != 1000.0 for uint16_mm strictly rejected.")

        print("\n=== [Unit Tests T004 - Rev 2] ALL 10 VALIDATOR TEST SUITES PASSED! ===")

    finally:
        shutil.rmtree(td, ignore_errors=True)


def main():
    parser = argparse.ArgumentParser(description="RoomScan AI - Scan Package Validator (T004)")
    parser.add_argument("--package-dir", type=str, help="Path to the scan package directory containing manifest.json")
    parser.add_argument("--schema-path", type=str, default=DEFAULT_SCHEMA_PATH, help="Path to scan_package.v1.json schema")
    parser.add_argument("--output-report", type=str, default=None, help="Optional path to write validation report JSON")
    parser.add_argument("--check-all-images", action="store_true", help="Inspect dimensions of 100%% of images")
    parser.add_argument("--run-tests", action="store_true", help="Run validator unit tests and exit")

    args = parser.parse_args()

    if args.run_tests:
        run_tests()
        sys.exit(0)

    if not args.package_dir:
        parser.print_help()
        sys.exit(1)

    report = validate_scan_package(
        args.package_dir,
        schema_path=args.schema_path,
        check_all_images=args.check_all_images
    )

    if args.output_report:
        os.makedirs(os.path.dirname(os.path.abspath(args.output_report)), exist_ok=True)
        with open(args.output_report, "w", encoding="utf-8") as fp:
            json.dump(report, fp, indent=2)
        print(f"Validation report saved to: {args.output_report}")

    print("================================================================================")
    print("RoomScan AI — Scan Package Validation Report")
    print("================================================================================")
    print(f"Package Dir:            {report['package_dir']}")
    print(f"Scan ID:                {report.get('scan_id')}")
    print(f"Profile:                {report.get('profile')}")
    print(f"Total Frames:           {report.get('total_frames', 0)}")
    print(f"Schema & Data Valid:    {report['valid']}")
    print(f"Pipeline Compatible:    {report['pipeline_compatible']} ({report.get('compatibility_status')})")
    if not report['pipeline_compatible']:
        print(f"Compatibility Note:     {report.get('compatibility_reason')}")
    if report.get("warnings"):
        print(f"Warnings ({len(report['warnings'])}):")
        for w in report["warnings"]:
            print(f"  ⚠ {w}")
    if report.get("errors"):
        print(f"Errors ({len(report['errors'])}):")
        for e in report["errors"]:
            print(f"  ✖ {e}")
    print("================================================================================")

    # Exit code: 0 if valid AND pipeline_compatible, 1 otherwise
    sys.exit(0 if (report["valid"] and report["pipeline_compatible"]) else 1)


if __name__ == "__main__":
    main()
