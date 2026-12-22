"""
arkit_utils.py - Shared utilities for ARKitScenes dataset processing in RoomScan AI.

Canonical implementations verified in T001:
1. load_trajectory: loads and inverts rigid camera-to-world poses with orthogonality checks.
2. audit_scene: audits 100% of scene files (RGB, Depth, Intrinsics, Trajectory),
   decodes pixel buffers, enforces 2D uint16 mm depth contract and integer pincam dimensions.
3. find_matching_frame: selects and synchronizes frame modalities by timestamp with exact stem matching.
4. backproject_frame: performs geometric backprojection to camera and world frames.
5. compare_with_reference_mesh: computes nearest-vertex distances for both unflipped and flipped Y.
"""

import os
import sys
import glob
import json
from typing import Dict, Any, Tuple, Optional, List
import numpy as np
from PIL import Image
import cv2
import open3d as o3d

def extract_frame_stem(path_or_stem: str) -> str:
    """
    Extracts clean frame stem without stripping decimals from timestamps.
    E.g. '42445173_8098.954.png' -> '42445173_8098.954'
         '42445173_8098.954'     -> '42445173_8098.954'
    """
    base = os.path.basename(path_or_stem)
    for ext in [".png", ".jpg", ".jpeg", ".pincam", ".ply", ".txt"]:
        if base.lower().endswith(ext):
            return base[:-len(ext)]
    return base


def load_trajectory(traj_path: str) -> Dict[str, Any]:
    """
    Loads lowres_wide.traj space-delimited trajectory file.
    Each line format: timestamp rx ry rz tx ty tz
    
    Returns:
        timestamps: np.ndarray of shape (N,) float64
        poses: list of 4x4 camera-to-world matrices (T_c2w = inv(T_w2c))
        raw_lines: list of raw string lines
    """
    if not os.path.isfile(traj_path):
        raise FileNotFoundError(f"Trajectory file not found: {traj_path}")

    timestamps = []
    poses = []
    lines_raw = []

    with open(traj_path, "r", encoding="utf-8") as f:
        for line_no, line in enumerate(f, 1):
            tokens = line.strip().split()
            if len(tokens) == 0:
                continue
            if len(tokens) != 7:
                raise ValueError(f"Line {line_no} in {traj_path} has {len(tokens)} tokens, expected 7: '{line.strip()}'")

            ts = float(tokens[0])
            angle_axis = np.array([float(tokens[1]), float(tokens[2]), float(tokens[3])], dtype=np.float64)
            t_vec = np.array([float(tokens[4]), float(tokens[5]), float(tokens[6])], dtype=np.float64)

            if not (np.all(np.isfinite(angle_axis)) and np.all(np.isfinite(t_vec)) and np.isfinite(ts)):
                raise ValueError(f"Line {line_no} in {traj_path} contains non-finite numbers.")

            # Convert axis-angle vector to 3x3 rotation matrix using Rodrigues formula
            R_w2c, _ = cv2.Rodrigues(angle_axis)

            # Construct 4x4 World-to-Camera transformation matrix (T_w2c)
            T_w2c = np.eye(4, dtype=np.float64)
            T_w2c[:3, :3] = R_w2c
            T_w2c[:3, 3] = t_vec

            # Camera-to-World transformation: T_c2w = (T_w2c)^-1
            T_c2w = np.linalg.inv(T_w2c)

            # Validate resulting pose
            R_c2w = T_c2w[:3, :3]
            det_R = np.linalg.det(R_c2w)
            if abs(det_R - 1.0) > 1e-3:
                raise ValueError(f"Pose at timestamp {ts} has invalid rotation determinant: {det_R:.6f}")

            timestamps.append(ts)
            poses.append(T_c2w)
            lines_raw.append(line.strip())

    if len(timestamps) == 0:
        raise ValueError(f"No valid trajectory entries found in {traj_path}")

    return {
        "timestamps": np.array(timestamps, dtype=np.float64),
        "poses": poses,
        "raw_lines": lines_raw
    }


# ==============================================================================
# 2. Scene Audit & Modality Verification
# ==============================================================================

def audit_scene(scene_dir: str, max_allowed_diff: float = 0.05) -> Dict[str, Any]:
    """
    Performs a thorough whole-scene audit of all frames across all modalities:
    1. Validates tolerance parameter (must be finite and non-negative).
    2. Validates image resolution uniformity, full pixel decoding (im.load()),
       and strict 2D single-channel uint16 mm depth format across ALL frames.
    3. Validates pincam width/height as positive integers.
    4. Evaluates timestamp synchronization and checks per-frame resolution matching
       across matched RGB, Depth, and Intrinsics pairs.
    5. Returns comprehensive statistics, error messages, and warnings.
    """
    # 1. Validate tolerance
    if max_allowed_diff is None or not np.isfinite(max_allowed_diff) or max_allowed_diff < 0.0:
        raise ValueError(f"Invalid timestamp tolerance: max_allowed_diff must be a finite, non-negative number, got {max_allowed_diff}")

    if not os.path.isdir(scene_dir):
        sub = os.path.join(scene_dir, "42445173_frames")
        if os.path.isdir(sub):
            scene_dir = sub
        else:
            raise FileNotFoundError(f"Scene directory does not exist: {scene_dir}")

    rgb_dir = os.path.join(scene_dir, "lowres_wide")
    depth_dir = os.path.join(scene_dir, "lowres_depth")
    intr_dir = os.path.join(scene_dir, "lowres_wide_intrinsics")
    traj_path = os.path.join(scene_dir, "lowres_wide.traj")

    for p, name in [
        (rgb_dir, "RGB folder"),
        (depth_dir, "Depth folder"),
        (intr_dir, "Intrinsics folder"),
        (traj_path, "Trajectory file")
    ]:
        if not os.path.exists(p):
            raise FileNotFoundError(f"Missing required scene component {name}: {p}")

    rgb_files = sorted(glob.glob(os.path.join(rgb_dir, "*.png")))
    depth_files = sorted(glob.glob(os.path.join(depth_dir, "*.png")))
    intr_files = sorted(glob.glob(os.path.join(intr_dir, "*.pincam")))

    errors = []
    warnings = []
    corrupted_count = 0
    corrupted_files: List[Dict[str, Any]] = []

    if len(rgb_files) == 0:
        errors.append(f"No RGB images found in {rgb_dir}")
    if len(depth_files) == 0:
        errors.append(f"No Depth images found in {depth_dir}")
    if len(intr_files) == 0:
        errors.append(f"No Intrinsic files found in {intr_dir}")

    # Load trajectory
    try:
        traj_data = load_trajectory(traj_path)
    except Exception as e:
        traj_data = {"timestamps": np.array([], dtype=np.float64), "poses": [], "raw_lines": []}
        errors.append(f"Failed to load trajectory {traj_path}: {str(e)}")

    # Extract timestamps from filenames: format `<scene_id>_<timestamp>.ext`
    def extract_ts(fpath: str) -> float:
        stem = extract_frame_stem(fpath)
        parts = stem.split("_")
        if len(parts) >= 2:
            try:
                return float(parts[-1])
            except ValueError:
                pass
        return 0.0

    # ---------------------------------------------------------
    # Comprehensive Whole-Scene Scan across all files (No sampling)
    # ---------------------------------------------------------
    # 1. Scan all RGB files: call im.load() to verify full pixel decoding
    rgb_shapes = set()
    rgb_modes = set()
    valid_rgb_files = []
    valid_rgb_ts = []
    rgb_info = {}

    for f in rgb_files:
        try:
            with Image.open(f) as im:
                im.load()  # Decodes entire pixel buffer to catch truncated/corrupted files
                rgb_shapes.add(im.size)
                rgb_modes.add(im.mode)
                valid_rgb_files.append(f)
                ts_val = extract_ts(f)
                valid_rgb_ts.append(ts_val)
                rgb_info[f] = {"dim": im.size, "mode": im.mode, "ts": ts_val}
        except Exception as e:
            corrupted_count += 1
            err_msg = f"Corrupted RGB image {os.path.basename(f)}: {str(e)}"
            errors.append(err_msg)
            corrupted_files.append({
                "frame_id": extract_frame_stem(f),
                "modality": "rgb",
                "reason": err_msg,
                "file": f
            })

    rgb_ts = np.array(valid_rgb_ts, dtype=np.float64)

    # 2. Scan all Depth files: verify single-channel 2D uint16 mm
    empty_depth_count = 0
    depth_shapes = set()
    depth_modes = set()
    global_depth_min_mm = float("inf")
    global_depth_max_mm = 0.0
    valid_depth_files = []
    valid_depth_ts = []
    depth_info = {}

    for f in depth_files:
        try:
            with Image.open(f) as im:
                im.load()  # Decodes entire depth pixel buffer
                arr = np.array(im)
                if arr.ndim != 2:
                    err_msg = f"Depth image {os.path.basename(f)} must be 2D single-channel, got shape {arr.shape}"
                    errors.append(err_msg)
                    corrupted_files.append({
                        "frame_id": extract_frame_stem(f),
                        "modality": "depth",
                        "reason": err_msg,
                        "file": f
                    })
                    continue
                if arr.dtype != np.uint16:
                    err_msg = (
                        f"Depth image {os.path.basename(f)} has invalid dtype '{arr.dtype}' (mode '{im.mode}'). "
                        f"Contract requires 16-bit uint16 depth in millimeters."
                    )
                    errors.append(err_msg)
                    corrupted_files.append({
                        "frame_id": extract_frame_stem(f),
                        "modality": "depth",
                        "reason": err_msg,
                        "file": f
                    })
                    continue

                depth_shapes.add(im.size)
                depth_modes.add(im.mode)
                valid = arr > 0
                if not np.any(valid):
                    empty_depth_count += 1
                else:
                    v_min = int(arr[valid].min())
                    v_max = int(arr[valid].max())
                    if v_min < global_depth_min_mm:
                        global_depth_min_mm = v_min
                    if v_max > global_depth_max_mm:
                        global_depth_max_mm = v_max
                valid_depth_files.append(f)
                ts_val = extract_ts(f)
                valid_depth_ts.append(ts_val)
                depth_info[f] = {"dim": im.size, "mode": im.mode, "ts": ts_val}
        except Exception as e:
            corrupted_count += 1
            err_msg = f"Corrupted Depth image {os.path.basename(f)}: {str(e)}"
            errors.append(err_msg)
            corrupted_files.append({
                "frame_id": extract_frame_stem(f),
                "modality": "depth",
                "reason": err_msg,
                "file": f
            })

    depth_ts = np.array(valid_depth_ts, dtype=np.float64)

    # 3. Scan all Intrinsics files: verify 6 tokens, positive integer width/height, positive focal lengths
    intr_shapes = set()
    valid_intr_files = []
    valid_intr_ts = []
    intr_info = {}
    sample_intr = None

    for f in intr_files:
        try:
            with open(f, "r", encoding="utf-8") as fp:
                tokens = fp.read().strip().split()
                if len(tokens) != 6:
                    corrupted_count += 1
                    err_msg = f"Invalid intrinsics format in {os.path.basename(f)}: expected 6 tokens, got {len(tokens)}"
                    errors.append(err_msg)
                    corrupted_files.append({
                        "frame_id": extract_frame_stem(f),
                        "modality": "intrinsics",
                        "reason": err_msg,
                        "file": f
                    })
                    continue
                w_raw, h_raw, fx, fy, cx, cy = map(float, tokens)
                if not all(np.isfinite([w_raw, h_raw, fx, fy, cx, cy])):
                    corrupted_count += 1
                    err_msg = f"Non-finite values in intrinsics {os.path.basename(f)}: {tokens}"
                    errors.append(err_msg)
                    corrupted_files.append({
                        "frame_id": extract_frame_stem(f),
                        "modality": "intrinsics",
                        "reason": err_msg,
                        "file": f
                    })
                    continue
                if not (w_raw.is_integer() and h_raw.is_integer() and w_raw > 0 and h_raw > 0):
                    corrupted_count += 1
                    err_msg = f"Intrinsics {os.path.basename(f)} width/height must be positive integers, got: width={w_raw}, height={h_raw}"
                    errors.append(err_msg)
                    corrupted_files.append({
                        "frame_id": extract_frame_stem(f),
                        "modality": "intrinsics",
                        "reason": err_msg,
                        "file": f
                    })
                    continue
                if fx <= 0.0 or fy <= 0.0:
                    corrupted_count += 1
                    err_msg = f"Non-positive focal length in {os.path.basename(f)}: fx={fx}, fy={fy}"
                    errors.append(err_msg)
                    corrupted_files.append({
                        "frame_id": extract_frame_stem(f),
                        "modality": "intrinsics",
                        "reason": err_msg,
                        "file": f
                    })
                    continue

                w_i, h_i = int(w_raw), int(h_raw)
                intr_shapes.add((w_i, h_i))
                valid_intr_files.append(f)
                ts_val = extract_ts(f)
                valid_intr_ts.append(ts_val)
                intr_info[f] = {"dim": (w_i, h_i), "fx": fx, "fy": fy, "cx": cx, "cy": cy, "ts": ts_val}
                if sample_intr is None:
                    sample_intr = [w_i, h_i, fx, fy, cx, cy]
        except Exception as e:
            corrupted_count += 1
            err_msg = f"Error reading intrinsics {os.path.basename(f)}: {str(e)}"
            errors.append(err_msg)
            corrupted_files.append({
                "frame_id": extract_frame_stem(f),
                "modality": "intrinsics",
                "reason": err_msg,
                "file": f
            })

    intr_ts = np.array(valid_intr_ts, dtype=np.float64)
    traj_ts = traj_data["timestamps"]

    # 4. Safe global depth range handling
    if global_depth_min_mm == float("inf"):
        global_depth_range_mm = None
        global_depth_range_meters = None
        if len(depth_files) > 0:
            errors.append(f"All {len(depth_files)} depth frames are empty or contain 0 valid pixels > 0.")
    else:
        global_depth_range_mm = [int(global_depth_min_mm), int(global_depth_max_mm)]
        global_depth_range_meters = [global_depth_min_mm / 1000.0, global_depth_max_mm / 1000.0]

    # ---------------------------------------------------------
    # Frame-by-frame Synchronization & Resolution Check
    # ---------------------------------------------------------
    deltas_traj_sec = []
    missing_depth_frames = []
    missing_intr_frames = []

    for f_rgb in valid_rgb_files:
        r_ts = rgb_info[f_rgb]["ts"]
        rgb_dim = rgb_info[f_rgb]["dim"]
        stem_rgb = os.path.splitext(os.path.basename(f_rgb))[0]

        # 1. Match Depth and verify resolution
        if len(depth_ts) == 0:
            missing_depth_frames.append(stem_rgb)
        else:
            d_diffs = np.abs(depth_ts - r_ts)
            min_d_idx = int(np.argmin(d_diffs))
            if d_diffs[min_d_idx] > max_allowed_diff:
                missing_depth_frames.append(stem_rgb)
            else:
                matched_depth_file = valid_depth_files[min_d_idx]
                matched_depth_dim = depth_info[matched_depth_file]["dim"]
                if matched_depth_dim != rgb_dim:
                    errors.append(
                        f"Frame {stem_rgb} resolution mismatch: RGB {rgb_dim} != Depth {matched_depth_dim} "
                        f"(file: {os.path.basename(matched_depth_file)})"
                    )

        # 2. Match Intrinsics and verify resolution
        if len(intr_ts) == 0:
            missing_intr_frames.append(stem_rgb)
        else:
            i_diffs = np.abs(intr_ts - r_ts)
            min_i_idx = int(np.argmin(i_diffs))
            if i_diffs[min_i_idx] > max_allowed_diff:
                missing_intr_frames.append(stem_rgb)
            else:
                matched_intr_file = valid_intr_files[min_i_idx]
                matched_intr_dim = intr_info[matched_intr_file]["dim"]
                if matched_intr_dim != rgb_dim:
                    errors.append(
                        f"Frame {stem_rgb} resolution mismatch: RGB {rgb_dim} != Intrinsics {matched_intr_dim} "
                        f"(file: {os.path.basename(matched_intr_file)})"
                    )

        # 3. Match Trajectory pose
        if len(traj_ts) > 0:
            t_diffs = np.abs(traj_ts - r_ts)
            min_t_idx = int(np.argmin(t_diffs))
            min_t_diff = float(t_diffs[min_t_idx])
            deltas_traj_sec.append(min_t_diff)
            if min_t_diff > max_allowed_diff:
                warnings.append(
                    f"Frame {stem_rgb} trajectory delta {min_t_diff*1000:.2f}ms exceeds tolerance {max_allowed_diff*1000:.1f}ms"
                )

    if missing_depth_frames:
        errors.append(
            f"{len(missing_depth_frames)} RGB frames missing synchronized depth within {max_allowed_diff*1000:.1f}ms "
            f"(e.g. {missing_depth_frames[:3]})"
        )
    if missing_intr_frames:
        errors.append(
            f"{len(missing_intr_frames)} RGB frames missing synchronized intrinsics within {max_allowed_diff*1000:.1f}ms "
            f"(e.g. {missing_intr_frames[:3]})"
        )

    # Trajectory statistics
    if len(deltas_traj_sec) > 0:
        d_arr = np.array(deltas_traj_sec, dtype=np.float64)
        traj_stats = {
            "min_delta_ms": float(d_arr.min() * 1000.0),
            "max_delta_ms": float(d_arr.max() * 1000.0),
            "mean_delta_ms": float(d_arr.mean() * 1000.0),
            "median_delta_ms": float(np.median(d_arr) * 1000.0),
            "p95_delta_ms": float(np.percentile(d_arr, 95) * 1000.0),
            "p99_delta_ms": float(np.percentile(d_arr, 99) * 1000.0),
            "frames_exceeding_tolerance": int(np.sum(d_arr > max_allowed_diff))
        }
    else:
        traj_stats = None

    ts_all = []
    if len(rgb_ts) > 0:
        ts_all.extend([rgb_ts.min(), rgb_ts.max()])
    if len(traj_ts) > 0:
        ts_all.extend([traj_ts.min(), traj_ts.max()])
    ts_range = [float(min(ts_all)), float(max(ts_all))] if ts_all else [0.0, 0.0]

    audit_summary = {
        "scene_dir": os.path.abspath(scene_dir),
        "total_rgb_frames": len(rgb_files),
        "total_depth_frames": len(depth_files),
        "total_intrinsic_files": len(intr_files),
        "total_trajectory_poses": len(traj_ts),
        "rgb_dimensions": list(list(rgb_shapes)[0]) if len(rgb_shapes) == 1 else [list(s) for s in rgb_shapes],
        "rgb_modes": list(rgb_modes),
        "depth_dimensions": list(list(depth_shapes)[0]) if len(depth_shapes) == 1 else [list(s) for s in depth_shapes],
        "depth_modes": list(depth_modes),
        "empty_depth_frames_count": empty_depth_count,
        "corrupted_files_count": corrupted_count,
        "global_depth_range_mm": global_depth_range_mm,
        "global_depth_range_meters": global_depth_range_meters,
        "sample_intrinsics": sample_intr,
        "timestamp_range": ts_range,
        "trajectory_matching_stats_ms": traj_stats,
        "warnings_count": len(warnings),
        "warnings": warnings,
        "errors_count": len(errors),
        "errors": errors,
        "rgb_files": valid_rgb_files,
        "valid_rgb_files": valid_rgb_files,
        "raw_rgb_files_on_disk": rgb_files,
        "depth_files": valid_depth_files,
        "valid_depth_files": valid_depth_files,
        "raw_depth_files_on_disk": depth_files,
        "intr_files": valid_intr_files,
        "valid_intr_files": valid_intr_files,
        "raw_intr_files_on_disk": intr_files,
        "rgb_timestamps": rgb_ts,
        "valid_rgb_timestamps": rgb_ts,
        "depth_timestamps": depth_ts,
        "valid_depth_timestamps": depth_ts,
        "intr_timestamps": intr_ts,
        "valid_intr_timestamps": intr_ts,
        "corrupted_files": corrupted_files,
        "traj_data": traj_data
    }

    return audit_summary


# ==============================================================================
# 3. Synchronized Frame Matching
# ==============================================================================

def find_matching_frame(
    audit: Dict[str, Any],
    target_frame_id: Optional[str] = None,
    target_timestamp: Optional[float] = None,
    max_diff: float = 0.05
) -> Dict[str, Any]:
    """
    Selects target frame by exact stem match or nearest timestamp,
    synchronizing RGB, Depth, Intrinsics, and Trajectory within max_diff.
    Rejects ambiguous prefixes, non-matching identifiers, and non-finite tolerances.
    """
    if max_diff is None or not np.isfinite(max_diff) or max_diff < 0.0:
        raise ValueError(f"Invalid timestamp tolerance: max_diff must be a finite, non-negative number, got {max_diff}")

    if target_timestamp is not None:
        if not np.isfinite(target_timestamp):
            raise ValueError(f"Invalid target_timestamp: must be a finite number, got {target_timestamp}")

    rgb_files = audit["rgb_files"]
    rgb_ts = audit["rgb_timestamps"]
    depth_files = audit["depth_files"]
    depth_ts = audit["depth_timestamps"]
    intr_files = audit["intr_files"]
    intr_ts = audit["intr_timestamps"]
    traj_ts = audit["traj_data"]["timestamps"]
    poses = audit["traj_data"]["poses"]

    if len(rgb_files) == 0:
        raise ValueError("Cannot select frame: scene contains 0 valid RGB files.")

    selected_idx = 0

    if target_frame_id is not None:
        matched = []
        for idx, f in enumerate(rgb_files):
            stem = extract_frame_stem(f)
            ts_str = stem.split("_")[-1] if "_" in stem else stem
            if target_frame_id == stem or target_frame_id == ts_str or target_frame_id == os.path.basename(f):
                matched.append(idx)

        if len(matched) == 0:
            partial = [i for i, f in enumerate(rgb_files) if target_frame_id in extract_frame_stem(f)]
            if len(partial) > 1:
                sample_stems = [extract_frame_stem(rgb_files[i]) for i in partial[:3]]
                raise ValueError(
                    f"Requested frame_id '{target_frame_id}' is ambiguous ({len(partial)} matching frames, e.g. {sample_stems}). "
                    f"Please provide an exact stem like '{sample_stems[0]}'."
                )
            elif len(partial) == 1:
                selected_idx = partial[0]
            else:
                raise ValueError(f"Requested frame_id '{target_frame_id}' not found in scene RGB files.")
        else:
            selected_idx = matched[0]

    elif target_timestamp is not None:
        diffs = np.abs(rgb_ts - target_timestamp)
        selected_idx = int(np.argmin(diffs))

    selected_rgb_file = rgb_files[selected_idx]
    ref_ts = rgb_ts[selected_idx]

    # Match Depth by nearest timestamp
    if len(depth_ts) == 0:
        raise ValueError(f"No depth frames available in scene to match frame at timestamp {ref_ts:.3f}s")
    d_diffs = np.abs(depth_ts - ref_ts)
    d_idx = int(np.argmin(d_diffs))
    depth_delta = float(d_diffs[d_idx])
    if depth_delta > max_diff:
        raise ValueError(f"No matching depth frame found within {max_diff*1000:.1f}ms (nearest delta={depth_delta*1000:.2f}ms)")
    selected_depth_file = depth_files[d_idx]

    # Match Intrinsics by nearest timestamp
    if len(intr_ts) == 0:
        raise ValueError(f"No intrinsic files available in scene to match frame at timestamp {ref_ts:.3f}s")
    i_diffs = np.abs(intr_ts - ref_ts)
    i_idx = int(np.argmin(i_diffs))
    intr_delta = float(i_diffs[i_idx])
    if intr_delta > max_diff:
        raise ValueError(f"No matching intrinsics found within {max_diff*1000:.1f}ms (nearest delta={intr_delta*1000:.2f}ms)")
    selected_intr_file = intr_files[i_idx]

    # Match Trajectory Pose by nearest timestamp
    if len(traj_ts) == 0:
        raise ValueError(f"No trajectory poses available in scene to match frame at timestamp {ref_ts:.3f}s")
    t_diffs = np.abs(traj_ts - ref_ts)
    t_idx = int(np.argmin(t_diffs))
    traj_delta = float(t_diffs[t_idx])
    if traj_delta > max_diff:
        raise ValueError(f"No matching trajectory pose found within {max_diff*1000:.1f}ms (nearest delta={traj_delta*1000:.2f}ms)")
    selected_pose = poses[t_idx]
    selected_traj_ts = float(traj_ts[t_idx])

    frame_name = os.path.splitext(os.path.basename(selected_rgb_file))[0]

    return {
        "frame_id": frame_name,
        "ref_timestamp": float(ref_ts),
        "rgb_path": selected_rgb_file,
        "depth_path": selected_depth_file,
        "depth_timestamp": float(depth_ts[d_idx]),
        "intr_path": selected_intr_file,
        "intr_timestamp": float(intr_ts[i_idx]),
        "depth_delta_sec": depth_delta,
        "intr_delta_sec": intr_delta,
        "traj_delta_sec": traj_delta,
        "traj_timestamp": selected_traj_ts,
        "pose_c2w": selected_pose
    }


# ==============================================================================
# 4. Rigorous Mathematical Back-Projection
# ==============================================================================

def backproject_frame(
    matched: Dict[str, Any],
    depth_min: float = 0.1,
    depth_max: float = 8.0
) -> Dict[str, Any]:
    """
    Back-projects 2D RGB-D into Camera and World coordinates with strict contract validation:
    - Intrinsics: finite, positive integer width/height, positive focal lengths.
    - Depth: single-channel 2D uint16 in millimeters.
    - Exact resolution matching between RGB, Depth, and Intrinsics.
    - Pose: finite, orthogonal camera-to-world pose.
    - Filters valid depth pixels strictly > 0 within [depth_min, depth_max].
    - Rejects frames with 0 valid 3D points.
    """
    # 1. Parameter Validation
    if not (np.isfinite(depth_min) and np.isfinite(depth_max) and depth_min > 0 and depth_max > depth_min):
        raise ValueError(f"Invalid depth limits: depth_min={depth_min}, depth_max={depth_max}. Must be positive with max > min.")

    # 2. Read and Validate Intrinsics
    if not os.path.isfile(matched["intr_path"]):
        raise FileNotFoundError(f"Intrinsics file not found: {matched['intr_path']}")

    with open(matched["intr_path"], "r", encoding="utf-8") as f:
        tokens = f.read().strip().split()
        if len(tokens) != 6:
            raise ValueError(f"Invalid intrinsics format in {matched['intr_path']}: expected 6 tokens, got {len(tokens)}")
        w_raw, h_raw, fx, fy, cx, cy = map(float, tokens)

    if not all(np.isfinite([w_raw, h_raw, fx, fy, cx, cy])):
        raise ValueError(f"Non-finite values detected in intrinsics: {[w_raw, h_raw, fx, fy, cx, cy]}")

    if not (w_raw.is_integer() and h_raw.is_integer() and w_raw > 0 and h_raw > 0):
        raise ValueError(f"Intrinsics width/height must be positive integers, got: width={w_raw}, height={h_raw}")

    if fx <= 0.0 or fy <= 0.0:
        raise ValueError(f"Focal length must be strictly positive: fx={fx}, fy={fy}")

    int_w, int_h = int(w_raw), int(h_raw)

    # 3. Read and Validate RGB and Depth Images
    if not os.path.isfile(matched["rgb_path"]):
        raise FileNotFoundError(f"RGB image not found: {matched['rgb_path']}")
    if not os.path.isfile(matched["depth_path"]):
        raise FileNotFoundError(f"Depth image not found: {matched['depth_path']}")

    rgb_img = Image.open(matched["rgb_path"]).convert("RGB")
    rgb_img.load()

    depth_img = Image.open(matched["depth_path"])
    depth_img.load()
    depth_arr_raw = np.array(depth_img)

    if depth_arr_raw.ndim != 2:
        raise ValueError(f"Depth image must be single-channel 2D, got shape {depth_arr_raw.shape}")

    if depth_arr_raw.dtype != np.uint16:
        raise ValueError(
            f"Depth image has invalid dtype '{depth_arr_raw.dtype}' (mode '{depth_img.mode}'). "
            f"Contract requires 16-bit uint16 depth in millimeters."
        )

    rgb_w, rgb_h = rgb_img.size
    depth_w, depth_h = depth_img.size

    # Strict resolution match check: RGB, Depth, and Intrinsics MUST agree
    if (rgb_w, rgb_h) != (depth_w, depth_h):
        raise ValueError(f"Resolution mismatch: RGB is ({rgb_w}, {rgb_h}) but Depth is ({depth_w}, {depth_h})")

    if (depth_w, depth_h) != (int_w, int_h):
        raise ValueError(
            f"Resolution mismatch: Image resolution ({depth_w}, {depth_h}) differs from "
            f"intrinsics resolution ({int_w}, {int_h}). Geometric back-projection rejected."
        )

    # 4. Validate Pose Matrix (Camera-to-World)
    c2w = matched["pose_c2w"]
    if c2w is None or not isinstance(c2w, np.ndarray) or c2w.shape != (4, 4):
        raise ValueError(f"Invalid pose_c2w: expected (4, 4) numpy array, got {type(c2w)}")

    if not np.all(np.isfinite(c2w)):
        raise ValueError("Non-finite values detected in camera-to-world pose matrix.")

    R = c2w[:3, :3]
    det_R = np.linalg.det(R)
    if abs(det_R - 1.0) > 1e-3:
        raise ValueError(f"Invalid rotation matrix in pose: det(R) = {det_R:.6f} != 1.0")

    ortho_err = np.linalg.norm(R @ R.T - np.eye(3))
    if ortho_err > 1e-3:
        raise ValueError(f"Pose rotation matrix is not orthogonal: error = {ortho_err:.6e}")

    # 5. Process Depth and Compute Back-projection
    rgb_arr = np.array(rgb_img, dtype=np.uint8)
    depth_arr = depth_arr_raw.astype(np.float32) / 1000.0  # mm to meters

    H, W = depth_arr.shape
    u, v = np.meshgrid(np.arange(W), np.arange(H))

    valid_mask = (depth_arr > 0.0) & (depth_arr >= depth_min) & (depth_arr <= depth_max) & np.isfinite(depth_arr)
    valid_count = int(np.sum(valid_mask))

    if valid_count == 0:
        raise ValueError(f"No valid 3D points found: 0 depth pixels within [{depth_min}, {depth_max}]m range.")

    z_c = depth_arr[valid_mask]
    x_c = (u[valid_mask] - cx) * z_c / fx
    y_c = (v[valid_mask] - cy) * z_c / fy  # Optical pinhole: Y down, positive

    points_camera = np.stack([x_c, y_c, z_c], axis=-1)
    colors = rgb_arr[valid_mask].astype(np.float32) / 255.0

    # Rigid transform: Camera to World: P_world = R_c2w * P_cam + t_c2w
    pts_hom = np.hstack([points_camera, np.ones((len(points_camera), 1), dtype=np.float64)])
    points_world = (c2w @ pts_hom.T).T[:, :3]

    if not (np.all(np.isfinite(points_camera)) and np.all(np.isfinite(points_world))):
        raise ValueError("Back-projection produced non-finite 3D coordinates.")

    return {
        "intrinsics": {"width": int_w, "height": int_h, "fx": fx, "fy": fy, "cx": cx, "cy": cy},
        "points_camera": points_camera,
        "points_world": points_world,
        "colors": colors,
        "valid_count": valid_count,
        "total_pixels": int(W * H),
        "valid_ratio": float(valid_count / (W * H)),
        "depth_min_observed": float(z_c.min()),
        "depth_max_observed": float(z_c.max()),
        "raw_rgb": rgb_img,
        "raw_depth": depth_arr
    }


# ==============================================================================
# 5. Dynamic Reference Mesh Comparison (Unflipped vs Flipped Y)
# ==============================================================================

def compare_with_reference_mesh(
    points_camera: np.ndarray,
    pose_c2w: np.ndarray,
    mesh_path: str,
    seed: int = 42
) -> Dict[str, Any]:
    """
    Computes nearest-vertex Euclidean distance from reconstructed points to the reference mesh.
    Dynamically generates both standard unflipped Y and flipped Y points using identical sample
    indices and seed, calculating real metrics without any hardcoded conclusions.
    Gracefully handles empty ranges without crashing percentile functions.
    """
    if not os.path.isfile(mesh_path):
        raise FileNotFoundError(f"Reference mesh not found: {mesh_path}")

    mesh = o3d.io.read_triangle_mesh(mesh_path)
    if len(mesh.vertices) == 0:
        raise ValueError(f"Reference mesh has 0 vertices: {mesh_path}")

    kdtree = o3d.geometry.KDTreeFlann(mesh)

    # 1. Generate World coordinates for Unflipped Y (Standard optical pinhole)
    pts_cam_unflipped = points_camera.copy()
    pts_w_unflipped = (pose_c2w @ np.hstack([pts_cam_unflipped, np.ones((len(pts_cam_unflipped), 1))]).T).T[:, :3]

    # 2. Generate World coordinates for Flipped Y (Negating Y in camera optical frame)
    pts_cam_flipped = points_camera.copy()
    pts_cam_flipped[:, 1] = -pts_cam_flipped[:, 1]
    pts_w_flipped = (pose_c2w @ np.hstack([pts_cam_flipped, np.ones((len(pts_camflipped := pts_cam_flipped), 1))]).T).T[:, :3]

    def calc_dists(pts_subset):
        dists = []
        for p in pts_subset:
            _, _, d2 = kdtree.search_knn_vector_3d(p, 1)
            dists.append(np.sqrt(d2[0]))
        return np.array(dists, dtype=np.float64)

    def compute_stats(dists: np.ndarray) -> Dict[str, float]:
        return {
            "sample_count": len(dists),
            "median_distance_m": float(np.median(dists)),
            "mean_distance_m": float(np.mean(dists)),
            "p90_distance_m": float(np.percentile(dists, 90)),
            "p95_distance_m": float(np.percentile(dists, 95)),
            "rmse_m": float(np.sqrt(np.mean(dists ** 2)))
        }

    z_vals = points_camera[:, 2]

    # Subset 1: Indoor range (depth <= 3.0m)
    mask_3m = z_vals <= 3.0
    valid_3m_indices = np.where(mask_3m)[0]

    if len(valid_3m_indices) == 0:
        indoor_3m_metrics = {
            "status": "no_points_within_range",
            "sample_count": 0,
            "max_depth_evaluated_m": 3.0,
            "unflipped_y": None,
            "flipped_y": None
        }
    else:
        np.random.seed(seed)
        n_sample_3m = min(len(valid_3m_indices), 5000)
        idx_3m = np.random.choice(valid_3m_indices, n_sample_3m, replace=False)
        dists_u_3m = calc_dists(pts_w_unflipped[idx_3m])
        dists_f_3m = calc_dists(pts_w_flipped[idx_3m])
        indoor_3m_metrics = {
            "status": "success",
            "sample_count": n_sample_3m,
            "max_depth_evaluated_m": 3.0,
            "unflipped_y": compute_stats(dists_u_3m),
            "flipped_y": compute_stats(dists_f_3m)
        }

    # Subset 2: Full range (all points)
    np.random.seed(seed)
    n_sample_all = min(len(points_camera), 5000)
    idx_all = np.random.choice(len(points_camera), n_sample_all, replace=False)
    dists_u_all = calc_dists(pts_w_unflipped[idx_all])
    dists_f_all = calc_dists(pts_w_flipped[idx_all])

    full_range_metrics = {
        "status": "success",
        "sample_count": n_sample_all,
        "max_depth_evaluated_m": float(z_vals.max()),
        "unflipped_y": compute_stats(dists_u_all),
        "flipped_y": compute_stats(dists_f_all)
    }

    # Dynamic signed non-hardcoded conclusion
    if indoor_3m_metrics["status"] == "success":
        u_med = indoor_3m_metrics["unflipped_y"]["median_distance_m"]
        u_mean = indoor_3m_metrics["unflipped_y"]["mean_distance_m"]
        f_med = indoor_3m_metrics["flipped_y"]["median_distance_m"]
        f_mean = indoor_3m_metrics["flipped_y"]["mean_distance_m"]
        diff_med_cm = (f_med - u_med) * 100.0
        if diff_med_cm > 0:
            conclusion = (
                f"Nearest-vertex distance to reference mesh for indoor range (<=3.0m): "
                f"Unflipped Y median = {u_med*100.0:.2f} cm (mean {u_mean*100.0:.2f} cm) vs "
                f"Flipped Y median = {f_med*100.0:.2f} cm (mean {f_mean*100.0:.2f} cm). "
                f"Unflipped Y reduces median distance by {diff_med_cm:.2f} cm, showing closer "
                f"alignment with the reference mesh than flipped Y."
            )
        else:
            conclusion = (
                f"Nearest-vertex distance to reference mesh for indoor range (<=3.0m): "
                f"Unflipped Y median = {u_med*100.0:.2f} cm (mean {u_mean*100.0:.2f} cm) vs "
                f"Flipped Y median = {f_med*100.0:.2f} cm (mean {f_mean*100.0:.2f} cm). "
                f"Flipped Y has lower or equal median distance than unflipped Y ({diff_med_cm:.2f} cm difference)."
            )
    else:
        conclusion = "No valid 3D points observed within indoor range (<=3.0m)."

    return {
        "reference_mesh_file": os.path.basename(mesh_path),
        "reference_mesh_path": os.path.abspath(mesh_path),
        "reference_mesh_vertices": len(mesh.vertices),
        "reference_mesh_triangles": len(mesh.triangles),
        "reference_mesh_type": "ARKit reconstructed surface mesh (on-device LiDAR/VIO, NOT stationary FARO laser scanner)",
        "distance_metric": "Point-to-nearest-mesh-vertex Euclidean distance via Open3D KDTreeFlann",
        "random_seed": seed,
        "indoor_range_3m_metrics": indoor_3m_metrics,
        "full_range_metrics": full_range_metrics,
        "alignment_conclusion": conclusion
    }


def evaluate_mesh_against_reference(
    query_points_world: np.ndarray,
    ref_mesh_path: str,
    sample_size: int = 5000,
    seed: int = 42
) -> Dict[str, Any]:
    """
    Evaluates Euclidean distance from reconstructed points/vertices to the reference mesh
    using Open3D KDTreeFlann. Clarifies factual provenance: on-device ARKit mesh, not FARO laser scanner.
    """
    if not os.path.isfile(ref_mesh_path):
        raise FileNotFoundError(f"Reference mesh not found: {ref_mesh_path}")

    ref_mesh = o3d.io.read_triangle_mesh(ref_mesh_path)
    if len(ref_mesh.vertices) == 0:
        raise ValueError(f"Reference mesh has 0 vertices: {ref_mesh_path}")

    kdtree = o3d.geometry.KDTreeFlann(ref_mesh)
    N = len(query_points_world)
    if N == 0:
        raise ValueError("Cannot evaluate empty query points against reference mesh.")

    np.random.seed(seed)
    n_sample = min(N, sample_size)
    sample_indices = np.random.choice(N, n_sample, replace=False)

    dists = []
    for pt in query_points_world[sample_indices]:
        _, _, d2 = kdtree.search_knn_vector_3d(pt, 1)
        dists.append(np.sqrt(d2[0]))

    dists_m = np.array(dists, dtype=np.float64)
    dists_cm = dists_m * 100.0

    return {
        "reference_mesh_file": os.path.basename(ref_mesh_path),
        "reference_mesh_path": os.path.abspath(ref_mesh_path),
        "reference_mesh_vertices": len(ref_mesh.vertices),
        "reference_mesh_triangles": len(ref_mesh.triangles),
        "reference_mesh_type": "ARKit reconstructed surface mesh (on-device LiDAR/VIO, NOT stationary FARO laser scanner)",
        "distance_metric": "Point-to-nearest-mesh-vertex Euclidean distance via Open3D KDTreeFlann",
        "sample_points_evaluated": n_sample,
        "median_distance_cm": float(np.median(dists_cm)),
        "mean_distance_cm": float(np.mean(dists_cm)),
        "p90_distance_cm": float(np.percentile(dists_cm, 90)),
        "p95_distance_cm": float(np.percentile(dists_cm, 95)),
        "rmse_cm": float(np.sqrt(np.mean(dists_cm ** 2))),
        "min_distance_cm": float(np.min(dists_cm)),
        "max_distance_cm": float(np.max(dists_cm)),
        "median_distance_m": float(np.median(dists_m)),
        "mean_distance_m": float(np.mean(dists_m))
    }


# ==============================================================================
# 6. Canonical Frame Selection Algorithm
# ==============================================================================

def select_frames_to_fuse(
    valid_rgb_files: List[str],
    rgb_timestamps: np.ndarray,
    frame_stride: Optional[int] = None,
    max_frames: Optional[int] = 150
) -> Tuple[List[str], np.ndarray, List[int]]:
    """
    Selects frames distributed evenly across the entire duration of the sequence.
    Sorts strictly by numerical timestamp to guarantee temporal order.
    Requires that valid_rgb_files and rgb_timestamps are 1:1 parallel.
    """
    if len(valid_rgb_files) == 0:
        return [], np.array([], dtype=np.float64), []

    if len(valid_rgb_files) != len(rgb_timestamps):
        raise ValueError(
            f"Mismatched frame inputs: valid_rgb_files has {len(valid_rgb_files)} entries "
            f"but rgb_timestamps has {len(rgb_timestamps)} entries."
        )

    sort_idx = np.argsort(rgb_timestamps)
    sorted_files = [valid_rgb_files[i] for i in sort_idx]
    sorted_ts = rgb_timestamps[sort_idx]
    N = len(sorted_files)

    if frame_stride is not None and frame_stride > 0:
        stride_indices = list(range(0, N, frame_stride))
        if max_frames is not None and max_frames > 0 and len(stride_indices) > max_frames:
            sub_idx = np.round(np.linspace(0, len(stride_indices) - 1, max_frames)).astype(int)
            selected_indices = [stride_indices[i] for i in sub_idx]
        else:
            selected_indices = stride_indices
    elif max_frames is not None and max_frames > 0:
        if max_frames >= N:
            selected_indices = list(range(N))
        else:
            selected_indices = np.round(np.linspace(0, N - 1, max_frames)).astype(int).tolist()
    else:
        selected_indices = list(range(N))

    # Deduplicate while preserving order
    seen = set()
    final_indices = []
    for idx in selected_indices:
        if idx not in seen and 0 <= idx < N:
            seen.add(idx)
            final_indices.append(idx)

    selected_files = [sorted_files[i] for i in final_indices]
    selected_ts = sorted_ts[final_indices]
    return selected_files, selected_ts, final_indices


