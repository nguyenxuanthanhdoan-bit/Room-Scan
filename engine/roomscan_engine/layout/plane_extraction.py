"""
Plane extraction and structural classification (floor, ceiling, walls, rejected furniture)
using deterministic seeded RANSAC, SVD refinement, and spatial clustering.
"""

import math
from typing import Any, Dict, List, Optional, Tuple
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from roomscan_engine.layout.geometry_utils import (
    convex_hull_2d,
    fit_plane_svd,
    normalize_plane,
    occupied_grid_area_2d,
)


def _ransac_best_plane_vectorized(
    pts: np.ndarray,
    rng: np.random.Generator,
    distance_thresh: float = 0.04,
    num_iterations: int = 800,
) -> Tuple[Optional[np.ndarray], np.ndarray]:
    """
    Deterministic vectorized RANSAC plane fitting on Nx3 points.
    Returns (plane_eq_4, boolean_inlier_mask).
    """
    n_pts = len(pts)
    if n_pts < 3:
        return None, np.zeros(n_pts, dtype=bool)

    best_count = 0
    best_mask = np.zeros(n_pts, dtype=bool)
    best_plane: Optional[np.ndarray] = None

    # Local-neighborhood triplet sampling via cKDTree dramatically improves hit rate
    # on small/distant walls inside large multi-room point clouds.
    k_nn = min(64, n_pts)
    tree = cKDTree(pts) if k_nn >= 4 else None

    batch_size = min(num_iterations, 250)
    remaining_iters = num_iterations
    while remaining_iters > 0:
        cur_batch = min(batch_size, remaining_iters)
        remaining_iters -= cur_batch
        i0 = rng.integers(0, n_pts, size=cur_batch)
        if tree is not None:
            _, nn_idx = tree.query(pts[i0], k=k_nn)
            c1 = rng.integers(1, k_nn, size=cur_batch)
            c2 = rng.integers(1, k_nn, size=cur_batch)
            i1 = nn_idx[np.arange(cur_batch), c1]
            i2 = nn_idx[np.arange(cur_batch), c2]
        else:
            i1 = rng.integers(0, n_pts, size=cur_batch)
            i2 = rng.integers(0, n_pts, size=cur_batch)

        p0 = pts[i0]
        p1 = pts[i1]
        p2 = pts[i2]
        normals = np.cross(p1 - p0, p2 - p0)
        norms = np.linalg.norm(normals, axis=1)
        valid = norms > 1e-6
        if not np.any(valid):
            continue
        normals = normals[valid] / norms[valid, None]
        p0_v = p0[valid]
        ds = -np.sum(normals * p0_v, axis=1)

        # Evaluate distances: (K, 3) @ (3, N) + (K, 1)
        # To keep memory bounded on large clouds, subsample scoring if n_pts > 40000
        if n_pts > 40000:
            score_idx = rng.choice(n_pts, size=25000, replace=False)
            eval_pts = pts[score_idx]
        else:
            eval_pts = pts

        dists = np.abs(normals @ eval_pts.T + ds[:, None])
        counts = np.sum(dists <= distance_thresh, axis=1)
        top_i = int(np.argmax(counts))
        top_count = int(counts[top_i])
        if top_count > best_count:
            # Verify on full cloud
            n_cand = normals[top_i]
            d_cand = float(ds[top_i])
            full_mask = np.abs(pts @ n_cand + d_cand) <= distance_thresh
            full_count = int(np.sum(full_mask))
            if full_count > best_count:
                best_count = full_count
                best_mask = full_mask
                best_plane = np.array([n_cand[0], n_cand[1], n_cand[2], d_cand], dtype=np.float64)

    if best_plane is None or best_count < 3:
        return None, np.zeros(n_pts, dtype=bool)

    # SVD refinement + second inlier pass
    refined_plane, _ = fit_plane_svd(pts[best_mask])
    refined_mask = np.abs(pts @ refined_plane[:3] + refined_plane[3]) <= distance_thresh
    if int(np.sum(refined_mask)) >= 3:
        refined_plane, _ = fit_plane_svd(pts[refined_mask])
        refined_mask = np.abs(pts @ refined_plane[:3] + refined_plane[3]) <= distance_thresh
    return refined_plane, refined_mask


def extract_candidate_planes(
    points: np.ndarray,
    seed: int = 42,
    distance_thresh: float = 0.04,
    num_iterations: int = 1200,
    min_plane_points: int = 250,
    max_planes: int = 60,
    cluster_eps: float = 0.28,
    min_cluster_points: int = 120,
) -> Tuple[List[Dict[str, Any]], np.ndarray]:
    """
    Iteratively extracts planar patches via deterministic RANSAC + DBSCAN spatial clustering.
    Returns (list of candidate plane dicts with inlier indices/points, remaining_unassigned_points).
    """
    rng = np.random.default_rng(seed)
    work_pts = points.copy()
    work_orig_idx = np.arange(len(points), dtype=np.int64)
    candidates: List[Dict[str, Any]] = []
    cand_counter = 0

    for _ in range(max_planes):
        if len(work_pts) < min_plane_points:
            break

        plane_eq, inlier_mask = _ransac_best_plane_vectorized(
            work_pts, rng=rng, distance_thresh=distance_thresh, num_iterations=num_iterations
        )
        n_inliers = int(np.sum(inlier_mask))
        if plane_eq is None or n_inliers < min_plane_points:
            break

        inlier_pts = work_pts[inlier_mask]
        inlier_local_indices = np.where(inlier_mask)[0]

        # Split disconnected spatial regions via density-tolerant DBSCAN
        pcd_in = o3d.geometry.PointCloud()
        pcd_in.points = o3d.utility.Vector3dVector(inlier_pts)
        dbscan_min_pts = max(4, min(10, len(inlier_pts) // 30))
        labels = np.asarray(pcd_in.cluster_dbscan(eps=cluster_eps, min_points=dbscan_min_pts))

        consumed_local_indices = []
        unique_labels = [lbl for lbl in np.unique(labels) if lbl >= 0]

        if not unique_labels:
            # Fallback if DBSCAN considers all noise (e.g. very sparse synthetic cloud)
            unique_labels = [-999]

        for lbl in unique_labels:
            if lbl == -999:
                c_mask = np.ones(len(inlier_pts), dtype=bool)
            else:
                c_mask = labels == lbl

            c_pts = inlier_pts[c_mask]
            if len(c_pts) < min_cluster_points:
                continue

            c_plane, c_rmse = fit_plane_svd(c_pts)
            a, b, c, d = normalize_plane(float(c_plane[0]), float(c_plane[1]), float(c_plane[2]), float(c_plane[3]))
            cand_counter += 1
            c_orig_idx = work_orig_idx[inlier_local_indices[c_mask]]
            consumed_local_indices.append(inlier_local_indices[c_mask])

            candidates.append({
                "candidate_id": f"cand_{cand_counter:03d}",
                "plane_equation": [a, b, c, d],
                "normal": [a, b, c],
                "centroid": [float(v) for v in c_pts.mean(axis=0)],
                "support_points": int(len(c_pts)),
                "residual_rmse_m": float(c_rmse),
                "points": c_pts,
                "point_indices": c_orig_idx,
            })

        if not consumed_local_indices:
            # Avoid infinite loop: remove all inliers if none formed a valid cluster
            keep_mask = ~inlier_mask
        else:
            consumed_all = np.concatenate(consumed_local_indices)
            keep_mask = np.ones(len(work_pts), dtype=bool)
            keep_mask[consumed_all] = False

        work_pts = work_pts[keep_mask]
        work_orig_idx = work_orig_idx[keep_mask]

    return candidates, work_pts


def _horizontal_metrics(pts: np.ndarray, plane_eq: List[float], cell_size: float = 0.14) -> Dict[str, Any]:
    area = occupied_grid_area_2d(pts[:, 0], pts[:, 1], cell_size=cell_size)
    z_med = float(np.median(pts[:, 2]))
    a, b, c, d = plane_eq
    if c < 0:
        a, b, c, d = -a, -b, -c, -d
    return {
        "plane_equation": [float(a), float(b), float(c), float(d)],
        "normal": [float(a), float(b), float(c)],
        "z_med": z_med,
        "area_m2": float(area),
    }


def _vertical_metrics(pts: np.ndarray, plane_eq: List[float], cell_size: float = 0.14) -> Dict[str, Any]:
    a, b, c, d = plane_eq
    n_xy_raw = np.array([a, b], dtype=np.float64)
    n_xy_norm = float(np.linalg.norm(n_xy_raw))
    if n_xy_norm < 1e-6:
        raise ValueError("Non-vertical plane passed to vertical metrics.")
    n_xy = n_xy_raw / n_xy_norm
    # Re-project 2D line offset against centroid to eliminate tiny nz tilt distortion at floor z
    centroid = pts.mean(axis=0)
    d_2d = float(-np.dot(n_xy, centroid[:2]))

    t_xy = np.array([n_xy[1], -n_xy[0]], dtype=np.float64)
    s_vals = pts[:, :2] @ t_xy
    z_vals = pts[:, 2]

    if len(pts) >= 20:
        s_min = float(np.percentile(s_vals, 1.0))
        s_max = float(np.percentile(s_vals, 99.0))
        z_min = float(np.percentile(z_vals, 1.0))
        z_max = float(np.percentile(z_vals, 99.0))
    else:
        s_min = float(np.min(s_vals))
        s_max = float(np.max(s_vals))
        z_min = float(np.min(z_vals))
        z_max = float(np.max(z_vals))

    length_m = max(0.0, s_max - s_min)
    height_span_m = max(0.0, z_max - z_min)
    area_m2 = occupied_grid_area_2d(s_vals, z_vals, cell_size=cell_size)

    # Representative 2D segment endpoints projected onto the 2D wall line
    line_pt0 = -d_2d * n_xy
    # Vector along line: line_pt0 + s * t_xy; check projection offset of line_pt0
    # Strictly, for any point p on line: p = (-d_2d * n_xy) + (p · t_xy) * t_xy
    seg_start = (-d_2d * n_xy) + s_min * t_xy
    seg_end = (-d_2d * n_xy) + s_max * t_xy

    return {
        "n_xy": n_xy,
        "d_2d": d_2d,
        "t_xy": t_xy,
        "s_min": s_min,
        "s_max": s_max,
        "z_min": z_min,
        "z_max": z_max,
        "length_m": float(length_m),
        "height_span_m": float(height_span_m),
        "area_m2": float(area_m2),
        "seg_start_xy": seg_start,
        "seg_end_xy": seg_end,
    }


def _horizontal_boundary_context(
    points: np.ndarray, plane: np.ndarray, walls: List[Dict[str, Any]],
    side: str, tolerance_m: float = 0.25, contact_xy_m: float = 0.35,
) -> Dict[str, Any]:
    """Require boundary contacts and reject walls continuing past a putative floor/roof.

    Tests signed distances to the fitted surface, so translation, yaw and small
    floor tilt do not change the decision. Insufficient context stays unknown.
    """
    plane = plane.copy()
    if plane[2] < 0:
        plane *= -1
    tree = cKDTree(points[:, :2])
    contacts, contradictions = [], []
    for wall in walls:
        pts = wall["points"]
        signed = pts @ plane[:3] + plane[3]
        inward = signed if side == "floor" else -signed
        # A meaningful portion of a structural vertical patch lies beyond the
        # proposed boundary: a tabletop/cabinet top is not that room boundary.
        if np.count_nonzero(inward < -tolerance_m) >= max(20, int(0.10 * len(pts))):
            contradictions.append(wall["candidate_id"])
        near = pts[np.abs(signed) <= tolerance_m]
        if len(near) >= 10 and np.percentile(inward, 90) >= 0.5:
            distances, _ = tree.query(near[:, :2], k=1)
            if np.count_nonzero(distances <= contact_xy_m) >= 10:
                contacts.append(wall)

    # Repeated fragments on a single wall are not independent boundary contacts.
    def has_distinct_directions(items):
        return any(
            abs(float(np.dot(a["n_xy"], b["n_xy"]))) < math.cos(math.radians(15))
            for i, a in enumerate(items) for b in items[i + 1:]
        )

    contradicted = [w for w in walls if w["candidate_id"] in contradictions]
    conflict = has_distinct_directions(contradicted)
    enough_contacts = has_distinct_directions(contacts)
    reason = (
        f"structural_walls_continue_beyond_proposed_{side}_likely_furniture"
        if conflict else
        f"insufficient_independent_wall_contacts_for_{side}" if not enough_contacts else None
    )
    return {
        "accepted": not conflict and enough_contacts,
        "reason": reason,
        "contact_candidate_ids": [w["candidate_id"] for w in contacts],
        "contradicting_candidate_ids": contradictions,
        "boundary_tolerance_m": tolerance_m,
        "contact_xy_tolerance_m": contact_xy_m,
        "minimum_independent_directions": 2,
        "minimum_direction_separation_deg": 15.0,
        "minimum_contact_points": 10,
        "minimum_inward_wall_extent_m": 0.5,
        "minimum_contradicting_points": 20,
        "minimum_contradicting_fraction": 0.10,
    }


def classify_and_filter_planes(
    candidates: List[Dict[str, Any]],
    total_roi_points: int,
    max_tilt_deg: float = 12.0,
    min_floor_area_m2: float = 1.2,
    min_floor_points: int = 250,
    floor_merge_dz_m: float = 0.14,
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
) -> Dict[str, Any]:
    """
    Classifies extracted planar patches into floor, ceiling, merged walls, and rejected candidates
    (tabletops, beds, cabinets, low aprons, oblique surfaces).
    """
    cos_horiz = math.cos(math.radians(max_tilt_deg))
    sin_vert = math.sin(math.radians(max_tilt_deg))

    horiz_candidates: List[Dict[str, Any]] = []
    vert_candidates: List[Dict[str, Any]] = []
    rejected: List[Dict[str, Any]] = []

    for c in candidates:
        nz = abs(c["normal"][2])
        if nz >= cos_horiz:
            hm = _horizontal_metrics(c["points"], c["plane_equation"])
            c_copy = dict(c)
            c_copy.update(hm)
            horiz_candidates.append(c_copy)
        elif nz <= sin_vert:
            vm = _vertical_metrics(c["points"], c["plane_equation"])
            c_copy = dict(c)
            c_copy.update(vm)
            vert_candidates.append(c_copy)
        else:
            rejected.append({
                "candidate_id": c["candidate_id"],
                "plane_equation": c["plane_equation"],
                "normal": c["normal"],
                "centroid": c["centroid"],
                "support_points": c["support_points"],
                "residual_rmse_m": c["residual_rmse_m"],
                "area_approx_m2": None,
                "classification_guess": "oblique",
                "rejected_reason": f"oblique_surface_tilt_exceeds_{max_tilt_deg:.0f}_deg",
            })

    # Establish geometric context before selecting horizontal surfaces. These are
    # candidates, not yet accepted room walls; do not depend on a guessed floor.
    context_walls = [v for v in vert_candidates
                     if v["support_points"] >= min_wall_points
                     and v["height_span_m"] >= min_wall_height_m
                     and v["length_m"] >= min_wall_length_m
                     and v["area_m2"] >= min_wall_area_m2]
    horizontal_rejections: Dict[str, str] = {}

    def supported_horizontal_group(options, side):
        checked = set()
        last_context = None
        for seed in options:
            if seed["candidate_id"] in checked:
                continue
            group = [h for h in options if abs(h["z_med"] - seed["z_med"]) <= floor_merge_dz_m]
            checked.update(h["candidate_id"] for h in group)
            pts = np.vstack([h["points"] for h in group])
            plane, _ = fit_plane_svd(pts)
            context = _horizontal_boundary_context(pts, plane, context_walls, side)
            last_context = context
            if context["accepted"]:
                return group, context
            for h in group:
                horizontal_rejections[h["candidate_id"]] = context["reason"]
        return [], last_context

    # -------------------------------------------------------------------------
    # 1. Floor selection (lowest qualifying structural horizontal plane)
    # -------------------------------------------------------------------------
    valid_floor_cands = [
        h for h in horiz_candidates
        if h["area_m2"] >= min_floor_area_m2 and h["support_points"] >= min_floor_points
    ]
    valid_floor_cands.sort(key=lambda h: h["z_med"])

    floor_obj: Dict[str, Any]
    floor_z: Optional[float] = None
    floor_point_indices = np.empty(0, dtype=np.int64)
    used_horiz_ids = set()

    merged_floor_cands, floor_context = supported_horizontal_group(valid_floor_cands, "floor")
    if merged_floor_cands:
        floor_pts = np.vstack([h["points"] for h in merged_floor_cands])
        floor_point_indices = np.concatenate([h["point_indices"] for h in merged_floor_cands])
        for h in merged_floor_cands:
            used_horiz_ids.add(h["candidate_id"])

        f_plane, f_rmse = fit_plane_svd(floor_pts)
        fa, fb, fc, fd = normalize_plane(float(f_plane[0]), float(f_plane[1]), float(f_plane[2]), float(f_plane[3]))
        if fc < 0:
            fa, fb, fc, fd = -fa, -fb, -fc, -fd
        floor_z = float(np.median(floor_pts[:, 2]))
        floor_area = occupied_grid_area_2d(floor_pts[:, 0], floor_pts[:, 1], cell_size=0.14)
        floor_obj = {
            "status": "observed",
            "plane_equation": [fa, fb, fc, fd],
            "normal": [fa, fb, fc],
            "elevation_z_m": floor_z,
            "support_points": int(len(floor_pts)),
            "residual_rmse_m": float(f_rmse),
            "coverage_ratio": float(min(1.0, len(floor_pts) / max(1, total_roi_points))),
            "area_observed_m2": float(floor_area),
            "observed_polygon_xy": convex_hull_2d(floor_pts[:, :2]),
            "rejection_notes": None,
            "boundary_context": floor_context,
        }
    else:
        floor_obj = {
            "status": "unknown",
            "plane_equation": None,
            "normal": None,
            "elevation_z_m": None,
            "support_points": 0,
            "residual_rmse_m": None,
            "coverage_ratio": None,
            "observed_polygon_xy": None,
            "rejection_notes": "No horizontal surface satisfied floor area/support and independent wall boundary context.",
            "boundary_context": floor_context,
        }

    # -------------------------------------------------------------------------
    # 2. Ceiling selection (highest qualifying horizontal plane >= floor_z + min_ceiling_height_m)
    # -------------------------------------------------------------------------
    ceiling_obj: Dict[str, Any]
    ceiling_point_indices = np.empty(0, dtype=np.int64)
    ceiling_z: Optional[float] = None

    remaining_horiz = [h for h in horiz_candidates if h["candidate_id"] not in used_horiz_ids]
    valid_ceiling_cands = []
    for h in remaining_horiz:
        above_floor = (floor_z is not None and h["z_med"] >= floor_z + min_ceiling_height_m)
        if above_floor and h["area_m2"] >= min_ceiling_area_m2 and h["support_points"] >= min_ceiling_points:
            valid_ceiling_cands.append(h)

    valid_ceiling_cands.sort(key=lambda h: h["z_med"], reverse=True)
    merged_ceil_cands, ceiling_context = supported_horizontal_group(valid_ceiling_cands, "ceiling")
    if merged_ceil_cands:
        ceil_pts = np.vstack([h["points"] for h in merged_ceil_cands])
        ceiling_point_indices = np.concatenate([h["point_indices"] for h in merged_ceil_cands])
        for h in merged_ceil_cands:
            used_horiz_ids.add(h["candidate_id"])

        c_plane, c_rmse = fit_plane_svd(ceil_pts)
        ca, cb, cc, cd = normalize_plane(float(c_plane[0]), float(c_plane[1]), float(c_plane[2]), float(c_plane[3]))
        if cc < 0:
            ca, cb, cc, cd = -ca, -cb, -cc, -cd
        ceiling_z = float(np.median(ceil_pts[:, 2]))
        ceil_area = occupied_grid_area_2d(ceil_pts[:, 0], ceil_pts[:, 1], cell_size=0.14)
        ceiling_obj = {
            "status": "observed",
            "plane_equation": [ca, cb, cc, cd],
            "normal": [ca, cb, cc],
            "elevation_z_m": ceiling_z,
            "support_points": int(len(ceil_pts)),
            "residual_rmse_m": float(c_rmse),
            "coverage_ratio": float(min(1.0, len(ceil_pts) / max(1, total_roi_points))),
            "area_observed_m2": float(ceil_area),
            "observed_polygon_xy": convex_hull_2d(ceil_pts[:, :2]),
            "rejection_notes": None,
            "boundary_context": ceiling_context,
        }
    else:
        ceiling_obj = {
            "status": "unknown",
            "plane_equation": None,
            "normal": None,
            "elevation_z_m": None,
            "support_points": 0,
            "residual_rmse_m": None,
            "coverage_ratio": None,
            "observed_polygon_xy": None,
            "rejection_notes": (
                "No horizontal surface observed above floor + "
                f"{min_ceiling_height_m:.2f}m satisfying minimum ceiling area/support."
                " Independent wall boundary context is also required."
            ),
            "boundary_context": ceiling_context,
        }

    # Log all unused horizontal planes as rejected candidates (tables, beds, counters, noise)
    for h in horiz_candidates:
        if h["candidate_id"] in used_horiz_ids:
            continue
        if h["candidate_id"] in horizontal_rejections:
            reason = horizontal_rejections[h["candidate_id"]]
        elif h["area_m2"] < min_floor_area_m2 or h["support_points"] < min_floor_points:
            reason = "horizontal_patch_insufficient_area_or_support"
        elif floor_z is not None and (floor_z + 0.16) < h["z_med"] < (floor_z + min_ceiling_height_m):
            reason = "elevated_horizontal_surface_likely_furniture_table_bed_or_counter"
        else:
            reason = "secondary_horizontal_surface_not_selected_as_primary_floor_or_ceiling"

        rejected.append({
            "candidate_id": h["candidate_id"],
            "plane_equation": h["plane_equation"],
            "normal": h["normal"],
            "centroid": h["centroid"],
            "support_points": h["support_points"],
            "residual_rmse_m": h["residual_rmse_m"],
            "area_approx_m2": round(float(h["area_m2"]), 4),
            "classification_guess": "horizontal_furniture_or_secondary",
            "rejected_reason": reason,
        })

    # -------------------------------------------------------------------------
    # 3. Vertical Wall Filtering & Coplanar Merging
    # -------------------------------------------------------------------------
    scene_max_z = max([float(np.max(c["points"][:, 2])) for c in candidates], default=0.0)
    enforce_top_above_floor = (
        floor_z is not None and (scene_max_z - floor_z) >= (min_wall_top_above_floor_m + 0.15)
    )

    accepted_vert: List[Dict[str, Any]] = []
    for v in vert_candidates:
        if v["support_points"] < min_wall_points:
            rejected.append({
                "candidate_id": v["candidate_id"],
                "plane_equation": v["plane_equation"],
                "normal": v["normal"],
                "centroid": v["centroid"],
                "support_points": v["support_points"],
                "residual_rmse_m": v["residual_rmse_m"],
                "area_approx_m2": round(float(v["area_m2"]), 4),
                "classification_guess": "vertical_patch_low_support",
                "rejected_reason": f"support_points_below_{min_wall_points}",
            })
            continue

        if v["height_span_m"] < min_wall_height_m or v["length_m"] < min_wall_length_m or v["area_m2"] < min_wall_area_m2:
            rejected.append({
                "candidate_id": v["candidate_id"],
                "plane_equation": v["plane_equation"],
                "normal": v["normal"],
                "centroid": v["centroid"],
                "support_points": v["support_points"],
                "residual_rmse_m": v["residual_rmse_m"],
                "area_approx_m2": round(float(v["area_m2"]), 4),
                "classification_guess": "vertical_furniture_or_fragment",
                "rejected_reason": "insufficient_wall_height_length_or_area_likely_furniture",
            })
            continue

        if enforce_top_above_floor and floor_z is not None and v["z_max"] < (floor_z + min_wall_top_above_floor_m):
            rejected.append({
                "candidate_id": v["candidate_id"],
                "plane_equation": v["plane_equation"],
                "normal": v["normal"],
                "centroid": v["centroid"],
                "support_points": v["support_points"],
                "residual_rmse_m": v["residual_rmse_m"],
                "area_approx_m2": round(float(v["area_m2"]), 4),
                "classification_guess": "low_vertical_furniture_panel",
                "rejected_reason": "top_elevation_too_low_above_floor_likely_furniture_side",
            })
            continue

        if floor_z is not None and ceiling_z is not None:
            if v["z_min"] > (floor_z + 0.50) and v["z_max"] < (ceiling_z - 0.30):
                rejected.append({
                    "candidate_id": v["candidate_id"],
                    "plane_equation": v["plane_equation"],
                    "normal": v["normal"],
                    "centroid": v["centroid"],
                    "support_points": v["support_points"],
                    "residual_rmse_m": v["residual_rmse_m"],
                    "area_approx_m2": round(float(v["area_m2"]), 4),
                    "classification_guess": "floating_vertical_object",
                    "rejected_reason": "floating_vertical_patch_touches_neither_floor_nor_ceiling",
                })
                continue

        accepted_vert.append(v)

    # Merge coplanar collinear wall segments (e.g. wall split by doorway/window)
    cos_merge = math.cos(math.radians(wall_merge_angle_deg))
    merged_groups: List[List[Dict[str, Any]]] = []
    for v in sorted(accepted_vert, key=lambda x: x["support_points"], reverse=True):
        placed = False
        for grp in merged_groups:
            rep = grp[0]
            dot_xy = float(np.dot(v["n_xy"], rep["n_xy"]))
            if abs(dot_xy) < cos_merge:
                continue
            sign = 1.0 if dot_xy >= 0 else -1.0
            d_diff = abs(sign * v["d_2d"] - rep["d_2d"])
            if d_diff > wall_merge_offset_m:
                continue
            # Check gap along shared tangent axis
            pts_v_s = v["points"][:, :2] @ rep["t_xy"]
            pts_grp_s = np.vstack([g["points"] for g in grp])[:, :2] @ rep["t_xy"]
            v_smin, v_smax = float(np.min(pts_v_s)), float(np.max(pts_v_s))
            g_smin, g_smax = float(np.min(pts_grp_s)), float(np.max(pts_grp_s))
            gap = max(0.0, max(v_smin, g_smin) - min(v_smax, g_smax))
            if gap <= wall_merge_gap_m:
                grp.append(v)
                placed = True
                break
        if not placed:
            merged_groups.append([v])

    walls: List[Dict[str, Any]] = []
    for w_idx, grp in enumerate(merged_groups):
        w_pts = np.vstack([g["points"] for g in grp])
        w_indices = np.concatenate([g["point_indices"] for g in grp])
        w_plane, w_rmse = fit_plane_svd(w_pts)
        wa, wb, wc, wd = normalize_plane(float(w_plane[0]), float(w_plane[1]), float(w_plane[2]), float(w_plane[3]))
        vm = _vertical_metrics(w_pts, [wa, wb, wc, wd])

        walls.append({
            "wall_id": f"wall_{w_idx:02d}",
            "plane_equation": [wa, wb, wc, wd],
            "normal_3d": [wa, wb, wc],
            "normal_xy": [float(vm["n_xy"][0]), float(vm["n_xy"][1])],
            "d_2d": float(vm["d_2d"]),
            "support_points": int(len(w_pts)),
            "residual_rmse_m": float(w_rmse),
            "z_min_m": float(vm["z_min"]),
            "z_max_m": float(vm["z_max"]),
            "height_span_m": float(vm["height_span_m"]),
            "observed_length_m": float(vm["length_m"]),
            "area_approx_m2": float(vm["area_m2"]),
            "observed_segment_xy": [
                [float(vm["seg_start_xy"][0]), float(vm["seg_start_xy"][1])],
                [float(vm["seg_end_xy"][0]), float(vm["seg_end_xy"][1])],
            ],
            "points": w_pts,
            "point_indices": w_indices,
            "merged_candidate_ids": [g["candidate_id"] for g in grp],
        })

    return {
        "floor": floor_obj,
        "floor_point_indices": floor_point_indices,
        "ceiling": ceiling_obj,
        "ceiling_point_indices": ceiling_point_indices,
        "walls": walls,
        "rejected_candidates": rejected,
    }
