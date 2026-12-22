"""Geometry-based reflection detection and filtering for 3D room reconstruction.

Two-stage pipeline (works identically for RGB-D LiDAR and predicted RGB+Pose):
  Stage A (pre-TSDF): Extracts vertical wall planes, detects behind-wall depth
    regions with planar reflection symmetry (geometry + color + operator envelope)
    and zero camera traversal, and masks out only pixels whose viewing rays pass
    through the confirmed 2D mirror aperture and land behind the mirror plane.
  Stage B (post-TSDF): Clusters connected mesh components, checks camera
    reachability, planar mirror symmetry, and unreachable stray criteria, and
    removes only high-confidence phantom geometry (never keeping only largest).
"""
from __future__ import annotations

from typing import Any, Callable, Sequence
import cv2
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def _extract_wall_planes(
    pts_w: np.ndarray,
    cam_centers: np.ndarray,
    max_planes: int = 12,
) -> list[dict[str, Any]]:
    if len(pts_w) < 300:
        return []
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts_w))
    pcd = pcd.voxel_down_sample(0.05)
    if len(pcd.points) < 200:
        return []
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.16, max_nn=30))
    normals = np.asarray(pcd.normals)
    all_pts = np.asarray(pcd.points)
    vert_mask = np.abs(normals[:, 2]) < 0.28
    rem_pts = all_pts[vert_mask]
    if len(rem_pts) < 150:
        return []

    planes: list[dict[str, Any]] = []
    med_cam = np.median(cam_centers, axis=0)
    work_pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(rem_pts))

    for _ in range(max_planes):
        if len(work_pcd.points) < 150:
            break
        model, inliers = work_pcd.segment_plane(
            distance_threshold=0.04, ransac_n=3, num_iterations=350
        )
        if len(inliers) < 150:
            break
        a, b, c, _d = [float(v) for v in model]
        work_pts = np.asarray(work_pcd.points)
        inlier_pts = work_pts[inliers]
        work_pcd = work_pcd.select_by_index(inliers, invert=True)

        if abs(c) > 0.18:
            continue
        n_xy = np.array([a, b, 0.0], dtype=np.float64)
        norm_xy = float(np.linalg.norm(n_xy))
        if norm_xy < 1e-6:
            continue
        n_xy /= norm_xy
        d_val = -float(np.median(inlier_pts @ n_xy))
        if float(med_cam @ n_xy + d_val) < 0.0:
            n_xy = -n_xy
            d_val = -d_val

        # Deduplicate near-collinear planes with same orientation
        if any(
            float(p["normal"] @ n_xy) > 0.96 and abs(p["d"] - d_val) < 0.25
            for p in planes
        ):
            continue

        u_axis = np.array([-n_xy[1], n_xy[0], 0.0], dtype=np.float64)
        v_axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        u_vals = inlier_pts @ u_axis
        v_vals = inlier_pts @ v_axis
        planes.append(
            {
                "plane_id": f"plane_{len(planes):02d}",
                "normal": n_xy,
                "d": d_val,
                "u_axis": u_axis,
                "v_axis": v_axis,
                "u_min": float(np.percentile(u_vals, 1)),
                "u_max": float(np.percentile(u_vals, 99)),
                "v_min": float(np.percentile(v_vals, 1)),
                "v_max": float(np.percentile(v_vals, 99)),
                "inliers": len(inliers),
            }
        )
    return planes


def _evaluate_planar_reflection(
    behind_pts: np.ndarray,
    behind_cols: np.ndarray | None,
    front_tree: cKDTree,
    front_cols: np.ndarray | None,
    plane: dict[str, Any],
    cam_centers: np.ndarray,
    floor_z: float,
    tol_geo: float,
) -> dict[str, Any]:
    n = plane["normal"]
    d = plane["d"]
    sd = behind_pts @ n + d
    refl = behind_pts - 2.0 * sd[:, None] * n[None, :]

    dists, idx = front_tree.query(refl, workers=-1)
    scene_match = dists < tol_geo
    if behind_cols is not None and front_cols is not None and len(front_cols) > 0:
        col_diff = np.linalg.norm(behind_cols - front_cols[idx], axis=1)
        scene_match &= col_diff < 0.36

    # Check reflection of operator / iPad moving near camera trajectory
    d_cam_xy = np.linalg.norm(
        refl[:, None, :2] - cam_centers[None, :, :2], axis=2
    ).min(axis=1)
    z_ok = (refl[:, 2] >= floor_z - 0.10) & (refl[:, 2] <= float(cam_centers[:, 2].max()) + 0.35)
    operator_match = (d_cam_xy < 0.45) & z_ok

    combined = scene_match | operator_match
    return {
        "scene_match": scene_match,
        "operator_match": operator_match,
        "combined_match": combined,
        "scene_ratio": float(scene_match.mean()) if len(behind_pts) else 0.0,
        "operator_ratio": float(operator_match.mean()) if len(behind_pts) else 0.0,
        "combined_ratio": float(combined.mean()) if len(behind_pts) else 0.0,
        "median_behind_m": float(np.median(np.abs(sd))) if len(behind_pts) else 0.0,
    }


def _camera_crossed_behind(
    behind_pts: np.ndarray,
    plane: dict[str, Any],
    cam_centers: np.ndarray,
) -> bool:
    n = plane["normal"]
    d = plane["d"]
    cam_sd = cam_centers @ n + d
    neg_cams = cam_centers[cam_sd < -0.25]
    if len(neg_cams) == 0:
        return False
    bmin = behind_pts[:, :2].min(axis=0) - 0.80
    bmax = behind_pts[:, :2].max(axis=0) + 0.80
    in_xy = (
        (neg_cams[:, 0] >= bmin[0])
        & (neg_cams[:, 0] <= bmax[0])
        & (neg_cams[:, 1] >= bmin[1])
        & (neg_cams[:, 1] <= bmax[1])
    )
    return bool(in_xy.any())


def detect_and_filter_reflections_pre_tsdf(
    frames: Sequence[dict[str, Any]],
    depth_loader: Callable[[int, dict[str, Any]], np.ndarray],
    rgb_loader: Callable[[int, dict[str, Any]], np.ndarray | None] | None = None,
    depth_min: float = 0.1,
    depth_max: float = 5.0,
    is_predicted_depth: bool = False,
) -> tuple[list[np.ndarray], dict[str, Any]]:
    """Detect mirror planes and mask behind-mirror ray pixels in-memory.

    Returns:
        filtered_depths: list of float32 depth arrays (in meters; masked pixels set to 0.0).
        report: diagnostic report dict (contains confirmed mirror planes, counts, warnings).
    """
    n_frames = len(frames)
    depths_raw: list[np.ndarray] = []
    cam_centers = np.zeros((n_frames, 3), dtype=np.float64)

    sub_pts: list[np.ndarray] = []
    sub_cols: list[np.ndarray] = []
    sub_cam: list[np.ndarray] = []
    sub_fidx: list[np.ndarray] = []

    stride = 4
    for i, f in enumerate(frames):
        d_m = np.asarray(depth_loader(i, f), dtype=np.float32)
        depths_raw.append(d_m)
        pose = np.asarray(f["pose_c2w"], dtype=np.float64)
        cam_c = pose[:3, 3]
        cam_centers[i] = cam_c

        k = f["intrinsics"]
        d_sub = d_m[::stride, ::stride]
        vs, us = np.nonzero((d_sub >= depth_min) & (d_sub <= depth_max) & np.isfinite(d_sub))
        if len(vs) == 0:
            continue
        z = d_sub[vs, us].astype(np.float64)
        u_px = (us * stride).astype(np.float64)
        v_px = (vs * stride).astype(np.float64)
        x_c = (u_px - k["cx"]) * z / k["fx"]
        y_c = (v_px - k["cy"]) * z / k["fy"]
        pts_w = (pose[:3, :3] @ np.vstack([x_c, y_c, z])).T + cam_c

        rgb = rgb_loader(i, f) if rgb_loader is not None else None
        if rgb is not None:
            cols = rgb[vs * stride, us * stride].astype(np.float64) / 255.0
        else:
            cols = np.full((len(pts_w), 3), 0.5, dtype=np.float64)

        sub_pts.append(pts_w)
        sub_cols.append(cols)
        sub_cam.append(np.repeat(cam_c[None, :], len(pts_w), axis=0))
        sub_fidx.append(np.full(len(pts_w), i, dtype=np.int32))

    report: dict[str, Any] = {
        "enabled": True,
        "applied": False,
        "is_predicted_depth": bool(is_predicted_depth),
        "frames_total": n_frames,
        "wall_planes_detected": 0,
        "confirmed_mirrors": [],
        "suspicious_planes": [],
        "removed_pixels_pre_tsdf": 0,
        "total_valid_pixels_before": int(sum(int(((d >= depth_min) & (d <= depth_max)).sum()) for d in depths_raw)),
        "warnings": [],
        "wall_planes": [],
    }

    if not sub_pts:
        return depths_raw, report

    all_pts = np.concatenate(sub_pts, axis=0)
    all_cols = np.concatenate(sub_cols, axis=0)
    all_cams = np.concatenate(sub_cam, axis=0)
    all_fidx = np.concatenate(sub_fidx, axis=0)
    floor_z = float(np.percentile(all_pts[:, 2], 2))

    if hasattr(o3d.utility, "random") and hasattr(o3d.utility.random, "seed"):
        o3d.utility.random.seed(42)

    planes = _extract_wall_planes(all_pts, cam_centers)
    report["wall_planes_detected"] = len(planes)
    report["wall_planes"] = [
        {"plane_id": p["plane_id"], "normal": p["normal"].tolist(), "d": p["d"], "inliers": p["inliers"]}
        for p in planes
    ]
    if not planes:
        return depths_raw, report

    tol_geo = 0.26 if is_predicted_depth else 0.18
    min_scene_ratio = 0.45 if is_predicted_depth else 0.55
    min_combined_ratio = 0.68 if is_predicted_depth else 0.75
    n_pts_total = len(all_pts)
    min_behind_subsamples = min(400 if is_predicted_depth else 1500, max(80, int(0.004 * n_pts_total)))
    min_plane_inliers = min(350 if is_predicted_depth else 700, max(60, int(0.003 * n_pts_total)))
    confirmed_masks: list[dict[str, Any]] = []

    for p in planes:
        if p["inliers"] < min_plane_inliers:
            continue
        n, d = p["normal"], p["d"]
        s_pts = all_pts @ n + d
        s_cams = all_cams @ n + d
        behind_mask = (s_pts < -0.18) & (s_cams > 0.10)
        if int(behind_mask.sum()) < min_behind_subsamples:
            continue

        b_pts = all_pts[behind_mask]
        b_cols = all_cols[behind_mask]
        b_cams = all_cams[behind_mask]
        b_s_pts = s_pts[behind_mask]
        b_s_cams = s_cams[behind_mask]
        b_fidx = all_fidx[behind_mask]

        # Ray-plane intersection on Pi_k
        denom = b_s_cams - b_s_pts
        t_hit = np.divide(b_s_cams, denom, out=np.zeros_like(b_s_cams), where=np.abs(denom) > 1e-6)
        q_hit = b_cams + t_hit[:, None] * (b_pts - b_cams)
        u_q = q_hit @ p["u_axis"]
        v_q = q_hit @ p["v_axis"]
        in_span = (
            (u_q >= p["u_min"] - 0.15)
            & (u_q <= p["u_max"] + 0.15)
            & (v_q >= p["v_min"] - 0.15)
            & (v_q <= p["v_max"] + 0.15)
        )
        if int(in_span.sum()) < min_behind_subsamples:
            continue

        b_pts = b_pts[in_span]
        b_cols = b_cols[in_span]
        b_fidx = b_fidx[in_span]
        u_q = u_q[in_span]
        v_q = v_q[in_span]

        if _camera_crossed_behind(b_pts, p, cam_centers):
            continue

        # Guard against interior glass partitions splitting a room in half:
        # if a larger parallel outer wall exists behind these points, skip.
        has_larger_outer_wall_behind = False
        for q_plane in planes:
            if q_plane["plane_id"] == p["plane_id"]:
                continue
            if float(q_plane["normal"] @ n) > 0.92 and q_plane["d"] > d + 0.25 and q_plane["inliers"] > p["inliers"] * 1.5:
                has_larger_outer_wall_behind = True
                break
        if has_larger_outer_wall_behind or len(b_pts) > 0.25 * len(all_pts):
            continue

        front_mask = s_pts > -0.08
        if int(front_mask.sum()) < 100:
            continue
        f_pts = all_pts[front_mask]
        f_cols = all_cols[front_mask]
        if len(f_pts) > 60000:
            step = len(f_pts) // 60000
            f_pts = f_pts[::step]
            f_cols = f_cols[::step]
        front_tree = cKDTree(f_pts)

        ev = _evaluate_planar_reflection(
            b_pts,
            b_cols if rgb_loader is not None else None,
            front_tree,
            f_cols if rgb_loader is not None else None,
            p,
            cam_centers,
            floor_z,
            tol_geo,
        )

        # Depth discontinuity check: at least one frame sees both the wall/front & behind-wall jump
        frame_ids, frame_counts = np.unique(b_fidx, return_counts=True)
        has_discontinuity = False
        for fid in frame_ids[frame_counts >= 10]:
            f_mask = all_fidx == fid
            if (s_pts[f_mask] >= -0.08).sum() >= 20:
                has_discontinuity = True
                break

        confirmed = (
            ev["combined_ratio"] >= min_combined_ratio
            and ev["scene_ratio"] >= min_scene_ratio
            and ev["median_behind_m"] > 0.30
            and has_discontinuity
        )
        if confirmed:
            # Build 2D aperture grid on (u, v) plane
            cell = 0.05
            u0 = p["u_min"] - 0.15
            v0 = p["v_min"] - 0.15
            u1 = p["u_max"] + 0.15
            v1 = p["v_max"] + 0.15
            gw = max(4, int(np.ceil((u1 - u0) / cell)) + 1)
            gh = max(4, int(np.ceil((v1 - v0) / cell)) + 1)
            grid = np.zeros((gh, gw), dtype=np.uint8)

            sel = ev["combined_match"]
            iu = np.clip(((u_q[sel] - u0) / cell).astype(int), 0, gw - 1)
            iv = np.clip(((v_q[sel] - v0) / cell).astype(int), 0, gh - 1)
            grid[iv, iu] = 1
            kernel = np.ones((3, 3), dtype=np.uint8)
            grid = cv2.morphologyEx(grid, cv2.MORPH_CLOSE, kernel)
            grid = cv2.dilate(grid, kernel, iterations=1) > 0

            confirmed_masks.append(
                {
                    "plane": p,
                    "u0": u0,
                    "v0": v0,
                    "cell": cell,
                    "grid": grid,
                    "gw": gw,
                    "gh": gh,
                }
            )
            report["confirmed_mirrors"].append(
                {
                    "plane_id": p["plane_id"],
                    "behind_subsamples": int(len(b_pts)),
                    "scene_match_ratio": round(ev["scene_ratio"], 3),
                    "operator_match_ratio": round(ev["operator_ratio"], 3),
                    "combined_match_ratio": round(ev["combined_ratio"], 3),
                    "median_behind_m": round(ev["median_behind_m"], 3),
                }
            )
        else:
            # Warn only when partial reflection symmetry exists (0.25 <= combined < threshold),
            # avoiding false alarms on open doorways with 0% reflection symmetry.
            suspicious = (
                len(b_pts) >= 200
                and 0.25 <= ev["combined_ratio"] < min_combined_ratio
                and ev["median_behind_m"] > 0.35
            )
            if suspicious:
                report["suspicious_planes"].append(
                    {
                        "plane_id": p["plane_id"],
                        "behind_subsamples": int(len(b_pts)),
                        "combined_match_ratio": round(ev["combined_ratio"], 3),
                        "median_behind_m": round(ev["median_behind_m"], 3),
                    }
                )
                report["warnings"].append(
                    f"Phát hiện vùng điểm bất thường phía sau tường {p['plane_id']} "
                    f"(cách ~{ev['median_behind_m']:.2f} m) nhưng chưa đủ bằng chứng phản chiếu để tự loại bỏ."
                )

    if not confirmed_masks:
        return depths_raw, report

    # Mask out confirmed mirror aperture rays per frame in-memory
    filtered_depths: list[np.ndarray] = []
    removed_total = 0

    for i, f in enumerate(frames):
        d_m = depths_raw[i].copy()
        pose = np.asarray(f["pose_c2w"], dtype=np.float64)
        cam_c = pose[:3, 3]
        k = f["intrinsics"]

        valid = (d_m >= depth_min) & (d_m <= depth_max) & np.isfinite(d_m)
        if not valid.any():
            filtered_depths.append(d_m)
            continue

        vs, us = np.nonzero(valid)
        z = d_m[vs, us].astype(np.float64)
        x_c = (us.astype(np.float64) - k["cx"]) * z / k["fx"]
        y_c = (vs.astype(np.float64) - k["cy"]) * z / k["fy"]
        pts_w = (pose[:3, :3] @ np.vstack([x_c, y_c, z])).T + cam_c

        drop_local = np.zeros(len(pts_w), dtype=bool)
        for cm in confirmed_masks:
            p = cm["plane"]
            n, d = p["normal"], p["d"]
            s_c = float(cam_c @ n + d)
            if s_c <= 0.08:
                continue
            s_p = pts_w @ n + d
            cand = s_p < -0.10
            if not cand.any():
                continue

            sub_pts_c = pts_w[cand]
            sub_sp = s_p[cand]
            denom = s_c - sub_sp
            t_hit = np.divide(s_c, denom, out=np.zeros_like(denom), where=np.abs(denom) > 1e-6)
            q_hit = cam_c[None, :] + t_hit[:, None] * (sub_pts_c - cam_c[None, :])
            uq = q_hit @ p["u_axis"]
            vq = q_hit @ p["v_axis"]
            iu = np.floor((uq - cm["u0"]) / cm["cell"]).astype(int)
            iv = np.floor((vq - cm["v0"]) / cm["cell"]).astype(int)
            in_grid = (iu >= 0) & (iu < cm["gw"]) & (iv >= 0) & (iv < cm["gh"])
            hit = np.zeros(len(sub_pts_c), dtype=bool)
            if in_grid.any():
                hit[in_grid] = cm["grid"][iv[in_grid], iu[in_grid]]
            cand_idx = np.nonzero(cand)[0]
            drop_local[cand_idx[hit]] = True

        if drop_local.any():
            d_m[vs[drop_local], us[drop_local]] = 0.0
            removed_total += int(drop_local.sum())
        filtered_depths.append(d_m)

    report["removed_pixels_pre_tsdf"] = removed_total
    if removed_total > 0:
        report["applied"] = True
    return filtered_depths, report


def cleanup_mesh_components_post_tsdf(
    mesh: o3d.geometry.TriangleMesh,
    camera_centers: np.ndarray,
    reflection_report: dict[str, Any] | None = None,
    is_predicted_depth: bool = False,
) -> tuple[o3d.geometry.TriangleMesh, dict[str, Any]]:
    """Remove only high-confidence phantom/unreachable disconnected components post-TSDF.

    Never drops real doors, hallways, or visited adjacent rooms. Never reduces
    the mesh via a naive 'largest component only' rule.
    """
    verts = np.asarray(mesh.vertices)
    tris = np.asarray(mesh.triangles)
    cols = np.asarray(mesh.vertex_colors) if mesh.has_vertex_colors() else None
    report = dict(reflection_report or {})

    if len(tris) == 0 or len(verts) == 0:
        report.update(
            components_before=0,
            components_after=0,
            removed_components=[],
            removed_triangles_post_tsdf=0,
            removed_vertices_post_tsdf=0,
        )
        return mesh, report

    tc, ct, ca = mesh.cluster_connected_triangles()
    tc = np.asarray(tc)
    ct = np.asarray(ct)
    ca = np.asarray(ca)
    n_comp = len(ct)

    if n_comp <= 1:
        report.update(
            components_before=int(n_comp),
            components_after=int(n_comp),
            removed_components=[],
            removed_triangles_post_tsdf=0,
            removed_vertices_post_tsdf=0,
        )
        return mesh, report

    cam_centers = np.asarray(camera_centers, dtype=np.float64)
    confirmed_planes = [
        p for p in (report.get("wall_planes") or [])
        if any(m["plane_id"] == p["plane_id"] for m in (report.get("confirmed_mirrors") or []))
    ]
    all_planes = report.get("wall_planes") or []

    comp_meta: list[dict[str, Any]] = []
    for cid in range(n_comp):
        t_mask = tc == cid
        v_idx = np.unique(tris[t_mask])
        c_pts = verts[v_idx]
        c_cols = cols[v_idx] if cols is not None else None
        bmin, bmax = c_pts.min(axis=0), c_pts.max(axis=0)
        d_cam = np.linalg.norm(c_pts[:, None, :] - cam_centers[None, :, :], axis=2).min(axis=1)
        min_cam_dist = float(d_cam.min())
        in_bbox = (
            (cam_centers[:, 0] >= bmin[0] - 0.25)
            & (cam_centers[:, 0] <= bmax[0] + 0.25)
            & (cam_centers[:, 1] >= bmin[1] - 0.25)
            & (cam_centers[:, 1] <= bmax[1] + 0.25)
            & (cam_centers[:, 2] >= bmin[2] - 0.50)
            & (cam_centers[:, 2] <= bmax[2] + 0.50)
        ).any()
        has_cam = bool(min_cam_dist < 0.65 or in_bbox)

        behind_confirmed = False
        for cp in confirmed_planes:
            n = np.asarray(cp["normal"], dtype=np.float64)
            sd = c_pts @ n + float(cp["d"])
            if float((sd < -0.15).mean()) >= 0.80 and float(np.median(np.abs(sd))) > 0.15:
                behind_confirmed = True
                break

        comp_meta.append(
            {
                "cid": cid,
                "tris": int(ct[cid]),
                "area_m2": float(ca[cid]),
                "v_idx": v_idx,
                "pts": c_pts,
                "cols": c_cols,
                "min_cam_dist": min_cam_dist,
                "has_cam": has_cam,
                "behind_confirmed": behind_confirmed,
            }
        )

    primary_pts_list = [
        cm["pts"] for cm in comp_meta
        if cm["has_cam"] or (cm["area_m2"] >= 1.0 and not cm["behind_confirmed"])
    ]
    primary_cols_list = [
        cm["cols"] for cm in comp_meta
        if (cm["has_cam"] or (cm["area_m2"] >= 1.0 and not cm["behind_confirmed"])) and cm["cols"] is not None
    ]
    if not primary_pts_list:
        biggest = max(comp_meta, key=lambda c: c["tris"])
        primary_pts_list = [biggest["pts"]]
        if biggest["cols"] is not None:
            primary_cols_list = [biggest["cols"]]

    primary_pts = np.concatenate(primary_pts_list, axis=0)
    primary_cols = np.concatenate(primary_cols_list, axis=0) if len(primary_cols_list) == len(primary_pts_list) else None
    primary_tree = cKDTree(primary_pts)
    floor_z = float(np.percentile(primary_pts[:, 2], 2))
    tol_geo = 0.26 if is_predicted_depth else 0.18
    min_scene_ratio = 0.40 if is_predicted_depth else 0.48
    min_combined_ratio = 0.60 if is_predicted_depth else 0.65
    total_tris = len(tris)

    remove_cids: set[int] = set()
    removed_info: list[dict[str, Any]] = []

    for cm in comp_meta:
        cid = cm["cid"]
        if cm["has_cam"]:
            continue
        pts = cm["pts"]

        # Rule B1: Confirmed mirror ghost
        reason = None
        if cm["behind_confirmed"]:
            reason = "confirmed_mirror_plane"
        elif cm["tris"] >= 300 and all_planes:
            # Standalone planar reflection symmetry check (only on substantial components)
            for p in all_planes:
                n = np.asarray(p["normal"], dtype=np.float64)
                d = float(p["d"])
                sd = pts @ n + d
                if float((sd < -0.15).mean()) < 0.85:
                    continue
                plane_dict = {"normal": n, "d": d}
                if _camera_crossed_behind(pts, plane_dict, cam_centers):
                    continue
                ev = _evaluate_planar_reflection(
                    pts, cm["cols"], primary_tree, primary_cols, plane_dict, cam_centers, floor_z, tol_geo
                )
                if ev["combined_ratio"] >= min_combined_ratio and ev["scene_ratio"] >= min_scene_ratio:
                    reason = f"mirror_symmetry_{p['plane_id']}"
                    break

        # Rule B2: Far unreachable stray fragment behind wall
        if reason is None and cm["tris"] < max(800, int(0.015 * total_tris)) and cm["area_m2"] < 0.60 and cm["min_cam_dist"] > 2.2:
            d_prim, _ = primary_tree.query(pts, workers=-1)
            if float(np.min(d_prim)) > 0.65:
                for p in all_planes:
                    n = np.asarray(p["normal"], dtype=np.float64)
                    d = float(p["d"])
                    if float(((pts @ n + d) < -0.15).mean()) >= 0.80 and not _camera_crossed_behind(pts, {"normal": n, "d": d}, cam_centers):
                        reason = f"far_stray_behind_{p['plane_id']}"
                        break

        if reason is not None:
            remove_cids.add(cid)
            removed_info.append(
                {
                    "component_id": cid,
                    "triangles": cm["tris"],
                    "area_m2": round(cm["area_m2"], 3),
                    "min_cam_dist_m": round(cm["min_cam_dist"], 3),
                    "reason": reason,
                }
            )
        elif cm["area_m2"] >= 0.60 and all_planes:
            # Ambiguous large behind-wall disconnected component -> preserve & warn
            for p in all_planes:
                n = np.asarray(p["normal"], dtype=np.float64)
                d = float(p["d"])
                if float(((pts @ n + d) < -0.20).mean()) >= 0.85 and not _camera_crossed_behind(pts, {"normal": n, "d": d}, cam_centers):
                    report.setdefault("warnings", []).append(
                        f"Có khối hình học rời ({cm['tris']} tam giác, {cm['area_m2']:.2f} m²) phía sau tường {p['plane_id']} "
                        "không có camera đi qua nhưng chưa đủ bằng chứng phản chiếu để tự xóa."
                    )
                    break

    if not remove_cids:
        report.update(
            components_before=int(n_comp),
            components_after=int(n_comp),
            removed_components=[],
            removed_triangles_post_tsdf=0,
            removed_vertices_post_tsdf=0,
        )
        return mesh, report

    # Never drop 100% of mesh
    if len(remove_cids) == n_comp:
        biggest = max(comp_meta, key=lambda c: c["tris"])["cid"]
        remove_cids.discard(biggest)
        removed_info = [r for r in removed_info if r["component_id"] != biggest]

    cleaned = o3d.geometry.TriangleMesh(mesh)
    drop_tri_mask = np.isin(tc, list(remove_cids))
    # Do not wipe all triangles
    if drop_tri_mask.all():
        report.update(
            components_before=int(n_comp),
            components_after=int(n_comp),
            removed_components=[],
            removed_triangles_post_tsdf=0,
            removed_vertices_post_tsdf=0,
        )
        return mesh, report

    v_before = len(cleaned.vertices)
    t_before = len(cleaned.triangles)
    cleaned.remove_triangles_by_mask(drop_tri_mask)
    cleaned.remove_unreferenced_vertices()
    v_after = len(cleaned.vertices)
    t_after = len(cleaned.triangles)
    if t_after > 0:
        cleaned.compute_vertex_normals()

    _, ct_after, _ = cleaned.cluster_connected_triangles()
    report.update(
        applied=True,
        components_before=int(n_comp),
        components_after=int(len(ct_after)),
        removed_components=removed_info,
        removed_triangles_post_tsdf=int(t_before - t_after),
        removed_vertices_post_tsdf=int(v_before - v_after),
    )
    return cleaned, report
