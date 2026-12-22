"""
Footprint construction, selective Manhattan snapping, corner intersection validation,
and honest COMPLETE/PARTIAL closure detection in World X/Y (Z-up meters).
"""

import math
from typing import Any, Dict, List, Optional, Tuple
import numpy as np

from roomscan_engine.layout.geometry_utils import (
    count_polygon_self_intersections,
    line_intersection_2d,
    normalize_plane,
    point_to_segment_distance_2d,
    polygon_signed_area_shoelace,
    supported_line_intervals,
)


def _compute_wall_endpoints_from_line(
    pts_xy: np.ndarray, n_xy: np.ndarray, d_2d: float
) -> Tuple[np.ndarray, np.ndarray, float, float]:
    """Projects wall XY points onto 2D line n_xy·p + d_2d = 0 using CCW tangent t_xy = [ny, -nx]."""
    t_xy = np.array([n_xy[1], -n_xy[0]], dtype=np.float64)
    s_vals = pts_xy @ t_xy
    if len(s_vals) >= 20:
        s_min = float(np.percentile(s_vals, 1.0))
        s_max = float(np.percentile(s_vals, 99.0))
    else:
        s_min = float(np.min(s_vals))
        s_max = float(np.max(s_vals))
    p0 = -d_2d * n_xy
    return p0 + s_min * t_xy, p0 + s_max * t_xy, s_min, s_max


def apply_selective_manhattan_snapping(
    walls: List[Dict[str, Any]],
    enabled: bool = True,
    snap_tolerance_deg: float = 6.0,
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """
    Finds dominant room axis (modulo 90 deg) weighted by wall length * support_points,
    and snaps ONLY walls within snap_tolerance_deg of 0/90 deg around that dominant axis.
    Preserves non-orthogonal angled walls untouched. Records pre/post normals and deltas.
    """
    if not walls:
        return [], {
            "enabled": enabled,
            "dominant_axis_angle_deg": None,
            "snapped_wall_count": 0,
            "max_adjustment_deg": None,
            "mean_adjustment_deg": None,
        }

    if not enabled:
        out_walls = []
        for w in walls:
            wc = dict(w)
            wc["snapping"] = {
                "applied": False,
                "pre_normal_xy": list(w["normal_xy"]),
                "post_normal_xy": list(w["normal_xy"]),
                "adjustment_deg": 0.0,
            }
            out_walls.append(wc)
        return out_walls, {
            "enabled": False,
            "dominant_axis_angle_deg": None,
            "snapped_wall_count": 0,
            "max_adjustment_deg": None,
            "mean_adjustment_deg": None,
        }

    # Weighted circular mean of 4 * angle to estimate dominant orientation mod 90 deg
    sum_cos = 0.0
    sum_sin = 0.0
    for w in walls:
        nx, ny = w["normal_xy"]
        ang = math.atan2(ny, nx)
        weight = max(1e-3, float(w["observed_length_m"]) * math.sqrt(max(1, w["support_points"])))
        sum_cos += weight * math.cos(4.0 * ang)
        sum_sin += weight * math.sin(4.0 * ang)

    dom_rad = math.atan2(sum_sin, sum_cos) / 4.0
    dom_deg = math.degrees(dom_rad) % 90.0

    snapped_walls: List[Dict[str, Any]] = []
    adjustments: List[float] = []

    for w in walls:
        wc = dict(w)
        pre_n = np.array(w["normal_xy"], dtype=np.float64)
        pre_ang = math.atan2(pre_n[1], pre_n[0])

        # Find nearest multiple of pi/2 from dom_rad
        diff_from_dom = pre_ang - dom_rad
        k = round(diff_from_dom / (math.pi / 2.0))
        target_ang = dom_rad + k * (math.pi / 2.0)

        # Signed shortest angle delta in degrees
        delta_rad = math.atan2(math.sin(target_ang - pre_ang), math.cos(target_ang - pre_ang))
        delta_deg = math.degrees(delta_rad)

        if abs(delta_deg) <= snap_tolerance_deg:
            post_n = np.array([math.cos(target_ang), math.sin(target_ang)], dtype=np.float64)
            pts = w["points"]
            centroid_xy = pts[:, :2].mean(axis=0)
            post_d = float(-np.dot(post_n, centroid_xy))
            seg_start, seg_end, _, _ = _compute_wall_endpoints_from_line(pts[:, :2], post_n, post_d)

            na, nb, nc, nd = normalize_plane(float(post_n[0]), float(post_n[1]), 0.0, post_d)
            residuals = np.abs(pts[:, :2] @ post_n + post_d)
            post_rmse = float(np.sqrt(np.mean(residuals ** 2)))

            wc["normal_xy"] = [float(post_n[0]), float(post_n[1])]
            wc["normal_3d"] = [na, nb, nc]
            wc["plane_equation"] = [na, nb, nc, nd]
            wc["d_2d"] = float(post_d)
            wc["residual_rmse_m"] = post_rmse
            wc["observed_segment_xy"] = [
                [float(seg_start[0]), float(seg_start[1])],
                [float(seg_end[0]), float(seg_end[1])],
            ]
            wc["observed_length_m"] = float(np.linalg.norm(seg_end - seg_start))
            wc["snapping"] = {
                "applied": True,
                "pre_normal_xy": [float(pre_n[0]), float(pre_n[1])],
                "post_normal_xy": [float(post_n[0]), float(post_n[1])],
                "adjustment_deg": float(round(delta_deg, 4)),
            }
            adjustments.append(abs(delta_deg))
        else:
            wc["snapping"] = {
                "applied": False,
                "pre_normal_xy": [float(pre_n[0]), float(pre_n[1])],
                "post_normal_xy": [float(pre_n[0]), float(pre_n[1])],
                "adjustment_deg": 0.0,
            }

        snapped_walls.append(wc)

    summary = {
        "enabled": True,
        "dominant_axis_angle_deg": float(round(dom_deg, 4)),
        "snapped_wall_count": int(len(adjustments)),
        "max_adjustment_deg": float(round(max(adjustments), 4)) if adjustments else 0.0,
        "mean_adjustment_deg": float(round(sum(adjustments) / len(adjustments), 4)) if adjustments else 0.0,
    }
    merged_walls = _merge_post_snap_coplanar_walls(snapped_walls)
    return merged_walls, summary


def _merge_post_snap_coplanar_walls(
    walls: List[Dict[str, Any]],
    angle_tol_deg: float = 3.0,
    offset_tol_m: float = 0.22,
    gap_tol_m: float = 1.60,
) -> List[Dict[str, Any]]:
    """
    Merges wall fragments that become coplanar/overlapping after selective Manhattan snapping
    (e.g. a curtain/headboard layer or doorway-split wall within offset_tol_m).
    """
    if len(walls) <= 1:
        return walls

    cos_tol = math.cos(math.radians(angle_tol_deg))
    groups: List[List[Dict[str, Any]]] = []
    for w in sorted(walls, key=lambda x: x["support_points"], reverse=True):
        placed = False
        wn = np.array(w["normal_xy"], dtype=np.float64)
        wd = float(w["d_2d"])
        for grp in groups:
            rep = grp[0]
            rn = np.array(rep["normal_xy"], dtype=np.float64)
            rd = float(rep["d_2d"])
            dot_val = float(np.dot(wn, rn))
            if abs(dot_val) < cos_tol:
                continue
            sign = 1.0 if dot_val >= 0 else -1.0
            if abs(sign * wd - rd) > offset_tol_m:
                continue
            rt = np.array([rn[1], -rn[0]], dtype=np.float64)
            w_s = w["points"][:, :2] @ rt
            g_s = np.vstack([g["points"] for g in grp])[:, :2] @ rt
            gap = max(0.0, max(float(w_s.min()), float(g_s.min())) - min(float(w_s.max()), float(g_s.max())))
            if gap <= gap_tol_m:
                grp.append(w)
                placed = True
                break
        if not placed:
            groups.append([w])

    out: List[Dict[str, Any]] = []
    for idx, grp in enumerate(groups):
        if len(grp) == 1:
            out.append(grp[0])
            continue
        rep = grp[0]
        w_pts = np.vstack([g["points"] for g in grp])
        w_indices = np.concatenate([g["point_indices"] for g in grp])
        rn = np.array(rep["normal_xy"], dtype=np.float64)
        centroid_xy = w_pts[:, :2].mean(axis=0)
        new_d = float(-np.dot(rn, centroid_xy))
        seg_start, seg_end, _, _ = _compute_wall_endpoints_from_line(w_pts[:, :2], rn, new_d)
        na, nb, nc, nd = normalize_plane(float(rn[0]), float(rn[1]), 0.0, new_d)
        rmse = float(np.sqrt(np.mean(np.abs(w_pts[:, :2] @ rn + new_d) ** 2)))
        zs = w_pts[:, 2]
        z_min = float(np.percentile(zs, 1.0)) if len(zs) >= 20 else float(zs.min())
        z_max = float(np.percentile(zs, 99.0)) if len(zs) >= 20 else float(zs.max())
        merged = dict(rep)
        merged.update({
            "wall_id": f"wall_{idx:02d}",
            "plane_equation": [na, nb, nc, nd],
            "normal_3d": [na, nb, nc],
            "normal_xy": [float(rn[0]), float(rn[1])],
            "d_2d": float(new_d),
            "support_points": int(len(w_pts)),
            "residual_rmse_m": rmse,
            "z_min_m": z_min,
            "z_max_m": z_max,
            "height_span_m": max(0.0, z_max - z_min),
            "observed_length_m": float(np.linalg.norm(seg_end - seg_start)),
            "observed_segment_xy": [
                [float(seg_start[0]), float(seg_start[1])],
                [float(seg_end[0]), float(seg_end[1])],
            ],
            "points": w_pts,
            "point_indices": w_indices,
            "merged_candidate_ids": sum((g.get("merged_candidate_ids", [g["wall_id"]]) for g in grp), []),
        })
        out.append(merged)
    return out


def _attach_wall_support(wall: Dict[str, Any], max_gap_m: float) -> Dict[str, Any]:
    """Recompute support from original points after ALL merging/snapping steps."""
    w = dict(wall)
    n = np.asarray(w["normal_xy"], dtype=np.float64)
    a, b, lower, upper = _compute_wall_endpoints_from_line(w["points"][:, :2], n, w["d_2d"])
    tangent = np.array([n[1], -n[0]])
    intervals = supported_line_intervals(w["points"][:, :2] @ tangent, lower, upper, max_gap_m)
    p0 = -float(w["d_2d"]) * n
    w.update({
        "t_xy": tangent, "s_min": lower, "s_max": upper,
        "observed_segment_xy": [a.tolist(), b.tolist()],  # internal envelope only
        "support_intervals_s": intervals,
        "observed_intervals_xy": [
            [(p0 + start * tangent).tolist(), (p0 + end * tangent).tolist()]
            for start, end in intervals
        ],
    })
    return w


def _wall_evidence_segments(wall: Dict[str, Any], start: float, end: float) -> List[Dict[str, Any]]:
    """Partition a boundary span; an envelope is never itself observed support."""
    lower, upper = wall["s_min"], wall["s_max"]
    intervals = wall["support_intervals_s"]
    cuts = sorted({start, end, *[v for v in [lower, upper] if start < v < end],
                   *[v for pair in intervals for v in pair if start < v < end]})
    p0 = -float(wall["d_2d"]) * np.asarray(wall["normal_xy"])
    segments = []
    for a, b in zip(cuts, cuts[1:]):
        if b - a < 1e-7:
            continue
        mid = (a + b) / 2
        if mid < lower or mid > upper:
            kind = "inferred_intersection"
            reason = "corner_extrapolation_to_previous_wall" if mid < lower else "corner_extrapolation_to_next_wall"
        elif any(lo <= mid <= hi for lo, hi in intervals):
            kind, reason = "observed_wall", None
        else:
            kind, reason = "unknown_gap", "missing_support_inside_wall_extent"
        segments.append({
            "kind": kind,
            "start_xy": (p0 + a * wall["t_xy"]).tolist(),
            "end_xy": (p0 + b * wall["t_xy"]).tolist(),
            "length_m": float(b - a), "wall_id": wall["wall_id"], "reason": reason,
        })
    return segments


def _support_gaps(segments: List[Dict[str, Any]], first_id: int = 0) -> List[Dict[str, Any]]:
    gaps = []
    for seg in segments:
        if seg["kind"] == "unknown_gap":
            gaps.append({
                "gap_id": f"gap_{first_id + len(gaps):02d}",
                "from_wall_id": seg["wall_id"], "to_wall_id": seg["wall_id"],
                "start_xy": seg["start_xy"], "end_xy": seg["end_xy"],
                "span_m": seg["length_m"], "reason": seg["reason"],
            })
    return gaps


def build_footprint(
    walls: List[Dict[str, Any]],
    floor_info: Dict[str, Any],
    ceiling_info: Dict[str, Any],
    interior_hint_xy: Optional[np.ndarray] = None,
    max_corner_gap_m: float = 1.25,
    min_corner_angle_deg: float = 15.0,
    max_wall_support_gap_m: float = 0.30,
) -> Dict[str, Any]:
    """
    Orders walls CCW around the room interior, checks corner connectivity vs unknown gaps,
    distinguishes observed_wall vs inferred_intersection vs unknown_gap segments,
    validates simple polygon non-self-intersection, and derives honest room status.
    """
    notes: List[str] = []
    warnings: List[str] = []
    walls = [_attach_wall_support(w, max_wall_support_gap_m) for w in walls]

    if floor_info["status"] != "observed":
        notes.append("Floor surface not observed with sufficient structural support.")

    if ceiling_info["status"] == "unknown":
        notes.append(
            "Ceiling not observed sufficiently; ceiling_elevation_z_m, room_height_m, and room_volume_m3 remain null (never defaulted to 2.8m)."
        )

    if len(walls) < 2 or floor_info["status"] != "observed":
        reason = (
            "Insufficient evidence: need observed floor and at least 2 walls for partial layout or >=3 closed walls for complete footprint "
            f"(floor={floor_info['status']}, walls={len(walls)})."
        )
        segments = [seg for w in walls for seg in _wall_evidence_segments(w, w["s_min"], w["s_max"])]
        for i, seg in enumerate(segments):
            seg["segment_id"] = f"seg_{i:02d}"
        return {
            "status": "INSUFFICIENT_EVIDENCE",
            "status_reason": reason,
            "walls_ordered": walls,
            "footprint": {
                "is_closed": False,
                "closure_status": "UNKNOWN",
                "vertices_xy": [],
                "segments": segments,
                "unknown_gaps": _support_gaps(segments),
                "is_valid_polygon": False,
                "self_intersections": 0,
                "area_m2": None,
            },
            "dimensions": {
                "floor_elevation_z_m": floor_info.get("elevation_z_m"),
                "ceiling_elevation_z_m": ceiling_info.get("elevation_z_m"),
                "room_height_m": (
                    float(ceiling_info["elevation_z_m"] - floor_info["elevation_z_m"])
                    if floor_info["status"] == "observed" and ceiling_info["status"] == "observed"
                    else None
                ),
                "footprint_area_m2": None,
                "room_volume_m3": None,
                "notes": notes,
            },
            "warnings": warnings,
        }

    # Determine interior centroid in X/Y
    if interior_hint_xy is not None:
        c_xy = np.asarray(interior_hint_xy, dtype=np.float64)
    elif floor_info.get("observed_polygon_xy"):
        fpoly = np.array(floor_info["observed_polygon_xy"], dtype=np.float64)
        c_xy = fpoly.mean(axis=0)
    else:
        mids = np.array([
            0.5 * (np.array(w["observed_segment_xy"][0]) + np.array(w["observed_segment_xy"][1]))
            for w in walls
        ])
        c_xy = mids.mean(axis=0)

    # Orient each wall's normal to point inward toward c_xy and recompute CCW segment endpoints
    oriented_walls: List[Dict[str, Any]] = []
    for w in walls:
        wc = dict(w)
        n_xy = np.array(w["normal_xy"], dtype=np.float64)
        d_2d = float(w["d_2d"])
        if float(np.dot(n_xy, c_xy) + d_2d) < 0:
            n_xy = -n_xy
            d_2d = -d_2d
            pa, pb, pc, pd = w["plane_equation"]
            wc["plane_equation"] = [-pa, -pb, -pc, -pd]
            wc["normal_3d"] = [-pa, -pb, -pc]

        seg_start, seg_end, s_min, s_max = _compute_wall_endpoints_from_line(w["points"][:, :2], n_xy, d_2d)
        mid_xy = 0.5 * (seg_start + seg_end)
        polar_ang = math.atan2(mid_xy[1] - c_xy[1], mid_xy[0] - c_xy[0])

        wc["normal_xy"] = [float(n_xy[0]), float(n_xy[1])]
        wc["d_2d"] = float(d_2d)
        wc["t_xy"] = np.array([n_xy[1], -n_xy[0]], dtype=np.float64)
        wc["s_min"] = float(s_min)
        wc["s_max"] = float(s_max)
        wc["observed_segment_xy"] = [
            [float(seg_start[0]), float(seg_start[1])],
            [float(seg_end[0]), float(seg_end[1])],
        ]
        wc["observed_length_m"] = float(np.linalg.norm(seg_end - seg_start))
        wc["_polar_angle"] = polar_ang
        oriented_walls.append(_attach_wall_support(wc, max_wall_support_gap_m))

    oriented_walls.sort(key=lambda x: x["_polar_angle"])
    # Reassign clean sequential wall IDs after CCW ordering
    for idx, wc in enumerate(oriented_walls):
        wc["wall_id"] = f"wall_{idx:02d}"

    n_w = len(oriented_walls)
    corner_results: List[Dict[str, Any]] = []
    unknown_gaps: List[Dict[str, Any]] = []

    for i in range(n_w):
        w_curr = oriented_walls[i]
        w_next = oriented_walls[(i + 1) % n_w]
        n1 = np.array(w_curr["normal_xy"], dtype=np.float64)
        d1 = float(w_curr["d_2d"])
        n2 = np.array(w_next["normal_xy"], dtype=np.float64)
        d2 = float(w_next["d_2d"])

        v_pt = line_intersection_2d(n1, d1, n2, d2, min_angle_deg=min_corner_angle_deg)
        curr_end = np.array(w_curr["observed_segment_xy"][1], dtype=np.float64)
        next_start = np.array(w_next["observed_segment_xy"][0], dtype=np.float64)

        if v_pt is None:
            gap_span = float(np.linalg.norm(next_start - curr_end))
            gap = {
                "gap_id": f"gap_{len(unknown_gaps):02d}",
                "from_wall_id": w_curr["wall_id"],
                "to_wall_id": w_next["wall_id"],
                "start_xy": [float(curr_end[0]), float(curr_end[1])],
                "end_xy": [float(next_start[0]), float(next_start[1])],
                "span_m": gap_span,
                "reason": "parallel_walls_missing_connecting_wall",
            }
            unknown_gaps.append(gap)
            corner_results.append({"connected": False, "gap": gap})
            continue

        dist_curr = point_to_segment_distance_2d(
            v_pt,
            np.array(w_curr["observed_segment_xy"][0], dtype=np.float64),
            curr_end,
        )
        dist_next = point_to_segment_distance_2d(
            v_pt,
            next_start,
            np.array(w_next["observed_segment_xy"][1], dtype=np.float64),
        )
        max_ext = max(dist_curr, dist_next)
        if max_ext > max_corner_gap_m:
            gap_span = float(np.linalg.norm(next_start - curr_end))
            gap = {
                "gap_id": f"gap_{len(unknown_gaps):02d}",
                "from_wall_id": w_curr["wall_id"],
                "to_wall_id": w_next["wall_id"],
                "start_xy": [float(curr_end[0]), float(curr_end[1])],
                "end_xy": [float(next_start[0]), float(next_start[1])],
                "span_m": gap_span,
                "reason": f"corner_extrapolation_{max_ext:.2f}m_exceeds_max_gap_{max_corner_gap_m:.2f}m",
            }
            unknown_gaps.append(gap)
            corner_results.append({"connected": False, "gap": gap})
            continue

        corner_results.append({
            "connected": True,
            "vertex": v_pt,
            "dist_curr": dist_curr,
            "dist_next": dist_next,
        })

    segments: List[Dict[str, Any]] = []
    vertices_xy: List[List[float]] = []
    is_closed = False
    is_valid_polygon = False
    self_intersections = 0
    area_m2: Optional[float] = None
    closure_status = "PARTIAL"

    # Internal holes survive coplanar merges and block a supported closed shell.
    internal_segments = [seg for w in oriented_walls
                         for seg in _wall_evidence_segments(w, w["s_min"], w["s_max"])]
    internal_gaps = _support_gaps(internal_segments, first_id=len(unknown_gaps))
    unknown_gaps.extend(internal_gaps)
    all_connected = (n_w >= 3) and all(cr["connected"] for cr in corner_results) and not internal_gaps

    if all_connected:
        # Vertex i sits between wall[(i-1)%n_w] and wall[i] so edge i runs along wall[i]: vertex[i] -> vertex[(i+1)%n_w]
        raw_verts = [corner_results[(i - 1) % n_w]["vertex"] for i in range(n_w)]
        # Verify forward edge ordering along each wall's CCW tangent
        direction_ok = True
        for i in range(n_w):
            v_in = raw_verts[i]
            v_out = raw_verts[(i + 1) % n_w]
            edge_vec = v_out - v_in
            edge_len = float(np.linalg.norm(edge_vec))
            t_xy = oriented_walls[i]["t_xy"]
            if edge_len < 0.05 or float(np.dot(edge_vec, t_xy)) <= 0:
                direction_ok = False
                warnings.append(
                    f"Corner ordering inversion or degenerate edge on {oriented_walls[i]['wall_id']} (projected length={float(np.dot(edge_vec, t_xy)):.3f}m)."
                )
                break

        candidate_verts = [[float(v[0]), float(v[1])] for v in raw_verts]
        if direction_ok:
            self_intersections = count_polygon_self_intersections(candidate_verts)
            signed_area = polygon_signed_area_shoelace(candidate_verts)
            if self_intersections == 0 and abs(signed_area) >= 0.25:
                is_closed = True
                is_valid_polygon = True
                closure_status = "CLOSED"
                vertices_xy = candidate_verts
                area_m2 = float(abs(signed_area))

                for i, wc in enumerate(oriented_walls):
                    s_in = float(np.dot(raw_verts[i], wc["t_xy"]))
                    s_out = float(np.dot(raw_verts[(i + 1) % n_w], wc["t_xy"]))
                    segments.extend(_wall_evidence_segments(wc, s_in, s_out))
            else:
                warnings.append(
                    f"Closed polygon candidate rejected: self_intersections={self_intersections}, area={abs(signed_area):.3f} m2."
                )

    if not is_closed:
        # Keep every supported interval and expose missing data within each wall.
        for i, wc in enumerate(oriented_walls):
            cr_prev = corner_results[(i - 1) % n_w]
            cr_next = corner_results[i]
            s_start, s_end = wc["s_min"], wc["s_max"]
            if cr_prev["connected"]:
                s_start = min(s_start, float(np.dot(cr_prev["vertex"], wc["t_xy"])))
            if cr_next["connected"]:
                s_end = max(s_end, float(np.dot(cr_next["vertex"], wc["t_xy"])))
            segments.extend(_wall_evidence_segments(wc, s_start, s_end))
            if not cr_next["connected"]:
                gap = cr_next["gap"]
                segments.append({
                    "kind": "unknown_gap", "start_xy": gap["start_xy"],
                    "end_xy": gap["end_xy"], "length_m": float(gap["span_m"]),
                    "wall_id": None, "reason": gap["reason"],
                })

    for i, seg in enumerate(segments):
        seg["segment_id"] = f"seg_{i:02d}"

    # Compute height and volume ONLY when both floor AND ceiling are observed
    floor_z = floor_info.get("elevation_z_m")
    ceil_z = ceiling_info.get("elevation_z_m")
    room_height_m: Optional[float] = None
    room_volume_m3: Optional[float] = None

    if floor_z is not None and ceil_z is not None:
        room_height_m = float(ceil_z - floor_z)
        if area_m2 is not None and room_height_m > 0:
            room_volume_m3 = float(area_m2 * room_height_m)

    if is_closed and ceiling_info["status"] == "observed":
        overall_status = "COMPLETE"
        status_reason = (
            f"Observed floor, {n_w} enclosing walls forming valid closed footprint ({area_m2:.2f} m2), "
            f"and observed ceiling (height {room_height_m:.2f} m) within ROI."
        )
    elif is_closed and ceiling_info["status"] == "unknown":
        overall_status = "PARTIAL"
        status_reason = (
            f"Closed floor footprint ({area_m2:.2f} m2) and {n_w} enclosing walls observed within ROI, "
            "but ceiling was not observed sufficiently (height and volume left null)."
        )
    else:
        overall_status = "PARTIAL"
        status_reason = (
            f"Partial structure: observed floor and {n_w} walls, with {len(unknown_gaps)} unknown boundary gap(s) "
            "or rejected polygon closure; footprint area left null."
        )

    return {
        "status": overall_status,
        "status_reason": status_reason,
        "walls_ordered": oriented_walls,
        "footprint": {
            "is_closed": is_closed,
            "closure_status": closure_status,
            "vertices_xy": vertices_xy,
            "segments": segments,
            "unknown_gaps": unknown_gaps,
            "is_valid_polygon": is_valid_polygon,
            "self_intersections": self_intersections,
            "area_m2": round(area_m2, 6) if area_m2 is not None else None,
        },
        "dimensions": {
            "floor_elevation_z_m": round(float(floor_z), 6) if floor_z is not None else None,
            "ceiling_elevation_z_m": round(float(ceil_z), 6) if ceil_z is not None else None,
            "room_height_m": round(float(room_height_m), 6) if room_height_m is not None else None,
            "footprint_area_m2": round(float(area_m2), 6) if area_m2 is not None else None,
            "room_volume_m3": round(float(room_volume_m3), 6) if room_volume_m3 is not None else None,
            "notes": notes,
        },
        "warnings": warnings,
    }
