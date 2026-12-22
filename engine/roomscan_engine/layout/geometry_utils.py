"""
Geometric utilities for RoomScan M3 layout extraction.
World coordinate system is strictly right-handed Z-up with X/Y horizontal floor plane in meters.
"""

import math
from typing import Any, Dict, List, Optional, Tuple
import numpy as np
import open3d as o3d


def normalize_plane(a: float, b: float, c: float, d: float) -> Tuple[float, float, float, float]:
    """Normalizes plane equation a*x + b*y + c*z + d = 0 so ||(a, b, c)|| = 1."""
    norm = math.sqrt(a * a + b * b + c * c)
    if norm < 1e-12:
        raise ValueError("Degenerate zero-normal plane cannot be normalized.")
    return (a / norm, b / norm, c / norm, d / norm)


def fit_plane_svd(points: np.ndarray) -> Tuple[np.ndarray, float]:
    """
    Fits a plane n · p + d = 0 to Nx3 points using SVD on centered coordinates.
    Returns (plane_eq_4, rmse_m).
    """
    if len(points) < 3:
        raise ValueError("At least 3 points required to fit a plane.")
    centroid = points.mean(axis=0)
    centered = points - centroid
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1]
    normal = normal / np.linalg.norm(normal)
    d = float(-np.dot(normal, centroid))
    residuals = np.abs(points @ normal + d)
    rmse = float(np.sqrt(np.mean(residuals ** 2)))
    return np.array([normal[0], normal[1], normal[2], d], dtype=np.float64), rmse


def supported_line_intervals(
    values: np.ndarray, lower: float, upper: float, max_gap_m: float = 0.30,
) -> List[Tuple[float, float]]:
    """Keep disconnected projected support separate, including after plane merging.

    The tolerance bridges sample spacing, not arbitrary gaps between coplanar patches.
    Isolated groups with fewer than three samples do not establish observed length.
    """
    if not math.isfinite(max_gap_m) or max_gap_m <= 0:
        raise ValueError("max_wall_support_gap_m must be finite and positive")
    ordered = np.sort(np.asarray(values, dtype=np.float64))
    if not len(ordered):
        return []
    groups = np.split(ordered, np.flatnonzero(np.diff(ordered) > max_gap_m) + 1)
    intervals = []
    for group in groups:
        if len(group) < 3:
            continue
        start, end = max(lower, float(group[0])), min(upper, float(group[-1]))
        if end > start:
            intervals.append((start, end))
    return intervals


def load_points_from_mesh(
    mesh_path: str,
    sample_points: int = 120000,
    seed: int = 42,
) -> Tuple[np.ndarray, Optional[np.ndarray], Dict[str, Any]]:
    """
    Loads a triangle mesh (.ply/.obj) or point cloud and deterministically samples points
    across surface area using numpy default_rng(seed).
    Returns (points_nx3, colors_nx3_or_None, metadata).
    """
    mesh = o3d.io.read_triangle_mesh(mesh_path)
    if len(mesh.vertices) > 0 and len(mesh.triangles) > 0:
        verts = np.asarray(mesh.vertices, dtype=np.float64)
        tris = np.asarray(mesh.triangles, dtype=np.int64)
        has_colors = mesh.has_vertex_colors()
        vcolors = np.asarray(mesh.vertex_colors, dtype=np.float64) if has_colors else None

        # Deterministic area-weighted sampling
        v0 = verts[tris[:, 0]]
        v1 = verts[tris[:, 1]]
        v2 = verts[tris[:, 2]]
        cross = np.cross(v1 - v0, v2 - v0)
        areas = 0.5 * np.linalg.norm(cross, axis=1)
        total_area = float(np.sum(areas))

        if total_area > 1e-9 and sample_points > 0:
            rng = np.random.default_rng(seed)
            probs = areas / total_area
            tri_idx = rng.choice(len(tris), size=sample_points, replace=True, p=probs)
            r1 = np.sqrt(rng.random(sample_points))
            r2 = rng.random(sample_points)
            w0 = (1.0 - r1)[:, None]
            w1 = (r1 * (1.0 - r2))[:, None]
            w2 = (r1 * r2)[:, None]

            t_sel = tris[tri_idx]
            pts = w0 * verts[t_sel[:, 0]] + w1 * verts[t_sel[:, 1]] + w2 * verts[t_sel[:, 2]]
            cols = None
            if vcolors is not None and len(vcolors) == len(verts):
                cols = np.clip(
                    w0 * vcolors[t_sel[:, 0]] + w1 * vcolors[t_sel[:, 1]] + w2 * vcolors[t_sel[:, 2]],
                    0.0,
                    1.0,
                )
            meta = {
                "source_kind": "triangle_mesh_area_sampled",
                "mesh_vertices": int(len(verts)),
                "mesh_triangles": int(len(tris)),
                "sampled_points": int(len(pts)),
                "seed": int(seed),
            }
            return pts, cols, meta

        meta = {
            "source_kind": "triangle_mesh_vertices",
            "mesh_vertices": int(len(verts)),
            "mesh_triangles": int(len(tris)),
            "sampled_points": int(len(verts)),
            "seed": int(seed),
        }
        return verts, vcolors, meta

    pcd = o3d.io.read_point_cloud(mesh_path)
    pts = np.asarray(pcd.points, dtype=np.float64)
    if len(pts) == 0:
        raise ValueError(f"Loaded geometry from '{mesh_path}' contains 0 points.")
    cols = np.asarray(pcd.colors, dtype=np.float64) if pcd.has_colors() else None
    meta = {
        "source_kind": "point_cloud",
        "sampled_points": int(len(pts)),
        "seed": int(seed),
    }
    return pts, cols, meta


def apply_roi_filter(
    points: np.ndarray,
    colors: Optional[np.ndarray],
    roi_config: Optional[Dict[str, Any]],
) -> Tuple[np.ndarray, Optional[np.ndarray], np.ndarray, Optional[np.ndarray], Dict[str, Any]]:
    """
    Spatially filters points according to a reproducible ROI configuration.
    Supported modes:
    - None or mode='full_scene': keeps all points
    - mode='axis_aligned_box': requires bounds=[xmin, xmax, ymin, ymax, zmin, zmax] (or dict with min/max)
    Never uses or injects room dimensions/angles/wall references.
    """
    n_total = int(len(points))
    if not roi_config or roi_config.get("mode", "full_scene") == "full_scene":
        info = {
            "mode": "full_scene",
            "config": roi_config,
            "total_points_before_roi": n_total,
            "points_in_roi": n_total,
            "points_excluded": 0,
        }
        return points, colors, np.empty((0, 3), dtype=np.float64), None, info

    mode = roi_config["mode"]
    if mode != "axis_aligned_box":
        raise ValueError(f"Unsupported ROI mode: {mode}")

    bounds = roi_config["bounds"]
    xmin, xmax = float(bounds["x_min"]), float(bounds["x_max"])
    ymin, ymax = float(bounds["y_min"]), float(bounds["y_max"])
    zmin = float(bounds.get("z_min", -1e6))
    zmax = float(bounds.get("z_max", 1e6))

    if xmin >= xmax or ymin >= ymax or zmin >= zmax:
        raise ValueError(f"Invalid ROI bounds: {bounds}")

    mask = (
        (points[:, 0] >= xmin) & (points[:, 0] <= xmax) &
        (points[:, 1] >= ymin) & (points[:, 1] <= ymax) &
        (points[:, 2] >= zmin) & (points[:, 2] <= zmax)
    )
    pts_in = points[mask]
    pts_out = points[~mask]
    cols_in = colors[mask] if colors is not None else None
    cols_out = colors[~mask] if colors is not None else None

    info = {
        "mode": "axis_aligned_box",
        "config": {
            "bounds": {
                "x_min": xmin,
                "x_max": xmax,
                "y_min": ymin,
                "y_max": ymax,
                "z_min": zmin,
                "z_max": zmax,
            }
        },
        "total_points_before_roi": n_total,
        "points_in_roi": int(len(pts_in)),
        "points_excluded": int(len(pts_out)),
    }
    return pts_in, cols_in, pts_out, cols_out, info


def occupied_grid_area_2d(u: np.ndarray, v: np.ndarray, cell_size: float = 0.15) -> float:
    """
    Approximates observed surface area by counting occupied 2D grid cells of size cell_size x cell_size.
    Much less sensitive to outliers and non-convex openings than convex hull area.
    """
    if len(u) == 0:
        return 0.0
    iu = np.floor(u / cell_size).astype(np.int64)
    iv = np.floor(v / cell_size).astype(np.int64)
    cells = np.column_stack((iu, iv))
    unique_cells = np.unique(cells, axis=0)
    return float(len(unique_cells) * (cell_size ** 2))


def convex_hull_2d(points_xy: np.ndarray) -> List[List[float]]:
    """Computes 2D convex hull vertices in CCW order using Andrew's monotone chain."""
    if len(points_xy) < 3:
        return [[float(p[0]), float(p[1])] for p in points_xy]

    pts = np.unique(np.round(points_xy, decimals=5), axis=0)
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]
    if len(pts) < 3:
        return [[float(p[0]), float(p[1])] for p in pts]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)

    upper = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)

    hull = lower[:-1] + upper[:-1]
    return [[float(p[0]), float(p[1])] for p in hull]


def line_intersection_2d(
    n1: np.ndarray, d1: float, n2: np.ndarray, d2: float, min_angle_deg: float = 12.0
) -> Optional[np.ndarray]:
    """
    Computes intersection point (x, y) of two 2D lines n1·p + d1 = 0 and n2·p + d2 = 0.
    Returns None if angle between lines is < min_angle_deg (parallel or nearly parallel).
    """
    det = float(n1[0] * n2[1] - n1[1] * n2[0])
    sin_angle = abs(det) / max(1e-12, float(np.linalg.norm(n1) * np.linalg.norm(n2)))
    if sin_angle < math.sin(math.radians(min_angle_deg)):
        return None
    x = (n1[1] * d2 - n2[1] * d1) / det
    y = (n2[0] * d1 - n1[0] * d2) / det
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    return np.array([float(x), float(y)], dtype=np.float64)


def point_to_segment_distance_2d(pt: np.ndarray, seg_start: np.ndarray, seg_end: np.ndarray) -> float:
    """Computes minimum Euclidean distance from 2D point pt to finite segment [seg_start, seg_end]."""
    v = seg_end - seg_start
    denom = float(np.dot(v, v))
    if denom < 1e-12:
        return float(np.linalg.norm(pt - seg_start))
    t = max(0.0, min(1.0, float(np.dot(pt - seg_start, v) / denom)))
    proj = seg_start + t * v
    return float(np.linalg.norm(pt - proj))


def segments_intersect_2d(p1: np.ndarray, p2: np.ndarray, p3: np.ndarray, p4: np.ndarray, eps: float = 1e-7) -> bool:
    """Strict 2D line segment intersection check (excluding shared endpoints when verified outside)."""
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    o1 = orient(p1, p2, p3)
    o2 = orient(p1, p2, p4)
    o3 = orient(p3, p4, p1)
    o4 = orient(p3, p4, p2)

    if (o1 > eps and o2 < -eps or o1 < -eps and o2 > eps) and (o3 > eps and o4 < -eps or o3 < -eps and o4 > eps):
        return True

    # Collinear overlap check
    def on_seg(a, b, c):
        return (
            min(a[0], b[0]) - eps <= c[0] <= max(a[0], b[0]) + eps
            and min(a[1], b[1]) - eps <= c[1] <= max(a[1], b[1]) + eps
        )

    if abs(o1) <= eps and on_seg(p1, p2, p3):
        return True
    if abs(o2) <= eps and on_seg(p1, p2, p4):
        return True
    if abs(o3) <= eps and on_seg(p3, p4, p1):
        return True
    if abs(o4) <= eps and on_seg(p3, p4, p2):
        return True
    return False


def count_polygon_self_intersections(vertices_xy: List[List[float]]) -> int:
    """Counts intersections among non-adjacent edges of a closed 2D polygon."""
    n = len(vertices_xy)
    if n < 4:
        return 0
    pts = [np.array(v, dtype=np.float64) for v in vertices_xy]
    intersections = 0
    for i in range(n):
        a1, a2 = pts[i], pts[(i + 1) % n]
        for j in range(i + 2, n):
            if i == 0 and j == n - 1:
                continue  # Adjacent closing edge
            b1, b2 = pts[j], pts[(j + 1) % n]
            if segments_intersect_2d(a1, a2, b1, b2):
                intersections += 1
    return intersections


def polygon_signed_area_shoelace(vertices_xy: List[List[float]]) -> float:
    """Signed polygon area via Shoelace formula (positive = CCW)."""
    n = len(vertices_xy)
    if n < 3:
        return 0.0
    area2 = 0.0
    for i in range(n):
        x1, y1 = vertices_xy[i]
        x2, y2 = vertices_xy[(i + 1) % n]
        area2 += x1 * y2 - x2 * y1
    return 0.5 * area2


def triangulate_polygon_2d_ear_clipping(vertices_xy: List[List[float]]) -> List[Tuple[int, int, int]]:
    """
    Deterministic ear-clipping triangulation of a simple 2D polygon (handles convex & concave shapes).
    Returns list of 0-based vertex index triples oriented CCW.
    """
    n = len(vertices_xy)
    if n < 3:
        return []
    if n == 3:
        return [(0, 1, 2)]

    pts = [np.array(v, dtype=np.float64) for v in vertices_xy]
    indices = list(range(n))
    if polygon_signed_area_shoelace(vertices_xy) < 0:
        indices.reverse()

    def is_ccw(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 1e-9

    def point_in_tri(p, a, b, c):
        d1 = (p[0] - b[0]) * (a[1] - b[1]) - (a[0] - b[0]) * (p[1] - b[1])
        d2 = (p[0] - c[0]) * (b[1] - c[1]) - (b[0] - c[0]) * (p[1] - c[1])
        d3 = (p[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (p[1] - a[1])
        has_neg = (d1 < -1e-9) or (d2 < -1e-9) or (d3 < -1e-9)
        has_pos = (d1 > 1e-9) or (d2 > 1e-9) or (d3 > 1e-9)
        return not (has_neg and has_pos)

    triangles: List[Tuple[int, int, int]] = []
    guard = 0
    while len(indices) > 3 and guard < n * n:
        guard += 1
        ear_found = False
        m = len(indices)
        for i in range(m):
            i_prev = indices[(i - 1) % m]
            i_curr = indices[i]
            i_next = indices[(i + 1) % m]
            a, b, c = pts[i_prev], pts[i_curr], pts[i_next]
            if not is_ccw(a, b, c):
                continue
            inside = False
            for j in indices:
                if j in (i_prev, i_curr, i_next):
                    continue
                if point_in_tri(pts[j], a, b, c):
                    inside = True
                    break
            if not inside:
                triangles.append((i_prev, i_curr, i_next))
                indices.pop(i)
                ear_found = True
                break
        if not ear_found:
            break

    if len(indices) == 3:
        triangles.append((indices[0], indices[1], indices[2]))
    return triangles
