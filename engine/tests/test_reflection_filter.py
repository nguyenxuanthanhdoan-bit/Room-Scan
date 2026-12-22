import math
import sys
import unittest
from pathlib import Path

import numpy as np
import open3d as o3d

ENGINE_ROOT = Path(__file__).resolve().parents[1]
if str(ENGINE_ROOT) not in sys.path:
    sys.path.insert(0, str(ENGINE_ROOT))

from roomscan_engine.reconstruction.reflection_filter import (
    cleanup_mesh_components_post_tsdf,
    detect_and_filter_reflections_pre_tsdf,
)


def _look_at_c2w(eye: np.ndarray, target: np.ndarray) -> np.ndarray:
    """OpenCV-convention camera-to-world matrix (+Z forward, +Y down, +X right)."""
    fwd = target - eye
    fwd = fwd / np.linalg.norm(fwd)
    up_world = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    right = np.cross(fwd, up_world)
    if np.linalg.norm(right) < 1e-6:
        right = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    right = right / np.linalg.norm(right)
    down = np.cross(fwd, right)
    down = down / np.linalg.norm(down)
    c2w = np.eye(4, dtype=np.float64)
    c2w[:3, 0] = right
    c2w[:3, 1] = down
    c2w[:3, 2] = fwd
    c2w[:3, 3] = eye
    return c2w


def _render_synthetic_frames(
    camera_specs: list[tuple[np.ndarray, np.ndarray]],
    surfaces: list[dict],
    width: int = 160,
    height: int = 120,
    fx: float = 130.0,
    fy: float = 130.0,
) -> tuple[list[dict], list[np.ndarray], list[np.ndarray]]:
    """Ray-cast axis-aligned rectangular surfaces into synthetic RGB-D frames."""
    cx, cy = width * 0.5, height * 0.5
    us, vs = np.meshgrid(np.arange(width, dtype=np.float64), np.arange(height, dtype=np.float64))
    dirs_cam = np.stack([(us - cx) / fx, (vs - cy) / fy, np.ones_like(us)], axis=-1)

    frames, depths, rgbs = [], [], []
    for idx, (eye, target) in enumerate(camera_specs):
        c2w = _look_at_c2w(np.asarray(eye, dtype=np.float64), np.asarray(target, dtype=np.float64))
        dirs_w = dirs_cam @ c2w[:3, :3].T  # (H, W, 3)

        best_t = np.full((height, width), np.inf, dtype=np.float64)
        best_rgb = np.zeros((height, width, 3), dtype=np.uint8)

        for surf in surfaces:
            axis = surf["axis"]  # 0=x, 1=y, 2=z
            val = surf["val"]
            denom = dirs_w[..., axis]
            valid_dir = np.abs(denom) > 1e-6
            t = np.where(valid_dir, (val - eye[axis]) / np.where(valid_dir, denom, 1.0), -1.0)
            hit = valid_dir & (t > 0.15) & (t < 4.9) & (t < best_t)
            if not hit.any():
                continue
            pts = eye[None, None, :] + t[..., None] * dirs_w
            u_ax, v_ax = (1, 2) if axis == 0 else ((0, 2) if axis == 1 else (0, 1))
            u0, u1 = surf["u_range"]
            v0, v1 = surf["v_range"]
            inside = hit & (pts[..., u_ax] >= u0) & (pts[..., u_ax] <= u1) & (pts[..., v_ax] >= v0) & (pts[..., v_ax] <= v1)
            for hole in surf.get("holes", []):
                hu0, hu1, hv0, hv1 = hole
                in_hole = (pts[..., u_ax] >= hu0) & (pts[..., u_ax] <= hu1) & (pts[..., v_ax] >= hv0) & (pts[..., v_ax] <= hv1)
                inside &= ~in_hole
            if inside.any():
                best_t[inside] = t[inside]
                best_rgb[inside] = np.asarray(surf["color"], dtype=np.uint8)

        d_out = np.where(np.isfinite(best_t), best_t, 0.0).astype(np.float32)
        frames.append(
            {
                "frame_id": f"f_{idx:03d}",
                "pose_c2w": c2w.tolist(),
                "intrinsics": {"width": width, "height": height, "fx": fx, "fy": fy, "cx": cx, "cy": cy},
            }
        )
        depths.append(d_out)
        rgbs.append(best_rgb)
    return frames, depths, rgbs


def _make_box_mesh(bounds_min: tuple[float, float, float], bounds_max: tuple[float, float, float], color: tuple[float, float, float]) -> o3d.geometry.TriangleMesh:
    dx = bounds_max[0] - bounds_min[0]
    dy = bounds_max[1] - bounds_min[1]
    dz = bounds_max[2] - bounds_min[2]
    box = o3d.geometry.TriangleMesh.create_box(width=dx, height=dy, depth=dz)
    box.translate(bounds_min)
    box.paint_uniform_color(color)
    return box


class TestReflectionFilter(unittest.TestCase):
    def test_mirror_reflection_removed(self):
        # Room: x in [-1.5, 1.5], y in [-1.5, 1.5], z in [0, 2.5].
        # Mirror on x = 1.5 (y in [-0.4, 0.4], z in [1.0, 1.8]) reflects x = -1.5 wall to x = 4.5.
        mirror_hole = (-0.4, 0.4, 1.0, 1.8)
        surfaces = [
            {"axis": 2, "val": 0.0, "u_range": (-1.5, 1.5), "v_range": (-1.5, 1.5), "color": (180, 175, 165)},
            {"axis": 2, "val": 2.5, "u_range": (-1.5, 1.5), "v_range": (-1.5, 1.5), "color": (220, 220, 220)},
            {"axis": 0, "val": -1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (190, 120, 80)},
            {"axis": 0, "val": 1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "holes": [mirror_hole], "color": (210, 210, 205)},
            {"axis": 1, "val": -1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
            {"axis": 1, "val": 1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
            # Reflected opposite wall at x = 4.5 with matching color
            {"axis": 0, "val": 4.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (190, 120, 80)},
            # Reflected side walls / floor
            {"axis": 2, "val": 0.0, "u_range": (1.5, 4.5), "v_range": (-1.5, 1.5), "color": (180, 175, 165)},
            {"axis": 1, "val": -1.5, "u_range": (1.5, 4.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
            {"axis": 1, "val": 1.5, "u_range": (1.5, 4.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
        ]
        cams = []
        for ang in np.linspace(0, 2 * math.pi, 12, endpoint=False):
            eye = np.array([0.5 * math.cos(ang), 0.5 * math.sin(ang), 1.4])
            target = np.array([2.0 * math.cos(ang), 2.0 * math.sin(ang), 1.35])
            cams.append((eye, target))
        # Extra views looking across the mirror wall and opposite wall
        cams.extend([
            (np.array([0.2, -0.8, 1.4]), np.array([1.5, -0.8, 1.4])),
            (np.array([0.2, 0.8, 1.4]), np.array([1.5, 0.8, 1.4])),
            (np.array([0.2, 0.0, 1.4]), np.array([1.5, 0.0, 1.4])),
            (np.array([0.4, -0.5, 1.4]), np.array([-1.5, -0.5, 1.4])),
            (np.array([0.4, 0.5, 1.4]), np.array([-1.5, 0.5, 1.4])),
        ])

        frames, depths, rgbs = _render_synthetic_frames(cams, surfaces)
        filtered, report = detect_and_filter_reflections_pre_tsdf(
            frames, lambda i, _f: depths[i], rgb_loader=lambda i, _f: rgbs[i]
        )
        self.assertGreater(len(report["confirmed_mirrors"]), 0, f"Expected mirror detection, got {report}")
        self.assertGreater(report["removed_pixels_pre_tsdf"], 0)

        # Stage B post-TSDF check: real room + reflected residual box behind x=1.5
        real_mesh = _make_box_mesh((-1.5, -1.5, 0.0), (1.5, 1.5, 2.5), (0.75, 0.47, 0.31))
        ghost_mesh = _make_box_mesh((4.3, -0.8, 0.5), (4.5, 0.8, 2.2), (0.75, 0.47, 0.31))
        combined = real_mesh + ghost_mesh
        cam_centers = np.array([np.asarray(f["pose_c2w"])[:3, 3] for f in frames])
        cleaned, post_rep = cleanup_mesh_components_post_tsdf(combined, cam_centers, report)
        self.assertGreater(post_rep["removed_triangles_post_tsdf"], 0)
        self.assertEqual(len(cleaned.triangles), len(real_mesh.triangles))

    def test_open_doorway_preserved(self):
        # Open doorway on x = 1.5 leading to a distinct adjacent room with different dimensions & colors.
        door_hole = (-0.5, 0.5, 0.0, 2.0)
        surfaces = [
            {"axis": 2, "val": 0.0, "u_range": (-1.5, 4.2), "v_range": (-2.2, 2.2), "color": (180, 175, 165)},
            {"axis": 2, "val": 2.5, "u_range": (-1.5, 4.2), "v_range": (-2.2, 2.2), "color": (220, 220, 220)},
            {"axis": 0, "val": -1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (210, 200, 180)},
            {"axis": 0, "val": 1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "holes": [door_hole], "color": (210, 210, 205)},
            {"axis": 1, "val": -1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
            {"axis": 1, "val": 1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
            # Adjacent room has completely different geometry & teal walls
            {"axis": 0, "val": 3.4, "u_range": (-2.2, 2.2), "v_range": (0.0, 2.5), "color": (60, 150, 190)},
            {"axis": 1, "val": -2.2, "u_range": (1.5, 3.4), "v_range": (0.0, 2.5), "color": (60, 150, 190)},
            {"axis": 1, "val": 2.2, "u_range": (1.5, 3.4), "v_range": (0.0, 2.5), "color": (60, 150, 190)},
        ]
        cams = [
            (np.array([0.0, 0.0, 1.4]), np.array([1.5, 0.0, 1.2])),
            (np.array([0.4, -0.4, 1.4]), np.array([1.5, 0.0, 1.2])),
            (np.array([0.4, 0.4, 1.4]), np.array([1.5, 0.0, 1.2])),
            (np.array([0.0, 0.0, 1.4]), np.array([-1.5, 0.0, 1.4])),
            (np.array([0.0, 0.0, 1.4]), np.array([0.0, 1.5, 1.4])),
            (np.array([0.0, 0.0, 1.4]), np.array([0.0, -1.5, 1.4])),
        ]
        frames, depths, rgbs = _render_synthetic_frames(cams, surfaces)
        _, report = detect_and_filter_reflections_pre_tsdf(
            frames, lambda i, _f: depths[i], rgb_loader=lambda i, _f: rgbs[i]
        )
        self.assertEqual(len(report["confirmed_mirrors"]), 0)
        self.assertEqual(report["removed_pixels_pre_tsdf"], 0)

    def test_hallway_with_camera_entry_preserved(self):
        # Symmetric geometry across x = 1.5, BUT camera physically walks into the hallway (x > 1.5).
        door_hole = (-0.6, 0.6, 0.0, 2.1)
        surfaces = [
            {"axis": 2, "val": 0.0, "u_range": (-1.5, 4.5), "v_range": (-1.5, 1.5), "color": (180, 175, 165)},
            {"axis": 2, "val": 2.5, "u_range": (-1.5, 4.5), "v_range": (-1.5, 1.5), "color": (220, 220, 220)},
            {"axis": 0, "val": -1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (190, 120, 80)},
            {"axis": 0, "val": 1.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "holes": [door_hole], "color": (210, 210, 205)},
            {"axis": 0, "val": 4.5, "u_range": (-1.5, 1.5), "v_range": (0.0, 2.5), "color": (190, 120, 80)},
            {"axis": 1, "val": -1.5, "u_range": (-1.5, 4.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
            {"axis": 1, "val": 1.5, "u_range": (-1.5, 4.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
        ]
        cams = [
            (np.array([0.0, 0.0, 1.4]), np.array([1.5, 0.0, 1.4])),
            (np.array([0.8, 0.0, 1.4]), np.array([2.5, 0.0, 1.4])),
            (np.array([2.2, 0.0, 1.4]), np.array([4.5, 0.0, 1.4])),
            (np.array([2.5, 0.0, 1.4]), np.array([1.5, 0.0, 1.4])),
            (np.array([0.2, 0.0, 1.4]), np.array([-1.5, 0.0, 1.4])),
        ]
        frames, depths, rgbs = _render_synthetic_frames(cams, surfaces)
        _, report = detect_and_filter_reflections_pre_tsdf(
            frames, lambda i, _f: depths[i], rgb_loader=lambda i, _f: rgbs[i]
        )
        self.assertEqual(len(report["confirmed_mirrors"]), 0)
        self.assertEqual(report["removed_pixels_pre_tsdf"], 0)

        room_a = _make_box_mesh((-1.5, -1.5, 0.0), (1.5, 1.5, 2.5), (0.7, 0.7, 0.7))
        hall = _make_box_mesh((1.6, -0.6, 0.0), (4.5, 0.6, 2.5), (0.7, 0.7, 0.7))
        cam_centers = np.array([np.asarray(f["pose_c2w"])[:3, 3] for f in frames])
        cleaned, post_rep = cleanup_mesh_components_post_tsdf(room_a + hall, cam_centers, report)
        self.assertEqual(post_rep["removed_triangles_post_tsdf"], 0)
        self.assertEqual(len(cleaned.triangles), len((room_a + hall).triangles))

    def test_two_adjacent_rooms_preserved(self):
        # Two visited rooms separated by a partition wall at x = 1.5.
        door_hole = (-0.5, 0.5, 0.0, 2.0)
        surfaces = [
            {"axis": 2, "val": 0.0, "u_range": (-1.5, 4.5), "v_range": (-1.8, 1.8), "color": (180, 175, 165)},
            {"axis": 2, "val": 2.5, "u_range": (-1.5, 4.5), "v_range": (-1.8, 1.8), "color": (220, 220, 220)},
            {"axis": 0, "val": -1.5, "u_range": (-1.8, 1.8), "v_range": (0.0, 2.5), "color": (210, 200, 180)},
            {"axis": 0, "val": 1.5, "u_range": (-1.8, 1.8), "v_range": (0.0, 2.5), "holes": [door_hole], "color": (210, 210, 205)},
            {"axis": 0, "val": 4.5, "u_range": (-1.8, 1.8), "v_range": (0.0, 2.5), "color": (110, 160, 130)},
            {"axis": 1, "val": -1.8, "u_range": (-1.5, 4.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
            {"axis": 1, "val": 1.8, "u_range": (-1.5, 4.5), "v_range": (0.0, 2.5), "color": (200, 195, 185)},
        ]
        cams = [
            (np.array([0.0, 0.0, 1.4]), np.array([1.5, 0.0, 1.4])),
            (np.array([0.0, 0.0, 1.4]), np.array([-1.5, 0.0, 1.4])),
            (np.array([3.0, 0.0, 1.4]), np.array([4.5, 0.0, 1.4])),
            (np.array([3.0, 0.0, 1.4]), np.array([1.5, 0.0, 1.4])),
        ]
        frames, depths, rgbs = _render_synthetic_frames(cams, surfaces)
        _, report = detect_and_filter_reflections_pre_tsdf(
            frames, lambda i, _f: depths[i], rgb_loader=lambda i, _f: rgbs[i]
        )
        self.assertEqual(len(report["confirmed_mirrors"]), 0)
        self.assertEqual(report["removed_pixels_pre_tsdf"], 0)

        room_a = _make_box_mesh((-1.5, -1.8, 0.0), (1.45, 1.8, 2.5), (0.8, 0.8, 0.8))
        room_b = _make_box_mesh((1.55, -1.8, 0.0), (4.5, 1.8, 2.5), (0.5, 0.7, 0.6))
        cam_centers = np.array([np.asarray(f["pose_c2w"])[:3, 3] for f in frames])
        cleaned, post_rep = cleanup_mesh_components_post_tsdf(room_a + room_b, cam_centers, report)
        self.assertEqual(post_rep["removed_triangles_post_tsdf"], 0)
        self.assertEqual(len(cleaned.triangles), len((room_a + room_b).triangles))

    def test_ambiguous_behind_wall_cluster_warns_without_deleting(self):
        # Large (>= 0.60 m^2) disconnected cluster behind a wall with no camera crossing
        # and no mirror confirmation -> preserve & emit warning.
        real_mesh = _make_box_mesh((-1.5, -1.5, 0.0), (1.5, 1.5, 2.5), (0.8, 0.8, 0.8))
        ambiguous = _make_box_mesh((2.0, -0.5, 0.0), (2.8, 0.5, 1.5), (0.4, 0.6, 0.8))
        cam_centers = np.array([[0.0, 0.0, 1.4], [0.2, 0.3, 1.4], [-0.3, -0.2, 1.4]])
        fake_report = {
            "confirmed_mirrors": [],
            "wall_planes": [
                {
                    "plane_id": "wall_01",
                    "normal": np.array([-1.0, 0.0, 0.0]),
                    "d": 1.5,
                }
            ],
            "warnings": [],
        }
        cleaned, post_rep = cleanup_mesh_components_post_tsdf(real_mesh + ambiguous, cam_centers, fake_report)
        self.assertEqual(post_rep["removed_triangles_post_tsdf"], 0)
        self.assertEqual(len(cleaned.triangles), len((real_mesh + ambiguous).triangles))
        self.assertGreaterEqual(len(post_rep["warnings"]), 1)


if __name__ == "__main__":
    unittest.main()
