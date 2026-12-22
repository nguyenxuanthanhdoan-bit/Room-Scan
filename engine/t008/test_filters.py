"""CPU tests for the T008 clean-up filters and the wide-baseline window plan (no GPU, no data needed)."""
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d

import filters
from package import COORD, read, sha, write
from reconstruct import CLEAN_PRESET, fuse, plan_windows

K = dict(width=64, height=48, fx=52.0, fy=52.0, cx=32.0, cy=24.0)


def wall_rig(n=6, step=0.2, z=2.0):
    """n cameras on the x axis looking at a fronto-parallel wall z metres away."""
    frames, depths, masks = [], [], []
    for i in range(n):
        pose = np.eye(4)
        pose[0, 3] = step * i
        frames.append(dict(frame_id=f"f{i}", timestamp=i / 10, intrinsics=K, pose_c2w=pose.tolist()))
        depths.append(np.full((48, 64), z))
        masks.append(np.ones((48, 64), bool))
    return frames, depths, masks


class Filters(unittest.TestCase):
    def test_confidence(self):
        conf = np.arange(100, dtype=float).reshape(10, 10)
        keep = filters.confidence_mask(conf, np.ones((10, 10), bool), 30)
        self.assertEqual(int(keep.sum()), 70)
        self.assertTrue(keep[-1, -1] and not keep[0, 0])
        self.assertTrue(filters.confidence_mask(conf, np.ones((10, 10), bool), 0).all())

    def test_edges(self):
        z = np.ones((20, 20))
        z[:, 10:] = 3.0
        keep = filters.edge_mask(z, np.ones_like(z, bool), 0.08, dilate=1)
        self.assertFalse(keep[:, 8:12].any())  # 2 px each side of the step (1 own + 1 dilation)
        self.assertTrue(keep[:, :8].all() and keep[:, 12:].all())

    def test_multiview_drops_outlier_frame_pixels(self):
        frames, depths, masks = wall_rig()
        depths[2] = depths[2].copy()
        depths[2][10:20, 10:20] = 1.0  # a floating blob only frame 2 sees
        out, stats = filters.multiview_mask(frames, depths, masks)
        self.assertFalse(out[2][10:20, 10:20].any())
        self.assertGreater(out[2].sum(), 0.8 * masks[2].sum())
        self.assertTrue(all(o[5:-5, 5:-5].all() for i, o in enumerate(out) if i != 2))

    def test_scale_votes_undoes_a_scale_jump(self):
        frames, depths, masks = wall_rig()
        depths[3] = depths[3] * 1.6
        fixed, factors, passes = filters.scale_votes(frames, depths, masks, iters=2)
        self.assertAlmostEqual(factors[3] * 1.6, 1.0, delta=0.04)
        self.assertTrue(np.allclose(np.delete(factors, 3), 1.0))
        self.assertAlmostEqual(float(np.median(fixed[3])), 2.0, delta=0.08)

    def test_floaters(self):
        big = o3d.geometry.TriangleMesh.create_box(1, 1, 1).subdivide_midpoint(4)
        small = o3d.geometry.TriangleMesh.create_tetrahedron(0.05).translate((3, 0, 0))
        mesh = big + small
        n = len(mesh.triangles)
        mesh, info = filters.remove_floaters(mesh, min_fraction=0.01, min_triangles=10)
        self.assertEqual(info["removed_clusters"], 1)
        self.assertEqual(len(mesh.triangles), n - 4)

    def test_plan_predicts_each_frame_once(self):
        frames = []
        for i in range(40):
            pose = np.eye(4)
            pose[0, 3] = 0.05 * i
            frames.append(dict(frame_id=str(i), intrinsics=K, pose_c2w=pose.tolist()))
        plan = plan_windows(frames, window=8, context=3, spacing=0.3)
        targets = [t for ts, _ in plan for t in ts]
        self.assertEqual(sorted(targets), list(range(40)))
        for ts, ctx in plan:
            self.assertLessEqual(len(ts) + len(ctx), 8)
            self.assertFalse(set(ts) & set(ctx))
            self.assertTrue(ctx, "every window should get context views")

    def test_fuse_with_clean_preset(self):
        frames, depths, _ = wall_rig(n=4)
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "pkg/rgb").mkdir(parents=True)
            for f in frames:
                f["rgb_path"] = f"rgb/{f['frame_id']}.png"
                cv2.imwrite(str(root / "pkg" / f["rgb_path"]), np.full((48, 64, 3), 120, np.uint8))
            m = dict(scene_id="fixture", frames=frames, coordinate_system=COORD, units=dict(spatial_coordinates="meters", timestamps="seconds"))
            write(root / "pkg/manifest.json", m)
            rows = []
            rng = np.random.default_rng(0)
            (root / "pred").mkdir()
            for f, z in zip(frames, depths):
                name = f["frame_id"] + ".npz"
                np.savez(root / "pred" / name, z_m=z, confidence=rng.random(z.shape), mask=np.ones(z.shape, bool))
                rows.append(dict(frame_id=f["frame_id"], sha256=sha(root / "pred" / name)))
            write(root / "pred/prediction.json", dict(input_sha256=sha(root / "pkg/manifest.json"), source="predicted_rgb_pose", frames=rows))
            fuse(root / "pkg", m, root / "pred", root / "mesh", dict(CLEAN_PRESET))
            info = read(root / "mesh/mesh.json")["clean"]
            self.assertEqual(info["options"], CLEAN_PRESET)
            self.assertLess(info["after_confidence"], info["valid_pixels_in"])
            self.assertTrue((root / "mesh/surface_mesh.ply").is_file())


if __name__ == "__main__":
    unittest.main()
