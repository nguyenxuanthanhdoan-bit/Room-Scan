"""CPU regressions for calibrated stereo and web imports. No network or model needed."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
import zipfile

import numpy as np

from stereo import choose_pair, pair_depth
from reconstruct import fuse
from package import sha, write


class StereoTests(unittest.TestCase):
    def test_rotation_and_forward_motion_are_not_sideways(self):
        poses = np.stack([np.eye(4)] * 3)
        poses[1, :3, :3] = np.diag((-1, -1, 1))
        poses[2, 2, 3] = .25
        self.assertIsNone(choose_pair(poses, 0))
        poses[1] = np.eye(4)
        poses[1, 1, 3] = -.14
        self.assertEqual(choose_pair(poses, 0), 1)

    def test_two_metre_plane_in_both_directions_and_axes(self):
        image = np.random.default_rng(81).integers(0, 256, (240, 320), dtype=np.uint8)
        k = np.array([[200., 0, 160], [0, 200., 120], [0, 0, 1.]])
        for axis in [0, 1]:
            for sign in [-1, 1]:
                with self.subTest(axis=axis, sign=sign):
                    transform = np.eye(4)
                    transform[axis, 3] = sign * .12
                    other = np.roll(image, sign * 12, axis=1-axis)
                    z = pair_depth(image, other, k, k, transform)
                    self.assertGreater(np.count_nonzero(z), z.size * .35)
                    self.assertAlmostEqual(float(np.median(z[z>0])), 2., places=2)

    def test_grid_mismatch_not_broadcast(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            manifest = {"scene_id":"demo", "frames":[{"frame_id":"f", "intrinsics":{"width":8,"height":4}}]}
            write(p/'manifest.json', manifest)
            np.savez(p/'f.npz', z_m=np.ones((4,8)), mask=np.ones((1,8)))
            write(p/'prediction.json', dict(input_sha256=sha(p/'manifest.json'),source='predicted_rgb_pose',
                                            frames=[dict(frame_id='f', sha256=sha(p/'f.npz'))]))
            with self.assertRaisesRegex(ValueError, 'grid'):
                fuse(p, manifest, p, p/'mesh')


@unittest.skipUnless((Path(__file__).resolve().parents[3]/'AutoRoDe/handoff_hung').is_dir(),
                     "Requires AutoRoDe scan handoff")
class ArchiveTests(unittest.TestCase):
    def test_lidar_import_preserves_staged_reflection_files(self):
        from unittest.mock import patch
        import studio_worker as worker
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            mesh = run / "mesh"
            mesh.mkdir()
            write(mesh / "reflection_report.json", {"enabled": True})
            (mesh / "surface_mesh_before_reflection.ply").write_bytes(b"before")
            (run / "job.ply").write_bytes(b"after")
            write(run / "manifest.json", {})
            write(run / "request.json", dict(mode="job", source="room", package=tmp,
                  manifest_hash=sha(run / "manifest.json"), title="Room", redetect=False, views=12))
            (run / "structure").mkdir()
            write(run / "structure/room_structure.json",
                  dict(status="PARTIAL", walls=[], dimensions={}))
            with patch.object(worker, "ActiveScene"), patch.object(worker, "recognize", return_value="live"):
                worker.process(run, run)
            self.assertEqual((mesh / "surface_mesh.ply").read_bytes(), b"after")
            self.assertEqual((mesh / "surface_mesh_before_reflection.ply").read_bytes(), b"before")
            self.assertTrue(worker.read(mesh / "reflection_report.json")["enabled"])

    def test_reject_duplicate_or_parent_member(self):
        from studio_worker import inspect_zip
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/'a.zip'
            for bad in ['../outside.png', '/absolute', 'RGB/A.PNG']:
                with zipfile.ZipFile(p, 'w') as z:
                    z.writestr('rgb/a.png', b'')
                    z.writestr(bad, b'')
                with self.assertRaises(ValueError):
                    inspect_zip(p)

    def test_colab_rejects_another_room(self):
        from studio_worker import unpack_prediction
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            with zipfile.ZipFile(p/'other.zip', 'w') as z:
                z.writestr('other/prediction.json', json.dumps(dict(scene_id='other',depth='axial_z_m')))
            with self.assertRaisesRegex(ValueError, 'sai lượt quét'):
                unpack_prediction(p/'other.zip', p/'extract', {'scene_id':'current'})

    def test_resolve_device_and_project_room_guard(self):
        import torch
        from unittest.mock import patch
        from reconstruct import resolve_device
        from project_room import view_data
        dev = resolve_device("auto")
        self.assertIn(dev.type, ("cuda", "mps", "cpu"))
        self.assertEqual(resolve_device("cpu"), torch.device("cpu"))
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            work = run / "work"
            (work / "input").mkdir(parents=True)
            write(work / "input/manifest.json", {"scene_id": "s1", "frames": []})
            with patch("project_room.read_phone"):
                with self.assertRaisesRegex(ValueError, "MapAnything"):
                    view_data(run, work, {"mode": "phone", "depth_mode": "mapanything"}, "s1", [{"frame_id": "f0"}])

    def test_studio_api_depth_mode_validation(self):
        import io
        import os
        from fastapi.testclient import TestClient
        root = Path(__file__).resolve().parents[2]
        auto_root = root.parent / "AutoRoDe"
        sys.path[:0] = [str(root / "backend"), str(auto_root)]
        from app.main import create_app
        from app.jobs import Settings
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            os.environ["AUTORODE_ROOT"] = str(auto_root)
            os.environ["ROOMSCAN_STUDIO_ROOT"] = str(t / "studio")
            os.environ["INTERIOR_STATE"] = str(t / "project.json")
            settings = Settings(
                package_root=root / "outputs/T006/packages",
                job_root=t / "jobs",
                regions_config=root / "backend/demo_regions.json",
                web_dist=root / "web/dist",
                timeout_seconds=60,
                queue_limit=3,
                python_executable=sys.executable,
            )
            with TestClient(create_app(settings)) as client:
                r = client.get("/api/studio/runs")
                self.assertEqual(r.status_code, 200)
                self.assertIn("local_mapanything", r.json())
                bad_colab = client.post(
                    "/api/studio/runs",
                    data={"mode": "phone", "depth_mode": "colab"},
                    files={"scan": ("scan.zip", io.BytesIO(b"PK\x05\x06" + b"\x00" * 18), "application/zip")},
                )
                self.assertEqual(bad_colab.status_code, 422)
                bad_mode = client.post(
                    "/api/studio/runs",
                    data={"mode": "phone", "depth_mode": "unknown"},
                    files={"scan": ("scan.zip", io.BytesIO(b"PK\x05\x06" + b"\x00" * 18), "application/zip")},
                )
                self.assertEqual(bad_mode.status_code, 422)


if __name__ == "__main__":
    unittest.main()
