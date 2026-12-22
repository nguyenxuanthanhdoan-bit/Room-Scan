#!/usr/bin/env python3
"""Unit tests for T009 iOS ZIP & trajectory validator (check_ios_zip.py)."""
from __future__ import annotations

import hashlib
import io
import json
import pathlib
import tempfile
import unittest
import zipfile

import numpy as np
from PIL import Image

from check_ios_zip import render_trajectory_plot, verify_ios_zip
from finish_single import finish_single
from package import COORD, sha


def _png_bytes(w: int = 640, h: int = 480) -> bytes:
    buf = io.BytesIO()
    Image.new("RGB", (w, h), (120, 140, 160)).save(buf, format="PNG")
    return buf.getvalue()


def _valid_manifest(rgb_bytes: bytes, n: int = 2) -> dict:
    sha = hashlib.sha256(rgb_bytes).hexdigest()
    frames = []
    for i in range(n):
        frames.append(
            {
                "frame_id": f"frame_{i:05d}",
                "timestamp": 10.0 + i * 0.5,
                "rgb_path": f"rgb/frame_{i:05d}.png",
                "sha256": sha,
                "intrinsics": {"width": 640, "height": 480, "fx": 500.0, "fy": 500.0, "cx": 320.0, "cy": 240.0},
                "pose_c2w": [
                    [1.0, 0.0, 0.0, float(i) * 0.5],
                    [0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 1.4],
                    [0.0, 0.0, 0.0, 1.0],
                ],
                "tracking_quality": "normal",
                "sensor_sync": {
                    "pose_timestamp": 10.0 + i * 0.5,
                    "pose_delta_sec": 0.0,
                    "intrinsics_delta_sec": 0.0,
                    "max_delta_sec": 0.0,
                },
            }
        )
    return {
        "version": "1.0.0",
        "scan_id": "test_scene",
        "scene_id": "test_scene",
        "created_at": "2026-12-16T03:00:00Z",
        "profile": "rgb_pose_v1",
        "capabilities": {"has_rgb": True, "has_depth": False, "has_pose": True, "has_imu": False, "has_video": False},
        "coordinate_system": COORD,
        "units": {"spatial_coordinates": "meters", "depth_values": "millimeters", "timestamps": "seconds"},
        "synchronization": {"clock_type": "monotonic_capture_session", "max_allowed_timestamp_diff_sec": 0.05},
        "frames": frames,
    }


def _write_zip(path: pathlib.Path, manifest: dict | None, files: dict[str, bytes], manifest_key: str = "manifest.json") -> None:
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_STORED) as zf:
        if manifest is not None:
            zf.writestr(manifest_key, json.dumps(manifest).encode("utf-8"))
        for k, v in files.items():
            zf.writestr(k, v)


class TestIOSZip(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = pathlib.Path(self.tmp.name)
        self.img = _png_bytes(640, 480)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_valid_zip_and_plot(self) -> None:
        zp = self.root / "ok.zip"
        m = _valid_manifest(self.img, n=3)
        files = {f["rgb_path"]: self.img for f in m["frames"]}
        _write_zip(zp, m, files)
        summary = verify_ios_zip(zp)
        self.assertEqual(summary["frame_count"], 3)
        self.assertEqual(summary["path_length_m"], 1.0)
        plot = render_trajectory_plot(summary, self.root / "traj.png")
        self.assertTrue(plot.is_file() and plot.stat().st_size > 1000)

    def test_reject_wrapper_folder(self) -> None:
        zp = self.root / "wrapped.zip"
        m = _valid_manifest(self.img)
        files = {f"scan/{f['rgb_path']}": self.img for f in m["frames"]}
        _write_zip(zp, m, files, manifest_key="scan/manifest.json")
        with self.assertRaisesRegex(ValueError, "Outside|Unexpected|Missing manifest"):
            verify_ios_zip(zp)

    def test_reject_missing_image(self) -> None:
        zp = self.root / "missing.zip"
        m = _valid_manifest(self.img)
        _write_zip(zp, m, {"rgb/frame_00000.png": self.img})
        with self.assertRaisesRegex(ValueError, "missing image"):
            verify_ios_zip(zp)

    def test_reject_bad_sha256(self) -> None:
        zp = self.root / "bad_sha.zip"
        m = _valid_manifest(self.img)
        m["frames"][0]["sha256"] = "0" * 64
        files = {f["rgb_path"]: self.img for f in m["frames"]}
        _write_zip(zp, m, files)
        with self.assertRaisesRegex(ValueError, "sha256 mismatch"):
            verify_ios_zip(zp)

    def test_reject_wrong_intrinsics_size(self) -> None:
        zp = self.root / "bad_k.zip"
        m = _valid_manifest(self.img)
        m["frames"][0]["intrinsics"]["width"] = 1280
        files = {f["rgb_path"]: self.img for f in m["frames"]}
        _write_zip(zp, m, files)
        with self.assertRaisesRegex(ValueError, "expected 640x480"):
            verify_ios_zip(zp)

    def test_reject_duplicate_timestamp(self) -> None:
        zp = self.root / "dup_ts.zip"
        m = _valid_manifest(self.img)
        m["frames"][1]["timestamp"] = m["frames"][0]["timestamp"]
        files = {f["rgb_path"]: self.img for f in m["frames"]}
        _write_zip(zp, m, files)
        with self.assertRaises(ValueError):
            verify_ios_zip(zp)

    def test_reject_invalid_pose(self) -> None:
        zp = self.root / "bad_pose.zip"
        m = _valid_manifest(self.img)
        m["frames"][0]["pose_c2w"][0][0] = 2.0  # non-orthonormal
        files = {f["rgb_path"]: self.img for f in m["frames"]}
        _write_zip(zp, m, files)
        with self.assertRaises(ValueError):
            verify_ios_zip(zp)

    def test_finish_single_end_to_end_and_scene_mismatch(self) -> None:
        in_zip = self.root / "room_smoke.zip"
        m = _valid_manifest(self.img, n=4)
        m["scan_id"] = "room_smoke"
        m["scene_id"] = "room_smoke"
        manifest_bytes = json.dumps(m).encode("utf-8")
        with zipfile.ZipFile(in_zip, "w", compression=zipfile.ZIP_STORED) as zf:
            zf.writestr("manifest.json", manifest_bytes)
            for f in m["frames"]:
                zf.writestr(f["rgb_path"], self.img)

        pred_zip = self.root / "room_smoke-predictions.zip"
        rng = np.random.default_rng(7)
        rows = []
        pred_dir = self.root / "pred_build"
        pred_dir.mkdir()
        for f in m["frames"]:
            z_m = np.full((480, 640), 2.0, dtype=np.float32)
            conf = rng.uniform(0.5, 1.0, size=(480, 640)).astype(np.float32)
            mask = np.ones((480, 640), dtype=bool)
            npz_path = pred_dir / f"{f['frame_id']}.npz"
            np.savez(npz_path, z_m=z_m, confidence=conf, mask=mask)
            rows.append({"frame_id": f["frame_id"], "sha256": sha(npz_path)})

        pred_meta = {
            "scene_id": "room_smoke",
            "input_sha256": hashlib.sha256(manifest_bytes).hexdigest(),
            "source": "predicted_rgb_pose",
            "frames": rows,
        }
        with zipfile.ZipFile(pred_zip, "w") as zf:
            zf.writestr("room_smoke/prediction.json", json.dumps(pred_meta).encode("utf-8"))
            for r in rows:
                zf.write(pred_dir / f"{r['frame_id']}.npz", arcname=f"room_smoke/{r['frame_id']}.npz")

        out_dir = self.root / "fused_clean"
        ply = finish_single(in_zip, pred_zip, out_dir, clean=True)
        self.assertTrue(ply.is_file() and ply.stat().st_size > 0)
        self.assertTrue((out_dir / "trajectory.png").is_file())
        self.assertTrue((out_dir / "mesh" / "mesh.json").is_file())

        bad_pred_zip = self.root / "wrong_scene-predictions.zip"
        bad_meta = dict(pred_meta, scene_id="other_scene")
        with zipfile.ZipFile(bad_pred_zip, "w") as zf:
            zf.writestr("other_scene/prediction.json", json.dumps(bad_meta).encode("utf-8"))
            for r in rows:
                zf.write(pred_dir / f"{r['frame_id']}.npz", arcname=f"other_scene/{r['frame_id']}.npz")
        with self.assertRaisesRegex(ValueError, "scene_id mismatch"):
            finish_single(in_zip, bad_pred_zip, self.root / "fused_fail", clean=True)


if __name__ == "__main__":
    unittest.main()
