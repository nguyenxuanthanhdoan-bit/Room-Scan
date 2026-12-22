#!/usr/bin/env python3
"""Strict verifier and trajectory visualizer for T009 iPhone RGB+Pose ZIP packages.

Validates:
- Single-ZIP structure (manifest.json + rgb/<frame_id>.png at archive root; no parent dir,
  symlinks, hidden/temp files, depth/, or .mp4 by default)
- manifest.json schema matching engine/t008/package.py (rgb_pose_v1, scene_id,
  capabilities booleans, coordinate_system, units, monotonic timestamps, rigid poses,
  positive finite intrinsics matched to PNG dimensions, per-frame SHA-256)
- Optional matplotlib plot of camera trajectory and +Z look vectors onto XY / 3D axes.
"""
from __future__ import annotations

import argparse
import hashlib
import io
import json
import math
import pathlib
import sys
import tempfile
import zipfile
from typing import Any

import numpy as np
from PIL import Image

from package import COORD, validate as validate_base_package


FORBIDDEN_PREFIXES = ("__MACOSX/", "./", "/")
FORBIDDEN_NAMES = {".DS_Store", "Thumbs.db"}


def _is_symlink_zipinfo(info: zipfile.ZipInfo) -> bool:
    mode = (info.external_attr >> 16) & 0o170000
    return mode == 0o120000


def verify_ios_zip(
    zip_path: str | pathlib.Path,
    expected_width: int = 640,
    expected_height: int = 480,
    allow_any_resolution: bool = False,
) -> dict[str, Any]:
    path = pathlib.Path(zip_path).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"ZIP file not found: {path}")

    with zipfile.ZipFile(path, "r") as zf:
        bad = zf.testzip()
        if bad is not None:
            raise ValueError(f"Corrupt ZIP member (CRC mismatch): {bad}")

        infos = zf.infolist()
        if not infos:
            raise ValueError("ZIP archive is empty")

        names: list[str] = []
        for info in infos:
            name = info.filename
            if _is_symlink_zipinfo(info):
                raise ValueError(f"Symlink entry not allowed in ZIP: {name}")
            if name.startswith(FORBIDDEN_PREFIXES) or ".." in pathlib.PurePosixPath(name).parts:
                raise ValueError(f"Unsafe or wrapper path in ZIP: {name}")
            base = pathlib.PurePosixPath(name).name
            if base in FORBIDDEN_NAMES or base.startswith("._") or base.endswith(".tmp"):
                raise ValueError(f"Forbidden temporary/hidden file in ZIP: {name}")
            if name.endswith("/"):
                continue
            if name.startswith("depth/") or name.endswith(".mp4"):
                raise ValueError(f"Forbidden depth/mp4 artifact in rgb_pose ZIP: {name}")
            if name != "manifest.json" and not name.startswith("rgb/"):
                raise ValueError(f"Unexpected archive entry outside manifest.json and rgb/: {name}")
            names.append(name)

        if "manifest.json" not in names:
            raise ValueError("Missing manifest.json at archive root (must not be inside a parent folder)")

        manifest_bytes = zf.read("manifest.json")
        manifest = json.loads(manifest_bytes.decode("utf-8"))

        if manifest.get("profile") != "rgb_pose_v1":
            raise ValueError(f"Expected profile='rgb_pose_v1', got {manifest.get('profile')!r}")
        scene_id = manifest.get("scene_id") or manifest.get("scan_id")
        if not scene_id or not isinstance(scene_id, str):
            raise ValueError("Missing scene_id / scan_id in manifest.json")
        if manifest.get("coordinate_system") != COORD:
            raise ValueError(f"coordinate_system mismatch: {manifest.get('coordinate_system')}")

        caps = manifest.get("capabilities")
        if not isinstance(caps, dict):
            raise ValueError("Missing capabilities object")
        expected_caps = {"has_rgb": True, "has_depth": False, "has_pose": True}
        for key, val in expected_caps.items():
            if caps.get(key) is not val:
                raise ValueError(f"capabilities.{key} must be {val!r}, got {caps.get(key)!r}")
        if manifest.get("depth_specification") is not None:
            raise ValueError("depth_specification must be omitted/null in rgb_pose_v1")

        frames = manifest.get("frames")
        if not isinstance(frames, list) or not frames:
            raise ValueError("manifest.frames must be a non-empty list")

        rgb_archive_set = {n for n in names if n.startswith("rgb/")}
        expected_rgb_set: set[str] = set()
        poses = []
        timestamps = []

        for idx, frame in enumerate(frames):
            rgb_path = frame.get("rgb_path")
            if not isinstance(rgb_path, str) or not rgb_path.startswith("rgb/"):
                raise ValueError(f"Frame {idx}: invalid rgb_path={rgb_path!r}")
            if frame.get("depth_path") is not None:
                raise ValueError(f"Frame {idx}: depth_path must be null/omitted in rgb_pose_v1")
            if rgb_path not in rgb_archive_set:
                raise ValueError(f"Frame {idx}: missing image in ZIP: {rgb_path}")
            expected_rgb_set.add(rgb_path)

            k = frame.get("intrinsics") or {}
            w, h = k.get("width"), k.get("height")
            if not allow_any_resolution and (w != expected_width or h != expected_height):
                raise ValueError(
                    f"Frame {idx} ({frame.get('frame_id')}): expected {expected_width}x{expected_height}, got {w}x{h}"
                )

            png_bytes = zf.read(rgb_path)
            digest = hashlib.sha256(png_bytes).hexdigest()
            declared_sha = frame.get("sha256")
            if declared_sha != digest:
                raise ValueError(
                    f"Frame {idx} ({frame.get('frame_id')}): sha256 mismatch (declared={declared_sha}, actual={digest})"
                )

            with Image.open(io.BytesIO(png_bytes)) as im:
                im_w, im_h = im.size
                if (im_w, im_h) != (w, h):
                    raise ValueError(f"Frame {idx}: PNG dimensions {im_w}x{im_h} != intrinsics {w}x{h}")

            timestamps.append(float(frame["timestamp"]))
            poses.append(np.asarray(frame["pose_c2w"], dtype=np.float64))

        extra_files = rgb_archive_set - expected_rgb_set
        if extra_files:
            raise ValueError(f"Unreferenced files in rgb/: {sorted(extra_files)[:5]}")

        # Run shared T008 base package validation against extracted directory
        with tempfile.TemporaryDirectory(prefix="t009_zip_chk_") as tmpdir:
            tmp_path = pathlib.Path(tmpdir)
            zf.extractall(tmp_path)
            validate_base_package(tmp_path, manifest)

    poses_arr = np.stack(poses, axis=0)
    positions = poses_arr[:, :3, 3]
    look_dirs = poses_arr[:, :3, 2]  # +Z in OpenCV camera convention
    path_length_m = float(np.sum(np.linalg.norm(np.diff(positions, axis=0), axis=1))) if len(positions) > 1 else 0.0
    duration_sec = float(timestamps[-1] - timestamps[0]) if len(timestamps) > 1 else 0.0
    input_sha256 = hashlib.sha256(path.read_bytes()).hexdigest()

    return {
        "zip_path": str(path),
        "input_sha256": input_sha256,
        "scene_id": scene_id,
        "profile": manifest["profile"],
        "frame_count": len(frames),
        "duration_sec": round(duration_sec, 3),
        "path_length_m": round(path_length_m, 3),
        "image_size": [int(frames[0]["intrinsics"]["width"]), int(frames[0]["intrinsics"]["height"])],
        "positions": positions,
        "look_dirs": look_dirs,
    }


def render_trajectory_plot(summary: dict[str, Any], out_png: str | pathlib.Path) -> pathlib.Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    positions = summary["positions"]
    look_dirs = summary["look_dirs"]
    out_path = pathlib.Path(out_png)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    fig = plt.figure(figsize=(10, 4.5), dpi=140)
    ax1 = fig.add_subplot(1, 2, 1)
    ax1.plot(positions[:, 0], positions[:, 1], "-o", markersize=4, color="#2563eb", label="Camera path")
    ax1.quiver(
        positions[:, 0],
        positions[:, 1],
        look_dirs[:, 0],
        look_dirs[:, 1],
        angles="xy",
        scale_units="xy",
        scale=3.0,
        color="#ef4444",
        width=0.006,
        label="+Z look dir",
    )
    ax1.scatter([positions[0, 0]], [positions[0, 1]], color="#16a34a", s=70, zorder=5, label="Start")
    ax1.set_title("Top-down XY (Z-up World)")
    ax1.set_xlabel("X (m)")
    ax1.set_ylabel("Y (m)")
    ax1.axis("equal")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="best", fontsize=8)

    ax2 = fig.add_subplot(1, 2, 2, projection="3d")
    ax2.plot(positions[:, 0], positions[:, 1], positions[:, 2], "-o", markersize=3, color="#2563eb")
    ax2.quiver(
        positions[:, 0],
        positions[:, 1],
        positions[:, 2],
        look_dirs[:, 0],
        look_dirs[:, 1],
        look_dirs[:, 2],
        length=0.25,
        normalize=True,
        color="#ef4444",
    )
    ax2.set_title(f"{summary['scene_id']} ({summary['frame_count']} frames, {summary['path_length_m']}m)")
    ax2.set_xlabel("X (m)")
    ax2.set_ylabel("Y (m)")
    ax2.set_zlabel("Z (m)")

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate T009 iOS RGB+Pose ZIP & plot camera trajectory")
    parser.add_argument("zip_path", type=pathlib.Path, help="Path to <scene_id>.zip exported by iOS app")
    parser.add_argument("--plot", type=pathlib.Path, default=None, help="Output PNG path for camera trajectory + look vectors")
    parser.add_argument("--allow-any-resolution", action="store_true", help="Do not enforce 640x480 strictly")
    args = parser.parse_args(argv)

    summary = verify_ios_zip(args.zip_path, allow_any_resolution=args.allow_any_resolution)
    printable = {k: v for k, v in summary.items() if k not in ("positions", "look_dirs")}
    print(json.dumps(printable, ensure_ascii=False, indent=2))
    if args.plot is not None:
        saved = render_trajectory_plot(summary, args.plot)
        print(f"TRAJECTORY_PLOT={saved}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
