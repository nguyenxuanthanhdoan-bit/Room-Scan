#!/usr/bin/env python3
"""Fuse a single arbitrary <scene_id>.zip + <scene_id>-predictions.zip (from T008-Colab-single.ipynb) on Mac."""
from __future__ import annotations

import argparse
import pathlib
import subprocess
import sys
import tempfile
import zipfile

from check_ios_zip import render_trajectory_plot, verify_ios_zip
from package import read, sha


def build_colab_engine_zip(out_zip: pathlib.Path) -> pathlib.Path:
    t008_dir = pathlib.Path(__file__).resolve().parent
    out_zip.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for fname in ("reconstruct.py", "package.py", "filters.py"):
            zf.write(t008_dir / fname, arcname=fname)
    return out_zip


def _safe_extract(archive: pathlib.Path, dest: pathlib.Path) -> None:
    dest_resolved = dest.resolve()
    with zipfile.ZipFile(archive, "r") as zf:
        for info in zf.infolist():
            target = (dest_resolved / info.filename).resolve()
            if target != dest_resolved and dest_resolved not in target.parents:
                raise ValueError(f"Unsafe ZIP member path: {info.filename}")
        zf.extractall(dest_resolved)


def _locate_prediction_dir(pred_root: pathlib.Path, scene_id: str) -> pathlib.Path:
    if (pred_root / "prediction.json").is_file():
        return pred_root
    if (pred_root / scene_id / "prediction.json").is_file():
        return pred_root / scene_id
    candidates = list(pred_root.glob("*/prediction.json"))
    if len(candidates) == 1:
        return candidates[0].parent
    raise FileNotFoundError(f"Could not locate prediction.json for scene {scene_id!r} inside {pred_root}")


def finish_single(
    input_zip: pathlib.Path,
    predictions_zip: pathlib.Path,
    output_dir: pathlib.Path,
    clean: bool = True,
    multiview: bool = True,
    allow_any_resolution: bool = False,
) -> pathlib.Path:
    if output_dir.exists():
        raise FileExistsError(f"Output directory already exists: {output_dir}")

    summary = verify_ios_zip(input_zip, allow_any_resolution=allow_any_resolution)
    scene_id = summary["scene_id"]
    output_dir.mkdir(parents=True, exist_ok=False)
    render_trajectory_plot(summary, output_dir / "trajectory.png")

    with tempfile.TemporaryDirectory(prefix="t009_finish_") as tmpdir:
        tmp = pathlib.Path(tmpdir)
        pkg_dir = tmp / "input"
        pred_extract = tmp / "preds"
        pkg_dir.mkdir()
        pred_extract.mkdir()
        _safe_extract(input_zip, pkg_dir)
        _safe_extract(predictions_zip, pred_extract)

        pred_dir = _locate_prediction_dir(pred_extract, scene_id)
        pred_meta = read(pred_dir / "prediction.json")
        if pred_meta.get("scene_id") != scene_id:
            raise ValueError(f"scene_id mismatch: prediction={pred_meta.get('scene_id')!r} vs zip={scene_id!r}")
        if pred_meta.get("input_sha256") != sha(pkg_dir / "manifest.json"):
            raise ValueError("input_sha256 mismatch against manifest.json")
        if pred_meta.get("source") != "predicted_rgb_pose":
            raise ValueError(f"Unexpected prediction source: {pred_meta.get('source')!r}")

        cmd = [
            sys.executable,
            str(pathlib.Path(__file__).with_name("reconstruct.py")),
            str(pkg_dir),
            str(output_dir / "mesh"),
            "--mode",
            "rgb_pose",
            "--predictions",
            str(pred_dir),
        ]
        if clean:
            cmd.append("--clean")
            if not multiview:
                cmd.append("--no-multiview")
        subprocess.run(cmd, check=True)
    return output_dir / "mesh" / "surface_mesh.ply"


def main() -> int:
    parser = argparse.ArgumentParser(description="Fuse single T009 iOS ZIP + Colab predictions ZIP on Mac")
    parser.add_argument("input_zip", type=pathlib.Path, nargs="?")
    parser.add_argument("predictions_zip", type=pathlib.Path, nargs="?")
    parser.add_argument("output_dir", type=pathlib.Path, nargs="?")
    parser.add_argument("--no-clean", action="store_true", help="Disable --clean filter preset")
    parser.add_argument("--no-multiview", action="store_true", help="Keep --clean confidence+edge+scale but disable multiview")
    parser.add_argument("--allow-any-resolution", action="store_true", help="Allow non-640x480 packages")
    parser.add_argument("--make-colab-engine", type=pathlib.Path, default=None, help="Build helper engine zip for Colab")
    args = parser.parse_args()

    if args.make_colab_engine is not None:
        out = build_colab_engine_zip(args.make_colab_engine)
        print(f"ENGINE_ZIP={out}")
        return 0
    if not (args.input_zip and args.predictions_zip and args.output_dir):
        parser.error("Require input_zip predictions_zip output_dir (or --make-colab-engine)")

    ply = finish_single(
        args.input_zip,
        args.predictions_zip,
        args.output_dir,
        clean=not args.no_clean,
        multiview=not args.no_multiview,
        allow_any_resolution=args.allow_any_resolution,
    )
    print(f"SURFACE_MESH_PLY={ply}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
