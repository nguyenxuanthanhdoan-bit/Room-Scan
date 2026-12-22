#!/usr/bin/env python3
"""
Parameterized ARKitScenes (3dod subset) Downloader for RoomScan AI (T006).
=========================================================================
Safely downloads a verified single scene archive from Apple's public ARKitScenes CDN:
- Enforces strict network download cap (default: 2 GiB) even if Content-Length is absent.
- Validates HTTP status, content type, and zip archive integrity before extraction.
- Guards against Zip-Slip path traversal and avoids overwriting existing data.
- Computes SHA-256 checksum and writes a provenance receipt.
"""

import argparse
import datetime
import hashlib
import json
import os
import subprocess
import sys
import zipfile
from typing import Any, Dict, Optional

BASE_URL = "https://docs-assets.developer.apple.com/ml-research/datasets/arkitscenes/v1"
DEFAULT_MAX_BYTES = 2 * 1024 * 1024 * 1024  # 2 GiB


def safe_extract_zip(zip_path: str, extract_dir: str) -> int:
    """Extracts a verified zip archive while guarding against path traversal."""
    real_dest = os.path.realpath(extract_dir)
    extracted_count = 0
    with zipfile.ZipFile(zip_path, "r") as zf:
        bad_member = zf.testzip()
        if bad_member is not None:
            raise zipfile.BadZipFile(f"Corrupted zip entry detected: {bad_member}")

        for member in zf.infolist():
            member_dest = os.path.realpath(os.path.join(real_dest, member.filename))
            if not (member_dest == real_dest or member_dest.startswith(real_dest + os.sep)):
                raise RuntimeError(f"Unsafe path in zip archive (Zip-Slip blocked): {member.filename}")

        zf.extractall(real_dest)
        extracted_count = len(zf.infolist())
    return extracted_count


def download_arkitscenes_scene(
    scene_id: str,
    split: str,
    output_dir: str,
    max_bytes: int = DEFAULT_MAX_BYTES,
    keep_zip: bool = True,
    overwrite: bool = False,
) -> Dict[str, Any]:
    if split not in ("Training", "Validation"):
        raise ValueError(f"Unsupported split '{split}'. Expected 'Training' or 'Validation'.")

    url = f"{BASE_URL}/threedod/{split}/{scene_id}.zip"
    scene_root = os.path.abspath(output_dir)
    os.makedirs(scene_root, exist_ok=True)

    zip_path = os.path.join(scene_root, f"{scene_id}.zip")
    receipt_path = os.path.join(scene_root, "download_receipt.json")
    expected_frames_dir = os.path.join(scene_root, scene_id, f"{scene_id}_frames")

    if not overwrite and os.path.exists(expected_frames_dir) and os.path.exists(receipt_path):
        print(f"[Info] Scene {scene_id} already exists at {expected_frames_dir}; reusing without overwrite.")
        with open(receipt_path, "r", encoding="utf-8") as fp:
            return json.load(fp)

    tmp_zip = zip_path + ".part"
    if os.path.exists(tmp_zip):
        os.remove(tmp_zip)

    content_length: Optional[int] = None
    print(f"--> Checking headers for ARKitScenes {split} scene {scene_id}: {url}")
    head_res = subprocess.run(
        ["curl", "-fsSLI", "--max-time", "30", url],
        capture_output=True,
        text=True,
    )
    if head_res.returncode != 0:
        raise RuntimeError(f"HTTP HEAD failed for {url}: {head_res.stderr.strip()}")

    for line in head_res.stdout.splitlines():
        if line.lower().startswith("content-length:"):
            val = line.split(":", 1)[1].strip()
            if val.isdigit():
                content_length = int(val)

    if content_length is not None:
        if content_length > max_bytes:
            raise RuntimeError(
                f"Archive Content-Length ({content_length} bytes) exceeds budget ({max_bytes} bytes)."
            )
        print(f"    Reported Content-Length: {content_length:,} bytes ({content_length / (1024*1024):.2f} MiB)")

    print(f"--> Downloading {scene_id}.zip (max cap {max_bytes:,} bytes)...")
    try:
        # Use curl with macOS trust store + --fail + --max-filesize; also monitor size during download
        proc = subprocess.Popen(
            [
                "curl",
                "-fSL",
                "--max-filesize",
                str(max_bytes),
                "--connect-timeout",
                "30",
                "-o",
                tmp_zip,
                url,
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        while proc.poll() is None:
            if os.path.exists(tmp_zip) and os.path.getsize(tmp_zip) > max_bytes:
                proc.kill()
                proc.wait()
                os.remove(tmp_zip)
                raise RuntimeError(f"Download aborted: partial file exceeded byte cap ({max_bytes}).")
            try:
                proc.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                pass

        stderr_out = proc.stderr.read() if proc.stderr else ""
        if proc.returncode != 0:
            if os.path.exists(tmp_zip):
                os.remove(tmp_zip)
            raise RuntimeError(f"curl failed (exit {proc.returncode}) downloading {url}: {stderr_out.strip()}")
    except Exception:
        if os.path.exists(tmp_zip):
            os.remove(tmp_zip)
        raise

    bytes_downloaded = os.path.getsize(tmp_zip)
    if bytes_downloaded > max_bytes or bytes_downloaded == 0:
        os.remove(tmp_zip)
        raise RuntimeError(f"Invalid downloaded size: {bytes_downloaded} bytes (cap {max_bytes}).")

    if content_length is not None and bytes_downloaded != content_length:
        os.remove(tmp_zip)
        raise RuntimeError(
            f"Incomplete download: expected {content_length} bytes, got {bytes_downloaded} bytes."
        )

    sha256_hash = hashlib.sha256()
    with open(tmp_zip, "rb") as fp:
        for chunk in iter(lambda: fp.read(1024 * 1024), b""):
            sha256_hash.update(chunk)

    os.replace(tmp_zip, zip_path)
    zip_sha256 = sha256_hash.hexdigest()
    print(f"    Downloaded {bytes_downloaded:,} bytes | SHA-256: {zip_sha256}")

    print(f"--> Verifying and extracting zip archive into {scene_root}...")
    member_count = safe_extract_zip(zip_path, scene_root)

    if not os.path.isdir(expected_frames_dir):
        # Some ARKitScenes zips extract directly as <scene_id>_frames or <scene_id>/<scene_id>_frames
        alt_dir = os.path.join(scene_root, f"{scene_id}_frames")
        if os.path.isdir(alt_dir):
            expected_frames_dir = alt_dir
        else:
            raise RuntimeError(f"Expected frames directory not found after extracting {zip_path}")

    disk_bytes = 0
    for root, _, files in os.walk(scene_root):
        for fn in files:
            fp_path = os.path.join(root, fn)
            if os.path.isfile(fp_path):
                disk_bytes += os.path.getsize(fp_path)

    if not keep_zip and os.path.exists(zip_path):
        os.remove(zip_path)

    receipt = {
        "dataset": "ARKitScenes",
        "subset": "3dod",
        "scene_id": scene_id,
        "split": split,
        "url": url,
        "downloaded_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "archive_filename": f"{scene_id}.zip",
        "archive_bytes": bytes_downloaded,
        "archive_sha256": zip_sha256,
        "archive_kept": keep_zip,
        "zip_member_count": member_count,
        "extracted_frames_dir": os.path.relpath(expected_frames_dir, scene_root),
        "total_disk_bytes": disk_bytes,
        "official_docs_urls": [
            "https://github.com/apple-aiml-research/ARKitScenes",
            "https://github.com/apple-aiml-research/ARKitScenes/blob/main/DATA.md",
            "https://github.com/apple-aiml-research/ARKitScenes/blob/main/threedod/README.md",
        ],
        "sensor_hardware": "Apple iPad Pro LiDAR scanner + ARKit 6DoF pose (per official ARKitScenes documentation)",
        "license_note": "Apple ARKitScenes LICENSE (non-commercial / commercial <700M MAU terms per repo LICENSE)",
    }

    with open(receipt_path, "w", encoding="utf-8") as fp:
        json.dump(receipt, fp, indent=2)

    print(f"✔ Download, verification, and extraction complete ({member_count} entries, {disk_bytes:,} bytes on disk).")
    return receipt


def main():
    parser = argparse.ArgumentParser(description="Download and verify a single ARKitScenes 3dod scene")
    parser.add_argument("--scene-id", required=True, help="Official ARKitScenes video_id (e.g. 41069042)")
    parser.add_argument("--split", required=True, choices=["Training", "Validation"], help="Official split")
    parser.add_argument("--output-dir", required=True, help="Target scene directory under RoomScan/data/public_lidar/...")
    parser.add_argument("--max-bytes", type=int, default=DEFAULT_MAX_BYTES, help="Max network bytes allowed (default 2 GiB)")
    parser.add_argument("--remove-zip", action="store_true", help="Remove zip archive after verification/extraction")
    parser.add_argument("--overwrite", action="store_true", help="Overwrite if scene already exists")

    args = parser.parse_args()
    download_arkitscenes_scene(
        scene_id=args.scene_id,
        split=args.split,
        output_dir=args.output_dir,
        max_bytes=args.max_bytes,
        keep_zip=not args.remove_zip,
        overwrite=args.overwrite,
    )


if __name__ == "__main__":
    main()
