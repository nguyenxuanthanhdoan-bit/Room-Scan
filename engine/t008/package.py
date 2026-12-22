"""Portable RGB / calibrated camera input for T008."""
import argparse
import hashlib
import json
import re
import tempfile
import zipfile
from pathlib import Path

import cv2
import numpy as np

COORD = dict(world_frame="right_handed_z_up_gravity_aligned", camera_frame="pinhole_opencv_x_right_y_down_z_forward", pose_convention="camera_to_world_4x4_rigid")
KEYS = ("frame_id", "timestamp", "intrinsics", "pose_c2w")


def read(path):
    return json.loads(Path(path).read_text())


def write(path, obj):
    Path(path).write_text(json.dumps(obj, indent=2, allow_nan=False))


def sha(path):
    with Path(path).open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def validate(root, m):
    if m["coordinate_system"] != COORD or m["units"]["spatial_coordinates"] != "meters" or m["units"]["timestamps"] != "seconds":
        raise ValueError("Expected OpenCV c2w, Z-up, metres and seconds")
    seen = set()
    last = -np.inf
    if not m["frames"]:
        raise ValueError("No frames")
    for f in m["frames"]:
        fid, ts, k, pose = (f[key] for key in KEYS)
        if not re.fullmatch(r"[\w-]+", fid) or fid in seen or not np.isfinite(ts) or ts <= last:
            raise ValueError("Invalid ID or timestamp")
        seen.add(fid)
        last = ts
        pose = np.asarray(pose)
        r = pose[:3, :3]
        if pose.shape != (4, 4) or not np.isfinite(pose).all() or not np.allclose(pose[3], [0,0,0,1]) or not np.allclose(r.T @ r, np.eye(3), atol=1e-4) or abs(np.linalg.det(r)-1)>1e-4:
            raise ValueError("Invalid rigid pose")
        path = (root / f["rgb_path"]).resolve()
        if not path.is_relative_to(root.resolve()):
            raise ValueError("RGB path outside package")
        img = cv2.imread(str(path))
        if img is None or img.shape[:2] != (k["height"], k["width"]) or not np.isfinite([k[key] for key in ("fx","fy","cx","cy")]).all() or min(k["fx"],k["fy"]) <= 0:
            raise ValueError("Invalid RGB/calibration")


def bundle(root, output):
    source = read(root/"manifest.json")
    validate(root, source)
    frames = []
    with zipfile.ZipFile(output, "x") as z:
        for f in source["frames"]:
            path = root/f["rgb_path"]
            relative = "rgb/" + f["frame_id"] + path.suffix.lower()
            z.write(path, relative)
            frames.append(dict({key:f[key] for key in KEYS}, rgb_path=relative, sha256=sha(path)))
        m = dict(profile="rgb_pose_v1", scene_id=source.get("scene_id") or source["source"]["dataset_provenance"]["scene_id"], coordinate_system=COORD, units=dict(spatial_coordinates="meters",timestamps="seconds"), capabilities=dict(has_depth=False,has_rgb=True,has_pose=True), frames=frames)
        z.writestr("manifest.json", json.dumps(m,allow_nan=False))


def video(path, sidecar, output, tolerance):
    m = read(sidecar)
    if not np.isfinite(tolerance) or tolerance < 0:
        raise ValueError("Invalid timestamp tolerance")
    camera = m["frames"]
    with tempfile.TemporaryDirectory() as d:
        root = Path(d)
        cap = cv2.VideoCapture(str(path))
        try:
            cap.set(cv2.CAP_PROP_ORIENTATION_AUTO, 0)
            if cap.get(cv2.CAP_PROP_ORIENTATION_META) % 360:
                raise ValueError("Normalize rotated video and calibration before import")
            i = 0
            while True:
                ok, img = cap.read()
                if not ok:
                    break
                pts = cap.get(cv2.CAP_PROP_POS_MSEC)/1000
                if i >= len(camera) or not np.isfinite(pts) or abs(pts-camera[i]["timestamp"]) > tolerance:
                    raise ValueError("Video PTS and camera sidecar disagree")
                f = camera[i]
                f["rgb_path"] = f"rgb_{i}.png"
                if not cv2.imwrite(str(root/f["rgb_path"]),img):
                    raise OSError("PNG export failed")
                i += 1
            if i != len(camera):
                raise ValueError("Camera/frame count mismatch")
        finally:
            cap.release()
        write(root/"manifest.json",m)
        bundle(root, output)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("input",type=Path)
    p.add_argument("output_zip",type=Path)
    p.add_argument("--camera",type=Path)
    p.add_argument("--tolerance",type=float,default=.005)
    a=p.parse_args()
    if a.camera:
        video(a.input,a.camera,a.output_zip,a.tolerance)
    else:
        bundle(a.input,a.output_zip)
