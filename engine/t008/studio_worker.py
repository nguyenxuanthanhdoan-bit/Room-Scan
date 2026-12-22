"""Execute one isolated scan → geometry → semantics run for the local studio."""
import json
import os
import re
import shutil
import sys
import tempfile
import traceback
import zipfile
from pathlib import Path

import cv2
import numpy as np

from check_ios_zip import verify_ios_zip
from package import read, sha, write
from reconstruct import CLEAN_PRESET, fuse, predict
from stereo import predict_stereo

ROOT = Path(__file__).resolve().parents[2]
AUTO = Path(os.environ.get("AUTORODE_ROOT", ROOT.parent / "AutoRoDe"))
HANDOFF = AUTO / "handoff_hung"
sys.path[:0] = [str(ROOT / "engine"), str(HANDOFF / "engine/scene_json")]
from common import Scene
from roomscan_engine.layout.extractor import extract_room_structure_from_mesh_or_manifest


def progress(run, stage, **fields):
    tmp = run / "progress.tmp"
    write(tmp, dict(stage=stage, **fields))
    tmp.replace(run / "progress.json")


def inspect_zip(path):
    with zipfile.ZipFile(path) as z:
        infos = z.infolist()
        if len(infos) > 3000 or sum(i.file_size for i in infos) > 2_000_000_000:
            raise ValueError("Gói giải nén vượt giới hạn 2 GB hoặc 3.000 file.")
        seen = set()
        for entry in infos:
            name = entry.filename.rstrip("/")
            if (not re.fullmatch(r"[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)*", name)
                    or any(p in (".", "..") for p in name.split("/"))
                    or name.casefold() in seen or entry.file_size > 16_000_000
                    or (entry.external_attr >> 16) & 0o170000 == 0o120000):
                raise ValueError("Đường dẫn, kích thước hoặc tên file trong ZIP không hợp lệ.")
            seen.add(name.casefold())


def read_phone(archive, dest):
    inspect_zip(archive)
    with zipfile.ZipFile(archive) as z:
        if "manifest.json" not in z.namelist():
            raise ValueError("Hãy chọn ZIP gốc do RoomScanRecorder xuất, có manifest.json ngay bên trong.")
        m = json.loads(z.read("manifest.json"))
        if not re.fullmatch(r"[a-zA-Z0-9_-]{1,100}", m.get("scene_id", "")):
            raise ValueError("Mã lượt quét không hợp lệ.")
        if not 2 <= len(m["frames"]) <= 600:
            raise ValueError("Gói cần từ 2 đến 600 ảnh. Hãy dùng một lượt quét ngắn hơn nếu quá giới hạn.")
        if any(not re.fullmatch(r"[a-zA-Z0-9_-]{1,100}", f["frame_id"]) for f in m["frames"]):
            raise ValueError("Mã ảnh không hợp lệ.")
        if any(f["intrinsics"]["width"] != 640 or f["intrinsics"]["height"] != 480
               for f in m["frames"]):
            raise ValueError("Gói iPhone cần ảnh 640 × 480.")
        summary = verify_ios_zip(archive)
        z.extractall(dest)
    return {k: summary[k] for k in ("frame_count", "scene_id", "duration_sec", "path_length_m")}


def unpack_prediction(archive, dest, manifest):
    inspect_zip(archive)
    with zipfile.ZipFile(archive) as z:
        z.extractall(dest)
    records = list(dest.rglob("prediction.json"))
    if len(records) != 1:
        raise ValueError("Cần đúng một prediction.json trong ZIP Colab.")
    folder = records[0].parent
    record = read(records[0])
    if record.get("scene_id") != manifest["scene_id"] or record.get("depth") != "axial_z_m":
        raise ValueError("Kết quả Colab sai lượt quét hoặc đơn vị độ sâu.")
    for f in manifest["frames"]:
        with zipfile.ZipFile(folder / (f["frame_id"] + ".npz")) as arrays:
            if sum(i.file_size for i in arrays.infolist()) > 12_000_000:
                raise ValueError("Mảng độ sâu vượt kích thước cho phép.")
    return folder


class ActiveScene(Scene):
    def __init__(self, scene_id, package, mesh, structure, roi, title, depth_dir=None):
        self.id = scene_id
        self.cfg = dict(id=scene_id, title=title, structure_path="structure/room_structure.json")
        self.package = package
        self.manifest = read(package / "manifest.json") if package else {"frames": []}
        self.frames = self.manifest["frames"]
        self.frame_by_id = {f["frame_id"]: f for f in self.frames}
        self.structure = structure
        self.mesh_path = mesh
        self.roi = roi.get("bounds") if roi else None
        self.floor_z = structure["dimensions"]["floor_elevation_z_m"]
        self.ceiling_z = structure["dimensions"]["ceiling_elevation_z_m"]
        self.depth_dir = depth_dir

    def depth_m(self, frame):
        if self.depth_dir is None:
            return super().depth_m(frame)
        depth = cv2.imread(str(self.depth_dir / (frame["frame_id"] + ".png")), cv2.IMREAD_UNCHANGED)
        if depth is None:
            raise ValueError("Thiếu độ sâu đã ghép của frame " + frame["frame_id"])
        return depth.astype(np.float32) / 1000


def match_cache(scene, folder):
    # Never match an uploaded archive solely on its scene ID.
    template = HANDOFF / "outputs/T006/packages" / scene.id
    ref = read(template / "manifest.json")
    known = {f["frame_id"]: f for f in ref["frames"]}
    for item in read(folder / "detections_2d.json")["frames"]:
        fid = item["frame_id"]
        f = scene.frame_by_id.get(fid)
        if not f or fid not in known or sha(scene.package / f["rgb_path"]) != sha(template / known[fid]["rgb_path"]):
            return False
    return True


def find_local_mapanything():
    snapshots = AUTO / "runs/hf/hub/models--facebook--map-anything-apache/snapshots"
    found = next(snapshots.glob("*/model.safetensors"), None)
    return found.parent if found else None


def recognize(scene, target, use_cache, n_views):
    from detect import Detector, detect_scene, draw
    import detect
    from verify_openings import verify_scene
    cached = HANDOFF / "outputs/scene_json" / scene.id
    folder = target / scene.id
    folder.mkdir(parents=True)
    cache_files = ("detections_2d.json", "openings_verify.json", "detections_2d.jpg")
    if use_cache and all((cached / name).is_file() for name in cache_files) and match_cache(scene, cached):
        for filename in cache_files:
            shutil.copyfile(cached / filename, folder / filename)
        return "cached"
    snapshots = AUTO / "runs/hf/hub/models--IDEA-Research--grounding-dino-tiny/snapshots"
    local = next(snapshots.glob("*/model.safetensors"), None)
    if local is None:
        raise ValueError("Chưa cài Grounding DINO cho lượt quét mới.")
    detect.MODEL_ID = str(local.parent)
    detector = Detector(threads=4)
    detect.MODEL_ID = "IDEA-Research/grounding-dino-tiny"
    detector.revision = local.parent.name
    data = detect_scene(scene, detector, n_views, .25, target)
    draw(scene, data, target)
    checked = verify_scene(scene, data, detector, .25)
    checked.update(model=data["model"], model_revision=detector.revision)
    write(folder / "openings_verify.json", checked)
    return "live"


def process(run, scratch):
    config = read(run / "request.json")
    mode = config["mode"]
    source = config["source"]
    roi = config.get("roi")
    progress(run, "validating")
    package = scratch / "input"
    mesh = run / "mesh/surface_mesh.ply"
    depth_dir = None
    info = {}
    if mode == "job":
        package = Path(config["package"])
        if sha(package / "manifest.json") != config["manifest_hash"]:
            raise ValueError("Gói nguồn đã thay đổi sau khi dựng.")
        # The API may already have staged the reflection report and unfiltered mesh.
        mesh.parent.mkdir(exist_ok=True)
        shutil.move(run / "job.ply", mesh)
        info["depth"] = "lidar"
    elif mode == "ply":
        mesh.parent.mkdir()
        shutil.move(run / "upload.ply", mesh)
        info["depth"] = "ply"
    else:
        if mode == "sample":
            with zipfile.ZipFile(ROOT / f"outputs/T008/{source}.zip") as z:
                z.extractall(package)
            predictions = ROOT / "outputs/T008/colab-run-01" / source
            info["depth"] = "mapanything-sample"
        else:
            info.update(read_phone(run / "scan.zip", package))
            source = info["scene_id"]
        m = read(package / "manifest.json")
        info["frame_count"] = len(m["frames"])
        progress(run, "depth", **info)
        options = dict(CLEAN_PRESET) if config["clean"] != "baseline" else {}
        if config["clean"] == "edges":
            options["multiview"] = False
        if mode == "phone" or not (predictions / "prediction.json").is_file():
            if (run / "predictions.zip").exists():
                predictions = unpack_prediction(run / "predictions.zip", scratch / "predictions", m)
                info["depth"] = "mapanything"
            elif config.get("depth_mode", "mapanything") == "mapanything":
                local_model = find_local_mapanything()
                if local_model is None:
                    raise ValueError("Chưa tải mô hình MapAnything trên Mac. Hãy dùng Stereo hoặc tải kết quả Colab.")
                predictions = scratch / "predictions"
                info["depth"] = "mapanything-local"
                predict(
                    package,
                    m,
                    predictions,
                    window=3,
                    limit=0,
                    revision=local_model.name,
                    context=0,
                    spacing=0.3,
                    conf_percentile=10,
                    model_path=local_model,
                    progress_cb=lambda done, total: progress(run, "depth", depth_done=done, depth_total=total, **info),
                )
            else:
                predictions = scratch / "predictions"
                predict_stereo(package, m, predictions)
                info["depth"] = "stereo"
                # Calibrated stereo has metric baselines and no learned confidence map.
                options.pop("scale_iters", None)
                options.pop("conf_pct", None)
        for f in m["frames"]:
            if sha(package / f["rgb_path"]) != f["sha256"]:
                raise ValueError("Ảnh không khớp với manifest.")
        progress(run, "fusion", **info)
        depth_dir = scratch / "depth"
        fuse(package, m, predictions, mesh.parent, options, depth_dir=depth_dir, reflection_filter=config.get("reflection_filter", True))
        mesh_meta = read(mesh.parent / "mesh.json")
        info["used_frames"] = len(m["frames"]) - len(mesh_meta["clean"]["empty_depth_frames"])
        if mesh_meta.get("reflection_filter"):
            info["reflection_filter"] = mesh_meta["reflection_filter"]
    progress(run, "structure", **info)
    if mode == "job":
        structure = read(run / "structure/room_structure.json")
    else:
        structure = extract_room_structure_from_mesh_or_manifest(
            str(run / "structure"), mesh_path=str(mesh), scene_id=source,
            run_id=run.name, roi_config=roi)
    info.update(geometry=structure["status"], walls=len(structure["walls"]),
                dimensions=structure["dimensions"], scene_id=source)
    progress(run, "detecting", **info)
    can_project = (structure["dimensions"].get("floor_elevation_z_m") is not None
                   and len(structure["walls"]) >= 2
                   and (structure.get("manhattan_snapping") or {}).get("dominant_axis_angle_deg") is not None)
    target = run / "objects"
    if mode != "ply":
        scene = ActiveScene(source, package, mesh, structure, roi, config["title"], depth_dir)
        try:
            info["detection"] = recognize(scene, target, mode != "phone" and not config["redetect"], config["views"])
            if depth_dir:
                # Keep only calibrated views used in detection. The room may
                # be selected or edited after the temporary fusion data is gone.
                selected = read(target / source / "detections_2d.json")["frames"]
                cache = run / "projection"
                cache.mkdir()
                for record in selected:
                    name = record["frame_id"] + ".png"
                    shutil.copyfile(depth_dir / name, cache / name)
                write(cache / "manifest.json", scene.manifest)
        except Exception as exc:
            traceback.print_exc()
            info["warning"] = "Lỗi nhận diện đồ đạc. " + str(exc)[:220]
    if can_project:
        from build_scene import build
        if mode == "ply" or "detection" not in info:
            # A standalone mesh supports geometry only.
            scene = ActiveScene(source, None, mesh, structure, roi, config["title"])
            (target / source).mkdir(parents=True, exist_ok=True)
            write(target / source / "detections_2d.json", dict(model="geometry-only", n_frames=0, frames=[]))
        progress(run, "projecting", **info)
        try:
            room, extra = build(source, target, scene=scene)
            info["height_source"] = extra["height_source"]
            info["outline"] = extra["room_frame"]["outline_source"]
            info["room"] = room
        except Exception as exc:
            traceback.print_exc()
            info["warning"] = "Không chiếu được hình học lên mặt bằng. " + str(exc)[:180]
    if "room" not in info:
        info["warning"] = info.get("warning") or "Thiếu sàn hoặc hệ tường để xác định biên. Bạn có thể nhập kích thước đo được."
    folder = target / source
    if folder.is_dir():
        for file in folder.iterdir():
            if file.is_file():
                file.replace(target / file.name)
    progress(run, "done", **info)


if __name__ == "__main__":
    directory = Path(sys.argv[1])
    try:
        with tempfile.TemporaryDirectory(dir=directory, prefix=".work-") as tmp:
            process(directory, Path(tmp))
    except Exception as exc:
        traceback.print_exc()
        progress(directory, "failed", error=str(exc)[:320] or type(exc).__name__)
        sys.exit(1)
