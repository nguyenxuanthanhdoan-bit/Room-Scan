"""Reproject the run's verified detections in one edited room (world XY, metres)."""
import math
import shutil
import sys
import zipfile
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
from shapely import intersects_xy
from shapely.geometry import Polygon, Point

from studio_worker import ActiveScene, ROOT, read_phone, unpack_prediction, predict_stereo
from package import read, sha, write
from reconstruct import filtered_depths
from build_scene import build


def view_data(run, work, cfg, source, records):
    if not records:
        return None, None
    if cfg["mode"] == "job":
        package = Path(cfg["package"])
        if sha(package / "manifest.json") != cfg["manifest_hash"]:
            raise ValueError("Gói LiDAR đã đổi. Hãy dựng lại.")
        return package, None
    cache = run / "projection"
    if (cache / "manifest.json").exists():
        return cache, cache

    # Old runs did not retain depth. Replay just the depth filters, never
    # substitute LiDAR for a predicted depth or re-run the object detector.
    package = work / "input"
    if cfg["mode"] == "sample":
        with zipfile.ZipFile(ROOT / f"outputs/T008/{source}.zip") as archive:
            archive.extractall(package)
        prediction = ROOT / "outputs/T008/colab-run-01" / source
    else:
        read_phone(run / "scan.zip", package)
        manifest = read(package / "manifest.json")
        if (run / "predictions.zip").exists():
            prediction = unpack_prediction(run / "predictions.zip", work / "pred", manifest)
        elif cfg.get("depth_mode") == "mapanything":
            raise ValueError("Thiếu bản đồ độ sâu đã lưu của lượt MapAnything. Hãy dựng lại lượt quét này.")
        else:
            prediction = work / "pred"
            predict_stereo(package, manifest, prediction)
    report = read(run / "mesh/mesh.json")
    if cfg["mode"] == "sample" and report["prediction_sha256"] != sha(prediction / "prediction.json"):
        raise ValueError("Dự đoán đã đổi. Hãy dựng lại từ cùng bộ ảnh.")
    _, frames, depths, masks, _ = filtered_depths(
        package, read(package / "manifest.json"), prediction, report["clean"]["options"])
    wanted = {r["frame_id"] for r in records}
    for f, z, mask in zip(frames, depths, masks, strict=True):
        if f["frame_id"] in wanted:
            mm = np.where(mask & (z >= .1) & (z <= 5), z * 1000, 0).round().astype(np.uint16)
            if not cv2.imwrite(str(work / (f["frame_id"] + ".png")), mm):
                raise OSError("Không lưu được độ sâu.")
    return package, work


def wall_segments(ring, open_edges):
    walls = []
    for i, a in enumerate(ring):
        if i in open_edges:
            continue
        b = ring[(i+1) % len(ring)]
        dx, dy = b-a
        normal = np.array([-dy, dx]) / math.hypot(dx, dy)
        walls.append(dict(wall_id=f"edge_{i}", observed_segment_xy=[a, b],
                          plane_equation=[*normal, 0., -float(a @ normal)]))
    return walls


def openings_for_plan(scene, extra, open_edges, warnings):
    # FormaCAD openings are specified on the four exterior axes. Never
    # relocate a detection from an interior partition to a parallel wall.
    w, d = scene["width_mm"], scene["depth_mm"]
    ring = scene["footprint_mm"]
    openings = []
    for i in open_edges:
        a, b = ring[i], ring[(i+1) % len(ring)]
        if max(a[1], b[1]) <= 5:
            wall = "south"
        elif min(a[1], b[1]) >= d-5:
            wall = "north"
        elif max(a[0], b[0]) <= 5:
            wall = "west"
        elif min(a[0], b[0]) >= w-5:
            wall = "east"
        else:
            warnings.append("Lối mở trên cạnh xiên hoặc góc lõm cần kiểm tra thủ công.")
            continue
        axis = 0 if wall in ("north", "south") else 1
        start, end = sorted((a[axis], b[axis]))
        if end > start:
            openings.append(dict(id=f"entry_{i}", kind="door", wall=wall, offset_mm=start,
                                 width_mm=end-start, sill_mm=0, height_mm=min(2050, scene["height_mm"]), hinge="none"))
    if openings:
        warnings.append("Giữ lối mở chưa có cánh. Chiều cao ô cửa là ước tính. Chọn bản lề nếu có cửa mở vào trong.")
    for item, meta in zip(scene["openings"], extra["openings"], strict=True):
        side = item["wall"]
        horizontal = side in ("north", "south")
        edge = {"west":0, "south":0, "north":d, "east":w}[side]
        start, end = item["offset_mm"], item["offset_mm"]+item["width_mm"]
        if (any(abs(p[int(horizontal)]-edge)>5 for p in meta["endpoints_room_mm"])
                or start < 0 or end > (w if horizontal else d)
                or item["height_mm"]+item["sill_mm"] > scene["height_mm"]):
            warnings.append("Bỏ một cửa không khớp với biên phòng. Kiểm tra lại trên ảnh.")
            continue
        if not any(o["wall"] == side and start < o["offset_mm"]+o["width_mm"]
                   and end > o["offset_mm"] for o in openings):
            openings.append(item)
    return openings


def project(run, work):
    cfg, info = read(run / "request.json"), read(run / "progress.json")
    scope = read(work / "scope.json")
    structure = read(run / "structure/room_structure.json")
    if scope["run_id"] != structure["run_id"]:
        raise ValueError("Phòng đã chọn không thuộc lượt dựng này.")
    source = info["scene_id"]
    ring = np.array(scope["outline_xy"], dtype=float)
    polygon = Polygon(ring)
    edges = np.roll(ring, -1, axis=0) - ring
    lengths = np.linalg.norm(edges, axis=1)
    if (not polygon.is_valid or polygon.area < .25 or lengths.min() < .009
            or np.ptp(ring,axis=0).max() > 29):
        raise ValueError("Kiểm tra lại biên phòng và các góc đã sửa.")
    floor = structure["dimensions"]["floor_elevation_z_m"]
    height = scope["height_m"]
    if floor is None:
        raise ValueError("Lượt này chưa xác định được sàn.")
    open_edges = scope["open_edges"]
    if any(i >= len(ring) for i in open_edges):
        raise ValueError("Vị trí lối mở không hợp lệ.")
    mesh = o3d.io.read_triangle_mesh(str(run / "mesh/surface_mesh.ply"))
    points = np.asarray(mesh.vertices)
    keep = intersects_xy(polygon, points[:,0], points[:,1])
    keep &= (points[:,2] >= floor-.1) & (points[:,2] <= floor+height+.1)
    if scope["room_index"]:
        # The browser passes a mask on the *original* vertices, excluding
        # discarded components, corridor and all synthetic backing surfaces.
        mask = np.fromfile(work / "retained.bin", dtype=np.uint8)
        if len(mask) != len(keep):
            raise ValueError("Mesh đã đổi. Hãy mở lại đúng lượt dựng.")
        keep &= mask == 1
    if keep.sum() < 3:
        raise ValueError("Không có đủ điểm của mesh trong biên đã chọn.")
    mesh.remove_vertices_by_mask(~keep)
    mesh_path = work / "selected.ply"
    if not o3d.io.write_triangle_mesh(str(mesh_path),mesh):
        raise ValueError("Không lưu được vùng quét.")
    angle = (structure.get("manhattan_snapping") or {}).get("dominant_axis_angle_deg")
    if angle is None:
        x,y = edges[lengths.argmax()]
        angle = math.degrees(math.atan2(y,x))
    structure.update(footprint=dict(is_closed=True,vertices_xy=ring.tolist()),
                     manhattan_snapping=dict(dominant_axis_angle_deg=angle),
                     walls=wall_segments(ring,open_edges))
    structure["dimensions"]["ceiling_elevation_z_m"] = floor + height
    target = work / "objects"
    folder = target / source
    folder.mkdir(parents=True)
    for key in ("detections_2d.json","openings_verify.json"):
        if info.get("detection"):
            shutil.copyfile(run / "objects" / key, folder / key)
    if not info.get("detection"):
        write(folder / "detections_2d.json", dict(model="geometry-only", n_frames=0, frames=[]))
    records = read(folder / "detections_2d.json")["frames"]
    package, depth = view_data(run, work, cfg, source, records)
    label = "Phòng " + str(scope["room_index"]) if scope["room_index"] else "Toàn cảnh"
    title = f"{cfg['title']} · {label}"
    active = ActiveScene(source,package,mesh_path,structure,None,title,depth)
    room, extra = build(source,target,scene=active)
    result = room["scene"]
    result["id"] = f"{run.name}-room-{scope['room_index']}"
    result["footprint_mm"] = extra["room_frame"]["footprint_mm"]
    plan = Polygon(result["footprint_mm"])
    warnings = []
    # Native polygon support replaces the legacy rectangular void boxes.
    result["obstacles"] = [o for o in result["obstacles"] if o["kind"] != "structure"
                           and o["width_mm"] > 0 and o["depth_mm"] > 0
                           and plan.covers(Point(o["center_mm"]))]
    result["openings"] = openings_for_plan(result,extra,open_edges,warnings)
    if not records:
        warnings.append("Chưa có nhận diện từ ảnh. Bổ sung cửa và vật cản theo thực tế.")
    return dict(room=room, warnings=warnings, vertices=int(keep.sum()), views=len(records),
                area_m2=polygon.area, source=source, room_index=scope["room_index"])


if __name__ == "__main__":
    directory = Path(sys.argv[2])
    try:
        write(directory / "result.json", project(Path(sys.argv[1]), directory))
    except ValueError as exc:
        write(directory / "result.json", dict(error=str(exc)[:240]))
