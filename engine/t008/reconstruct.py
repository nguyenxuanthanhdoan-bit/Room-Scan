"""Dual-mode RoomScan CLI. Predicted depth is returned on the input RGB grid.

Defaults reproduce baseline_colab_run_01 exactly (window 3, one keyframe overlap, confidence
percentile 10, no fusion clean-up). New options:
  inference : --context N --spacing M   add N wide-baseline views (>= M metres apart) to every window;
              only the window's own frames are saved, so every frame is still predicted once
  fusion    : --clean (recommended preset) or the individual --conf-pct / --edge-rel / --multiview /
              --scale-iters / --floaters switches, see filters.py
"""
import argparse
import gc
import json
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from package import read, write, sha, validate

MODEL = "facebook/map-anything-apache"
# floaters stays off: in the simulation (simulate.py) it removed real parts of partly scanned rooms
CLEAN_PRESET = dict(conf_pct=30.0, edge_rel=0.08, scale_iters=2, multiview=True, floaters=False)


def calibration(k):
    return np.array([[k["fx"],0,k["cx"]],[0,k["fy"],k["cy"]],[0,0,1]],np.float32)


# ------------------------------------------------------------------ inference planning

def select_context(frames, targets, count, spacing, look_m=1.5):
    """Pick `count` frames outside `targets` that see the targets' look-at point from >= `spacing` away."""
    if count <= 0:
        return []
    poses = [np.asarray(f["pose_c2w"], float) for f in frames]
    centre = np.mean([poses[i][:3, 3] for i in targets], axis=0)
    fwd = np.mean([poses[i][:3, 2] for i in targets], axis=0)
    fwd /= max(np.linalg.norm(fwd), 1e-9)
    look = centre + look_m * fwd
    tset = set(targets)
    cands = []
    for j, (f, p) in enumerate(zip(frames, poses)):
        if j in tset:
            continue
        k = f["intrinsics"]
        cam = p[:3, :3].T @ (look - p[:3, 3])
        if cam[2] < 0.3:
            continue
        u, v = k["fx"] * cam[0] / cam[2] + k["cx"], k["fy"] * cam[1] / cam[2] + k["cy"]
        if not (0.1 * k["width"] <= u <= 0.9 * k["width"] and 0.1 * k["height"] <= v <= 0.9 * k["height"]):
            continue
        cands.append((j, float(np.linalg.norm(p[:3, 3] - centre))))
    # fallback for views whose look-at point is poorly seen (e.g. looking at the floor):
    # any frame facing roughly the same way
    seen = {j for j, _ in cands}
    loose = [(j, float(np.linalg.norm(p[:3, 3] - centre))) for j, p in enumerate(poses)
             if j not in tset and j not in seen and float(p[:3, 2] @ fwd) >= 0.5]
    chosen = []
    for pool, min_d in ((cands, spacing), (cands, spacing / 2), (loose, spacing / 2)):
        for j, d in sorted(pool, key=lambda c: (abs(c[1] - 1.5 * spacing), c[0])):
            if len(chosen) >= count:
                break
            if d < min_d or j in chosen:
                continue
            if all(np.linalg.norm(poses[j][:3, 3] - poses[c][:3, 3]) >= 0.75 * min_d for c in chosen):
                chosen.append(j)
        if len(chosen) >= count:
            break
    return sorted(chosen)


def plan_windows(frames, window, context, spacing):
    """[(targets, context)] covering every frame once as a target (only used when context > 0)."""
    context = min(context, window - 1)
    step = max(1, window - context)
    plan = []
    for pos in range(0, len(frames), step):
        targets = list(range(pos, min(pos + step, len(frames))))
        plan.append((targets, select_context(frames, targets, context, spacing)))
    return plan


def resolve_device(preferred=None):
    import torch
    if preferred and preferred != "auto":
        return torch.device(preferred)
    if torch.cuda.is_available():
        return torch.device("cuda")
    if hasattr(torch.backends, "mps") and torch.backends.mps.is_available():
        return torch.device("mps")
    return torch.device("cpu")


def _empty_cache(dev):
    import torch
    if dev.type == "cuda" and torch.cuda.is_available():
        torch.cuda.empty_cache()
    elif dev.type == "mps" and hasattr(torch, "mps"):
        torch.mps.empty_cache()


def predict(root, m, out, window, limit, revision, context=0, spacing=0.3, conf_percentile=10, model_path=None, device=None, progress_cb=None):
    import torch
    from mapanything.models import MapAnything
    from mapanything.utils.image import preprocess_inputs

    if window < 2 or limit == 1 or limit < 0:
        raise ValueError("Multi-view inference needs at least two views")
    dev = resolve_device(device)
    if dev.type == "cuda":
        use_amp = True
        dtype = "bf16" if torch.cuda.is_bf16_supported() else "fp16"
    else:
        use_amp = False
        dtype = "fp32"

    if model_path is not None:
        model_dir = Path(model_path)
        revision = model_dir.name
        model = MapAnything.from_pretrained(str(model_dir), local_files_only=True).to(dev).eval()
    else:
        from huggingface_hub import model_info
        revision = model_info(MODEL, revision=revision).sha
        model = MapAnything.from_pretrained(MODEL, revision=revision).to(dev).eval()

    frames = m["frames"][:limit or None]
    if len(frames)<2:
        raise ValueError("Need two frames")
    out.mkdir(parents=True,exist_ok=False)
    saved = []
    used_context = {}
    tic = time.monotonic()

    def infer(batch):
        views = []
        for f in batch:
            img=cv2.cvtColor(cv2.imread(str(root/f["rgb_path"])),cv2.COLOR_BGR2RGB)
            views.append(dict(img=img,intrinsics=calibration(f["intrinsics"]),camera_poses=np.array(f["pose_c2w"],np.float32),is_metric_scale=torch.tensor([True])))
        processed=preprocess_inputs(views)
        with torch.inference_mode():
            predictions=model.infer(processed,memory_efficient_inference=True,minibatch_size=1,use_amp=use_amp,amp_dtype=dtype,apply_mask=True,mask_edges=True,apply_confidence_mask=True,confidence_percentile=conf_percentile)
        return processed, predictions

    def save(f, processed_i, pred):
        k=f["intrinsics"]
        scaled=processed_i["intrinsics"].detach().cpu().numpy().reshape(3,3)
        transform=scaled @ np.linalg.inv(calibration(k))
        def restore(key):
            value=pred[key].detach().float().cpu().numpy().squeeze()
            return cv2.warpAffine(value,transform[:2],(k["width"],k["height"]),flags=cv2.INTER_NEAREST|cv2.WARP_INVERSE_MAP)
        z,conf,valid=restore("depth_z"),restore("conf"),restore("mask")>0
        valid &= np.isfinite(z)&np.isfinite(conf)&(z>=.1)&(z<=5)
        filename=f["frame_id"]+".npz"
        np.savez_compressed(out/filename,z_m=np.where(valid,z,0),confidence=conf,mask=valid)
        saved.append(dict(frame_id=f["frame_id"],file=filename,sha256=sha(out/filename)))

    def is_oom(exc):
        return isinstance(exc, torch.cuda.OutOfMemoryError) or (
            isinstance(exc, RuntimeError) and "out of memory" in str(exc).lower()
        )

    try:
        if context <= 0:
            # baseline schedule: consecutive windows sharing one keyframe with a useful metric baseline
            start = 0
            while start < len(frames)-1:
                batch = frames[start:start+window]
                if start:
                    center = np.asarray(batch[1]["pose_c2w"])[:3, 3]
                    candidates = frames[max(0, start - window + 1):start + 1]
                    batch[0] = max(candidates, key=lambda f: np.linalg.norm(np.asarray(f["pose_c2w"])[:3, 3] - center))
                try:
                    processed, predictions = infer(batch)
                except Exception as exc:
                    if not is_oom(exc) or window==2:
                        raise
                    window=max(2,window//2)
                    _empty_cache(dev)
                    continue
                for i,(f,pred) in enumerate(zip(batch,predictions,strict=True)):
                    if start and i==0:
                        continue
                    save(f, processed[i], pred)
                del predictions
                if progress_cb:
                    progress_cb(len(saved), len(frames))
                start+=len(batch)-1
        else:
            pos = 0
            while pos < len(frames):
                ctx_n = min(context, window - 1)
                step = max(1, window - ctx_n)
                targets = list(range(pos, min(pos + step, len(frames))))
                ctx = select_context(frames, targets, ctx_n, spacing)
                if len(targets) + len(ctx) < 2:  # a lone frame with no context: borrow its neighbour
                    ctx = [targets[0] - 1 if targets[0] > 0 else targets[0] + 1]
                batch = [frames[i] for i in targets + ctx]
                try:
                    processed, predictions = infer(batch)
                except Exception as exc:
                    if not is_oom(exc) or window == 2:
                        raise
                    window = max(2, window // 2)
                    _empty_cache(dev)
                    continue
                for i, t in enumerate(targets):
                    save(frames[t], processed[i], predictions[i])
                    used_context[frames[t]["frame_id"]] = [frames[c]["frame_id"] for c in ctx]
                del predictions
                if progress_cb:
                    progress_cb(len(saved), len(frames))
                pos += len(targets)
        if dev.type == "cuda":
            gpu_name = torch.cuda.get_device_name()
            cuda_ver = torch.version.cuda
            vram_bytes = torch.cuda.get_device_properties(0).total_memory
            peak_bytes = torch.cuda.max_memory_allocated()
        else:
            gpu_name = "Apple MPS" if dev.type == "mps" else "CPU"
            cuda_ver = None
            vram_bytes = None
            peak_bytes = None
        write(out/"prediction.json",dict(scene_id=m.get("scene_id") or m.get("scan_id"),input_sha256=sha(root/"manifest.json"),source="predicted_rgb_pose",depth="axial_z_m",model=MODEL,revision=revision,torch=str(torch.__version__),device=dev.type,cuda=cuda_ver,gpu=gpu_name,vram_bytes=vram_bytes,peak_bytes=peak_bytes,duration_s=time.monotonic()-tic,dtype=dtype,window=window,overlap=1 if context<=0 else 0,context=context,spacing_m=spacing,confidence_percentile=conf_percentile,context_frames=used_context or None,frames=saved))
    finally:
        del model
        gc.collect()
        _empty_cache(dev)


# ------------------------------------------------------------------ fusion

def _integrate(root, frames, depths, masks, temp, *, skip_empty=False):
    import open3d as o3d
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
    from mesh_from_scan_package import compute_package_auto_bounds,create_tsdf_volume,integrate_package_mesh
    listed=[]
    for f,depth,mask in zip(frames,depths,masks):
        mm=np.where(mask&(depth>=.1)&(depth<=5),depth*1000,0).round().astype(np.uint16)
        depthfile=f["frame_id"]+".png"
        if not cv2.imwrite(str(temp/depthfile),mm):
            raise OSError("Depth write failed")
        if skip_empty and not mm.any():
            continue
        listed.append(dict(f,rgb_path=str((root/f["rgb_path"]).resolve()),depth_path=depthfile))
    if skip_empty and len(listed) < 2:
        raise ValueError("Không đủ cặp ảnh có độ sâu hợp lệ để ghép. Hãy dịch ngang khi quét.")
    manifest=dict(frames=listed)
    origin,length,voxel,_=compute_package_auto_bounds(str(temp),manifest)
    volume,params=create_tsdf_volume("uniform_tsdf",voxel_length=voxel,sdf_trunc=.12,origin=origin,volume_length=length,max_resolution=350)
    stats=integrate_package_mesh(volume,str(temp),manifest,volume_origin=origin,volume_length=length)
    return volume.extract_triangle_mesh(), params, stats


def filtered_depths(root,m,prediction,clean):
    """Recover the exact depth used for geometry, including for older Studio runs."""
    import filters
    clean = dict(clean or {})
    record=read(prediction/"prediction.json")
    expected_scene = m.get("scene_id") or m.get("scan_id")
    if (
        record["source"]!="predicted_rgb_pose"
        or (record.get("scene_id") is not None and expected_scene and record.get("scene_id") != expected_scene)
        or record["input_sha256"]!=sha(root/"manifest.json")
        or [f["frame_id"] for f in m["frames"]]!=[r["frame_id"] for r in record["frames"]]
    ):
        raise ValueError("Incomplete run or input mismatch")
    frames, depths, masks, confs = m["frames"], [], [], []
    for f,r in zip(frames,record["frames"],strict=True):
        path=prediction/(f["frame_id"]+".npz")
        if sha(path)!=r["sha256"]:
            raise ValueError("Prediction checksum mismatch")
        with np.load(path) as a:
            depth=a["z_m"].astype(np.float64)
            if depth.shape!=(f["intrinsics"]["height"],f["intrinsics"]["width"]) or not np.isfinite(depth).all():
                raise ValueError("Invalid depth grid")
            depths.append(depth)
            mask = a["mask"]
            confidence = a["confidence"] if "confidence" in a.files else None
            if mask.shape != depth.shape or (confidence is not None and confidence.shape != depth.shape):
                raise ValueError("Invalid mask or confidence grid")
            masks.append(mask.astype(bool)&(depth>=.1)&(depth<=5))
            confs.append(confidence)
    report = dict(options=clean, valid_pixels_in=int(sum(m_.sum() for m_ in masks)))
    if clean.get("conf_pct"):
        if any(c is None for c in confs):
            raise ValueError("--conf-pct needs the confidence array in every prediction file")
        masks=[filters.confidence_mask(c,m_,clean["conf_pct"]) for c,m_ in zip(confs,masks)]
        report["after_confidence"]=int(sum(m_.sum() for m_ in masks))
    if clean.get("edge_rel"):
        masks=[filters.edge_mask(d,m_,clean["edge_rel"]) for d,m_ in zip(depths,masks)]
        report["after_edges"]=int(sum(m_.sum() for m_ in masks))
    if clean.get("scale_iters"):
        depths,scales,passes=filters.scale_votes(frames,depths,masks,iters=int(clean["scale_iters"]))
        masks=[m_&(dep>=.1)&(dep<=5) for m_,dep in zip(masks,depths)]
        report["frame_scales"]=dict(passes=passes,min=float(scales.min()),median=float(np.median(scales)),max=float(scales.max()),per_frame=[round(float(s),4) for s in scales])
    if clean.get("multiview"):
        masks,mv=filters.multiview_mask(frames,depths,masks)
        report["after_multiview"]=int(sum(m_.sum() for m_ in masks))
        report["multiview_removed"]=int(sum(s["removed"] for s in mv))
    return record,frames,depths,masks,report


def fuse(root,m,prediction,out,clean=None, *, depth_dir=None, reflection_filter: bool = True):
    import tempfile
    import open3d as o3d
    import filters
    clean = dict(clean or {})
    out.mkdir(parents=True,exist_ok=False)
    record,frames,depths,masks,report = filtered_depths(root,m,prediction,clean)
    raw_masks = [m_.copy() for m_ in masks]
    camera_centers = np.array(
        [np.asarray(f["pose_c2w"], dtype=np.float64)[:3, 3] for f in frames],
        dtype=np.float64,
    )
    reflection_report = {
        "enabled": bool(reflection_filter),
        "applied": False,
        "is_predicted_depth": True,
        "removed_pixels_pre_tsdf": 0,
        "removed_triangles_post_tsdf": 0,
        "removed_vertices_post_tsdf": 0,
        "warnings": [],
    }
    if reflection_filter:
        engine_root = str(Path(__file__).resolve().parents[1])
        if engine_root not in sys.path:
            sys.path.insert(0, engine_root)
        from roomscan_engine.reconstruction.reflection_filter import (
            detect_and_filter_reflections_pre_tsdf,
        )
        def _depth_loader(i, _f):
            return np.where(masks[i], depths[i], 0.0).astype(np.float32)

        def _rgb_loader(i, f):
            img = cv2.imread(str((root / f["rgb_path"]).resolve()), cv2.IMREAD_COLOR)
            if img is None:
                return None
            img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            h, w = depths[i].shape
            if img.shape[0] != h or img.shape[1] != w:
                img = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)
            return img

        filtered_depths_list, stage_a = detect_and_filter_reflections_pre_tsdf(
            frames,
            _depth_loader,
            rgb_loader=_rgb_loader,
            depth_min=0.1,
            depth_max=5.0,
            is_predicted_depth=True,
        )
        masks = [m_ & (fd > 0.0) for m_, fd in zip(masks, filtered_depths_list)]
        reflection_report.update(stage_a)
        report["after_reflection"] = int(sum(m_.sum() for m_ in masks))
        report["reflection_removed_pixels"] = int(stage_a.get("removed_pixels_pre_tsdf", 0))
    # The room detector must project onto the same corrected depth used by TSDF.
    if depth_dir is not None:
        depth_dir.mkdir()
        report["empty_depth_frames"] = [f["frame_id"] for f, mask in zip(frames, masks) if not mask.any()]
        mesh,params,stats=_integrate(root,frames,depths,masks,depth_dir,skip_empty=True)
    else:
        with tempfile.TemporaryDirectory() as d:
            mesh,params,stats=_integrate(root,frames,depths,masks,Path(d))
    if clean.get("floaters"):
        kw=clean["floaters"] if isinstance(clean["floaters"],dict) else {}
        mesh,report["floaters"]=filters.remove_floaters(mesh,**kw)
    if reflection_filter:
        from roomscan_engine.reconstruction.reflection_filter import (
            cleanup_mesh_components_post_tsdf,
        )
        mesh, reflection_report = cleanup_mesh_components_post_tsdf(
            mesh,
            camera_centers=camera_centers,
            reflection_report=reflection_report,
            is_predicted_depth=True,
        )
        reflection_report["after_mesh_vertex_count"] = int(len(mesh.vertices))
        reflection_report["after_mesh_triangle_count"] = int(len(mesh.triangles))
        if reflection_report.get("applied"):
            with tempfile.TemporaryDirectory() as d_before:
                before_mesh, _, _ = _integrate(
                    root, frames, depths, raw_masks, Path(d_before), skip_empty=(depth_dir is not None)
                )
            if clean.get("floaters"):
                kw = clean["floaters"] if isinstance(clean["floaters"], dict) else {}
                before_mesh, _ = filters.remove_floaters(before_mesh, **kw)
            reflection_report["before_mesh_vertex_count"] = int(len(before_mesh.vertices))
            reflection_report["before_mesh_triangle_count"] = int(len(before_mesh.triangles))
            if before_mesh.has_triangles():
                o3d.io.write_triangle_mesh(str(out / "surface_mesh_before_reflection.ply"), before_mesh)
    public_reflection_report = {k: v for k, v in reflection_report.items() if k != "wall_planes"}
    write(out / "reflection_report.json", public_reflection_report)
    path=out/"surface_mesh.ply"
    if not mesh.has_triangles() or not mesh.has_vertex_colors() or not o3d.io.write_triangle_mesh(str(path),mesh) or not o3d.io.read_triangle_mesh(str(path)).has_vertex_colors():
        raise ValueError("Missing colored surface")
    write(out/"mesh.json",dict(source=record["source"],prediction_sha256=sha(prediction/"prediction.json"),mesh_sha256=sha(path),tsdf=params,stats=stats,clean=report,reflection_filter=public_reflection_report))


def clean_options(a):
    opts = dict(CLEAN_PRESET) if a.clean else {}
    for key in ("conf_pct","edge_rel","scale_iters"):
        value=getattr(a,key)
        if value is not None:
            opts[key]=value
    for key in ("multiview","floaters"):
        value=getattr(a,key)
        if value is not None:
            opts[key]=value
    return opts


def main():
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("package",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--mode",choices=["auto","lidar","rgb_pose"],default="auto")
    p.add_argument("--predictions",type=Path,help="Fuse returned GPU results")
    p.add_argument("--window",type=int,default=3)
    p.add_argument("--limit",type=int,default=0)
    p.add_argument("--revision",default="main")
    g=p.add_argument_group("inference (GPU)")
    g.add_argument("--context",type=int,default=0,help="wide-baseline context views per window (0 = baseline schedule)")
    g.add_argument("--spacing",type=float,default=0.3,help="minimum camera distance of context views, metres")
    g.add_argument("--confidence-percentile",type=float,default=10)
    g.add_argument("--device",choices=["auto","cuda","mps","cpu"],default="auto")
    g.add_argument("--model-path",type=Path,default=None,help="local HuggingFace snapshot directory")
    g.add_argument("--plan",action="store_true",help="print the window plan and exit (no GPU needed)")
    f=p.add_argument_group("fusion clean-up (CPU)")
    f.add_argument("--clean",action="store_true",help=f"recommended preset {CLEAN_PRESET}")
    f.add_argument("--conf-pct",type=float,default=None)
    f.add_argument("--edge-rel",type=float,default=None)
    f.add_argument("--scale-iters",type=int,default=None)
    f.add_argument("--multiview",action=argparse.BooleanOptionalAction,default=None)
    f.add_argument("--floaters",action=argparse.BooleanOptionalAction,default=None)
    f.add_argument("--reflection-filter",action=argparse.BooleanOptionalAction,default=True)
    a=p.parse_args()
    m=read(a.package/"manifest.json")
    if a.plan:
        frames=m["frames"][:a.limit or None]
        plan=plan_windows(frames,a.window,a.context,a.spacing) if a.context>0 else None
        print(json.dumps(None if plan is None else [dict(targets=[frames[i]["frame_id"] for i in t],context=[frames[i]["frame_id"] for i in c]) for t,c in plan],indent=1))
        return
    has=m["capabilities"]["has_depth"]
    if type(has) is not bool:
        p.error("has_depth must be boolean")
    if a.mode=="lidar" or (a.mode=="auto" and has):
        if not has:
            p.error("CAPABILITY_UNSUPPORTED: LiDAR depth required")
        script=Path(__file__).resolve().parents[1]/"scripts/mesh_from_scan_package.py"
        if a.output.exists():
            p.error("Use new output directory")
        subprocess.run([sys.executable,str(script),"--package-dir",str(a.package),"--output-dir",str(a.output),"--reflection-filter" if a.reflection_filter else "--no-reflection-filter"],check=True)
        return
    validate(a.package,m)
    for f in m["frames"]:
        if "sha256" in f and sha(a.package/f["rgb_path"])!=f["sha256"]:
            raise ValueError("RGB checksum mismatch")
    if a.predictions:
        fuse(a.package,m,a.predictions,a.output,clean_options(a),reflection_filter=a.reflection_filter)
    else:
        predict(a.package,m,a.output,a.window,a.limit,a.revision,a.context,a.spacing,a.confidence_percentile,model_path=a.model_path,device=a.device)


if __name__=="__main__":
    main()
