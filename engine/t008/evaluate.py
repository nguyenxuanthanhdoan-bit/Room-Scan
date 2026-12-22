"""Score returned predictions against held-out RGB-D and two 3D references."""
import argparse
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from package import read, write, sha


def depth_scores(pred,gt,mask):
    valid=(gt>=.1)&(gt<=5)&np.isfinite(gt)
    use=valid & mask & np.isfinite(pred) & (pred>0)
    p,g=pred[use],gt[use]
    return np.array([np.sum(abs(p-g)/g),np.sum((p-g)**2),np.sum(np.maximum(p/g,g/p)<1.25),len(g),valid.sum()],dtype=float)


def scores(total):
    rel,sq,delta,n,available=map(float,total)
    return dict(AbsRel=rel/n if n else None,RMSE_m=(sq/n)**.5 if n else None,delta1=delta/n if n else None,pixels=int(n),coverage=n/available if available else None,gt_pixels=int(available))


def cloud(path,box):
    mesh=o3d.io.read_triangle_mesh(str(path))
    mesh=mesh.crop(box)
    if not mesh.has_triangles():
        return None
    o3d.utility.random.seed(42)
    return mesh.sample_points_uniformly(120000)


def geometry(pred,ref):
    p,g=np.asarray(pred.points),np.asarray(ref.points)
    forward=cKDTree(g).query(p)[0]*100
    reverse=cKDTree(p).query(g)[0]*100
    result=dict(accuracy_cm=forward.mean(),completeness_cm=reverse.mean(),chamfer_cm=(forward.mean()+reverse.mean())/2)
    for t in (5,10):
        precision,recall=(forward<=t).mean(),(reverse<=t).mean()
        result[f"fscore_{t}cm"]=2*precision*recall/(precision+recall) if precision+recall else 0.
    return result,forward


def render(path,pred,ref,errors,box):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig=plt.figure(figsize=(12,8))
    center=box.get_center()
    radius=max(box.get_extent())/2
    for row,angle in enumerate((35,145)):
        for col,(cloud,label) in enumerate(((ref,"Reference"),(pred,"RGB + pose"),(pred,"Error (cm)"))):
            ax=fig.add_subplot(2,3,row*3+col+1,projection="3d")
            pts=np.asarray(cloud.points)[::10]
            colors=errors[::10] if col==2 else (np.clip(np.asarray(cloud.colors)[::10],0,1) if cloud.has_colors() else "gray")
            plot=ax.scatter(*pts.T,c=colors,s=.5,**(dict(cmap="inferno",vmin=0,vmax=20) if col==2 else {}))
            if col==2:
                fig.colorbar(plot,ax=ax,shrink=.55,label="cm (20+ clipped)")
            ax.set(xlim=center[0]+np.array([-radius,radius]),ylim=center[1]+np.array([-radius,radius]),zlim=center[2]+np.array([-radius,radius]),title=label)
            ax.set_box_aspect((1,1,1))
            ax.view_init(25,angle)
            ax.set_axis_off()
    fig.savefig(path)
    plt.close(fig)


def evaluate(project,scene,run):
    package=project/"outputs/T006/packages"/scene
    baseline=project/"outputs/T006/runs"/scene
    meta=read(run/"prediction.json")
    frames=read(package/"manifest.json")["frames"]
    if meta["scene_id"]!=scene or [f["frame_id"] for f in frames]!=[f["frame_id"] for f in meta["frames"]]:
        raise ValueError("Scene or frame correspondence mismatch")
    total=np.zeros(5)
    for f,p in zip(frames,meta["frames"],strict=True):
        path=run/(f["frame_id"]+".npz")
        if sha(path)!=p["sha256"]:
            raise ValueError("Prediction changed")
        with np.load(path) as a:
            gt=cv2.imread(str(package/f["depth_path"]),cv2.IMREAD_UNCHANGED)/1000
            if gt.shape!=a["z_m"].shape:
                raise ValueError("Depth grid mismatch")
            total+=depth_scores(a["z_m"],gt,a["mask"])
    gtmesh=baseline/"tsdf/surface_mesh.ply"
    crops=list(baseline.glob("roi_*_config.json"))
    if crops:
        b=read(crops[0])["bounds"]
        box=o3d.geometry.AxisAlignedBoundingBox([b[c+"_min"] for c in "xyz"],[b[c+"_max"] for c in "xyz"])
    else:
        box=o3d.io.read_triangle_mesh(str(gtmesh)).get_axis_aligned_bounding_box()
    pred=cloud(run/"mesh/surface_mesh.ply",box)
    refs=list((project/"data").rglob(scene+"_3dod_mesh.ply"))
    result=dict(scene=scene,depth=scores(total),frames=len(frames),bounds=[box.min_bound.tolist(),box.max_bound.tolist()],world_alignment="dataset world, identity; no fitted transform",sample_points_per_mesh=120000,seed=42,mesh={})
    for key,path in (("tsdf",gtmesh),("3dod",refs[0] if len(refs)==1 else None)):
        ref=cloud(path,box) if path else None
        if pred is None or ref is None:
            result["mesh"][key]=dict(reason="Reference missing/ambiguous or ROI has no triangles")
            continue
        result["mesh"][key],errors=geometry(pred,ref)
        render(run/(key+"-comparison.png"),pred,ref,errors,box)
    write(run/"metrics.json",result)
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("runs",type=Path,help="Parent of one prediction directory per scene")
    p.add_argument("--project",type=Path,default=Path.cwd())
    args=p.parse_args()
    results=[evaluate(args.project,s,args.runs/s) for s in ("41069042","41069043","41142278","42445173")]
    keys = {
        "depth": ["AbsRel", "RMSE_m", "delta1", "coverage"],
        "tsdf": ["accuracy_cm", "completeness_cm", "chamfer_cm", "fscore_5cm", "fscore_10cm"],
        "3dod": ["accuracy_cm", "completeness_cm", "chamfer_cm", "fscore_5cm", "fscore_10cm"],
    }
    means = {}
    for group, names in keys.items():
        rows = [r["depth"] if group == "depth" else r["mesh"][group] for r in results]
        means[group] = {}
        for name in names:
            values = [row[name] for row in rows if row.get(name) is not None]
            means[group][name] = float(np.mean(values)) if values else None
    write(args.runs/"metrics.json", dict(scenes=results, aggregation="unweighted scene mean over available values", means=means))
