"""CPU clean-up for predicted depth before and after TSDF fusion (T008, no LiDAR).

Each step only removes or rescales predicted depth; none reads a reference mesh or LiDAR depth.

  confidence_mask  drop the least confident pixels of each frame (percentile of the model's confidence)
  edge_mask        drop pixels on depth discontinuities ("flying pixels" between foreground and background)
  multiview_mask   drop pixels that disagree with the depth predicted for nearby views (poses are metric)
  scale_votes      rescale frames whose depth disagrees with their neighbours: undoes per-frame scale jumps
  remove_floaters  delete small disconnected triangle clusters from the extracted mesh
"""
import numpy as np


def _K(k):
    return np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1]], dtype=np.float64)


def confidence_mask(conf, valid, percentile):
    """Keep valid pixels whose confidence is at or above the frame's `percentile` (0-100) among valid pixels."""
    if percentile <= 0 or not valid.any():
        return valid
    thr = np.percentile(conf[valid], percentile)
    return valid & (conf >= thr)


def edge_mask(z, valid, rel_jump=0.08, dilate=1):
    """Drop pixels whose depth differs from a 4-neighbour by more than rel_jump (relative), plus a margin."""
    if rel_jump <= 0:
        return valid
    zz = np.where(valid, z, np.nan)
    bad = np.zeros(z.shape, bool)
    for axis in (0, 1):
        d = np.abs(np.diff(zz, axis=axis))
        ref = np.fmin(zz[:-1, :] if axis == 0 else zz[:, :-1], zz[1:, :] if axis == 0 else zz[:, 1:])
        with np.errstate(invalid="ignore", divide="ignore"):
            jump = (d / ref) > rel_jump
        jump = np.nan_to_num(jump, nan=False).astype(bool)
        if axis == 0:
            bad[:-1, :] |= jump
            bad[1:, :] |= jump
        else:
            bad[:, :-1] |= jump
            bad[:, 1:] |= jump
    if dilate:
        import cv2
        bad = cv2.dilate(bad.astype(np.uint8), np.ones((2 * dilate + 1, 2 * dilate + 1), np.uint8)) > 0
    return valid & ~bad


def neighbours(frames, i, k=6, min_baseline=0.15, max_baseline=1.5, min_view_dot=0.6):
    """Up to k other frames with a useful baseline and a similar viewing direction, closest in time first."""
    p = [np.asarray(f["pose_c2w"], float) for f in frames]
    ci, fi = p[i][:3, 3], p[i][:3, 2]
    cand = []
    for j in range(len(frames)):
        if j == i:
            continue
        b = np.linalg.norm(p[j][:3, 3] - ci)
        if min_baseline <= b <= max_baseline and float(p[j][:3, 2] @ fi) >= min_view_dot:
            cand.append((abs(j - i), j))
    return [j for _, j in sorted(cand)[:k]]


def multiview_mask(frames, depths, masks, k=6, min_baseline=0.15, abs_tol=0.08, rel_tol=0.05, min_agree=0.5, min_checked=2):
    """For each frame, project its pixels into neighbouring views and compare with their predicted depth.

    A pixel is checked in a neighbour when it lands inside that image on a valid predicted pixel and in
    front of the camera. It agrees when the depths match within max(abs_tol, rel_tol * depth). Pixels
    checked in at least `min_checked` neighbours are kept only if they agree in >= `min_agree` of them;
    pixels that cannot be checked are kept.
    """
    out = []
    stats = []
    poses = [np.asarray(f["pose_c2w"], float) for f in frames]
    for i, f in enumerate(frames):
        k_i = f["intrinsics"]
        H, W = depths[i].shape
        vv, uu = np.nonzero(masks[i])
        z = depths[i][vv, uu]
        rays = np.linalg.solve(_K(k_i), np.vstack([uu + 0.5, vv + 0.5, np.ones_like(uu, dtype=float)]))
        world = (poses[i][:3, :3] @ (rays * z)).T + poses[i][:3, 3]
        checked = np.zeros(len(z), int)
        agree = np.zeros(len(z), int)
        for j in neighbours(frames, i, k=k, min_baseline=min_baseline):
            kj = frames[j]["intrinsics"]
            cam = (world - poses[j][:3, 3]) @ poses[j][:3, :3]
            zj = cam[:, 2]
            with np.errstate(divide="ignore", invalid="ignore"):
                u = kj["fx"] * cam[:, 0] / zj + kj["cx"]
                v = kj["fy"] * cam[:, 1] / zj + kj["cy"]
            ok = (zj > 0.1) & (u >= 0) & (u < kj["width"]) & (v >= 0) & (v < kj["height"])
            iu = np.clip(np.nan_to_num(u), 0, kj["width"] - 1).astype(int)
            iv = np.clip(np.nan_to_num(v), 0, kj["height"] - 1).astype(int)
            ok &= masks[j][iv, iu]
            dj = depths[j][iv, iu]
            tol = np.maximum(abs_tol, rel_tol * zj)
            checked += ok
            agree += ok & (np.abs(dj - zj) < tol)
        keep = (checked < min_checked) | (agree >= min_agree * checked)
        m = np.zeros_like(masks[i])
        m[vv[keep], uu[keep]] = True
        out.append(m)
        stats.append(dict(frame=f["frame_id"], valid=int(len(z)), checked=int((checked >= min_checked).sum()), removed=int((~keep).sum())))
    return out, stats


def scale_votes(frames, depths, masks, iters=2, k=6, min_baseline=0.15, step=3, abs_tol=0.05, rel_tol=0.03,
                lo=0.5, hi=2.0, n_grid=49, min_gain=1.25, min_extra=150):
    """Per-frame scale factors chosen by majority vote of neighbouring views (poses are metric).

    For each frame and each candidate factor s on a log grid, the frame's pixels are lifted with depth
    s * z, projected into its neighbours and compared with their predicted depth. The factor with the
    most agreeing pixels wins, but only if it beats s = 1 by `min_gain` (and `min_extra` pixels), so
    frames that already agree are left alone. Factors are applied together after each pass.
    Returns (rescaled depths, cumulative factors, per-pass statistics).
    """
    grid = np.exp(np.linspace(np.log(lo), np.log(hi), n_grid))
    one = int(np.argmin(np.abs(np.log(grid))))
    poses = [np.asarray(f["pose_c2w"], float) for f in frames]
    nbrs = [neighbours(frames, i, k=k, min_baseline=min_baseline) for i in range(len(frames))]
    depths = [d.copy() for d in depths]
    total = np.ones(len(frames))
    passes = []
    for _ in range(iters):
        factors = np.ones(len(frames))
        for i, f in enumerate(frames):
            sub = np.zeros_like(masks[i])
            sub[::step, ::step] = masks[i][::step, ::step]
            vv, uu = np.nonzero(sub)
            if len(vv) < 50 or not nbrs[i]:
                continue
            z = depths[i][vv, uu]
            rays = np.linalg.solve(_K(f["intrinsics"]), np.vstack([uu + 0.5, vv + 0.5, np.ones(len(uu))]))
            rw = (poses[i][:3, :3] @ rays).T  # (N, 3), camera-z = 1
            pts = poses[i][:3, 3] + grid[:, None, None] * (z[:, None] * rw)[None]  # (S, N, 3)
            votes = np.zeros(len(grid))
            for j in nbrs[i]:
                kj = frames[j]["intrinsics"]
                cam = (pts - poses[j][:3, 3]) @ poses[j][:3, :3]
                zj = cam[..., 2]
                with np.errstate(divide="ignore", invalid="ignore"):
                    u = kj["fx"] * cam[..., 0] / zj + kj["cx"]
                    v = kj["fy"] * cam[..., 1] / zj + kj["cy"]
                ok = (zj > 0.1) & (u >= 0) & (u < kj["width"]) & (v >= 0) & (v < kj["height"])
                iu = np.clip(np.nan_to_num(u), 0, kj["width"] - 1).astype(int)
                iv = np.clip(np.nan_to_num(v), 0, kj["height"] - 1).astype(int)
                ok &= masks[j][iv, iu]
                dj = depths[j][iv, iu]
                votes += (ok & (np.abs(dj - zj) < np.maximum(abs_tol, rel_tol * zj))).sum(axis=1)
            b = int(np.argmax(votes))
            if votes[b] >= min_gain * votes[one] and votes[b] - votes[one] >= min_extra:
                factors[i] = grid[b]
        depths = [d * s for d, s in zip(depths, factors)]
        total *= factors
        passes.append(dict(changed=int((factors != 1).sum()), min=float(factors.min()), max=float(factors.max())))
    return depths, total, passes


def remove_floaters(mesh, min_fraction=0.002, min_triangles=50):
    """Delete connected triangle clusters smaller than max(min_triangles, min_fraction * largest)."""
    if not mesh.has_triangles():
        return mesh, dict(clusters=0, removed_clusters=0, removed_triangles=0)
    ids, counts, _ = mesh.cluster_connected_triangles()
    ids, counts = np.asarray(ids), np.asarray(counts)
    limit = max(min_triangles, min_fraction * counts.max())
    small = counts < limit
    remove = small[ids]
    mesh.remove_triangles_by_mask(remove)
    mesh.remove_unreferenced_vertices()
    return mesh, dict(clusters=int(len(counts)), removed_clusters=int(small.sum()), removed_triangles=int(remove.sum()), size_limit=float(limit))
