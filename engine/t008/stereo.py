"""Local calibrated stereo from overlapping ARKit views, in the input camera grid."""
import cv2
import numpy as np

from package import sha, write
from reconstruct import calibration


def choose_pair(poses, i):
    # Prefer sideways motion at a similar angle. Pure rotation has no metric baseline.
    camera = np.linalg.inv(poses[i]) @ poses
    offsets = camera[:, :3, 3]
    lateral = np.linalg.norm(offsets[:, :2], axis=1)
    forward = np.abs(offsets[:, 2])
    facing = camera[:, 2, 2]
    good = (lateral > .055) & (lateral < .48) & (forward < lateral * .7) & (facing > .91)
    if not good.any():
        return None
    cost = np.abs(lateral - .16) + forward + 2 * (1 - facing)
    return int(np.argmin(np.where(good, cost, np.inf)))


def pair_depth(left, right, k1, k2, transform):
    h, w = left.shape
    zero = np.zeros(5)
    r1, r2, p1, p2, _, _, _ = cv2.stereoRectify(
        k1, zero, k2, zero, (w, h), transform[:3, :3], transform[:3, 3:4],
        flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    vertical = abs(p2[1, 3]) > abs(p2[0, 3])
    bf = p2[int(vertical), 3]
    if not np.isfinite(bf) or abs(bf) < 1e-5:
        return np.zeros_like(left, dtype=np.float32)

    def rectify(image, k, rotation, projection):
        maps = cv2.initUndistortRectifyMap(k, zero, rotation, projection,
                                           (w, h), cv2.CV_32FC1)
        image = cv2.remap(image, *maps, cv2.INTER_LINEAR)
        if vertical:
            image = image.T
        return np.ascontiguousarray(image[:, ::-1] if bf > 0 else image), maps

    a, (u, v) = rectify(left, k1, r1, p1)
    b, _ = rectify(right, k2, r2, p2)
    count = max(16, min(144, a.shape[1] // 48 * 16))
    matcher = cv2.StereoSGBM_create(
        minDisparity=0, numDisparities=count, blockSize=5, P1=200, P2=800,
        uniquenessRatio=10, disp12MaxDiff=1, speckleWindowSize=90,
        speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    disparity = matcher.compute(a, b).astype(np.float32) / 16
    if bf > 0:
        disparity = disparity[:, ::-1]
    if vertical:
        disparity = disparity.T
    # Rectified Z is distinct from axial Z in the original camera.
    rays = np.stack(((u - k1[0, 2]) / k1[0, 0], (v - k1[1, 2]) / k1[1, 1],
                     np.ones_like(u)), axis=-1)
    denom = disparity * (rays @ r1[2])
    z = np.divide(abs(bf), denom, out=np.zeros_like(disparity), where=denom > 0)
    x, y = np.rint(u).astype(int), np.rint(v).astype(int)
    valid = (x >= 0) & (x < w) & (y >= 0) & (y < h) & (z >= .18) & (z <= 5)
    out = np.full((h, w), np.inf, np.float32)
    np.minimum.at(out, (y[valid], x[valid]), z[valid])
    out[~np.isfinite(out)] = 0
    return out


def predict_stereo(root, manifest, output):
    frames = manifest["frames"]
    poses = np.array([f["pose_c2w"] for f in frames], dtype=float)
    output.mkdir()
    saved = []
    usable = 0
    for i, frame in enumerate(frames):
        k = frame["intrinsics"]
        j = choose_pair(poses, i)
        if j is None:
            z = np.zeros((k["height"], k["width"]), np.float32)
        else:
            def gray(idx):
                return cv2.imread(str(root / frames[idx]["rgb_path"]), cv2.IMREAD_GRAYSCALE)
            z = pair_depth(gray(i), gray(j), calibration(k),
                           calibration(frames[j]["intrinsics"]), np.linalg.inv(poses[j]) @ poses[i])
        usable += int(np.count_nonzero(z) > z.size * .015)
        path = output / (frame["frame_id"] + ".npz")
        np.savez_compressed(path, z_m=z, mask=z > 0)
        saved.append(dict(frame_id=frame["frame_id"], file=path.name, sha256=sha(path)))
    if usable < 2:
        raise ValueError("Thiếu góc nhìn chồng lấp. Hãy quét chậm và dịch ngang, hoặc dùng ZIP dự đoán Colab.")
    write(output / "prediction.json", dict(
        scene_id=manifest["scene_id"], input_sha256=sha(root / "manifest.json"),
        source="predicted_rgb_pose", model="OpenCV StereoSGBM", depth="axial_z_m",
        usable_frames=usable, frames=saved))
