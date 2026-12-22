#!/usr/bin/env python3
"""
Targeted Production Verification Suite for M3 Room Structure Extractor (T006).
Calls production extract_room_structure_from_points and geometry_utils directly.
"""

import json
import argparse
import math
import os
import sys
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ENGINE_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
REPO_ROOT = os.path.abspath(os.path.join(ENGINE_ROOT, ".."))
if ENGINE_ROOT not in sys.path:
    sys.path.insert(0, ENGINE_ROOT)

from roomscan_engine.layout.extractor import (
    extract_room_structure_from_points,
    validate_room_structure_json,
)
from roomscan_engine.layout.geometry_utils import count_polygon_self_intersections


def _sample_rect_patch(rng, origin, u_vec, v_vec, u_len, v_len, n_pts, noise_std=0.004):
    u = rng.uniform(0.0, u_len, size=(n_pts, 1))
    v = rng.uniform(0.0, v_len, size=(n_pts, 1))
    pts = origin[None, :] + u * u_vec[None, :] + v * v_vec[None, :]
    n_vec = np.cross(u_vec, v_vec)
    n_vec = n_vec / np.linalg.norm(n_vec)
    pts = pts + rng.normal(0.0, noise_std, size=(n_pts, 1)) * n_vec[None, :]
    return pts


def generate_synthetic_room_points(
    width=4.0,
    length=3.0,
    height=2.6,
    yaw_deg=28.0,
    translation=(1.5, -2.0, 0.3),
    include_ceiling=True,
    omit_wall_idx=None,
    include_table=True,
    noise_std=0.004,
    seed=123,
):
    rng = np.random.default_rng(seed)
    yaw = math.radians(yaw_deg)
    rot = np.array([
        [math.cos(yaw), -math.sin(yaw), 0.0],
        [math.sin(yaw),  math.cos(yaw), 0.0],
        [0.0,            0.0,           1.0],
    ], dtype=np.float64)
    trans = np.array(translation, dtype=np.float64)

    def to_world(p_local):
        return (p_local @ rot.T) + trans[None, :]

    parts = []
    ex = np.array([1.0, 0.0, 0.0])
    ey = np.array([0.0, 1.0, 0.0])
    ez = np.array([0.0, 0.0, 1.0])

    # Floor (local z = 0)
    parts.append(to_world(_sample_rect_patch(rng, np.array([0.0, 0.0, 0.0]), ex, ey, width, length, 2500, noise_std)))

    # Ceiling (local z = height)
    if include_ceiling:
        parts.append(to_world(_sample_rect_patch(rng, np.array([0.0, 0.0, height]), ex, ey, width, length, 2400, noise_std)))

    # 4 Walls
    wall_specs = [
        (np.array([0.0, 0.0, 0.0]), ex, ez, width, height),
        (np.array([width, 0.0, 0.0]), ey, ez, length, height),
        (np.array([width, length, 0.0]), -ex, ez, width, height),
        (np.array([0.0, length, 0.0]), -ey, ez, length, height),
    ]
    wall_normals_local = [
        np.array([0.0, 1.0, 0.0]),
        np.array([-1.0, 0.0, 0.0]),
        np.array([0.0, -1.0, 0.0]),
        np.array([1.0, 0.0, 0.0]),
    ]
    for idx, (orig, u, v, ul, vl) in enumerate(wall_specs):
        if omit_wall_idx is not None and idx == omit_wall_idx:
            continue
        parts.append(to_world(_sample_rect_patch(rng, orig, u, v, ul, vl, 1600, noise_std)))

    # Horizontal table inside room at z = 0.78 m (dense points to stress-test furniture rejection!)
    if include_table:
        parts.append(to_world(_sample_rect_patch(
            rng, np.array([1.0, 0.8, 0.78]), ex, ey, 1.8, 1.0, 3200, noise_std
        )))

    pts_world = np.vstack(parts)
    wall_normals_world = [rot @ n for n in wall_normals_local]
    return pts_world, wall_normals_world


def verify_obj_readable_and_finite(obj_path: str):
    assert os.path.isfile(obj_path), f"Missing OBJ file: {obj_path}"
    verts = []
    faces = []
    with open(obj_path, "r", encoding="utf-8") as fp:
        for line in fp:
            s = line.strip()
            if s.startswith("v "):
                coords = [float(x) for x in s.split()[1:4]]
                assert len(coords) == 3 and all(math.isfinite(c) for c in coords)
                verts.append(coords)
            elif s.startswith("f "):
                f_idx = [int(tok.split("/")[0]) for tok in s.split()[1:]]
                assert len(f_idx) >= 3
                assert all(1 <= idx <= len(verts) for idx in f_idx)
                faces.append(f_idx)
    assert len(verts) >= 4 and len(faces) >= 2
    return len(verts), len(faces)


def main(output_dir=None):
    out_root = output_dir or os.path.join(REPO_ROOT, "outputs", "T006", "tests")
    os.makedirs(out_root, exist_ok=True)
    summary = {"tests": []}

    # -------------------------------------------------------------------------
    # Test 1: Rotated (28 deg) & Translated Box Room + Elevated Horizontal Table
    # -------------------------------------------------------------------------
    pts_full, true_normals = generate_synthetic_room_points(
        width=4.0, length=3.0, height=2.6, yaw_deg=28.0,
        translation=(1.5, -2.0, 0.3), include_ceiling=True,
        include_table=True, noise_std=0.004, seed=101,
    )
    dir1 = os.path.join(out_root, "test1_rotated_box_with_table")
    res1 = extract_room_structure_from_points(
        points=pts_full,
        output_dir=dir1,
        scene_id="synthetic_rotated_box_table",
        run_id="test1",
        provenance={
            "package_dir": None, "scan_id": "synthetic_rotated_box_table",
            "source_type": "synthetic_fixture", "generated_at_utc": "2026-11-30T00:00:00Z",
        },
        seed=42,
        enable_manhattan_snap=True,
    )
    validate_room_structure_json(res1)

    assert res1["status"] == "COMPLETE", f"Expected COMPLETE, got {res1['status']}"
    assert res1["floor"]["status"] == "observed"
    assert res1["ceiling"]["status"] == "observed"
    assert len(res1["walls"]) == 4, f"Expected 4 walls, got {len(res1['walls'])}"
    assert res1["footprint"]["is_closed"] is True
    assert res1["footprint"]["is_valid_polygon"] is True

    # Check floor/ceiling Z accuracy (true floor=0.30, true ceiling=2.90, height=2.60)
    floor_err = abs(res1["dimensions"]["floor_elevation_z_m"] - 0.30)
    ceil_err = abs(res1["dimensions"]["ceiling_elevation_z_m"] - 2.90)
    height_err = abs(res1["dimensions"]["room_height_m"] - 2.60)
    area_err_pct = abs(res1["dimensions"]["footprint_area_m2"] - 12.0) / 12.0 * 100.0

    assert floor_err <= 0.02, f"Floor offset error {floor_err:.4f}m > 0.02m"
    assert ceil_err <= 0.02, f"Ceiling offset error {ceil_err:.4f}m > 0.02m"
    assert height_err <= 0.02, f"Height error {height_err:.4f}m > 0.02m"
    assert area_err_pct <= 2.0, f"Area error {area_err_pct:.2f}% > 2%"

    # Check wall residual RMSE <= 2cm and normal angular error <= 2 deg
    max_wall_rmse = max(w["residual_rmse_m"] for w in res1["walls"])
    assert max_wall_rmse <= 0.02, f"Wall RMSE {max_wall_rmse:.4f}m > 0.02m"

    max_norm_err_deg = 0.0
    for w in res1["walls"]:
        n_est = np.array(w["normal_3d"], dtype=np.float64)
        best_ang = min(
            math.degrees(math.acos(min(1.0, max(-1.0, abs(float(np.dot(n_est, tn)))))))
            for tn in true_normals
        )
        max_norm_err_deg = max(max_norm_err_deg, best_ang)
    assert max_norm_err_deg <= 2.0, f"Wall normal error {max_norm_err_deg:.2f} deg > 2 deg"

    # Check table was rejected and logged in rejected_candidates
    rej_horiz = [r for r in res1["rejected_candidates"] if "furniture" in r["rejected_reason"]]
    assert len(rej_horiz) >= 1, "Elevated table horizontal plane must be logged in rejected_candidates"

    obj_v, obj_f = verify_obj_readable_and_finite(os.path.join(dir1, "room_shell.obj"))

    print(f"✔ Test 1 PASSED: COMPLETE | Area={res1['dimensions']['footprint_area_m2']:.3f}m2 (err {area_err_pct:.3f}%) | "
          f"Height={res1['dimensions']['room_height_m']:.3f}m | MaxNormErr={max_norm_err_deg:.3f}deg | TableRejected={len(rej_horiz)} | OBJ=({obj_v}v,{obj_f}f)")
    summary["tests"].append({
        "name": "test1_rotated_box_with_table",
        "passed": True,
        "area_m2": res1["dimensions"]["footprint_area_m2"],
        "area_err_pct": round(area_err_pct, 4),
        "floor_err_m": round(floor_err, 5),
        "ceil_err_m": round(ceil_err, 5),
        "max_wall_rmse_m": round(max_wall_rmse, 5),
        "max_normal_err_deg": round(max_norm_err_deg, 4),
    })

    # -------------------------------------------------------------------------
    # Test 2: Missing Wall Fixture -> Must Return PARTIAL with unknown_gaps & area=None
    # -------------------------------------------------------------------------
    pts_no_wall, _ = generate_synthetic_room_points(
        width=4.0, length=3.0, height=2.6, yaw_deg=28.0,
        translation=(1.5, -2.0, 0.3), include_ceiling=True,
        omit_wall_idx=2, include_table=True, noise_std=0.004, seed=102,
    )
    dir2 = os.path.join(out_root, "test2_missing_wall")
    res2 = extract_room_structure_from_points(
        points=pts_no_wall,
        output_dir=dir2,
        scene_id="synthetic_missing_wall",
        run_id="test2",
        provenance={
            "package_dir": None, "scan_id": "synthetic_missing_wall",
            "source_type": "synthetic_fixture", "generated_at_utc": "2026-11-30T00:00:00Z",
        },
        seed=42,
    )
    validate_room_structure_json(res2)
    assert res2["status"] == "PARTIAL", f"Missing wall must yield PARTIAL, got {res2['status']}"
    assert res2["footprint"]["is_closed"] is False
    assert res2["footprint"]["closure_status"] == "PARTIAL"
    assert res2["footprint"]["area_m2"] is None
    assert len(res2["footprint"]["unknown_gaps"]) >= 1
    assert not os.path.exists(os.path.join(dir2, "room_shell.obj")), "Partial open footprint must NOT fabricate room_shell.obj"
    print(f"✔ Test 2 PASSED: Missing wall -> PARTIAL, unknown_gaps={len(res2['footprint']['unknown_gaps'])}, area=None")
    summary["tests"].append({"name": "test2_missing_wall", "passed": True, "unknown_gaps": len(res2["footprint"]["unknown_gaps"])})

    # -------------------------------------------------------------------------
    # Test 3: Missing Ceiling Fixture -> Ceiling unknown, height/volume None (no 2.8m fallback!)
    # -------------------------------------------------------------------------
    pts_no_ceil, _ = generate_synthetic_room_points(
        width=4.0, length=3.0, height=2.6, yaw_deg=28.0,
        translation=(1.5, -2.0, 0.3), include_ceiling=False,
        omit_wall_idx=None, include_table=True, noise_std=0.004, seed=103,
    )
    dir3 = os.path.join(out_root, "test3_missing_ceiling")
    res3 = extract_room_structure_from_points(
        points=pts_no_ceil,
        output_dir=dir3,
        scene_id="synthetic_missing_ceiling",
        run_id="test3",
        provenance={
            "package_dir": None, "scan_id": "synthetic_missing_ceiling",
            "source_type": "synthetic_fixture", "generated_at_utc": "2026-11-30T00:00:00Z",
        },
        seed=42,
    )
    validate_room_structure_json(res3)
    assert res3["ceiling"]["status"] == "unknown", f"Expected ceiling unknown, got {res3['ceiling']['status']}"
    assert res3["dimensions"]["ceiling_elevation_z_m"] is None
    assert res3["dimensions"]["room_height_m"] is None, "Must NOT fabricate 2.8m default ceiling height!"
    assert res3["dimensions"]["room_volume_m3"] is None
    assert res3["footprint"]["is_closed"] is True
    assert res3["dimensions"]["footprint_area_m2"] is not None
    obj3_v, obj3_f = verify_obj_readable_and_finite(os.path.join(dir3, "room_shell.obj"))
    print(f"✔ Test 3 PASSED: Missing ceiling -> ceiling=unknown, height=None, area={res3['dimensions']['footprint_area_m2']:.3f}m2, OBJ=({obj3_v}v,{obj3_f}f)")
    summary["tests"].append({"name": "test3_missing_ceiling", "passed": True, "area_m2": res3["dimensions"]["footprint_area_m2"]})

    # -------------------------------------------------------------------------
    # Test 4: Negative Checks (Insufficient Points & Self-Intersecting Polygon Rejection)
    # -------------------------------------------------------------------------
    dir4 = os.path.join(out_root, "test4_insufficient_points")
    res4 = extract_room_structure_from_points(
        points=pts_full[:50],
        output_dir=dir4,
        scene_id="synthetic_insufficient_points",
        run_id="test4",
        provenance={
            "package_dir": None, "scan_id": "synthetic_insufficient_points",
            "source_type": "synthetic_fixture", "generated_at_utc": "2026-11-30T00:00:00Z",
        },
        render_previews=False,
    )
    validate_room_structure_json(res4)
    assert res4["status"] == "INSUFFICIENT_EVIDENCE"

    bowtie = [[0.0, 0.0], [2.0, 2.0], [2.0, 0.0], [0.0, 2.0]]
    si_count = count_polygon_self_intersections(bowtie)
    assert si_count >= 1, f"Bowtie polygon must report >=1 self-intersection, got {si_count}"
    print(f"✔ Test 4 PASSED: Insufficient points -> INSUFFICIENT_EVIDENCE; Bowtie self_intersections={si_count} rejected.")
    summary["tests"].append({"name": "test4_negative_checks", "passed": True, "bowtie_self_intersections": si_count})

    # Test 5: A hole INSIDE a wall must survive merging and either snapping mode.
    yaw = math.radians(28.0)
    rot = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                    [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    trans = np.array([1.5, -2.0, 0.3])
    local = (pts_full - trans) @ rot
    opening = (abs(local[:, 1]) < 0.04) & (local[:, 0] > 1.3) & (local[:, 0] < 2.7)
    hole_mid = (rot @ np.array([2.0, 0.0, 0.0]) + trans)[:2]
    provenance = {"package_dir": None, "scan_id": "synthetic_evidence",
                  "source_type": "synthetic_fixture", "generated_at_utc": "2026-11-30T00:00:00Z"}
    for snap in (True, False):
        out = os.path.join(out_root, f"test5_wall_opening_snap_{snap}")
        result = extract_room_structure_from_points(
            pts_full[~opening], out, "synthetic_open_wall", "test5", provenance,
            enable_manhattan_snap=snap, render_previews=False,
        )
        assert result["status"] == "PARTIAL"
        assert not result["footprint"]["is_closed"]
        assert result["footprint"]["area_m2"] is None
        assert any(g["span_m"] > 1.0 for g in result["footprint"]["unknown_gaps"])
        assert result["exports"]["room_shell_obj"] is None
        assert not os.path.exists(os.path.join(out, "room_shell.obj"))
        # Compare observed output against the known missing region, not just status.
        for seg in result["footprint"]["segments"]:
            if seg["kind"] != "observed_wall":
                continue
            a, b = np.array(seg["start_xy"]), np.array(seg["end_xy"])
            delta = b - a
            t = float(np.dot(hole_mid - a, delta) / np.dot(delta, delta))
            closest = a + np.clip(t, 0, 1) * delta
            assert np.linalg.norm(hole_mid - closest) > 0.1, "Observed wall crosses absent data"
    print("✔ Test 5 PASSED: 1.4m internal opening survives merging, rotated/translated, snap on/off")
    summary["tests"].append({"name": "test5_internal_wall_opening", "passed": True, "snap_modes": [True, False]})

    # Test 6: With no floor samples, a table is not an observed room floor.
    for height in (2.6, 3.0):
        points, _ = generate_synthetic_room_points(height=height, seed=101)
        no_floor = points[points[:, 2] > trans[2] + 0.03]
        out = os.path.join(out_root, f"test6_missing_floor_height_{height}")
        result = extract_room_structure_from_points(
            no_floor, out, "synthetic_no_floor", "test6", provenance, render_previews=False,
        )
        assert result["status"] == "INSUFFICIENT_EVIDENCE"
        assert result["floor"]["status"] == "unknown"
        assert result["dimensions"]["floor_elevation_z_m"] is None
        assert result["dimensions"]["room_height_m"] is None
        assert result["dimensions"]["room_volume_m3"] is None
        assert result["exports"]["room_shell_obj"] is None
        assert any("likely_furniture" in r["rejected_reason"] for r in result["rejected_candidates"])
    print("✔ Test 6 PASSED: Missing floor + table stays unknown for room heights 2.6/3.0m")
    summary["tests"].append({"name": "test6_missing_floor_with_table", "passed": True})

    # Test 7: Symmetric ceiling check rejects a tall cabinet top below wall tops.
    points, _ = generate_synthetic_room_points(height=3.0, include_ceiling=False, include_table=False, seed=104)
    top = _sample_rect_patch(np.random.default_rng(105), np.array([1.0, 0.8, 2.2]),
                             np.array([1, 0, 0]), np.array([0, 1, 0]), 1.8, 1.0, 3200)
    points = np.vstack([points, top @ rot.T + trans])
    result = extract_room_structure_from_points(
        points, os.path.join(out_root, "test7_cabinet_not_ceiling"),
        "synthetic_cabinet_top", "test7", provenance, render_previews=False,
    )
    assert result["floor"]["status"] == "observed"
    assert result["ceiling"]["status"] == "unknown"
    assert result["dimensions"]["room_height_m"] is None
    assert result["dimensions"]["room_volume_m3"] is None
    assert result["status"] == "PARTIAL"
    print("✔ Test 7 PASSED: Tall cabinet top is not an observed ceiling")
    summary["tests"].append({"name": "test7_cabinet_not_ceiling", "passed": True})

    # Test 8: Reusing an output directory must not retain a previously closed shell.
    reuse_dir = os.path.join(out_root, "test8_reused_output")
    extract_room_structure_from_points(pts_full, reuse_dir, "reuse", "closed", provenance, render_previews=False)
    assert os.path.isfile(os.path.join(reuse_dir, "room_shell.obj"))
    result = extract_room_structure_from_points(
        pts_full[:50], reuse_dir, "reuse", "insufficient", provenance, render_previews=False,
    )
    assert result["status"] == "INSUFFICIENT_EVIDENCE"
    assert not os.path.exists(os.path.join(reuse_dir, "room_shell.obj"))
    print("✔ Test 8 PASSED: Insufficient rerun removes obsolete generated OBJ")
    summary["tests"].append({"name": "test8_no_stale_shell", "passed": True})

    summary_path = os.path.join(out_root, "test_summary.json")
    with open(summary_path, "w", encoding="utf-8") as fp:
        json.dump(summary, fp, indent=2)
    print(f"\n=== ALL SYNTHETIC PRODUCTION TESTS PASSED! Summary saved to {summary_path} ===")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", help="Save fresh test artifacts without replacing earlier runs")
    main(parser.parse_args().output_dir)
