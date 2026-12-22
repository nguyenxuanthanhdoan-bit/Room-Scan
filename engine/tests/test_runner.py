"""Focused T007 orchestration tests, including a real TSDF/geometry run."""

import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ENGINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ENGINE))
from roomscan_engine.pipeline import RoomScanPipeline
from roomscan_engine.runner import ReconstructionError, run_reconstruction


def make_package(path: Path, count=2) -> dict:
    import cv2
    import numpy as np
    (path / "rgb").mkdir(parents=True)
    (path / "depth").mkdir()
    cv2.imwrite(str(path / "rgb/frame.png"), np.full((20, 20, 3), [90, 160, 210], dtype=np.uint8))
    cv2.imwrite(str(path / "depth/frame.png"), np.full((20, 20), 2000, dtype=np.uint16))
    frames = []
    for i in range(count):
        ts = 1.0 + 0.1 * i
        pose = np.eye(4)
        pose[0, 3] = 0.25 * i
        frames.append({
            "frame_id": f"frame_{i:06d}", "timestamp": ts,
            "rgb_path": "rgb/frame.png", "depth_path": "depth/frame.png",
            "intrinsics": {"width": 20, "height": 20, "fx": 20.0, "fy": 20.0, "cx": 10.0, "cy": 10.0},
            "pose_c2w": pose.tolist(), "tracking_quality": "normal",
            "sensor_sync": {"depth_timestamp": ts, "depth_delta_sec": 0.0,
                            "pose_timestamp": ts, "pose_delta_sec": 0.0,
                            "intrinsics_delta_sec": 0.0, "max_delta_sec": 0.0},
        })
    data = {
        "version": "1.0.0", "scan_id": "synthetic_t007", "created_at": "2026-12-03T00:00:00Z",
        "profile": "synchronized_rgbd_pose_v1",
        "source": {"type": "dataset_adapter", "dataset_provenance": {
            "dataset_name": "SyntheticPlane", "scene_id": "synthetic_plane", "split": "Training",
            "reference_mesh_used_as_input": False}},
        "capabilities": {"has_rgb": True, "has_depth": True, "has_pose": True, "has_video": False, "has_imu": False},
        "coordinate_system": {"world_frame": "right_handed_z_up_gravity_aligned",
                              "camera_frame": "pinhole_opencv_x_right_y_down_z_forward",
                              "pose_convention": "camera_to_world_4x4_rigid"},
        "units": {"spatial_coordinates": "meters", "depth_values": "millimeters", "timestamps": "seconds"},
        "synchronization": {"clock_type": "monotonic", "max_allowed_timestamp_diff_sec": 0.05},
        "depth_specification": {"depth_type": "axial_z", "depth_format": "uint16_mm", "depth_scale": 1000.0,
                                "invalid_depth_value": 0, "min_valid_depth_m": 0.1, "max_valid_depth_m": 5.0,
                                "depth_registration": "aligned_to_rgb"},
        "frames": frames,
    }
    (path / "manifest.json").write_text(json.dumps(data))
    return data


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="roomscan_t007_runner_")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def test_real_plane_succeeds_without_fabricating_room(self):
        package, output = self.root / "package", self.root / "output"
        make_package(package)
        stages = []
        result = run_reconstruction(str(package), str(output), sample_points=5000,
                                    progress_callback=lambda record: stages.append(record["stage"]))
        self.assertEqual(result["status"], "SUCCEEDED")
        self.assertEqual(result["geometry_status"], "INSUFFICIENT_EVIDENCE")
        self.assertIsNone(result["dimensions"]["room_height_m"])
        self.assertIsNone(result["dimensions"]["footprint_area_m2"])
        self.assertNotIn("room_shell_obj", result["artifacts"])
        self.assertEqual(stages, ["VALIDATING", "RECONSTRUCTING", "EXTRACTING_STRUCTURE", "EXPORTING", "DONE"])
        self.assertGreater(result["mesh_checks"]["triangles"], 0)
        for artifact in result["artifacts"].values():
            path = output / artifact["path"]
            self.assertEqual(path.stat().st_size, artifact["bytes"])
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), artifact["sha256"])
        self.assertEqual(json.loads((output / "progress.json").read_text())["status"], "SUCCEEDED")

    def test_invalid_package_stops_without_result_manifest(self):
        output = self.root / "invalid_output"
        with self.assertRaises(ReconstructionError) as ctx:
            run_reconstruction(str(self.root / "missing_package"), str(output))
        self.assertEqual(ctx.exception.code, "INVALID_PACKAGE")
        self.assertFalse((output / "result_manifest.json").exists())
        self.assertEqual(json.loads((output / "progress.json").read_text())["status"], "FAILED")

    def test_declared_missing_depth_is_capability_unsupported(self):
        package, output = self.root / "package", self.root / "output"
        manifest = make_package(package)
        manifest["capabilities"]["has_depth"] = False
        for frame in manifest["frames"]:
            frame.pop("depth_path")
        (package / "manifest.json").write_text(json.dumps(manifest))
        with self.assertRaises(ReconstructionError) as ctx:
            run_reconstruction(str(package), str(output))
        self.assertEqual(ctx.exception.code, "CAPABILITY_UNSUPPORTED")
        self.assertFalse((output / "result_manifest.json").exists())
        self.assertFalse((output / "tsdf").exists())

    def test_validation_checks_unsampled_image(self):
        import cv2
        import numpy as np
        package, output = self.root / "package", self.root / "output"
        manifest = make_package(package, count=42)
        # T004 sampled validation would inspect every second frame here. Frame 1
        # must be inspected before the runner dispatches reconstruction.
        cv2.imwrite(str(package / "rgb/bad.png"), np.zeros((19, 20, 3), dtype=np.uint8))
        manifest["frames"][1]["rgb_path"] = "rgb/bad.png"
        (package / "manifest.json").write_text(json.dumps(manifest))
        with self.assertRaises(ReconstructionError) as ctx:
            run_reconstruction(str(package), str(output))
        self.assertEqual(ctx.exception.code, "INVALID_PACKAGE")
        report = json.loads((output / "validator_report.json").read_text())
        self.assertTrue(any("frame_000001" in str(error) for error in report["errors"]), report["errors"])
        self.assertFalse((output / "tsdf").exists())

    def test_reusing_existing_output_is_rejected_without_overwrite(self):
        output = self.root / "output"
        output.mkdir()
        sentinel = output / "result_manifest.json"
        sentinel.write_text("previous run")
        with self.assertRaises(ReconstructionError) as ctx:
            run_reconstruction(str(self.root / "package"), str(output))
        self.assertEqual(ctx.exception.code, "OUTPUT_EXISTS")
        self.assertEqual(sentinel.read_text(), "previous run")

    def test_output_cannot_be_inside_input(self):
        package = self.root / "package"
        with self.assertRaises(ReconstructionError) as ctx:
            run_reconstruction(str(package), str(package / "output"))
        self.assertEqual(ctx.exception.code, "UNSAFE_OUTPUT")
        self.assertFalse(package.exists())

    def test_missing_roi_mode_and_nonfinite_bounds_are_rejected(self):
        for i, roi in enumerate((
            {"bounds": {"x_min": 0, "x_max": 1, "y_min": 0, "y_max": 1}},
            {"mode": "axis_aligned_box", "bounds": {"x_min": 0, "x_max": float("nan"), "y_min": 0, "y_max": 1}},
        )):
            output = self.root / f"output_{i}"
            with self.assertRaises(ReconstructionError) as ctx:
                run_reconstruction(str(self.root / "package"), str(output), roi_config=roi)
            self.assertEqual(ctx.exception.code, "INVALID_ROI")
            self.assertFalse((output / "result_manifest.json").exists())

    def test_legacy_video_path_never_returns_hardcoded_geometry(self):
        with self.assertRaises(ReconstructionError) as ctx:
            RoomScanPipeline().process_video("sample.mp4")
        self.assertEqual(ctx.exception.code, "CAPABILITY_UNSUPPORTED")
        completed = subprocess.run([
            sys.executable, str(ENGINE / "scripts/run_pipeline.py"),
            "--input", "sample.mp4", "--output-dir", str(self.root / "output"),
        ], capture_output=True, text=True)
        self.assertNotEqual(completed.returncode, 0)
        self.assertIn("CAPABILITY_UNSUPPORTED", completed.stderr)
        self.assertFalse((self.root / "output").exists())


if __name__ == "__main__":
    unittest.main()
