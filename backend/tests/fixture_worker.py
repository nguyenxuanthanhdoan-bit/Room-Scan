"""Test-only subprocess for lifecycle/failure tests; never selected by API requests."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import os

parser = argparse.ArgumentParser()
parser.add_argument('--output', required=True)
parser.add_argument('--mode', default='partial')
parser.add_argument('--delay', type=float, default=0)
parser.add_argument('--events')
parser.add_argument('--run-id', required=True)
parser.add_argument('--scene-id', required=True)
parser.add_argument('--input-sha', required=True)
args = parser.parse_args()
out = Path(args.output)

def event(value):
    if args.events:
        with Path(args.events).open('a') as stream:
            stream.write(json.dumps({'event': value, 'time': time.monotonic(), 'output': str(out), 'pid': os.getpid()}) + '\n')

event('start')
time.sleep(args.delay)
if args.mode == 'crash':
    raise SystemExit(7)
if args.mode == 'missing':
    raise SystemExit(0)

# Known minimal fixture data tests orchestration, not room reconstruction accuracy.
unknown = {'status': 'unknown', 'plane_equation': None, 'normal': None, 'elevation_z_m': None,
           'support_points': 0, 'residual_rmse_m': None, 'coverage_ratio': None, 'observed_polygon_xy': None}
floor = {'status': 'observed', 'plane_equation': [0, 0, 1, 0], 'normal': [0, 0, 1], 'elevation_z_m': 0,
         'support_points': 3, 'residual_rmse_m': 0, 'coverage_ratio': 1, 'observed_polygon_xy': [[0, 0], [1, 0], [0, 1]]}
dimensions = {'floor_elevation_z_m': 0, 'ceiling_elevation_z_m': None, 'room_height_m': None,
              'footprint_area_m2': None, 'room_volume_m3': None, 'notes': []}
structure = {
    'version': '1.0.0', 'scene_id': 'test_fixture', 'run_id': 'test_fixture', 'status': 'PARTIAL',
    'status_reason': 'Test-only fixture with no measured closed boundary.', 'scope_disclaimer': 'Test-only fixture.',
    'provenance': {'package_dir': None, 'scan_id': 'fixture', 'source_type': 'synthetic_fixture', 'generated_at_utc': '2026-12-03T00:00:00Z'},
    'coordinate_system': {'world_frame': 'right_handed_z_up_gravity_aligned', 'floor_plane_axes': 'X/Y', 'up_axis': '+Z', 'unit': 'meters'},
    'roi': {'mode': 'full_scene', 'total_points_before_roi': 3, 'points_in_roi': 3, 'points_excluded': 0},
    'algorithm': {'method': 'test_only_fixture', 'seed': 1, 'parameters': {}},
    'floor': floor, 'ceiling': unknown, 'walls': [], 'rejected_candidates': [],
    'footprint': {'is_closed': False, 'closure_status': 'PARTIAL', 'vertices_xy': [], 'segments': [], 'unknown_gaps': [], 'is_valid_polygon': False, 'self_intersections': 0, 'area_m2': None},
    'dimensions': dimensions,
    'manhattan_snapping': {'enabled': False, 'dominant_axis_angle_deg': None, 'snapped_wall_count': 0, 'max_adjustment_deg': None, 'mean_adjustment_deg': None},
    'exports': {'room_shell_obj': None, 'preview_png': None, 'roi_overlay_png': None},
    'diagnostics': {'errors': [], 'warnings': [], 'confidence_formula_notes': 'Test-only fixture.'},
}
(out / 'room_structure.json').write_text(json.dumps(structure))
(out / 'validator_report.json').write_text(json.dumps({'valid': True, 'pipeline_compatible': True}))
(out / 'mesh_manifest.json').write_text(json.dumps({'mesh_metrics': {'cleaned_vertex_count': 3, 'cleaned_triangle_count': 1}}))
(out / 'mesh.ply').write_text('ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n')
artifacts = {}
for key, name in [('room_structure', 'room_structure.json'), ('validator_report', 'validator_report.json'), ('mesh_manifest', 'mesh_manifest.json'), ('mesh_ply', 'mesh.ply')]:
    path = out / name
    artifacts[key] = {'path': name, 'bytes': path.stat().st_size, 'sha256': hashlib.file_digest(path.open('rb'), 'sha256').hexdigest(), 'media_type': 'application/json' if name.endswith('.json') else 'application/octet-stream'}
if args.mode == 'escaped':
    artifacts['mesh_ply']['path'] = '../outside.ply'
if args.mode == 'bad_hash':
    artifacts['mesh_ply']['sha256'] = '0' * 64
(out / 'result_manifest.json').write_text(json.dumps({
    'status': 'SUCCEEDED', 'geometry_status': 'PARTIAL', 'dimensions': dimensions, 'artifacts': artifacts,
    'run_id': args.run_id if args.mode != 'wrong_job' else 'old_cached_job', 'scene_id': args.scene_id,
    'source': {'manifest_sha256': args.input_sha},
}))
event('finish')
