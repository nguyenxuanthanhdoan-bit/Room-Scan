"""Local job lifecycle tests. Fixture subprocesses only test the job supervisor."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import shutil
import os
import signal
import subprocess
import select
import time
import unittest
from unittest import mock
from types import SimpleNamespace
import errno

from fastapi.testclient import TestClient

ROOMSCAN = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOMSCAN / 'backend'))
from app.jobs import JobManager, Settings, atomic_json
from app.main import create_app


class JobTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='roomscan-api-tests-')
        self.root = Path(self.temp.name)
        self.packages = self.root / 'packages'
        source = self.packages / 'fixture'
        source.mkdir(parents=True)
        (source / 'manifest.json').write_text(json.dumps({'frames': []}))
        self.settings = Settings(package_root=self.packages, job_root=self.root / 'jobs',
                                 regions_config=self.root / 'no-regions.json', timeout_seconds=5,
                                 queue_limit=1, web_dist=self.root / 'no-web')

    def tearDown(self):
        self.temp.cleanup()

    def factory(self, mode='partial', delay=0, events=None):
        def command(job, package, output, roi):
            result = [sys.executable, str(ROOMSCAN / 'backend/tests/fixture_worker.py'), '--output', str(output), '--mode', mode, '--delay', str(delay)]
            result += ['--run-id', job['id'], '--scene-id', job['source_id'], '--input-sha', job['input_manifest_sha256']]
            if events:
                result += ['--events', str(events)]
            return result
        return command

    def wait(self, client, job_id, status=None, timeout=12):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            response = client.get('/api/v1/jobs/' + job_id)
            self.assertEqual(response.status_code, 200)
            job = response.json()
            if job['status'] == status or status is None and job['status'] in ('SUCCEEDED', 'FAILED'):
                return job
            time.sleep(.03)
        self.fail(f'Job {job_id} did not reach {status}: {job}')

    def create(self, client):
        response = client.post('/api/v1/jobs', json={'source_id': 'fixture'})
        self.assertEqual(response.status_code, 202, response.text)
        return response.json()['id']

    def test_sources_ids_regions_and_legacy_do_not_fabricate_success(self):
        outside = self.root / 'outside'
        outside.mkdir()
        (outside / 'manifest.json').write_text('{"frames": []}')
        (self.packages / 'escape').symlink_to(outside, target_is_directory=True)
        with TestClient(create_app(self.settings, self.factory())) as client:
            data = client.get('/api/v1/sources').json()
            self.assertEqual([s['id'] for s in data['sources']], ['fixture'])
            self.assertNotIn(str(self.root), json.dumps(data))
            self.assertEqual(client.post('/api/v1/jobs', json={'source_id': 'escape'}).status_code, 404)
            self.assertEqual(client.post('/api/v1/jobs', json={'source_id': 'missing'}).status_code, 404)
            self.assertEqual(client.post('/api/v1/jobs', json={'source_id': '../outside'}).status_code, 422)
            self.assertEqual(client.post('/api/v1/jobs', json={'source_id': 'fixture', 'region_id': 'missing'}).status_code, 422)
            self.assertEqual(client.post('/api/v1/jobs', json={'source_id': 'fixture', 'package_dir': str(outside)}).status_code, 422)
            self.assertEqual(client.get('/api/v1/jobs/' + '0'*32).status_code, 404)
            self.assertEqual(client.post('/api/v1/scans/upload').status_code, 410)
            self.assertEqual(client.get('/api/v1/scans/old/result').status_code, 410)

    def test_partial_is_processing_success_download_hash_and_reload(self):
        app = create_app(self.settings, self.factory())
        with TestClient(app) as client:
            job_id = self.create(client)
            job = self.wait(client, job_id)
            self.assertEqual(job['status'], 'SUCCEEDED', job)
            self.assertEqual(job['result']['geometry_status'], 'PARTIAL')
            self.assertIsNone(job['result']['dimensions']['footprint_area_m2'])
            self.assertNotIn('room_shell_obj', job['result']['artifacts'])
            for metadata in job['result']['artifacts'].values():
                response = client.get(metadata['url'])
                self.assertEqual(response.status_code, 200)
                self.assertEqual(hashlib.sha256(response.content).hexdigest(), metadata['sha256'])
            self.assertEqual(client.get(f'/api/v1/jobs/{job_id}/artifacts/room_shell_obj').status_code, 404)
            self.assertEqual(client.get(f'/api/v1/jobs/{job_id}/artifacts/%2e%2e%2fworker.log').status_code, 404)
        with TestClient(create_app(self.settings, self.factory())) as client:
            self.assertEqual(client.get('/api/v1/jobs/' + job_id).json()['status'], 'SUCCEEDED')
            self.assertEqual(len(client.get('/api/v1/jobs').json()['jobs']), 1)

    def test_queue_limit_and_only_one_child_at_a_time(self):
        events = self.root / 'events.jsonl'
        with TestClient(create_app(self.settings, self.factory(delay=.6, events=events))) as client:
            first = self.create(client)
            self.wait(client, first, 'RUNNING')
            second = self.create(client)
            self.assertEqual(client.post('/api/v1/jobs', json={'source_id': 'fixture'}).status_code, 429)
            self.assertEqual(self.wait(client, first)['status'], 'SUCCEEDED')
            self.assertEqual(self.wait(client, second)['status'], 'SUCCEEDED')
        rows = [json.loads(row) for row in events.read_text().splitlines()]
        self.assertEqual([row['event'] for row in rows], ['start', 'finish', 'start', 'finish'])
        self.assertLessEqual(rows[1]['time'], rows[2]['time'])

    def test_timeout_crash_missing_output_hash_and_escape_are_failures(self):
        for mode, expected, delay in [('partial', 'TIMEOUT', 2), ('crash', 'ENGINE_FAILED', 0), ('missing', 'INVALID_RESULT', 0), ('bad_hash', 'INVALID_RESULT', 0), ('escaped', 'INVALID_RESULT', 0), ('wrong_job', 'INVALID_RESULT', 0)]:
            settings = Settings(package_root=self.packages, job_root=self.root / ('jobs-' + mode), regions_config=self.root / 'none.json', timeout_seconds=.3 if delay else 5)
            with TestClient(create_app(settings, self.factory(mode=mode, delay=delay))) as client:
                job = self.wait(client, self.create(client))
                self.assertEqual(job['status'], 'FAILED', job)
                self.assertEqual(job['error']['code'], expected, job)
                self.assertIsNone(job['result'])
                self.assertEqual(client.get(f"/api/v1/jobs/{job['id']}/artifacts/result_manifest").status_code, 404)

    def test_artifacts_modified_or_symlinked_after_completion_are_not_served(self):
        with TestClient(create_app(self.settings, self.factory())) as client:
            job_id = self.create(client)
            self.wait(client, job_id)
            artifact = self.root / 'jobs' / job_id / 'output/mesh.ply'
            artifact.unlink()
            artifact.symlink_to(self.packages / 'fixture/manifest.json')
            self.assertEqual(client.get(f'/api/v1/jobs/{job_id}/artifacts/mesh_ply').status_code, 404)
            artifact.unlink()
            artifact.write_text('changed')
            self.assertEqual(client.get(f'/api/v1/jobs/{job_id}/artifacts/mesh_ply').status_code, 404)

    def test_restart_interrupts_stale_metadata_and_root_lock_is_exclusive(self):
        for index, status in enumerate(('QUEUED', 'RUNNING')):
            job_id = str(index + 1) * 32
            directory = self.settings.job_root / job_id
            directory.mkdir(parents=True)
            atomic_json(directory / 'job.json', {'id': job_id, 'status': status, 'stage': status,
                        'source_id': 'fixture', 'region_id': 'full', 'created_at': '2026-12-03T00:00:00Z',
                        'updated_at': '2026-12-03T00:00:00Z', 'error': None, 'result': None})
        with TestClient(create_app(self.settings, self.factory())) as client:
            for job in client.get('/api/v1/jobs').json()['jobs']:
                self.assertEqual(job['status'], 'FAILED')
                self.assertEqual(job['error']['code'], 'INTERRUPTED')
            second = JobManager(self.settings, self.factory())
            with self.assertRaises(RuntimeError):
                second.start()

    def test_shutdown_stops_child_and_next_start_has_no_running_job(self):
        with TestClient(create_app(self.settings, self.factory(delay=20))) as client:
            job_id = self.create(client)
            self.wait(client, job_id, 'RUNNING')
        with TestClient(create_app(self.settings, self.factory())) as client:
            job = client.get('/api/v1/jobs/' + job_id).json()
            self.assertEqual(job['status'], 'FAILED')
            self.assertEqual(job['error']['code'], 'INTERRUPTED')

    def test_unexpected_wait_or_termination_error_closes_pipe_and_reaps_child(self):
        for failure_site in ('wait', 'terminate'):
            with self.subTest(failure_site=failure_site):
                events = self.root / f'{failure_site}-cleanup-events.jsonl'
                app = create_app(self.settings, self.factory(delay=20, events=events))
                manager = app.state.manager
                real_pipe, real_popen = os.pipe, subprocess.Popen
                pipes, guards = [], []

                def capture_pipe():
                    pair = real_pipe()
                    pipes.append(pair)
                    return pair

                def capture_guard(command, **kwargs):
                    read_fd = int(command[command.index('--parent-fd') + 1])
                    write_fd = next(writer for reader, writer in pipes if reader == read_fd)
                    process = real_popen(command, **kwargs)
                    guards.append((process, write_fd))
                    return process

                def fail_wait(_timeout):
                    deadline = time.monotonic() + 5
                    while not events.exists() and time.monotonic() < deadline:
                        time.sleep(.01)
                    if not events.exists():
                        raise RuntimeError('Fixture engine did not start')
                    raise RuntimeError('Injected wait-loop error')

                # Force supervisor timeout only after the real fixture child has
                # started, without changing the guard's own monotonic clock.
                clock = SimpleNamespace(monotonic=lambda: time.monotonic() + (100 if events.exists() else 0))
                with TestClient(app) as client:
                    fault = mock.patch.object(manager._stop, 'wait', side_effect=fail_wait) if failure_site == 'wait' else mock.patch.object(manager, '_terminate', side_effect=RuntimeError('Injected termination error'))
                    clock_patch = mock.patch('app.jobs.time', clock) if failure_site == 'terminate' else mock.patch('app.jobs.time', time)
                    with mock.patch('app.jobs.os.pipe', side_effect=capture_pipe), mock.patch('app.jobs.subprocess.Popen', side_effect=capture_guard), fault, clock_patch:
                        job = self.wait(client, self.create(client))
                    self.assertEqual(job['status'], 'FAILED', job)
                    self.assertEqual(job['error']['code'], 'WORKER_ERROR', job)
                    self.assertIsNone(job['result'])
                    self.assertEqual(len(guards), 1)
                    process, writer = guards[0]
                    with self.assertRaises(OSError) as closed:
                        os.fstat(writer)
                    self.assertEqual(closed.exception.errno, errno.EBADF)
                    self.assertIsNotNone(process.returncode)
                    with self.assertRaises(ChildProcessError):
                        os.waitpid(process.pid, os.WNOHANG)
                    self.assertIsNone(manager._process)
                    child_pid = json.loads(events.read_text().splitlines()[0])['pid']
                    with self.assertRaises(ProcessLookupError):
                        os.kill(child_pid, 0)
                    # Unexpected failure did not poison the queue or let old
                    # work overlap a later job on this same manager.
                    manager.command_factory = self.factory()
                    self.assertEqual(self.wait(client, self.create(client))['status'], 'SUCCEEDED')

    def test_real_runner_rejects_invalid_and_missing_depth_packages(self):
        script = ROOMSCAN / 'engine/scripts/run_reconstruction.py'
        if not script.exists():
            self.skipTest('Engine agent has not finished the worker script yet')
        invalid = self.packages / 'invalid'
        invalid.mkdir()
        (invalid / 'manifest.json').write_text('{"frames": []}')
        # Use accepted schema to derive a declared missing-depth package, not a fake sensor stream.
        source = ROOMSCAN / 'outputs/T006/packages/41069043/manifest.json'
        manifest = json.loads(source.read_text())
        manifest['capabilities']['has_depth'] = False
        manifest['frames'] = manifest['frames'][:2]
        no_depth = self.packages / 'no_depth'
        no_depth.mkdir()
        for frame in manifest['frames']:
            frame.pop('depth_path', None)
            rgb = no_depth / frame['rgb_path']
            rgb.parent.mkdir(exist_ok=True)
            shutil.copy2(source.parent / frame['rgb_path'], rgb)
        (no_depth / 'manifest.json').write_text(json.dumps(manifest))
        settings = Settings(package_root=self.packages, job_root=self.root / 'real-jobs',
                            regions_config=self.root / 'none.json', timeout_seconds=60)
        with TestClient(create_app(settings)) as client:
            for source_id in ('invalid', 'no_depth'):
                response = client.post('/api/v1/jobs', json={'source_id': source_id})
                self.assertEqual(response.status_code, 202)
                job = self.wait(client, response.json()['id'], timeout=75)
                self.assertEqual(job['status'], 'FAILED')
                self.assertEqual(job['error']['code'], 'INVALID_PACKAGE' if source_id == 'invalid' else 'CAPABILITY_UNSUPPORTED')
                self.assertIsNone(job['result'])
                output = settings.job_root / job['id'] / 'output'
                self.assertFalse((output / 'result_manifest.json').exists())
                report = json.loads((output / 'validator_report.json').read_text())
                if source_id == 'no_depth':
                    self.assertTrue(report['valid'], report['errors'])
                    self.assertEqual(report['compatibility_status'], 'CAPABILITY_UNSUPPORTED')

    def test_hard_parent_crash_reaps_engine_before_restart_can_run(self):
        owner = subprocess.Popen([sys.executable, str(ROOMSCAN / 'backend/tests/hard_crash_driver.py'), str(self.root)],
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            ready, _, _ = select.select([owner.stdout], [], [], 10)
            self.assertTrue(ready, 'Crash-test supervisor did not start')
            row = owner.stdout.readline()
            self.assertTrue(row, owner.stderr.read() if owner.poll() is not None else 'No readiness record')
            info = json.loads(row)
            os.kill(owner.pid, signal.SIGKILL)
            owner.wait(timeout=5)
            # The guard's pipe reaches EOF and stops/reaps the engine. Its lock
            # lease prevents new work racing that cleanup on the same job root.
            with TestClient(create_app(self.settings, self.factory())) as client:
                stale = client.get('/api/v1/jobs/' + info['job_id']).json()
                self.assertEqual(stale['status'], 'FAILED')
                self.assertEqual(stale['error']['code'], 'INTERRUPTED')
                with self.assertRaises(ProcessLookupError):
                    os.kill(info['engine_pid'], 0)
                self.assertEqual(self.wait(client, self.create(client))['status'], 'SUCCEEDED')
        finally:
            if owner.poll() is None:
                owner.kill()
                owner.wait(timeout=5)
            owner.stdout.close()
            owner.stderr.close()


if __name__ == '__main__':
    unittest.main(verbosity=2)
