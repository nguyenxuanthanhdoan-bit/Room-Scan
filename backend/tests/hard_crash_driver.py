"""Test-only API supervisor owner intentionally killed by the hard-restart test."""
import json
from pathlib import Path
import sys
import time

ROOMSCAN = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOMSCAN / 'backend'))
from app.jobs import JobManager, Settings

root = Path(sys.argv[1])
settings = Settings(package_root=root/'packages', job_root=root/'jobs', regions_config=root/'none.json', timeout_seconds=60)

def command(job, package, output, roi):
    return [sys.executable, str(ROOMSCAN/'backend/tests/fixture_worker.py'), '--output', str(output),
            '--delay', '30', '--events', str(root/'hard-events.jsonl'), '--run-id', job['id'],
            '--scene-id', job['source_id'], '--input-sha', job['input_manifest_sha256']]

manager = JobManager(settings, command)
manager.start()
job = manager.create('fixture')
while not (root/'hard-events.jsonl').exists():
    time.sleep(.02)
worker = json.loads((root/'hard-events.jsonl').read_text().splitlines()[0])
print(json.dumps({'job_id': job['id'], 'engine_pid': worker['pid']}), flush=True)
while True:
    time.sleep(1)
