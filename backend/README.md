# RoomScan local API (T007)

The API runs the same package reconstruction CLI used outside the browser. It
accepts server-listed RGB-D/pose packages, not arbitrary uploaded videos or paths.
Its processing status is independent of geometry: `SUCCEEDED` may contain
`PARTIAL` or `INSUFFICIENT_EVIDENCE` room geometry.

From `RoomScan/`, after the Python demo environment and web build are prepared:

```sh
PYTHONPATH=backend .venv-t007/bin/python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

Use **one uvicorn worker**. Open `http://127.0.0.1:8000/` for the built web UI, or
`/docs` for the API. The API serves `web/dist/assets` and the UI index directly.
For web development the frontend may proxy `/api` to this loopback service.

## Configuration

| Environment variable | Default relative to `RoomScan/` |
| --- | --- |
| `ROOMSCAN_PACKAGE_ROOT` | `outputs/T006/packages` |
| `ROOMSCAN_JOB_ROOT` | `outputs/T007/jobs` |
| `ROOMSCAN_REGIONS_CONFIG` | `backend/demo_regions.json` |
| `ROOMSCAN_WEB_DIST` | `web/dist` |
| `ROOMSCAN_JOB_TIMEOUT_SECONDS` | `300` |
| `ROOMSCAN_QUEUE_LIMIT` | `3` waiting jobs, plus one running |
| `ROOMSCAN_PYTHON` | Python executable running the API |

Explicit relative environment paths resolve from the working directory. Use an
absolute path when launching elsewhere. Default paths derive from the checkout.
The region file maps source IDs to named ROI IDs and JSON config paths (relative
to the region file). Only `axis_aligned_box` configurations with finite increasing
bounds are accepted. `full` is always the explicit whole-scan option. ROI content
is copied into the job folder when queued, so refreshes retain the chosen region.

The standard demo config includes the already-reviewed `41069043/main_room` and
`41069042/bedroom` regions. Source IDs are immediate package directories with a
manifest. Packages are validated in full by the worker before TSDF integration.

## API

- `GET /api/v1/sources`: `{sources: [{id, name, frames, regions: [{id, name}]}]}`.
- `POST /api/v1/jobs`: JSON `{source_id, region_id: "full"}`; returns a queued job
  with HTTP 202. Invalid IDs/regions fail; a full queue returns 429.
- `GET /api/v1/jobs`: `{jobs: [...]}`, newest first.
- `GET /api/v1/jobs/{id}`: job status/stage and, after success, dimensions,
  geometry status and available artifact URLs. Unknown IDs return 404.
- `GET /api/v1/jobs/{id}/artifacts/{key}`: downloads only registered, unchanged
  artifacts within that job's output folder. Shell links exist only when the
  engine produced a supported shell. HTTP downloads match recorded SHA-256.

Legacy `/api/v1/scans/upload` and `/api/v1/scans/{id}/result` return 410, rather
than reporting a fabricated successful room. Failed jobs do not publish artifacts;
logs and validator diagnostics remain available to the operator on disk.

## Worker and restart behavior

Each job has `job.json`, `worker.log`, optional `roi.json`, and a fresh `output/`
folder. A background supervisor serializes subprocesses; it polls actual stage
updates, not a fabricated percentage. Worker failure, timeout, missing or invalid
output produce FAILED. Successful exit alone is insufficient: artifact existence,
containment, byte counts, hashes, the structure schema and geometry availability
are checked before publishing SUCCEEDED.

A job-root file lock prevents multiple API owners. The subprocess guard receives
a parent-liveness pipe and an inherited lock lease. If the API is killed abruptly,
the pipe closes and the guard terminates/reaps the engine process group. The lock
lease prevents another API owner starting work before that cleanup finishes. On
restart, persisted QUEUED/RUNNING jobs become FAILED/INTERRUPTED; completed jobs
remain readable. Normal shutdown also stops the owned child. This implementation
uses POSIX process groups and `flock` (macOS/Linux); Windows is not tested.

## Focused tests

```sh
.venv-t007/bin/python -m unittest discover -s backend/tests -v
```

The nine tests cover source/artifact containment, partial success, HTTP download
hashes and persistence, serial workers/queue bounds, failure/timeout/output checks,
soft and hard restart, stale job metadata and real runner rejection of invalid or
missing-depth packages. Lifecycle fixtures inject a test-only subprocess command
through the Python factory; API requests and environment variables cannot select
that fixture worker. The fixtures do not assert reconstruction accuracy; T006
production tests and the full real-data T007 demo provide that evidence.
