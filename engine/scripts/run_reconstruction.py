#!/usr/bin/env python3
"""Run T007 from a synchronized RGB-D/pose package into a fresh output folder."""

import argparse
import json
from pathlib import Path
import sys
import traceback

ENGINE_ROOT = Path(__file__).resolve().parents[1]
if str(ENGINE_ROOT) not in sys.path:
    sys.path.insert(0, str(ENGINE_ROOT))

from roomscan_engine.runner import ReconstructionError, run_reconstruction


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package-dir", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--scene-id")
    parser.add_argument("--run-id")
    parser.add_argument("--roi-config", help="JSON with explicit mode and bounds")
    parser.add_argument("--voxel-length", type=float, default=0.04)
    parser.add_argument("--sdf-trunc", type=float, default=0.12)
    parser.add_argument("--depth-min", type=float, default=0.1)
    parser.add_argument("--depth-max", type=float, default=5.0)
    parser.add_argument("--max-resolution", type=int, default=350)
    parser.add_argument("--sample-points", type=int, default=120000)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--reflection-filter", action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args(argv)
    try:
        roi = json.loads(Path(args.roi_config).read_text(encoding="utf-8")) if args.roi_config else None
        values = vars(args)
        values["roi_config"] = roi
        result = run_reconstruction(**values)
        print(json.dumps({"status": result["status"], "geometry_status": result["geometry_status"],
                          "manifest": str(Path(args.output_dir).resolve() / "result_manifest.json")}))
        return 0
    except Exception as exc:
        code = exc.code if isinstance(exc, ReconstructionError) else "INVALID_REQUEST"
        print(f"{code}: {exc}", file=sys.stderr)
        traceback.print_exc(file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
