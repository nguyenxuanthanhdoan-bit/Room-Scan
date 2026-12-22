#!/usr/bin/env python3
"""Compatibility CLI: package inputs run T007; RGB-only video is unsupported."""

import argparse
from pathlib import Path
import sys

SCRIPTS = Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
from run_reconstruction import main as reconstruction_main


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", help="Legacy input; only a directory with manifest.json is supported")
    parser.add_argument("--package-dir")
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--room-id", default="room_001")
    parser.add_argument("--roi-config")
    parser.add_argument("--config", help="Legacy YAML is not used for the T004/T006 parameters")
    args, remaining = parser.parse_known_args(argv)
    package = args.package_dir or args.input
    if not package or not (Path(package) / "manifest.json").is_file():
        print("CAPABILITY_UNSUPPORTED: supply --package-dir with a T004 RGB-D/pose package; raw RGB video is not supported.", file=sys.stderr)
        return 2
    command = ["--package-dir", package, "--output-dir", args.output_dir, "--run-id", args.room_id]
    if args.roi_config:
        command += ["--roi-config", args.roi_config]
    return reconstruction_main(command + remaining)


if __name__ == "__main__":
    raise SystemExit(main())
