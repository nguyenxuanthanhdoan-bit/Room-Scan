"""Compatibility entry point. The supported pipeline consumes a T004 scan package."""

from pathlib import Path
from typing import Optional
import yaml

from roomscan_engine.runner import ReconstructionError, run_reconstruction


class RoomScanPipeline:
    def __init__(self, config_path: Optional[str] = None):
        self.config = {}
        if config_path:
            with Path(config_path).open(encoding="utf-8") as fp:
                self.config = yaml.safe_load(fp) or {}

    def process_scan_package(self, package_dir: str, output_dir: str, **kwargs) -> dict:
        return run_reconstruction(package_dir, output_dir, **kwargs)

    def process_video(self, video_path: str, room_id: str = "demo_room"):
        raise ReconstructionError(
            "CAPABILITY_UNSUPPORTED",
            "RGB-only video reconstruction is not implemented. Supply a synchronized RGB-D/pose scan package through process_scan_package().",
        )
