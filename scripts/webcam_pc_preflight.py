#!/usr/bin/env python3
"""Optional reference adapter checks on the separate TEAM CAMERA PC only."""
import os
from pathlib import Path
import re
import sys

from integrated_runtime_check import (
    ROOT, check_imports, check_entry, check_module, check_model, check_map,
    digest, prefix, inside,
)


def check_calibration():
    import yaml
    from rc_vision.webcam_map_contract import read_calibration
    camera = os.environ.get("CAMERA_ID", "")
    approved = os.environ.get("CALIBRATION_SHA256", "")
    filename = os.environ.get("CALIBRATION_FILE", "")
    if not re.fullmatch(r"[0-9]+", camera) or not re.fullmatch(r"[0-9a-fA-F]{64}", approved) or not filename:
        raise ValueError("Set CAMERA_ID, CALIBRATION_FILE and independently approved CALIBRATION_SHA256.")
    cfg = yaml.safe_load((ROOT / "src/rc_vision/config/webcam_params.yaml").read_text())["rc_vision_node"]["ros__parameters"]
    points = cfg["slam_world_pts"]
    _, _, actual = read_calibration(Path(filename), map_id=cfg["map_id"],
                                    camera_id=int(camera), image_size=(cfg["width"], cfg["height"]),
                                    map_points=list(zip(points[::2], points[1::2])))
    if actual != approved.lower():
        raise ValueError("Calibration SHA256 differs from independently approved digest")
    print(f"PASS: calibration file identity and approved SHA256 match; camera_id={camera}")
    print("Physical placement, measured accuracy and live image are NOT verified.")


def check():
    # The normal main-PC checkout is deliberately blocked from building this package.
    if (ROOT / "src/rc_vision/COLCON_IGNORE").exists():
        raise ValueError("Reference adapter disabled. Use the team's own webcam workspace; "
                         "only enable in a separate camera-PC checkout.")
    check_imports()
    from rc_interfaces.msg import TargetMap  # noqa: F401 (legacy diagnostic)
    check_entry("rc_vision", "webcam_yolo_node", "webcam_yolo_node")
    for module in ("webcam_map_contract", "coordinate_transform", "team_detection"):
        check_module("rc_vision", module)
    model = ROOT / "src/rc_vision/weights/webcam/yolo8n_best.pt"
    check_model(model)
    share = prefix("rc_vision", share=True)
    inside(share, ROOT / "install")
    for rel in ("weights/webcam/yolo8n_best.pt", "config/webcam_params.yaml"):
        if digest(share / rel) != digest(ROOT / "src/rc_vision" / rel):
            raise ValueError(f"Installed camera asset differs from source: {rel}")
    check_map()
    check_calibration()


if __name__ == "__main__":
    try:
        check()
    except Exception as exc:
        print(f"FAIL: {type(exc).__name__}: {exc}", file=sys.stderr)
        sys.exit(1)
    print("PASS: team webcam PC file/import checks only; no motion.")
