#!/usr/bin/env python3
"""Convert a team NPY to the existing approval-gated JSON. Never auto-approve."""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/rc_vision"))
from rc_vision.coordinate_transform import normalize_homography, pixel_to_map
from rc_vision.webcam_map_contract import save_calibration


def recover_pixels(matrix, map_points):
    # Inverse projective transform using adjugate; scale is irrelevant.
    (a,b,c),(d,e,f),(g,h,i) = normalize_homography(matrix)
    inverse = ((e*i-f*h, c*h-b*i, b*f-c*e),
               (f*g-d*i, a*i-c*g, c*d-a*f),
               (d*h-e*g, b*g-a*h, a*e-b*d))
    return [pixel_to_map(x, y, inverse) for x, y in map_points]


def main():
    import numpy as np
    import yaml
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("npy", type=Path)
    p.add_argument("--camera-id", type=int, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    if args.camera_id < 0:
        p.error("explicit camera device required")
    output = args.output.expanduser().resolve()
    if output.is_relative_to(ROOT) or output.exists():
        p.error("use a new JSON path outside the checkout; never overwrite approved calibration")
    cfg = yaml.safe_load((ROOT / "src/rc_vision/config/webcam_params.yaml").read_text())["rc_vision_node"]["ros__parameters"]
    pts = cfg["slam_world_pts"]
    world = list(zip(pts[::2], pts[1::2]))
    matrix = np.load(args.npy.expanduser(), allow_pickle=False)
    if not isinstance(matrix, np.ndarray) or matrix.shape != (3, 3):
        p.error("expected a 3x3 numeric NPY matrix")
    pixels = recover_pixels(matrix, world)
    _, _, digest = save_calibration(output, map_id=cfg["map_id"], camera_id=args.camera_id,
                                    image_size=(cfg["width"], cfg["height"]), map_points=world,
                                    pixel_points=pixels, homography=matrix)
    print(f"Candidate only: {output}\nRecovered pixels: {pixels}\nSHA256: {digest}")
    print("Check map, camera placement, resolution and independent physical points before manually approving. No motion started.")


if __name__ == "__main__":
    main()
