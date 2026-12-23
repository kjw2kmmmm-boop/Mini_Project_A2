"""Offline tests: local geometry, explicit class choice, global fail-closed."""
import ast
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "rc_vision"))
sys.path.insert(0, str(ROOT / "src" / "rc_control"))

from rc_vision.coordinate_transform import normalize_homography, pixel_to_floor, pixel_to_map
from rc_vision.webcam_local_contract import (
    LOCAL_FRAME, classify, populate_detection_only, resolve_package_path,
)
from rc_control.contracts import valid_map


class LocalWebcamTests(unittest.TestCase):
    def test_local_projection(self):
        h = ((.01, 0, 0), (0, -.01, 1), (0, 0, 1))
        self.assertAlmostEqual(pixel_to_floor(20, 30, h)[0], .2)
        self.assertAlmostEqual(pixel_to_floor(20, 30, h)[1], .7)
        with self.assertRaises(NotImplementedError):
            pixel_to_map(20, 30, h)

    def test_invalid_homography_and_projection(self):
        for h in (None, ((1, 0), (0, 1)),
                  ((1, 0, 0), (1, 0, 0), (0, 0, 1)),
                  ((float("nan"), 0, 0), (0, 1, 0), (0, 0, 1))):
            with self.assertRaises(ValueError):
                normalize_homography(h)
        h = ((1, 0, 0), (0, 1, 0), (1, 0, -1))
        with self.assertRaises(ValueError):
            pixel_to_floor(1, 2, h)
        with self.assertRaises(ValueError):
            pixel_to_floor(float("inf"), 2, h)

    def test_existing_asset_is_local_only(self):
        # Read the actual tracked small NPY using standard-library only.
        data = (ROOT / "src/rc_vision/config/homography.npy").read_bytes()
        self.assertEqual(data[:8], b"\x93NUMPY\x01\x00")
        size = struct.unpack_from("<H", data, 8)[0]
        header = ast.literal_eval(data[10:10 + size].decode("ascii").strip())
        self.assertEqual(header["shape"], (3, 3))
        self.assertEqual(header["descr"], "<f8")
        self.assertFalse(header["fortran_order"])
        values = struct.unpack_from("<9d", data, 10 + size)
        h = [values[i:i + 3] for i in (0, 3, 6)]
        self.assertTrue(all(math.isfinite(v) for v in pixel_to_floor(320, 240, h)))
        # No physical accuracy/map origin claim is made here.

    def test_map_alert_never_provides_motion_coordinates(self):
        for conf in (.93, None, float("nan"), 1.1):
            msg = SimpleNamespace(header=SimpleNamespace(),
                                  position=SimpleNamespace(x=42., y=17., z=6.))
            populate_detection_only(msg, 10., conf)
            self.assertFalse(msg.position_valid)
            self.assertEqual(msg.header.frame_id, "map")
            self.assertEqual(msg.header.stamp, 10.)
            self.assertEqual((msg.position.x, msg.position.y, msg.position.z), (0., 0., 0.))
            self.assertEqual(msg.detected, conf == .93)
            self.assertFalse(valid_map(
                detected=msg.detected, position_valid=msg.position_valid,
                confidence=msg.confidence, xyz=(msg.position.x, msg.position.y, msg.position.z),
                frame_id=msg.header.frame_id, stamp_s=10., now_s=10.1,
                timeout_s=.5, min_confidence=.6))
        self.assertEqual(LOCAL_FRAME, "webcam_floor")

    def test_class_allowlist_and_weight_path(self):
        self.assertEqual(classify("RC car", ["rc_car"], ["dummy"]), "rc")
        self.assertEqual(classify("Dummy", ["rc_car"], ["dummy"]), "dummy")
        self.assertEqual(classify("alien", ["rc_car"], ["dummy"]), "unknown")
        self.assertEqual(classify("car", ["car"], ["car"]), "unknown")
        self.assertEqual(resolve_package_path("/repo/rc_vision", "weights/webcam/yolo8n_best.pt"),
                         "/repo/rc_vision/weights/webcam/yolo8n_best.pt")
        with self.assertRaises(ValueError):
            resolve_package_path("/repo/rc_vision", "")


if __name__ == "__main__":
    unittest.main()
