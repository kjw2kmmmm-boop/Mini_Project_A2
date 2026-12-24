"""Offline map projection, provenance, ROI and TargetMap contract checks."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/rc_vision"))
sys.path.insert(0, str(ROOT / "src/rc_control"))

from rc_vision.coordinate_transform import normalize_homography, pixel_to_map
from rc_vision.webcam_map_contract import (
    calibration_approved, classify, inside_polygon, populate_target_map,
    quadrilateral, read_calibration, resolve_package_path, save_calibration,
    validate_calibration,
)
from rc_control.contracts import valid_map

# Synthetic geometry only; not a measurement of the team's camera.
PIXELS = [(10, 10), (110, 10), (110, 110), (10, 110)]
WORLD = [(4.1, -1.9), (5.1, -1.9), (5.1, -.9), (4.1, -.9)]
H = [[.01, 0, 4], [0, .01, -2], [0, 0, 1]]
IDENTITY = dict(map_id='synthetic_map', camera_id=3, image_size=(640, 480), map_points=WORLD)


class MapWebcamTests(unittest.TestCase):
    def test_pixel_to_map(self):
        x, y = pixel_to_map(20, 30, H)
        self.assertAlmostEqual(x, 4.2)
        self.assertAlmostEqual(y, -1.7)

    def test_invalid_homography_and_projection(self):
        for h in (None, ((1, 0), (0, 1)),
                  ((1, 0, 0), (1, 0, 0), (0, 0, 1)),
                  ((float("nan"), 0, 0), (0, 1, 0), (0, 0, 1))):
            with self.assertRaises(ValueError):
                normalize_homography(h)
        with self.assertRaises(ValueError):
            pixel_to_map(1, 2, ((1, 0, 0), (0, 1, 0), (1, 0, -1)))
        with self.assertRaises(ValueError):
            pixel_to_map(float("inf"), 2, H)

    def test_polygon(self):
        poly = quadrilateral(PIXELS)
        for p in ((10, 10), (15, 20), (110, 110)):
            self.assertTrue(inside_polygon(p, poly))
        for p in ((9, 10), (120, 110), (float('nan'), 2)):
            self.assertFalse(inside_polygon(p, poly))
        with self.assertRaises(ValueError):
            quadrilateral([PIXELS[i] for i in (0, 2, 1, 3)])

    def test_saved_calibration_and_approval(self):
        with TemporaryDirectory() as d:
            path = Path(d) / "cal.json"
            h, poly, digest = save_calibration(path, **IDENTITY, pixel_points=PIXELS, homography=H)
            self.assertEqual(read_calibration(path, **IDENTITY), (h, poly, digest))
            self.assertTrue(calibration_approved(digest, digest, True))
            for approved, explicit in (("", True), (digest, False), ("a"*64, True)):
                self.assertFalse(calibration_approved(digest, approved, explicit))
            # The same numeric H must not be reused against a different map/camera/resolution.
            for change in (dict(map_id='other_map'), dict(camera_id=4),
                           dict(image_size=(1280, 720)), dict(map_points=PIXELS)):
                with self.assertRaises(ValueError):
                    read_calibration(path, **(IDENTITY | change))
            data = json.loads(path.read_text())
            data['homography'] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
            with self.assertRaises(ValueError):
                validate_calibration(data, **IDENTITY)
            # Exact-file digest changes even if data remain mathematically equivalent.
            path.write_text(path.read_text() + '\n')
            self.assertNotEqual(read_calibration(path, **IDENTITY)[2], digest)

    def test_legacy_matrix_not_accepted(self):
        with TemporaryDirectory() as d:
            p = Path(d) / 'old.npy'
            p.write_bytes(b'\x93NUMPY')
            with self.assertRaises(ValueError):
                read_calibration(p, **IDENTITY)
        self.assertFalse((ROOT/'src/rc_vision/config/homography.npy').exists())

    def test_map_message_guard(self):
        for confidence, pos, approved, valid in (
            (.93, (4.2, -1.7), True, True),
            (.93, (4.2, -1.7), False, False),
            (.93, None, True, False),
            (.93, (float('nan'), 2), True, False),
            (None, (4.2, -1.7), True, False),
            (1.1, (4.2, -1.7), True, False),
        ):
            msg = SimpleNamespace(header=SimpleNamespace(),
                                  position=SimpleNamespace(x=42., y=17., z=6.))
            populate_target_map(msg, 10., confidence=confidence, position=pos, approved=approved)
            self.assertEqual(msg.position_valid, valid)
            self.assertEqual(msg.detected, confidence == .93)
            self.assertEqual(msg.header.frame_id, 'map')
            self.assertEqual(msg.header.stamp, 10.)
            xyz = (msg.position.x, msg.position.y, msg.position.z)
            self.assertEqual(xyz, (4.2, -1.7, 0.) if valid else (0., 0., 0.))
            args = dict(detected=msg.detected, position_valid=msg.position_valid,
                        confidence=msg.confidence, xyz=xyz, frame_id=msg.header.frame_id,
                        stamp_s=10., timeout_s=.5, min_confidence=.6)
            self.assertEqual(valid_map(**args, now_s=10.1), valid)
            self.assertFalse(valid_map(**args, now_s=11.))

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
