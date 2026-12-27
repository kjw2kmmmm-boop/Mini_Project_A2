"""Deterministic regression tests: compare refactored calculations with V3 baseline."""
import math
from pathlib import Path
import random
import sys
import unittest

import numpy as np

from test_first_approach import grid
from test_launch_scenario import extracted

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / 'src/rc_mini_v3/rc_mini_v3'
sys.path.insert(0, str(PKG.parent))
from rc_mini_v3.helpers import box_depth_m, depth_to_metres, pixel_to_camera


class RefactorEquivalenceTests(unittest.TestCase):
    def test_depth_conversion_preserves_values_and_source(self):
        for encoding, image in (
            ('16UC1', np.array([[0, 750, 2000, 65535]], np.uint16)),
            ('32FC1', np.array([[0., .75, 2., np.nan, np.inf]], np.float32)),
            ('other', np.array([[0, 2, 5]], np.int32)),
        ):
            original = image.copy()
            expected = image.astype(np.float32)
            if encoding == '16UC1':
                expected /= 1000.0
            actual = depth_to_metres(image, encoding)
            np.testing.assert_array_equal(actual, expected)
            np.testing.assert_array_equal(image, original)
            self.assertFalse(np.shares_memory(actual, image))

    def test_depth_roi_median_matches_baseline(self):
        rng = np.random.default_rng(27)
        for _ in range(100):
            image = rng.uniform(0, 7, (30, 40)).astype(np.float32)
            image[4:8, 3:8] = np.nan
            original = image.copy()
            box = (1, 2, 35, 27)
            fraction = .3
            x1, y1, x2, y2 = box
            u, v = (x1+x2)/2, (y1+y2)/2
            hw, hh = max(1, int((x2-x1)*fraction/2)), max(1, int((y2-y1)*fraction/2))
            roi = image[max(0, int(v)-hh):int(v)+hh+1, max(0, int(u)-hw):int(u)+hw+1]
            valid = roi[(roi > .2) & (roi < 5.)]
            expected = float(np.median(valid)) if valid.size >= max(20, .3*roi.size) else None
            self.assertEqual(box_depth_m(image, box, fraction, .2, 5.), expected)
            np.testing.assert_array_equal(image, original)

    def test_existing_pinhole_formula(self):
        k = [[420., 0, 315.], [0, 430., 235.], [0, 0, 1.]]
        for u, v, millimetres in ((315,235,1000), (200,100,750), (450,380,2000)):
            z = float(millimetres) / 1000.
            self.assertEqual(pixel_to_camera(u,v,z,k),
                             ((u-k[0][2])*z/k[0][0], (v-k[1][2])*z/k[1][1], z))

    def test_rotated_costmap_disk_matches_baseline(self):
        rng = random.Random(27)
        blocked = [(rng.randrange(100), rng.randrange(100), rng.choice((-1, 99, 100))) for _ in range(500)]
        for yaw in (0., .27, -1.4):
            g = grid(blocked, yaw)
            for point in [(rng.uniform(-2, 12), rng.uniform(-2, 12)) for _ in range(200)] + [(0.,0.), (10.,10.)]:
                dx, dy = point[0]-g.origin[0], point[1]-g.origin[1]
                c, s = math.cos(g.yaw), math.sin(g.yaw)
                x, y = c*dx+s*dy, -s*dx+c*dy
                self.assertEqual(g.local(point), (x,y))
                for radius in (0., .21, .35):
                    r = g.res
                    expected = True
                    for i in range(math.floor((x-radius)/r), math.floor((x+radius)/r)+1):
                        for j in range(math.floor((y-radius)/r), math.floor((y+radius)/r)+1):
                            dx = max(i*r-x, 0., x-(i+1)*r)
                            dy = max(j*r-y, 0., y-(j+1)*r)
                            if dx*dx+dy*dy <= radius*radius and not g.clear((i,j),100):
                                expected = False
                    expected = expected and g.clear((math.floor(x/r), math.floor(y/r)), 99)
                    self.assertEqual(g.disk_clear(point,radius), expected)

    def test_dummy_ring_preserves_order_and_coordinates(self):
        cls = extracted(PKG/'dummy_costmap_node.py', {'DummyCostmapNode'},
                        dict(Node=object, math=math))['DummyCostmapNode']
        self.assertEqual(cls.RING_DIRECTIONS,
                         tuple((math.cos(k*math.pi/4.), math.sin(k*math.pi/4.)) for k in range(8)))


if __name__ == '__main__':
    unittest.main()
