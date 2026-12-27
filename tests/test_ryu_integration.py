"""Offline tests for new ryu logic, no ROS or movement."""
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from test_launch_scenario import extracted

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/rc_mini_v3'))
from rc_mini_v3.helpers import approach_pose, approach_step, search_spin_rad

class RyuIntegrationTests(unittest.TestCase):
    def test_dummy_avoidance_and_no_valid_candidate(self):
        goal = approach_pose((0.,0.), (2.,0.), .9, [(1.1,.05)], .65)
        self.assertLess(goal[1], 0.)
        self.assertGreaterEqual(math.dist(goal[:2], (1.1,.05)), .65)
        self.assertAlmostEqual(math.dist(goal[:2], (2.,0.)), .9)
        self.assertIsNone(approach_pose((0.,0.), (2.,0.), .9, [(2.,0.)], 1.))
        self.assertEqual(approach_step((0.,0.), (2.,0.), False, .9, 0., [(2.,0.)], 1.), (False,None))

    def test_spin_direction(self):
        self.assertEqual(search_spin_rad((0.,0.,0.), (1.,1.), 6.28), 6.28)
        self.assertEqual(search_spin_rad((0.,0.,0.), (1.,-1.), 6.28), -6.28)
        self.assertEqual(search_spin_rad((0.,0.,0.), (1.,-1.), 6.28, 100, 640), 6.28)
        self.assertEqual(search_spin_rad((0.,0.,0.), (1.,1.), 6.28, 500, 640), -6.28)

    def test_pointcloud_and_ttl(self):
        path = ROOT / 'src/rc_mini_v3/rc_mini_v3/dummy_costmap_node.py'
        def cloud():
            return SimpleNamespace(header=SimpleNamespace())
        def field(**kw):
            return SimpleNamespace(**kw)
        field.FLOAT32 = 7
        funcs = extracted(path, {'make_cloud_xyz32','DummyCostmapNode'},
                          dict(PointCloud2=cloud, PointField=field, Node=object, math=math, struct=struct))
        obj = funcs['DummyCostmapNode'].__new__(funcs['DummyCostmapNode'])
        obj.map_frame, obj.ttl_sec, obj.height_m, obj.radius_m = 'map', 1.5, .15, .15
        obj.obstacles, obj.pub = [], Mock()
        obj._now_sec = lambda: 12.0
        obj.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: 'stamp'))
        def point(sec, frame='map'):
            return SimpleNamespace(header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=sec,nanosec=0)),
                                   point=SimpleNamespace(x=1., y=2.))
        obj.on_dummy(point(9))
        obj.on_dummy(point(12,'wrong'))
        self.assertEqual(obj.obstacles, [])
        obj.on_dummy(point(12))
        obj.on_dummy(point(12))
        self.assertEqual(len(obj.obstacles), 1)
        obj.on_timer()
        msg = obj.pub.publish.call_args.args[0]
        self.assertEqual(msg.header.frame_id, 'map')
        self.assertEqual(msg.width, 9)
        self.assertEqual(len(msg.data), 108)
        self.assertAlmostEqual(struct.unpack_from('<3f', msg.data)[0], 1.)
        obj._now_sec = lambda: 14.0
        obj.on_timer()
        self.assertEqual(obj.obstacles, [])
        obj.pub.publish.assert_called_once()

if __name__ == '__main__':
    unittest.main()
