"""Offline tests of team PointStamped and ROI adaptation; no real ROS/motion."""
import math
from pathlib import Path
from types import SimpleNamespace as NS
import time
import unittest
from unittest.mock import Mock
from test_launch_scenario import extracted

ROOT = Path(__file__).resolve().parents[1]
F = ROOT/'src/rc_mini_v3/rc_mini_v3/rc_follower_node.py'
A = F.with_name('auto_readiness.py')
V = ROOT/'src/rc_vision/rc_vision/webcam_yolo_node.py'

class TeamStartTests(unittest.TestCase):
    def setUp(self):
        scope = extracted(A, {'fresh','stamp_sec'}, dict(math=math))
        scope.update(math=math,time=time)
        self.methods = extracted(F, {'on_target','on_start_event'}, scope, 'RcFollower')
        self.node = NS(strict_real=True, now_sec=lambda:100., map_frame='map',
                       lost_timeout_sec=1.2, webcam=None, webcam_live=False,
                       started=False, start_event_topic='/rc_event/started', get_logger=Mock())

    def point(self, t, x=2., y=1., frame='map'):
        return NS(header=NS(frame_id=frame,stamp=NS(sec=t,nanosec=0)),
                  point=NS(x=x,y=y,z=0.))

    def test_point_requires_positive_fresh_map_stamp_and_finite_xy(self):
        for msg in (self.point(0),self.point(98),self.point(101), self.point(100,frame='odom'),
                    self.point(100,x=float('nan')), self.point(100,y=float('inf'))):
            self.methods['on_target'](self.node,msg)
            self.assertFalse(self.node.webcam_live)
            self.assertIsNone(self.node.webcam)
        self.methods['on_target'](self.node,self.point(99))
        self.assertTrue(self.node.webcam_live)
        self.assertEqual(self.node.webcam,((2.,1.),99.))
        self.assertFalse(self.node.started)

    def test_invalid_point_never_refreshes_last_valid_observation(self):
        self.methods['on_target'](self.node,self.point(99))
        self.methods['on_target'](self.node,self.point(0,x=100.))
        self.assertFalse(self.node.webcam_live)
        self.assertEqual(self.node.webcam,((2.,1.),99.))

    def test_start_and_stop_only_update_latch(self):
        for v in ('start','started','go','true','1'):
            self.methods['on_start_event'](self.node, NS(data=v))
            self.assertTrue(self.node.started)
        self.methods['on_start_event'](self.node,NS(data='stop'))
        self.assertFalse(self.node.started)
        self.assertIsNone(self.node.webcam)

    def test_local_rc_publisher_requires_approval_and_single_detection(self):
        fn = extracted(V, {'publish_single_rc'}, {}, 'WebcamYoloNode')['publish_single_rc']
        n=NS(_approved=Mock(return_value=True), rc_pub=Mock(),make_point_msg=Mock())
        self.assertIsNone(fn(n,'stamp',2,[(2.,1.),(3.,1.)]))
        self.assertIsNone(fn(n,'stamp',2,[(2.,1.)]))
        self.assertIsNone(fn(n,'stamp',1,[]))
        n.rc_pub.publish.assert_not_called()
        n._approved.return_value=False
        self.assertEqual(fn(n,'stamp',1,[(2.,1.)]),(2.,1.))
        n.rc_pub.publish.assert_not_called()
        n._approved.return_value=True
        self.assertEqual(fn(n,'stamp',1,[(2.,1.)]),(2.,1.))
        n.make_point_msg.assert_called_once_with('stamp',2.,1.)
        n.rc_pub.publish.assert_called_once_with(n.make_point_msg.return_value)

    def test_manual_ready_never_calls_managed_startup(self):
        scope=dict(time=NS(monotonic=lambda:100.),Trigger=NS(Request=Mock()))
        method=extracted(A,{'ready'},scope,'AutoReadiness')['ready']
        g=Mock(LOCAL=('amcl',),NAV=('planner',),MANAGER='manager',
               nomotion_future=None,last_nomotion=0.)
        g.observation.return_value=NS()
        g.lifecycle.return_value=True
        g._has_state.return_value=True
        self.assertTrue(method(g,'pose',managed_startup=False))
        g.nav_startup_ready.assert_not_called()
        g._poll_read.assert_called_once()
        g._has_state.return_value=False
        self.assertFalse(method(g,'pose',managed_startup=False))

    def test_follower_does_not_subscribe_legacy_targetmap(self):
        source=F.read_text()
        self.assertIn("create_subscription(PointStamped, param('webcam_topic', '/rc_vision/rc_car_point')",source)
        self.assertNotIn('create_subscription(TargetMap',source)

if __name__=='__main__':
    unittest.main()
