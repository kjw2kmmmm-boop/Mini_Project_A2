import sys
import unittest
from math import pi
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'/'rc_control'))
sys.path.insert(0, str(ROOT/'src'/'rc_navigation'))
from rc_control.states import MissionFSM, State
from rc_navigation.approach_goal import approach_candidate, relative_to_map_xy

GLOBAL = ('start','valid_external','global_goal_accepted','global_nav_succeeded','stop_confirmed')
class MissionTests(unittest.TestCase):
    def ready(self):
        f=MissionFSM(); self.assertFalse(f.handle('start')); self.assertTrue(f.handle('checks_ok')); return f
    def run_events(self,f,events):
        for e in events: self.assertTrue(f.handle(e),(f.state,e))
    def test_normal(self):
        f=self.ready(); self.run_events(f,GLOBAL+('holding','resume','target_lost','reacquired','holding','finish'))
        self.assertEqual(f.state,State.DONE)
    def test_strict_stop_barrier(self):
        f=self.ready(); self.run_events(f,GLOBAL[:-1])
        self.assertEqual(f.state,State.STOP_GLOBAL)
        self.assertFalse(f.handle('holding'))
        self.assertTrue(f.handle('stop_confirmed')); self.assertEqual(f.state,State.FOLLOW)
    def test_search_exhausted(self):
        f=self.ready(); self.run_events(f,GLOBAL+('target_lost','search_exhausted'))
        self.assertEqual(f.state,State.WAIT_REACQUIRE)
        self.assertTrue(f.handle('reacquired'))
    def test_failures_latch_stop(self):
        for fault in ('nav_failed','control_lost','timeout','stop'):
            f=self.ready(); self.run_events(f,GLOBAL+(fault,))
            self.assertEqual(f.state,State.STOPPED); self.assertFalse(f.handle('start'))
            self.assertTrue(f.handle('reset'))
    def test_only_accepted_goal_can_request_nav(self):
        f=self.ready(); self.run_events(f,GLOBAL[:2]); self.assertEqual(f.requested_mode,'STOP')
        self.assertTrue(f.handle('global_goal_accepted')); self.assertEqual(f.requested_mode,'NAV')

    def test_approach_geometry(self):
        x,y,yaw = approach_candidate((0,0),(2,0),0.8)
        self.assertAlmostEqual(x,1.2)
        self.assertAlmostEqual(y,0)
        self.assertAlmostEqual(yaw,0)
        with self.assertRaises(ValueError):
            approach_candidate((0,0),(0.5,0),0.8)
        with self.assertRaises(ValueError):
            approach_candidate((0,0),(2,0),float('nan'))

    def test_local_to_map_geometry(self):
        x,y = relative_to_map_xy((2.,3.,pi/2),1.,0.)
        self.assertAlmostEqual(x,2.)
        self.assertAlmostEqual(y,4.)
        x,y = relative_to_map_xy((2.,3.,pi/2),1.,-pi/2)
        self.assertAlmostEqual(x,3.)
        self.assertAlmostEqual(y,3.)
        for distance,bearing in ((0.,0.),(-1.,0.),(1.,4.),(1.,float('nan'))):
            with self.assertRaises(ValueError):
                relative_to_map_xy((0.,0.,0.),distance,bearing)

if __name__ == '__main__':
    unittest.main()
