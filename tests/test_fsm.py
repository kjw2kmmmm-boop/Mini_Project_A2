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
PRECISE = ('valid_local','precise_goal_accepted','precise_nav_succeeded','stop_confirmed')

class MissionTests(unittest.TestCase):
    def ready(self):
        f = MissionFSM()
        self.assertFalse(f.handle('start'))
        self.assertTrue(f.handle('checks_ok'))
        return f

    def run_events(self, f, events):
        for event in events:
            self.assertTrue(f.handle(event), (f.state, event))

    def test_normal(self):
        f = self.ready()
        self.run_events(f, GLOBAL + PRECISE + ('verify_passed',))
        self.assertEqual(f.state, State.DONE)
        self.assertEqual(f.requested_mode, 'STOP')

    def test_strict_stop_barrier(self):
        f = self.ready()
        self.run_events(f, GLOBAL[:-1])
        self.assertEqual(f.state, State.STOP_GLOBAL)
        self.assertEqual(f.requested_mode, 'STOP')
        self.assertFalse(f.handle('valid_local'))
        self.assertFalse(f.handle('precise_goal_accepted'))
        self.assertTrue(f.handle('stop_confirmed'))
        self.run_events(f, PRECISE[:-1])
        self.assertEqual(f.state, State.STOP_PRECISE)
        self.assertFalse(f.handle('verify_passed'))
        self.assertEqual(f.requested_mode, 'STOP')
        self.assertTrue(f.handle('stop_confirmed'))
        self.assertTrue(f.handle('verify_passed'))

    def test_only_accepted_goal_can_request_nav(self):
        f = self.ready()
        self.run_events(f, GLOBAL[:2])
        self.assertEqual(f.state, State.PLAN_GLOBAL)
        self.assertEqual(f.requested_mode, 'STOP')
        self.assertTrue(f.handle('global_goal_accepted'))
        self.assertEqual(f.requested_mode, 'NAV')
        self.run_events(f, GLOBAL[3:] + PRECISE[:1])
        self.assertEqual(f.state, State.PLAN_PRECISE)
        self.assertEqual(f.requested_mode, 'STOP')
        self.assertTrue(f.handle('precise_goal_accepted'))
        self.assertEqual(f.requested_mode, 'NAV')

    def test_already_in_range_skips_second_motion_but_verifies(self):
        f = self.ready()
        self.run_events(f, GLOBAL + ('local_in_tolerance',))
        self.assertEqual(f.state, State.VERIFY)
        self.assertEqual(f.requested_mode, 'STOP')
        self.assertFalse(f.handle('precise_goal_accepted'))
        self.assertTrue(f.handle('verify_passed'))

    def test_failures_latch_stop(self):
        for events, fault, code in (
            (GLOBAL[:3], 'nav_failed', 'NAV_FAILED'),
            (GLOBAL, 'local_failed', 'TARGET_LOST'),
            (GLOBAL, 'range_invalid', 'RANGE_INVALID'),
            (GLOBAL[:-1], 'timeout', 'TIMEOUT'),
            (GLOBAL + PRECISE[:2], 'nav_failed', 'NAV_FAILED'),
            (GLOBAL + PRECISE, 'verify_failed', 'VERIFY_FAILED'),
            (GLOBAL[:3], 'control_lost', 'CONTROL_LOST'),
        ):
            with self.subTest(code=code, events=events):
                f = self.ready()
                self.run_events(f, events + (fault,))
                self.assertEqual(f.state, State.STOPPED)
                self.assertEqual(f.error, code)
                self.assertEqual(f.requested_mode, 'STOP')
                self.assertFalse(f.handle('start'))
                self.assertFalse(f.handle('valid_local'))
                self.assertTrue(f.handle('reset'))
                self.assertEqual(f.state, State.CHECKING)

    def test_stop_any_state(self):
        for events in ((), GLOBAL[:3], GLOBAL, GLOBAL + PRECISE[:2], GLOBAL + PRECISE):
            f = self.ready()
            self.run_events(f, events + ('stop',))
            self.assertEqual(f.state, State.STOPPED)
            self.assertFalse(f.handle('verify_passed'))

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
