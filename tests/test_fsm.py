import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'/'rc_control'))
sys.path.insert(0, str(ROOT/'src'/'rc_navigation'))

from rc_control.states import MissionFSM, State
from rc_navigation.approach_goal import approach_candidate

class MissionTests(unittest.TestCase):
    def ready(self):
        fsm = MissionFSM()
        self.assertFalse(fsm.handle('start'))
        self.assertTrue(fsm.handle('checks_ok'))
        return fsm

    def test_normal(self):
        f = self.ready()
        for event in ('start','valid_external','nav_succeeded','valid_local',
                      'distance_reached','stop_confirmed'):
            self.assertTrue(f.handle(event))
        self.assertEqual(f.state, State.DONE)
        self.assertEqual(f.requested_mode, 'STOP')

    def test_target_loss(self):
        f = self.ready()
        for event in ('start','valid_external','nav_succeeded','valid_local','target_lost'):
            self.assertTrue(f.handle(event))
        self.assertEqual(f.state, State.LOST_HOLD)
        self.assertEqual(f.requested_mode, 'STOP')
        self.assertTrue(f.handle('valid_local'))
        self.assertEqual(f.requested_mode, 'FOLLOW')

    def test_failure_and_reset(self):
        f = self.ready()
        self.assertTrue(f.handle('start'))
        self.assertTrue(f.handle('valid_external'))
        self.assertEqual(f.requested_mode, 'NAV')
        self.assertTrue(f.handle('nav_failed'))
        self.assertEqual(f.state, State.STOPPED)
        self.assertEqual(f.requested_mode, 'STOP')
        self.assertFalse(f.handle('start'))
        self.assertTrue(f.handle('reset'))
        self.assertEqual(f.state, State.CHECKING)
        self.assertTrue(f.handle('checks_ok'))

    def test_persistent_loss(self):
        f = self.ready()
        for event in ('start','valid_external','nav_succeeded','valid_local','target_lost','timeout'):
            self.assertTrue(f.handle(event))
        self.assertEqual(f.state, State.STOPPED)
        self.assertEqual(f.requested_mode, 'STOP')
        self.assertFalse(f.handle('valid_local'))

    def test_stop_any_state(self):
        f = MissionFSM()
        self.assertTrue(f.handle('stop'))
        self.assertFalse(f.handle('valid_external'))
        self.assertEqual(f.state, State.STOPPED)

    def test_approach_geometry(self):
        x,y,yaw = approach_candidate((0,0),(2,0),0.8)
        self.assertAlmostEqual(x,1.2)
        self.assertAlmostEqual(y,0)
        self.assertAlmostEqual(yaw,0)
        with self.assertRaises(ValueError):
            approach_candidate((0,0),(0.5,0),0.8)
        with self.assertRaises(ValueError):
            approach_candidate((0,0),(2,0),float('nan'))

if __name__ == '__main__':
    unittest.main()
