import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
sys.path.insert(0, str(ROOT/'src'/'rc_control'))
from check_interfaces import check
from rc_control.contracts import valid_map, valid_relative, permit_mode, fresh, verify_relative
from rc_control.states import State

class ContractTests(unittest.TestCase):
    def test_static_contract(self):
        self.assertEqual(check(), [])
        contract = json.loads((ROOT/'docs/contracts.json').read_text())
        self.assertEqual(set(contract['states']), {s.value for s in State})

    def test_map_validity(self):
        args = dict(detected=True, position_valid=True, confidence=.9, xyz=(1.,2.,0.),
                    frame_id='map', stamp_s=10., now_s=10.1,
                    timeout_s=.5, min_confidence=.6)
        self.assertTrue(valid_map(**args))
        for bad in (dict(detected=False), dict(position_valid=False),
                    dict(frame_id='odom'), dict(xyz=(float('nan'),2.,0.)),
                    dict(confidence=1.1), dict(stamp_s=9.), dict(stamp_s=10.2),
                    dict(confidence=.1)):
            self.assertFalse(valid_map(**(args | bad)), bad)

    def test_relative_validity(self):
        args = dict(detected=True, distance_valid=True, confidence=.95,
                    bearing_rad=-.2, distance_m=.8, frame_id='base_link',
                    stamp_s=10., now_s=10.1, timeout_s=.5, min_confidence=.6)
        self.assertTrue(valid_relative(**args))
        for bad in (dict(distance_valid=False), dict(detected=False),
                    dict(frame_id='camera'), dict(distance_m=-1.0), dict(distance_m=0.0),
                    dict(bearing_rad=4.0), dict(distance_m=float('nan')),
                    dict(stamp_s=9.0)):
            self.assertFalse(valid_relative(**(args | bad)), bad)

    def test_timestamp_fail_closed(self):
        self.assertFalse(fresh(0, .1, .5))
        self.assertFalse(fresh(1, 0, .5))
        self.assertFalse(fresh(1, 1, float('inf')))
        self.assertFalse(fresh(1, 1, 0))
        self.assertTrue(fresh(1, 1.3, .5))

    def test_exclusive_lease_reference_logic(self):
        args = dict(enabled=True, mode='NAV', mission_id='A', active_mission_id='A',
                    motion_id='global-1', active_motion_id='global-1',
                    stamp_s=10., now_s=10.1, timeout_s=.3, receipt_age_s=.1, safety_ok=True)
        self.assertEqual(permit_mode(**args), 'NAV')
        for bad in (dict(enabled=False), dict(safety_ok=False), dict(mode='STOP'),
                    dict(mode='OTHER'), dict(mode='FOLLOW'), dict(active_mission_id='B'), dict(mission_id=''),
                    dict(active_motion_id='precise-2'), dict(motion_id=''),
                    dict(receipt_age_s=.4), dict(stamp_s=9.0), dict(receipt_age_s=-.1)):
            self.assertEqual(permit_mode(**(args | bad)), 'STOP')

    def test_final_verification(self):
        args = dict(distance_m=.55, bearing_rad=.05, target_distance_m=.5,
                    distance_tolerance_m=.1, bearing_tolerance_rad=.1,
                    min_safe_distance_m=.4)
        self.assertTrue(verify_relative(**args))
        for bad in (dict(distance_m=.39), dict(distance_m=.75), dict(bearing_rad=.2),
                    dict(distance_m=float('nan')), dict(target_distance_m=.3),
                    dict(distance_tolerance_m=-.1)):
            self.assertFalse(verify_relative(**(args | bad)), bad)

if __name__ == '__main__':
    unittest.main()
