"""Offline tests for diagnostic reports and unchanged fail-closed wait behavior."""
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
from test_launch_scenario import extracted

ROOT = Path(__file__).resolve().parents[1]
AUTO = ROOT / 'src/rc_mini_v3/rc_mini_v3/auto_readiness.py'
FOLLOWER = ROOT / 'src/rc_mini_v3/rc_mini_v3/rc_follower_node.py'


def stamp(t):
    return NS(sec=int(t), nanosec=int((t-int(t))*1e9))


def header(t, frame='map'):
    return NS(stamp=stamp(t), frame_id=frame)


class DiagnosticsTests(unittest.TestCase):
    def make_gate(self):
        env = dict(math=math, time=NS(monotonic=lambda: 100.),
                   State=NS(PRIMARY_STATE_ACTIVE=3))
        cls = extracted(AUTO, {'stamp_sec', 'fresh', 'yaw', 'angle_error', 'free_cell', 'AutoReadiness'}, env)['AutoReadiness']
        gate = cls.__new__(cls)
        nav = Mock()
        nav.undock_action_client.server_is_ready.return_value = True
        nav.nav_to_pose_client.server_is_ready.return_value = True
        nav.spin_client.server_is_ready.return_value = True
        gate.node = NS(now_sec=lambda: 100., navigator=nav, initial_xy=[0., 0.],
                       lost_timeout_sec=2., webcam_live=False, webcam=None,
                       diag_target=(NS(header=header(96.), detected=True, position_valid=True,
                                       position=NS(x=.2, y=.2)), 100.),
                       get_namespace=lambda: '/robot2',
                       get_publishers_info_by_topic=lambda _: [],
                       get_subscriptions_info_by_topic=lambda _: [],
                       frame=None, camera_info_stamp=None, k=None,
                       diag_rgb=(99.9, 100.), diag_depth=(99.9, 100.),
                       diag_pair=None, get_logger=Mock())
        gate.samples = {'dock': (NS(header=header(99.), is_docked=True), 100.)}
        gate.states = {'map_server': (3, 99.), 'amcl': (2, 99.)}
        gate.pending = {}
        gate.grid = None
        return gate

    def test_pre_reports_stale_target_and_nonactive_amcl(self):
        gate = self.make_gate()
        rows = {name: (ok, detail) for name, ok, detail in gate.diagnostic_rows('pre_undock')}
        self.assertTrue(rows['Dock status'][0])
        self.assertFalse(rows['Lifecycle'][0])
        self.assertIn('amcl=state=2', rows['Lifecycle'][1])
        self.assertFalse(rows['Webcam TargetMap'][0])
        self.assertIn('age=+4.000s', rows['Webcam TargetMap'][1])
        self.assertIn('free_cell=False', rows['Webcam TargetMap'][1])
        self.assertNotIn('OAK-D RGB header (diagnostic)', rows)
        gate.node.navigator.undock_action_client.send_goal_async.assert_not_called()

    def test_ready_distinguishes_headers_from_missing_pair(self):
        gate = self.make_gate()
        tf = NS(header=header(99.), transform=NS(translation=NS(x=0.,y=0.), rotation=NS(w=1.,x=0.,y=0.,z=0.)))
        gate.transform = lambda: tf
        expected = NS(header=header(98.), pose=NS(position=NS(x=0.,y=0.), orientation=NS(w=1.,x=0.,y=0.,z=0.)))
        rows = {name: (ok, detail) for name, ok, detail in gate.diagnostic_rows('ready', expected)}
        self.assertTrue(rows['OAK-D RGB header (diagnostic)'][0])
        self.assertTrue(rows['OAK-D DEPTH header (diagnostic)'][0])
        self.assertFalse(rows['OAK-D RGB-D accepted frame'][0])
        self.assertIn('no synchronized callback', rows['OAK-D RGB-D accepted frame'][1])
        self.assertFalse(rows['AMCL pose gate'][0])
        self.assertTrue(rows['TF map->base_link'][0])
        self.assertFalse(rows['Velocity path'][0])

    def test_diagnostics_failure_does_not_authorize_motion(self):
        clock = Mock()
        clock.monotonic.side_effect = [0., 0., 0., 2.]
        scope = dict(math=math, time=clock, rclpy=NS(ok=lambda: True))
        wait = extracted(FOLLOWER, {'wait_ready'}, scope, 'RcFollower')['wait_ready']
        node = NS(get_logger=Mock())
        report = Mock()
        self.assertFalse(wait(node, lambda: False, 'ready', 1., report))
        self.assertEqual(report.call_count, 2)
        node.get_logger.return_value.error.assert_called_once()

    def test_diagnostic_report_exception_is_logged(self):
        gate = self.make_gate()
        gate.diagnostic_rows = Mock(side_effect=RuntimeError('snapshot'))
        gate.log_diagnostics('ready')
        gate.node.get_logger.return_value.warn.assert_called_once()


if __name__ == '__main__':
    unittest.main()
