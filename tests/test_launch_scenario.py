"""Offline checks of exact follower run body and launch event release; no ROS."""
import ast
import contextlib
import io
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
FOLLOWER = ROOT / 'src/rc_mini_v3/rc_mini_v3/rc_follower_node.py'
LAUNCH = ROOT / 'src/rc_bringup/launch/system.launch.py'


def extracted(path, names, namespace, class_name=None):
    tree = ast.parse(path.read_text())
    body = tree.body
    if class_name:
        body = next(n.body for n in body if isinstance(n, ast.ClassDef) and n.name == class_name)
    selected = []
    for node in body:
        if isinstance(node, (ast.ClassDef, ast.FunctionDef)) and node.name in names:
            selected.append(node)
        elif isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in names for t in node.targets):
            selected.append(node)
    exec(compile(ast.Module(body=selected, type_ignores=[]), str(path), 'exec'), namespace)
    return namespace


class LaunchTests(unittest.TestCase):
    def test_marker_split_exact_once(self):
        cls = extracted(LAUNCH, {'MARKER', 'Nav2Release'}, {})['Nav2Release']
        gate = cls()
        self.assertFalse(gate.feed(b'log ROKEY_V3_NAV2_READY\n'))
        self.assertFalse(gate.feed(b'ROKEY_V3_NAV'))
        self.assertTrue(gate.feed(b'2_READY\n'))
        self.assertFalse(gate.feed(b'ROKEY_V3_NAV2_READY\n'))

    def run_fake(self, pre=True, undock_status=4, post=True, ready=True,
                 running=True, finish=True, require_start_event=False, started=False, manual=False):
        nav = Mock()
        nav.undock_status = undock_status
        auto = Mock()
        auto.pre_undock.return_value = pre
        auto.docked.return_value = post
        auto.ready.return_value = ready
        auto.running_ok.return_value = running
        auto.samples = {'amcl': 'old'}
        node = SimpleNamespace(navigator=nav, auto=auto, launch_managed=not manual, manual_real=manual,
                               webcam=((1., 2.), 99.), require_start_event=require_start_event, started=started, initial_xy=[0., 0.],
                               initial_direction=SimpleNamespace(name='NORTH'),
                               wait_ready=lambda pred, *args: pred(),
                               now_sec=lambda: 100., get_logger=Mock(),
                               normal_finish_requested=False, following=False,
                               finish_requested=Mock(is_set=Mock(return_value=finish)),
                               detect_oakd=Mock(), approach=Mock())
        env = dict(math=math, time=Mock(), rclpy=SimpleNamespace(ok=lambda: True),
                   GoalStatus=SimpleNamespace(STATUS_SUCCEEDED=4))
        run = extracted(FOLLOWER, {'run'}, env, 'RcFollower')['run']
        stream = io.StringIO()
        with contextlib.redirect_stdout(stream):
            try:
                run(node)
            except KeyboardInterrupt:
                pass
        return nav, auto, node, stream.getvalue()

    def test_manual_real_waits_for_event_and_uses_read_only_manager(self):
        nav, auto, _, output = self.run_fake(manual=True, require_start_event=True, started=False)
        nav.undock.assert_not_called()
        self.assertNotIn('ROKEY_V3_NAV2_READY', output)
        nav, auto, _, output = self.run_fake(manual=True, require_start_event=True, started=True)
        nav.undock.assert_called_once()
        auto.ready.assert_called_once_with(nav.getPoseStamped.return_value, managed_startup=False)
        nav.waitUntilNav2Active.assert_not_called()
        self.assertNotIn('ROKEY_V3_NAV2_READY', output)

    def test_manual_real_failed_readiness_no_follow(self):
        nav, auto, node, _ = self.run_fake(manual=True, require_start_event=True, started=True, ready=False)
        nav.undock.assert_called_once()
        self.assertFalse(node.following)
        node.approach.assert_not_called()

    def test_pre_gate_failure_no_motion(self):
        nav, _, _, output = self.run_fake(pre=False)
        nav.undock.assert_not_called()
        nav.dock.assert_not_called()
        self.assertNotIn('READY', output)

    def test_optional_roi_gate_cannot_bypass_readiness(self):
        nav, _, _, _ = self.run_fake(require_start_event=True, started=False)
        nav.undock.assert_not_called()
        nav, _, _, _ = self.run_fake(pre=False, require_start_event=True, started=True)
        nav.undock.assert_not_called()
        nav, _, _, _ = self.run_fake(require_start_event=True, started=True)
        nav.undock.assert_called_once()

    def test_failed_undock_no_nav2(self):
        nav, _, _, output = self.run_fake(undock_status=6)
        nav.setInitialPose.assert_not_called()
        self.assertNotIn('READY', output)

    def test_no_dock_status_no_nav2(self):
        nav, _, _, output = self.run_fake(post=False)
        nav.setInitialPose.assert_not_called()
        self.assertNotIn('READY', output)

    def test_nav2_or_sensor_failure_no_follow(self):
        nav, auto, node, output = self.run_fake(ready=False)
        self.assertIn('ROKEY_V3_NAV2_READY', output)
        nav.setInitialPose.assert_called_once()
        self.assertNotIn('amcl', auto.samples)
        node.approach.assert_not_called()
        self.assertFalse(node.following)

    def test_runtime_loss_no_return(self):
        _, _, node, _ = self.run_fake(running=False)
        self.assertFalse(node.normal_finish_requested)
        node.approach.assert_not_called()

    def test_finish_only_explicit_service_request(self):
        _, _, node, _ = self.run_fake()
        self.assertTrue(node.normal_finish_requested)
        self.assertFalse(node.following)

    def test_timestamp_rejects_stale_future_nonfinite(self):
        path = ROOT / 'src/rc_mini_v3/rc_mini_v3/auto_readiness.py'
        fresh = extracted(path, {'fresh'}, dict(math=math))['fresh']
        self.assertTrue(fresh(10., 9., 2.))
        self.assertFalse(fresh(10., 7., 2.))
        self.assertFalse(fresh(10., 11., 2.))
        self.assertFalse(fresh(10., float('nan'), 2.))

    def test_occupied_unknown_outside_target(self):
        path = ROOT / 'src/rc_mini_v3/rc_mini_v3/auto_readiness.py'
        fn = extracted(path, {'free_cell', 'yaw'}, dict(math=math))['free_cell']
        pose = SimpleNamespace(position=SimpleNamespace(x=0., y=0.),
                               orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))
        grid = SimpleNamespace(info=SimpleNamespace(resolution=1., width=2, height=2, origin=pose),
                               data=[0, 100, -1, 0])
        self.assertTrue(fn(grid, (0.5, 0.5)))
        self.assertFalse(fn(grid, (1.5, 0.5)))
        self.assertFalse(fn(grid, (0.5, 1.5)))
        self.assertFalse(fn(grid, (-0.1, 0.)))
        self.assertFalse(fn(grid, (2., 2.)))
        self.assertFalse(fn(None, (0., 0.)))

    def test_readiness_requires_all_conditions(self):
        path = ROOT / 'src/rc_mini_v3/rc_mini_v3/auto_readiness.py'
        cls = extracted(path, {'AutoReadiness'}, dict(time=Mock(), math=math))['AutoReadiness']
        gate = cls.__new__(cls)
        gate.node = Mock()
        gate.nomotion_future = None
        gate.observation = Mock(return_value=object())
        names = ('lifecycle', 'nav_startup_ready', 'docked', 'sensor_ok', 'pose_ok', 'target', 'velocity_path')
        for name in names:
            setattr(gate, name, Mock(return_value=True))
        gate.node.navigator.nav_to_pose_client.server_is_ready.return_value = True
        gate.node.navigator.spin_client.server_is_ready.return_value = True
        self.assertTrue(gate.ready(object()))
        for name in names:
            getattr(gate, name).return_value = False
            self.assertFalse(gate.ready(object()), name)
            getattr(gate, name).return_value = True

    def test_manual_mode_keeps_original_input(self):
        source = FOLLOWER.read_text()
        self.assertIn("param('launch_managed', False)", source)
        self.assertIn("nav.waitUntilNav2Active()", source)
        self.assertIn("input('RViz", source)


if __name__ == '__main__':
    unittest.main()
