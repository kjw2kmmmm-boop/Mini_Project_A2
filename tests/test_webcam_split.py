"""Offline tests: no camera, ROS network or motion."""
from pathlib import Path
from types import SimpleNamespace
import sys
import os
import re
import shutil
import unittest
from unittest.mock import Mock, patch
from test_launch_scenario import extracted
ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/rc_vision"), str(ROOT / "src/rc_mini_v3"), str(ROOT / "scripts")]
from rc_mini_v3.remote_webcam_graph import validate_publishers, validate_start_publishers, validate_dummy_publishers, TYPE, START_TYPE
from rc_vision.team_detection import ranked_indices, claim_kind
from import_team_calibration import recover_pixels
from rc_vision.coordinate_transform import pixel_to_map


def endpoint(type_=TYPE, reliability="RELIABLE", durability="VOLATILE"):
    return SimpleNamespace(topic_type=type_, qos_profile=SimpleNamespace(
        reliability=SimpleNamespace(name=reliability), durability=SimpleNamespace(name=durability)))


class SplitTests(unittest.TestCase):
    def test_dummy_publisher(self):
        validate_dummy_publishers([endpoint()])
        for infos in ([], [endpoint(), endpoint()], [endpoint(durability="TRANSIENT_LOCAL")]):
            with self.assertRaises(RuntimeError):
                validate_dummy_publishers(infos)

    def test_external_exact_compatible_publisher(self):
        validate_publishers([endpoint()])
        for endpoints in [[], [endpoint(), endpoint()], [endpoint("std_msgs/msg/String")],
                          [endpoint(reliability="BEST_EFFORT")], [endpoint(durability="TRANSIENT_LOCAL")]]:
            with self.assertRaises(RuntimeError):
                validate_publishers(endpoints)

    def test_event_publisher_qos_and_uniqueness(self):
        event = endpoint(START_TYPE, "RELIABLE", "TRANSIENT_LOCAL")
        validate_start_publishers([event])
        for endpoints in ([], [event,event], [endpoint(START_TYPE)],
                          [endpoint(START_TYPE,"BEST_EFFORT","TRANSIENT_LOCAL")], [endpoint()]):
            with self.assertRaises(RuntimeError):
                validate_start_publishers(endpoints)

    def test_team_diagnostics_selection(self):
        self.assertEqual(ranked_indices([.81, float("nan"), .99, .9]), [2, 3, 0])
        picked = set()
        self.assertTrue(claim_kind("rc", picked))
        self.assertFalse(claim_kind("rc", picked))
        self.assertTrue(claim_kind("dummy", picked))
        self.assertFalse(claim_kind("unknown", picked))

    def test_inverse_projection(self):
        h = ((.01, 0, 4), (0, .01, -2), (0, 0, 1))
        world = [(4.1,-1.9), (5.1,-1.9), (5.1,-.9), (4.1,-.9)]
        for pixel, expected in zip(recover_pixels(h, world), world):
            actual = pixel_to_map(*pixel, h)
            for v, e in zip(actual, expected):
                self.assertAlmostEqual(v, e)

    def test_setup_external_skips_camera_variables_and_node(self):
        path = ROOT / 'src/rc_bringup/launch/system.launch.py'
        for source in ('external',):
            def configuration(name):
                return SimpleNamespace(perform=lambda ctx: {
                    'authorize_motion': 'true', 'webcam_source': source, 'rviz': 'false', 'require_start_event': 'true'
                }[name])
            env = {
                'ROS_DISTRO': 'jazzy', 'ROS_DOMAIN_ID': '2',
                'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'ROBOT_NS': '/robot2',
                'MAP_ID': 'robot2_map_v2', 'USE_SIM_TIME': 'false',
                'ROS_DISCOVERY_SERVER': ';;robot:11811;', 'DISPLAY': ':0',
                'MAP_PATH': str(ROOT / 'install/rc_navigation/share/rc_navigation/maps/robot2_map_v2.yaml'),
            }
            commands = Mock()
            commands.check_output.return_value = '/robot2/create3_repub\n/rc_vision_node\n'
            node = Mock(side_effect=lambda **kwargs: SimpleNamespace(**kwargs))
            namespace = dict(os=os, Path=Path, re=re, shutil=shutil, subprocess=commands,
                             LaunchConfiguration=configuration,
                             get_package_share_directory=lambda pkg: str(ROOT / f'install/{pkg}/share/{pkg}'),
                             Node=node, Nav2Release=Mock())
            for name in ('GroupAction', 'IncludeLaunchDescription', 'PythonLaunchDescriptionSource',
                         'LogInfo', 'RegisterEventHandler', 'OnProcessExit', 'OnProcessIO', 'EmitEvent', 'Shutdown'):
                namespace[name] = Mock()
            setup = extracted(path, {'setup'}, namespace)['setup']
            with patch.dict(os.environ, env, clear=True):
                setup(SimpleNamespace())
            executables = [call.kwargs['executable'] for call in node.call_args_list]
            self.assertEqual(executables, ['dummy_costmap', 'rc_follower'])
            self.assertIn('main', commands.run.call_args_list[0].args[0])
            self.assertEqual(commands.run.call_args_list[1].args[0][-1], 'rc_mini_v3.remote_webcam_graph')

    def test_launch_wiring(self):
        launch = (ROOT / "src/rc_bringup/launch/system.launch.py").read_text()
        self.assertIn("default_value='external', choices=['external']", launch)
        for old in ('webcam_yolo_node', 'CAMERA_ID', 'CALIBRATION_FILE', 'local_webcam'):
            self.assertNotIn(old, launch)
        self.assertTrue((ROOT / 'src/rc_vision/COLCON_IGNORE').exists())
        for filename in ('scripts/mission.sh', 'scripts/run_real_scenario.sh', 'scripts/integrated_runtime_check.py'):
            body = (ROOT / filename).read_text()
            for old in ('webcam_yolo_node', 'CALIBRATION_FILE', 'CAMERA_ID', 'real:webcam'):
                self.assertNotIn(old, body)
        self.assertNotIn('>rc_vision<', (ROOT / 'src/rc_bringup/package.xml').read_text())
        self.assertNotIn('>rc_interfaces<', (ROOT / 'src/rc_mini_v3/package.xml').read_text())
        self.assertIn("actions + [follower]", launch)
        self.assertIn("'require_start_event': True", launch)
        standalone = (ROOT / "src/rc_vision/launch/webcam.launch.py").read_text()
        self.assertIn("executable='webcam_yolo_node'", standalone)
        self.assertNotIn("rc_follower", standalone)


if __name__ == "__main__":
    unittest.main()
