"""Offline tests for the shared map assets and opt-in shell profile (no ROS)."""
import ast
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
MAPS = ROOT / 'src/rc_navigation/maps'
PROFILE = ROOT / 'scripts/real_robot_env.sh'


class DefaultMapTests(unittest.TestCase):
    def test_original_map_and_webcam_map_id(self):
        # Pin the user's exact supplied bytes; reject a silently rotated/edited map.
        expected = {
            'robot2_map_v2.yaml': 'd41016af32d3d5f5f75907b196ea239a24c4a53c2095f7097de44d207208bafc',
            'robot2_map_v2.pgm': 'de4378c1edc7be084ba13efc659413ae9f23d7246993bbce3937d4ea647ecd2a',
        }
        for name, digest in expected.items():
            self.assertEqual(hashlib.sha256((MAPS / name).read_bytes()).hexdigest(), digest)
        manifest = dict((name, digest) for digest, name in
                        (line.split() for line in (MAPS / 'robot2_map_v2.sha256').read_text().splitlines()))
        self.assertEqual(manifest, expected)

        settings = dict(line.split(': ', 1) for line in (MAPS / 'robot2_map_v2.yaml').read_text().splitlines())
        self.assertEqual(settings['image'], 'robot2_map_v2.pgm')
        self.assertEqual(float(settings['resolution']), .05)
        self.assertEqual(ast.literal_eval(settings['origin']), [-.486, -2.716, 0])
        raw = (MAPS / settings['image']).read_bytes()
        match = re.match(rb'P5\s+(\d+)\s+(\d+)\s+(\d+)\s', raw)
        self.assertIsNotNone(match)
        width, height, maxval = map(int, match.groups())
        self.assertEqual((width, height, maxval), (117, 266, 255))
        self.assertEqual(len(raw) - match.end(), width * height)
        webcam = (ROOT / 'src/rc_vision/config/webcam_params.yaml').read_text()
        self.assertIn('map_id: "robot2_map_v2"', webcam)
        pts = ast.literal_eval(re.search(r'slam_world_pts:\s*(\[.*\])', webcam).group(1))
        x0, y0, _ = ast.literal_eval(settings['origin'])
        for x, y in zip(pts[::2], pts[1::2]):
            self.assertTrue(x0 <= x < x0 + width * .05)
            self.assertTrue(y0 <= y < y0 + height * .05)
        # In-map coordinates are not proof of calibration accuracy.
        self.assertIn('approved_calibration_sha256: ""', webcam)
        self.assertIn("glob('maps/*.sha256')", (ROOT / 'src/rc_navigation/setup.py').read_text())


class RealProfileTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        (self.root / 'scripts').mkdir()
        shutil.copyfile(PROFILE, self.root / 'scripts/real_robot_env.sh')
        self.share = self.root / 'install/rc_navigation/share/rc_navigation'
        shutil.copytree(MAPS, self.share / 'maps')
        (self.root / 'install/local_setup.bash').write_text('# Mock overlay; no ROS process\n')
        mockbin = self.root / 'bin'
        mockbin.mkdir()
        ros2 = mockbin / 'ros2'
        ros2.write_text('#!/bin/bash\n[[ "$*" == "pkg prefix --share rc_navigation" ]] || exit 9\nprintf "%s\\n" "$MOCK_SHARE"\n')
        ros2.chmod(0o755)
        self.discovery = self.root / 'discovery.bash'
        self.discovery.write_text('export ROS_DOMAIN_ID=2 RMW_IMPLEMENTATION=rmw_fastrtps_cpp\n'
                                  'export ROS_DISCOVERY_SERVER=";;test-robot:11811;"\n')
        self.env = {
            **os.environ,
            'PATH': f'{mockbin}:{os.environ["PATH"]}',
            'ROS_DISTRO': 'jazzy',
            'MOCK_SHARE': str(self.share),
            'ROKEY_DISCOVERY_SETUP': str(self.discovery),
            'AMENT_PREFIX_PATH': '',
            'COLCON_PREFIX_PATH': '',
            'PYTHONPATH': '',
            'CMAKE_PREFIX_PATH': '',
            'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
            'ROS_LOCALHOST_ONLY': '1',
            'ROS_STATIC_PEERS': 'stale',
            'FASTDDS_DEFAULT_PROFILES_FILE': 'stale',
            'ROS_DISCOVERY_SERVER': 'stale',
        }

    def run_profile(self, extra=''):
        return subprocess.run(
            ['bash', '--noprofile', '--norc', '-c',
             'source scripts/real_robot_env.sh || exit $?; ' + extra],
            cwd=self.root, env=self.env, text=True, capture_output=True, check=False)

    def test_profile_exports_default_and_removes_stale_discovery(self):
        result = self.run_profile(
            '[[ "$MAP_ID" == robot2_map_v2 && "$ROBOT_NS" == /robot2 '
            '&& "$ROBOT_IP" == test-robot && "$USE_SIM_TIME" == false '
            '&& "$ROS_DOMAIN_ID" == 2 && "$ROS_DISCOVERY_SERVER" == ";;test-robot:11811;" '
            '&& "$MAP_PATH" == "$MOCK_SHARE/maps/robot2_map_v2.yaml" '
            '&& -z "${ROS_LOCALHOST_ONLY+x}${ROS_AUTOMATIC_DISCOVERY_RANGE+x}${ROS_STATIC_PEERS+x}${FASTDDS_DEFAULT_PROFILES_FILE+x}" ]]')
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)

    def test_rejects_wrong_domain(self):
        self.discovery.write_text(self.discovery.read_text().replace('ROS_DOMAIN_ID=2', 'ROS_DOMAIN_ID=99'))
        self.assertNotEqual(self.run_profile().returncode, 0)

    def test_rejects_wrong_server_slot(self):
        self.discovery.write_text(self.discovery.read_text().replace(';;test-robot', ';test-robot'))
        self.assertNotEqual(self.run_profile().returncode, 0)

    def test_rejects_changed_map(self):
        with (self.share / 'maps/robot2_map_v2.pgm').open('ab') as handle:
            handle.write(b'changed')
        self.assertNotEqual(self.run_profile().returncode, 0)

    def test_rejects_sim_overlay(self):
        self.env['AMENT_PREFIX_PATH'] = '/tmp/tb4_sim_ws/install'
        self.assertNotEqual(self.run_profile().returncode, 0)


if __name__ == '__main__':
    unittest.main()
