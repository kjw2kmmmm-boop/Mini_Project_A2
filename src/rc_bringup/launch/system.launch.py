"""Real V3 only. Existing vendor launches and nodes; no velocity publisher."""
import os
from pathlib import Path
import re
import shutil
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MARKER = b'ROKEY_V3_NAV2_READY'


class Nav2Release:
    """Consume exact complete stdout lines once; arbitrary chunk boundaries allowed."""
    def __init__(self):
        self.pending = b''
        self.started = False

    def feed(self, chunk):
        if self.started:
            return False
        lines = (self.pending + chunk).split(b'\n')
        self.pending = lines.pop()[-8192:]
        if MARKER in lines:
            self.started = True
            return True
        return False


def setup(context):
    if LaunchConfiguration('authorize_motion').perform(context) != 'true':
        raise RuntimeError('After on-site checks, explicitly set authorize_motion:=true; no nodes started.')
    source = LaunchConfiguration('webcam_source').perform(context)
    local_webcam = source == 'local'
    # This branch uses the original non-symlink workspace layout and source configs.
    share = Path(get_package_share_directory('rc_bringup')).resolve()
    root = share.parents[3]
    if share != root / 'install/rc_bringup/share/rc_bringup':
        raise RuntimeError('Use the documented isolated, non-symlink build.')
    expected = {'ROS_DISTRO': 'jazzy', 'ROS_DOMAIN_ID': '2',
                'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'ROBOT_NS': '/robot2',
                'MAP_ID': 'robot2_map_v2', 'USE_SIM_TIME': 'false'}
    if any(os.environ.get(k) != v for k, v in expected.items()):
        raise RuntimeError('Use scripts/run_real_scenario.sh or source the approved real profile.')
    if not re.fullmatch(r';;[^;:]+:11811;?', os.environ.get('ROS_DISCOVERY_SERVER', '')):
        raise RuntimeError('Wrong Discovery Server profile')
    for package in ('rc_vision', 'rc_mini_v3', 'rc_interfaces', 'rc_navigation',
                    'turtlebot4_navigation', 'turtlebot4_viz'):
        if not Path(get_package_share_directory(package)).resolve().is_relative_to(root / 'install'):
            raise RuntimeError(f'Wrong overlay: {package}')
    map_path = Path(get_package_share_directory('rc_navigation')) / 'maps/robot2_map_v2.yaml'
    if Path(os.environ.get('MAP_PATH', '')).resolve() != map_path.resolve():
        raise RuntimeError('Wrong map path')
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise RuntimeError('Original OpenCV/RViz display requires a desktop session.')
    python = shutil.which('python3')
    print(f'AUTO PREFLIGHT: webcam_source={source}; checking installed runtime', flush=True)
    subprocess.run([python, str(root / 'scripts/integrated_runtime_check.py'),
                    'real' if local_webcam else 'external'],
                   check=True, timeout=120)
    # Discovery snapshot catches common accidental duplicate launch instances.
    # This is NOT an ownership or safety guarantee; site authorization is required.
    print('AUTO PREFLIGHT: waiting 10s for DDS robot graph discovery', flush=True)
    graph = subprocess.check_output(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '10'],
                                    text=True, timeout=25)
    nodes = set(graph.splitlines())
    conflicts = nodes & {'/robot2/amcl', '/robot2/map_server', '/robot2/controller_server',
                         '/robot2/bt_navigator', '/robot2/collision_monitor',
                         '/robot2/rc_follower', '/robot2/dummy_costmap'}
    if local_webcam and '/rc_vision_node' in nodes:
        conflicts.add('/rc_vision_node')
    if conflicts:
        raise RuntimeError('Existing scenario nodes: ' + ', '.join(sorted(conflicts)))
    if '/robot2/create3_repub' not in nodes:
        raise RuntimeError('Robot bridge not discovered after 10s; check real ROS connectivity. '
                           f'Discovered nodes: {sorted(nodes)}')
    print('AUTO PREFLIGHT PASS: robot bridge discovered, checking webcam publisher', flush=True)
    subprocess.run([python, '-m', 'rc_vision.webcam_graph', source], check=True, timeout=20)
    if local_webcam:
        camera = os.environ['CAMERA_ID']
        calibration = Path(os.environ['CALIBRATION_FILE'])
        if not calibration.is_absolute():
            raise RuntimeError('Calibration path must be absolute')
        approved = os.environ['CALIBRATION_SHA256']

    def include(package, filename, **args):
        # Scope vendor arguments to each included launch.
        return GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(get_package_share_directory(package)) / 'launch' / filename)),
            launch_arguments=args.items())])

    localization = include('turtlebot4_navigation', 'localization.launch.py',
                           namespace='/robot2', map=str(map_path), use_sim_time='false')
    nav2 = include('turtlebot4_navigation', 'nav2.launch.py',
                   namespace='/robot2', use_sim_time='false', autostart='false')
    rviz = include('turtlebot4_viz', 'view_navigation.launch.py', namespace='/robot2')
    webcam = Node(package='rc_vision', executable='webcam_yolo_node', output='screen',
                  parameters=[str(root / 'src/rc_vision/config/webcam_params.yaml'),
                              {'camera_id': int(camera), 'calibration_file': str(calibration),
                               'approved_calibration_sha256': approved}]) if local_webcam else None
    dummy = Node(package='rc_mini_v3', executable='dummy_costmap', namespace='/robot2',
                 output='screen')
    follower = Node(package='rc_mini_v3', executable='rc_follower', namespace='/robot2',
                    output='screen', remappings=[('/tf', '/robot2/tf'), ('/tf_static', '/robot2/tf_static')],
                    parameters=[str(root / 'src/rc_mini_v3/config/rc_follower.yaml'),
                                {'model_path': str(root / 'models/best.pt'),
                                 'launch_managed': True, 'wait_enter_before_go': False,
                                 'require_start_event': LaunchConfiguration('require_start_event').perform(context) == 'true'}],
                    sigterm_timeout='15', sigkill_timeout='10')
    # Only the follower's dedicated marker after confirmed undock can release Nav2.
    # ProcessIO can split lines arbitrarily; consume bytes and trigger at most once.
    release = Nav2Release()

    def follower_stdout(event):
        if not context.is_shutdown and release.feed(event.text):
            return [LogInfo(msg='V3 undock/initial pose confirmed: launching Nav2 with delayed managed startup'), nav2]
        return None

    def follower_exit(event, _context):
        return [EmitEvent(event=Shutdown(reason=f'Follower exited ({event.returncode}); inspect robot state'))]

    def webcam_exit(event, _context):
        return [EmitEvent(event=Shutdown(reason=f'Webcam exited ({event.returncode}); inspect robot state'))]

    def dummy_exit(event, _context):
        return [EmitEvent(event=Shutdown(reason=f'Dummy costmap exited ({event.returncode}); inspect robot state'))]

    actions = [
        LogInfo(msg='AUTO STAGE: starting Localization and Follower; Nav2 waits for confirmed undock'),
        RegisterEventHandler(OnProcessIO(target_action=follower, on_stdout=follower_stdout)),
        RegisterEventHandler(OnProcessExit(target_action=follower, on_exit=follower_exit)),
        RegisterEventHandler(OnProcessExit(target_action=dummy, on_exit=dummy_exit)),
        localization,
        dummy,
    ]
    if LaunchConfiguration('rviz').perform(context) == 'true':
        actions.append(rviz)
    if local_webcam:
        actions.insert(0, RegisterEventHandler(OnProcessExit(target_action=webcam, on_exit=webcam_exit)))
        actions.append(webcam)
    else:
        actions.append(LogInfo(msg='External webcam: receiving /rc_car/global_goal; no local USB node'))
    return actions + [follower]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('authorize_motion', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('webcam_source', default_value='local', choices=['local', 'external']),
        DeclareLaunchArgument('require_start_event', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
