"""Standalone USB perception. No robot control nodes."""
from pathlib import Path
import subprocess
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def check_graph(context):
    subprocess.run([sys.executable, "-m", "rc_vision.webcam_graph", "local"], check=True, timeout=20)
    return []


def generate_launch_description():
    config = Path(get_package_share_directory('rc_vision')) / 'config/webcam_params.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('camera_id', default_value='-1'),
        DeclareLaunchArgument('calibration_file', default_value='~/.ros/rc_vision/webcam_map_calibration.json'),
        DeclareLaunchArgument('approved_calibration_sha256', default_value=''),
        OpaqueFunction(function=check_graph),
        Node(package='rc_vision', executable='webcam_yolo_node', output='screen',
             parameters=[str(config), {
                 'camera_id': ParameterValue(LaunchConfiguration('camera_id'), value_type=int),
                 'calibration_file': LaunchConfiguration('calibration_file'),
                 'approved_calibration_sha256': ParameterValue(LaunchConfiguration('approved_calibration_sha256'), value_type=str),
                 'use_sim_time': False,
             }]),
    ])
