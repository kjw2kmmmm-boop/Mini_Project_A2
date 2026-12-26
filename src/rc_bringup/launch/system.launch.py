"""Only isolated offline demonstrations; real/sim launch deliberately disabled."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node

def launch_isolated(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('fake', 'contract', 'follow_preview'):
        raise RuntimeError('Only isolated fake/contract/follow_preview modes are implemented; sim/real are disabled')
    if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise RuntimeError('Set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST')
    if mode == 'follow_preview':
        return [Node(package='rc_control', executable='follow_preview_node', output='screen'),
                Node(package='rc_navigation', executable='follow_candidate_node', output='screen')]
    if mode == 'fake':
        return [Node(package='rc_control', executable='mission_fsm_node', output='screen',
                     parameters=[{'scenario': LaunchConfiguration('scenario')}])]
    # No synthetic FSM mixed with perception/service adapters.
    return [
        Node(package='rc_vision', executable='webcam_node', output='screen',
             parameters=[
                 PathJoinSubstitution([FindPackageShare('rc_vision'), 'config', 'webcam_params.yaml']),
                 {'image_topic': '/rc_car/fake/test/webcam_rgb'},
             ]),
        Node(package='rc_vision', executable='oakd_node', output='screen',
             parameters=[
                 PathJoinSubstitution([FindPackageShare('rc_vision'), 'config', 'oakd_params.yaml']),
                 {'image_topic': '/rc_car/fake/test/oakd_rgb'},
             ]),
        Node(package='rc_navigation', executable='navigation_node', output='screen'),
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='fake'),
        DeclareLaunchArgument('scenario', default_value='normal'),
        OpaqueFunction(function=launch_isolated),
    ])
