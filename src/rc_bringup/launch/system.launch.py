from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def launch_fake(context):
    if LaunchConfiguration('mode').perform(context) != 'fake':
        raise RuntimeError('Only isolated fake mode is implemented; sim/real are disabled')
    return [Node(
        package='rc_control', executable='mission_fsm_node', output='screen',
        parameters=[{'scenario': LaunchConfiguration('scenario')}],
    )]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='fake'),
        DeclareLaunchArgument('scenario', default_value='normal'),
        OpaqueFunction(function=launch_fake),
    ])
