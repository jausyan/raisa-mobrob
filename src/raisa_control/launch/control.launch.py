from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare('raisa_control'), 'config', 'config.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=cfg, description='mission parameter file'),
        Node(package='raisa_control', executable='control', name='raisa_controller', output='screen',
             parameters=[LaunchConfiguration('params')]),
    ])
