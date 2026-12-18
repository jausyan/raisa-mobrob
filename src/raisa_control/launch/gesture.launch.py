from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare('raisa_control'), 'config', 'gesture.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=cfg, description='gesture mission parameter file'),
        DeclareLaunchArgument('autostart', default_value='false', description='arm immediately without /mission/start'),
        DeclareLaunchArgument('gst_host', default_value='', description='GStreamer UDP receiver IP (empty = off)'),
        DeclareLaunchArgument('gst_port', default_value='5600', description='GStreamer UDP port'),
        Node(
            package='raisa_vision',
            executable='gesture_node',
            name='gesture_node',
            output='screen',
            parameters=[{
                'gst_host': LaunchConfiguration('gst_host'),
                'gst_port': ParameterValue(LaunchConfiguration('gst_port'), value_type=int),
            }],
        ),
        Node(
            package='raisa_control',
            executable='gesture_mission',
            name='raisa_controller',
            output='screen',
            parameters=[
                LaunchConfiguration('params'),
                {'mission.autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool)},
            ],
        ),
    ])

