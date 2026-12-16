"""Run named waypoints in order (names as defined on the Reeman web UI):
   ros2 launch reeman_bridge waypoints.launch.py waypoints:=A,B,C loop:=false dwell_s:=3.0"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('waypoints', default_value='A,B'),
        DeclareLaunchArgument('loop', default_value='false'),
        DeclareLaunchArgument('dwell_s', default_value='3.0'),
        Node(package='reeman_bridge', executable='waypoint_runner_node', output='screen',
             parameters=[{'waypoints_csv': ParameterValue(LC('waypoints'), value_type=str),
                          'loop': ParameterValue(LC('loop'), value_type=bool),
                          'dwell_s': ParameterValue(LC('dwell_s'), value_type=float)}]),
    ])
