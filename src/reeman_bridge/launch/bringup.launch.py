"""Reeman bridge + (optional) mock server, RViz, social supervisor.
   ros2 launch reeman_bridge bringup.launch.py mock:=true
   ros2 launch reeman_bridge bringup.launch.py base_url:=http://<reeman-ip>"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('reeman_bridge')
    params = PathJoinSubstitution([pkg, 'config', 'params.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('base_url', default_value='http://127.0.0.1:8080', description='Reeman host, e.g. http://192.168.77.166'),
        DeclareLaunchArgument('mock', default_value='false', description='start the mock Reeman server on :8080'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('social', default_value='false', description='enable the social supervisor (phase 2)'),
        ExecuteProcess(cmd=['python3', PathJoinSubstitution([pkg, '..', '..', 'lib', 'reeman_bridge', 'mock_reeman.py'])],
                       condition=IfCondition(LC('mock')), output='screen'),
        Node(package='reeman_bridge', executable='reeman_bridge_node', output='screen',
             parameters=[params, {'base_url': LC('base_url')}]),
        Node(package='reeman_bridge', executable='rviz_waypoints_node', output='screen', parameters=[params]),
        Node(package='reeman_bridge', executable='social_supervisor_node', output='screen',
             condition=IfCondition(LC('social')), parameters=[params]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LC('rviz')),
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'reeman.rviz'])]),
    ])
