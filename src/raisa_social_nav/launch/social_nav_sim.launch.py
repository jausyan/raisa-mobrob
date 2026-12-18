import os
from ament_index_python.packages import get_package_share_directory as pkg
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, GroupAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    me = pkg('raisa_social_nav')
    tb3_gz = pkg('turtlebot3_gazebo')
    gz_ros = pkg('gazebo_ros')
    nav2 = pkg('nav2_bringup')
    world = os.path.join(me, 'worlds', 'social_world.world')
    map_yaml = os.path.join(pkg('turtlebot3_navigation2'), 'map', 'map.yaml')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world}.items())
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_ros, 'launch', 'gzclient.launch.py')))
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3_gz, 'launch', 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items())
    # TurtleBot3 model whose diff-drive listens on /cmd_vel_safe (output of social_filter)
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-entity', 'waffle', '-file', os.path.join(me, 'models', 'waffle_social.sdf'),
                            '-x', '-2.0', '-y', '-0.5', '-z', '0.01'])

    # Nav2 publishes /cmd_vel as usual; social_filter turns it into /cmd_vel_safe for the robot.
    nav = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
            launch_arguments={'map': map_yaml, 'use_sim_time': 'true',
                              'params_file': os.path.join(me, 'config', 'nav2_params.yaml')}.items()),
    ])
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'rviz_launch.py')))

    social = Node(package='raisa_social_nav', executable='social_filter', output='screen',
                  parameters=[{'use_sim_time': True}],
                  remappings=[('cmd_vel_in', '/cmd_vel'), ('cmd_vel_out', '/cmd_vel_safe')])
    walker = Node(package='raisa_social_nav', executable='person_walker',
                  parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', os.environ.get('TURTLEBOT3_MODEL', 'waffle')),
        gzserver, gzclient, rsp, spawn, nav, rviz, social, walker])
