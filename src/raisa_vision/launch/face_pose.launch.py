from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('topic_name', default_value='/face_pose'),
        DeclareLaunchArgument('video_source', default_value='http://127.0.0.1:8090/mjpeg'),
        DeclareLaunchArgument('source_is_mirrored', default_value='true'),
        DeclareLaunchArgument('hfov_deg', default_value='70.4'),
        DeclareLaunchArgument('calib_file', default_value='~/.ros/raisa_c922_calib.yaml'),
        DeclareLaunchArgument('gst_host', default_value=''),
        DeclareLaunchArgument('gst_port', default_value='5600'),
        DeclareLaunchArgument('mjpeg_port', default_value='8091'),
        Node(
            package='raisa_vision',
            executable='face_pose_node',
            name='face_pose_node',
            output='screen',
            parameters=[{
                'topic_name': LaunchConfiguration('topic_name'),
                'video_source': LaunchConfiguration('video_source'),
                'source_is_mirrored': LaunchConfiguration('source_is_mirrored'),
                'hfov_deg': LaunchConfiguration('hfov_deg'),
                'calib_file': LaunchConfiguration('calib_file'),
                'gst_host': LaunchConfiguration('gst_host'),
                'gst_port': LaunchConfiguration('gst_port'),
                'mjpeg_port': LaunchConfiguration('mjpeg_port'),
            }],
        ),
    ])
