import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    video_path = LaunchConfiguration('video_path')

    return LaunchDescription([
        DeclareLaunchArgument(
            'video_path',
            default_value=os.path.expanduser('~/Videos/test_map3.mp4')
        ),
        Node(
            package='car_camera',
            executable='video_camera_node',
            output='screen',
            parameters=[{
                'use_camera': False,
                'video_path': video_path,
                'fps': 30.0,
            }],
        ),
        Node(
            package='car_perception',
            executable='lane_detection_node',
            output='screen',
        ),
        Node(
            package='image_tools',
            executable='showimage',
            name='lane_debug_view',
            output='screen',
            remappings=[('image', '/lane/debug_image')],
        ),
    ])
