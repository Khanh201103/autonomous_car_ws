from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration('port')
    camera_id = LaunchConfiguration('camera_id')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('camera_id', default_value='0'),
        Node(
            package='car_control',
            executable='serial_control_node',
            output='screen',
            parameters=[{
                'port': port,
                'protocol': 'nucleo',
                'baudrate': 19200,
                'fake_serial': False,
                'wait_for_ready': False,
                'send_steering': True,
                'motor_run_value': 10,
            }],
        ),
        Node(
            package='car_camera',
            executable='video_camera_node',
            output='screen',
            parameters=[{
                'use_camera': True,
                'camera_id': ParameterValue(camera_id, value_type=int),
                'fps': 30.0,
                'width': 640,
                'height': 480,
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
