import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    video_path = LaunchConfiguration('video_path')
    use_camera = LaunchConfiguration('use_camera')
    camera_id = LaunchConfiguration('camera_id')
    camera_width = LaunchConfiguration('camera_width')
    camera_height = LaunchConfiguration('camera_height')
    camera_fps = LaunchConfiguration('camera_fps')
    port = LaunchConfiguration('port')
    motor_enabled = LaunchConfiguration('motor_enabled')
    normal_speed = LaunchConfiguration('normal_speed')
    slow_speed = LaunchConfiguration('slow_speed')
    sign_slow_distance = LaunchConfiguration('sign_slow_distance')
    sign_stop_distance = LaunchConfiguration('sign_stop_distance')
    obstacle_stop_distance = LaunchConfiguration(
        'obstacle_stop_distance'
    )
    steering_gain = LaunchConfiguration('steering_gain')
    steering_offset = LaunchConfiguration('steering_offset')
    invert_steering = LaunchConfiguration('invert_steering')
    show_debug_views = LaunchConfiguration('show_debug_views')
    object_debug_width = LaunchConfiguration('object_debug_width')

    return LaunchDescription([
        DeclareLaunchArgument(
            'video_path',
            default_value=os.path.expanduser('~/Videos/test_map3.mp4')
        ),
        DeclareLaunchArgument('use_camera', default_value='false'),
        DeclareLaunchArgument('camera_id', default_value='0'),
        DeclareLaunchArgument('camera_width', default_value='640'),
        DeclareLaunchArgument('camera_height', default_value='480'),
        DeclareLaunchArgument('camera_fps', default_value='30.0'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('motor_enabled', default_value='true'),
        DeclareLaunchArgument('normal_speed', default_value='30'),
        DeclareLaunchArgument('slow_speed', default_value='15'),
        DeclareLaunchArgument(
            'sign_slow_distance',
            default_value='50.0'
        ),
        DeclareLaunchArgument(
            'sign_stop_distance',
            default_value='10.0'
        ),
        DeclareLaunchArgument(
            'obstacle_stop_distance',
            default_value='15.0'
        ),
        DeclareLaunchArgument('steering_gain', default_value='1.0'),
        DeclareLaunchArgument('steering_offset', default_value='0.0'),
        DeclareLaunchArgument('invert_steering', default_value='false'),
        DeclareLaunchArgument('show_debug_views', default_value='true'),
        DeclareLaunchArgument('object_debug_width', default_value='640'),
        Node(
            package='car_camera',
            executable='video_camera_node',
            output='screen',
            parameters=[{
                'use_camera': ParameterValue(
                    use_camera,
                    value_type=bool
                ),
                'video_path': video_path,
                'camera_id': ParameterValue(
                    camera_id,
                    value_type=int
                ),
                'width': ParameterValue(
                    camera_width,
                    value_type=int
                ),
                'height': ParameterValue(
                    camera_height,
                    value_type=int
                ),
                'fps': ParameterValue(
                    camera_fps,
                    value_type=float
                ),
            }],
        ),
        Node(
            package='car_perception',
            executable='lane_detection_node',
            output='screen',
        ),
        Node(
            package='car_perception',
            executable='object_detection_node',
            output='screen',
            parameters=[{
                'process_every_n_frames': 2,
                'min_confidence': 0.5,
                'debug_width': ParameterValue(
                    object_debug_width,
                    value_type=int
                ),
            }],
        ),
        Node(
            package='car_decision',
            executable='decision_node',
            output='screen',
            parameters=[{
                'motor_enabled': ParameterValue(
                    motor_enabled,
                    value_type=bool
                ),
                'normal_speed': ParameterValue(
                    normal_speed,
                    value_type=int
                ),
                'slow_speed': ParameterValue(
                    slow_speed,
                    value_type=int
                ),
                'max_steering_angle': 25.0,
                'steering_gain': ParameterValue(
                    steering_gain,
                    value_type=float
                ),
                'steering_offset': ParameterValue(
                    steering_offset,
                    value_type=float
                ),
                'invert_steering': ParameterValue(
                    invert_steering,
                    value_type=bool
                ),
                'sign_slow_distance': ParameterValue(
                    sign_slow_distance,
                    value_type=float
                ),
                'sign_stop_distance': ParameterValue(
                    sign_stop_distance,
                    value_type=float
                ),
                'obstacle_stop_distance': ParameterValue(
                    obstacle_stop_distance,
                    value_type=float
                ),
            }],
        ),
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
                'use_direct_motor_value': True,
            }],
        ),
        Node(
            package='image_tools',
            executable='showimage',
            name='lane_debug_view',
            output='log',
            condition=IfCondition(show_debug_views),
            remappings=[('image', '/lane/debug_image')],
        ),
        Node(
            package='image_tools',
            executable='showimage',
            name='object_debug_view',
            output='log',
            condition=IfCondition(show_debug_views),
            remappings=[('image', '/object/debug_image')],
        ),
    ])
