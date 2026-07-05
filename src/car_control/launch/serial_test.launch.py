from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration('port')
    baudrate = LaunchConfiguration('baudrate')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM1'),
        DeclareLaunchArgument('baudrate', default_value='9600'),
        Node(
            package='car_control',
            executable='serial_control_node',
            name='serial_control_node',
            output='screen',
            parameters=[{
                'port': port,
                'baudrate': ParameterValue(baudrate, value_type=int),
                'fake_serial': False,
                'protocol': 'arduino',
                'wait_for_ready': True,
                'send_steering': False,
            }],
        ),
        Node(
            package='car_control',
            executable='serial_test_node',
            name='serial_test_node',
            output='screen',
        ),
    ])
