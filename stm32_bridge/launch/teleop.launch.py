import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('stm32_bridge'), 'config', 'teleop.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('joy_device', default_value='0'),
        Node(
            package='joy', executable='joy_node', name='joy_node', output='screen',
            parameters=[{'device_id': ParameterValue(LaunchConfiguration('joy_device'), value_type=int),
                         'deadzone': 0.05, 'autorepeat_rate': 20.0}],
        ),
        Node(
            package='stm32_bridge', executable='bridge_node', name='stm32_bridge', output='screen',
            parameters=[{'port': LaunchConfiguration('port'), 'baud': 115200,
                         'send_rate_hz': 50.0, 'cmd_timeout': 0.5}],
        ),
        Node(
            package='stm32_bridge', executable='joystick_teleop', name='joystick_teleop',
            output='screen', parameters=[cfg],
        ),
    ])
