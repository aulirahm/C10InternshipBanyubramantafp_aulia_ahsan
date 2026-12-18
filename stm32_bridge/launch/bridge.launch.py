from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud', default_value='115200'),
        Node(
            package='stm32_bridge',
            executable='bridge_node',
            name='stm32_bridge',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baud': 115200,
                'frame_id': 'imu_link',
                'cmd_timeout': 1.0,
                'send_rate_hz': 20.0,
                'publish_sim_depth': True,
            }],
        ),
    ])
