import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('slambot_teleop'), 'config', '8bitdo_xinput.yaml'
    )
    config = LaunchConfiguration('config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='YAML with joy_node + teleop_twist_joy_node parameters (button/axis mapping)'
        ),

        # Reads the Bluetooth gamepad (paired on the host, visible in the container via /dev) -> /joy
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[config],
            output='screen',
        ),

        # /joy -> /cmd_vel (Twist), consumed by esp32_bridge_node
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[config],
            output='screen',
        ),
    ])
