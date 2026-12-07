import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():

    pkg_share = get_package_share_directory('my_robot_description')

    urdf_path = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    robot_description = {
        'robot_description': xacro.process_file(urdf_path).toxml()
    }

    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')
    slam_config = os.path.join(pkg_share, 'config', 'slam_toolbox_config.yaml')

    # --- Launch arguments ---
    # teleop:=joy      -> 8BitDo gamepad via joy + teleop_twist_joy (default)
    # teleop:=keyboard -> nothing started here; run teleop_twist_keyboard in its own terminal
    teleop_arg = DeclareLaunchArgument(
        'teleop', default_value='joy',
        description="cmd_vel source: 'joy' (gamepad) or 'keyboard' (run teleop_twist_keyboard yourself)"
    )

    # --- Core robot nodes (NO DELAY) ---
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
        output='screen'
    )

    # --- ESP32 link ---
    # ONE node owns /dev/esp32: cmd_vel -> motor commands, and encoder+IMU packets -> /wheel_odom, /imu/data.
    # Never start cmdvel_to_esp32 and esp32_odom_node together: two processes reading the same
    # serial port split the incoming bytes between them and corrupt/lose the ODOM packets.
    esp32_bridge = Node(
        package='esp32_bridge',
        executable='esp32_bridge_node',
        name='esp32_bridge',
        output='screen',
        parameters=[{
            'port': '/dev/esp32',
            'baud': 115200
        }]
    )

    # --- Gamepad teleop (only when teleop:=joy) ---
    teleop_joy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slambot_teleop'),
                'launch',
                'gamepad_teleop.launch.py'
            )
        ),
        condition=LaunchConfigurationEquals('teleop', 'joy')
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config],
        output='screen'
    )

    # --- RPLIDAR (delayed) ---
    rplidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rplidar_ros'),
                'launch',
                'rplidar_a1_launch.py'
            )
        ),
        launch_arguments={
            'serial_port': '/dev/rplidar_a1',
            'serial_baudrate': '115200',
            'frame_id': 'laser',
        }.items()
    )

    rplidar_delayed = TimerAction(period=3.0, actions=[rplidar])

    # --- SLAM (delayed more) ---
    slam_delayed = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                parameters=[slam_config],
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        teleop_arg,
        robot_state_pub,
        esp32_bridge,
        teleop_joy,
        ekf_node,
        rplidar_delayed,
        slam_delayed,
    ])
