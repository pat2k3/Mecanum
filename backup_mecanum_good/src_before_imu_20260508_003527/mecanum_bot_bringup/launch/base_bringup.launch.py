from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    baudrate = LaunchConfiguration('baudrate')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')

    pkg_desc = get_package_share_directory('mecanum_bot_description')
    urdf_file = os.path.join(pkg_desc, 'urdf', 'mecanum_robot.urdf')

    with open(urdf_file, 'r') as infp:
        robot_description_content = infp.read()

    robot_description = {
        'robot_description': robot_description_content
    }

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    controller = Node(
        package='mecanum_bot_controller',
        executable='mecanum_bot_controller',
        output='screen',
        parameters=[{
            'serial_port': serial_port,
            'baudrate': baudrate,

            # SLAM/teleop default: /cmd_vel
            # NAV will override this to: /cmd_vel_smoothed
            'cmd_vel_topic': cmd_vel_topic,

            'publish_tf': True,
            'publish_joint_states': True,
            'fast_mode': True,

            # Motor speed limits
            'max_vx_mps': 0.150,
            'max_vy_mps': 0.00,
            'max_wz_radps': 0.80,

            'cmd_vel_timeout_sec': 0.40,

            # Encoder signs. Keep 1 if odom direction is already correct.
            'enc_sign_fl': 1,
            'enc_sign_fr': 1,
            'enc_sign_rl': 1,
            'enc_sign_rr': 1,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),

        robot_state_publisher,
        controller,
    ])
