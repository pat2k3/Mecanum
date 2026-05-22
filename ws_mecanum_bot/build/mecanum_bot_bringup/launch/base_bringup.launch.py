from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    baudrate = LaunchConfiguration('baudrate')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    publish_tf = LaunchConfiguration('publish_tf')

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
            'cmd_vel_topic': cmd_vel_topic,

            # true  = mecanum_bot_controller publish TF odom -> base_link
            # false = EKF publish TF odom -> base_link
            'publish_tf': ParameterValue(publish_tf, value_type=bool),

            'publish_joint_states': True,
            'fast_mode': False,

            'max_vx_mps': 0.180,
            'max_vy_mps': 0.00,
            'max_wz_radps': 0.90,
            'cmd_vel_timeout_sec': 0.40,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('publish_tf', default_value='true'),

        robot_state_publisher,
        controller,
    ])
