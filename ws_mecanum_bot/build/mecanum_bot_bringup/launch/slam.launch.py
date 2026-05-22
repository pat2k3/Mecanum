from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    lidar_port = LaunchConfiguration('lidar_port')

    bringup_share = get_package_share_directory('mecanum_bot_bringup')
    rplidar_share = get_package_share_directory('rplidar_ros')
    slam_share = get_package_share_directory('slam_toolbox')

    slam_params = os.path.join(
        bringup_share,
        'config',
        'slam_toolbox_online_async.yaml'
    )

    rviz_config = os.path.join(
        bringup_share,
        'rviz',
        'slam_light.rviz'
    )

    # 1) Robot model + Mega controller
    base_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'base_bringup.launch.py')
        ),
        launch_arguments={
            'serial_port': serial_port,
            'baudrate': '115200',
        }.items()
    )

    # 2) RPLidar
    # This Jazzy rplidar_ros package provides rplidar.launch.py.
    # Its default scan frame is "laser", so URDF already has:
    # base_link -> laser_link -> laser
    lidar_bringup = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(rplidar_share, 'launch', 'rplidar.launch.py')
                ),
                launch_arguments={
                    'serial_port': lidar_port,
                }.items()
            )
        ]
    )

    # 3) SLAM Toolbox
    # Pass both possible parameter argument names for compatibility.
    slam_bringup = TimerAction(
        period=7.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_share, 'launch', 'online_async_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'false',
                    'slam_params_file': slam_params,
                    'params_file': slam_params,
                    'autostart': 'true',
                }.items()
            )
        ]
    )

    # 4) RViz
    rviz_process = TimerAction(
        period=10.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'bash',
                    '-lc',
                    f'LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 rviz2 -d "{rviz_config}"'
                ],
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),

        base_bringup,
        lidar_bringup,
        slam_bringup,
        rviz_process,
    ])
