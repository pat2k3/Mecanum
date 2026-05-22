from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    lidar_port = LaunchConfiguration('lidar_port')
    map_file = LaunchConfiguration('map')

    bringup_share = get_package_share_directory('mecanum_bot_bringup')
    rplidar_share = get_package_share_directory('rplidar_ros')
    nav2_share = get_package_share_directory('nav2_bringup')

    nav2_params = os.path.join(
        bringup_share,
        'config',
        'nav2_params.yaml'
    )

    rviz_config = os.path.join(
        bringup_share,
        'rviz',
        'nav_light.rviz'
    )

    # Robot model + Mega controller
    # NAV mode without Collision Monitor:
    # Nav2 controller -> /cmd_vel_nav
    # velocity_smoother -> /cmd_vel_smoothed
    # mecanum_bot_controller listens to /cmd_vel_smoothed
    base_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'base_bringup.launch.py')
        ),
        launch_arguments={
            'serial_port': serial_port,
            'baudrate': '115200',
            'cmd_vel_topic': '/cmd_vel_smoothed',
        }.items()
    )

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

    nav2_bringup = TimerAction(
        period=7.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_share, 'launch', 'bringup_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'false',
                    'map': map_file,
                    'params_file': nav2_params,
                    'autostart': 'true',
                }.items()
            )
        ]
    )

    auto_activate_nav = TimerAction(
        period=22.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'bash',
                    '-lc',
                    '''
source /opt/ros/jazzy/setup.bash
source ~/ws_mecanum_bot/install/setup.bash

activate_node() {
  NODE=$1
  STATE=$(ros2 lifecycle get "$NODE" 2>/dev/null || true)

  echo "[auto_nav] $NODE state: $STATE"

  if echo "$STATE" | grep -q "unconfigured"; then
    ros2 lifecycle set "$NODE" configure || true
    sleep 0.5
    ros2 lifecycle set "$NODE" activate || true
  elif echo "$STATE" | grep -q "inactive"; then
    ros2 lifecycle set "$NODE" activate || true
  else
    echo "[auto_nav] $NODE already active or not available"
  fi
}

activate_node /map_server
activate_node /amcl
activate_node /planner_server
activate_node /controller_server
activate_node /velocity_smoother
activate_node /behavior_server
activate_node /waypoint_follower
activate_node /bt_navigator

echo "[auto_nav] lifecycle activation done"
                    '''
                ],
                output='screen'
            )
        ]
    )

    rviz_process = TimerAction(
        period=26.0,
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

    default_map = os.path.expanduser('~/ws_mecanum_bot/maps/lab_map.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('map', default_value=default_map),

        base_bringup,
        lidar_bringup,
        nav2_bringup,
        auto_activate_nav,
        rviz_process,
    ])
