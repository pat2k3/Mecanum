from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    imu_node = Node(
        package='mecanum_bot_imu',
        executable='mpu6050_node',
        name='mpu6050_node',
        output='screen',
        parameters=[{
            'bus': 1,
            'address': 0x68,
            'frame_id': 'imu_link',
            'publish_rate_hz': 50.0,

            # Bạn đã test: quay trái thì gyro_z dương
            'gyro_sign_x': 1.0,
            'gyro_sign_y': 1.0,
            'gyro_sign_z': 1.0,

            'accel_sign_x': 1.0,
            'accel_sign_y': 1.0,
            'accel_sign_z': 1.0,

            'calibrate_gyro_on_start': True,
            'calibration_samples': 300,
        }],
    )

    return LaunchDescription([
        imu_node,
    ])
