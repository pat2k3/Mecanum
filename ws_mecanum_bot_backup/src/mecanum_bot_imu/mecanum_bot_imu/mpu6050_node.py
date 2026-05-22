#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

try:
    import smbus
except ImportError:
    smbus = None


class MPU6050:
    PWR_MGMT_1 = 0x6B
    CONFIG = 0x1A
    GYRO_CONFIG = 0x1B
    ACCEL_CONFIG = 0x1C

    ACCEL_XOUT_H = 0x3B
    GYRO_XOUT_H = 0x43

    def __init__(self, bus_num=1, address=0x68):
        if smbus is None:
            raise RuntimeError(
                'python3-smbus is not installed. Run: sudo apt install python3-smbus'
            )

        self.bus = smbus.SMBus(bus_num)
        self.address = address

        # Wake up MPU6050
        self.bus.write_byte_data(self.address, self.PWR_MGMT_1, 0x00)
        time.sleep(0.1)

        # Digital low pass filter
        self.bus.write_byte_data(self.address, self.CONFIG, 0x03)

        # Gyro +/-250 deg/s
        self.bus.write_byte_data(self.address, self.GYRO_CONFIG, 0x00)

        # Accel +/-2g
        self.bus.write_byte_data(self.address, self.ACCEL_CONFIG, 0x00)

        time.sleep(0.1)

    def read_i16(self, reg):
        high = self.bus.read_byte_data(self.address, reg)
        low = self.bus.read_byte_data(self.address, reg + 1)
        value = (high << 8) | low

        if value >= 32768:
            value -= 65536

        return value

    def read_raw(self):
        ax = self.read_i16(self.ACCEL_XOUT_H)
        ay = self.read_i16(self.ACCEL_XOUT_H + 2)
        az = self.read_i16(self.ACCEL_XOUT_H + 4)

        gx = self.read_i16(self.GYRO_XOUT_H)
        gy = self.read_i16(self.GYRO_XOUT_H + 2)
        gz = self.read_i16(self.GYRO_XOUT_H + 4)

        return ax, ay, az, gx, gy, gz


class MPU6050Node(Node):
    def __init__(self):
        super().__init__('mpu6050_node')

        self.declare_parameter('bus', 1)
        self.declare_parameter('address', 0x68)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('publish_rate_hz', 50.0)

        self.declare_parameter('gyro_sign_x', 1.0)
        self.declare_parameter('gyro_sign_y', 1.0)
        self.declare_parameter('gyro_sign_z', 1.0)

        self.declare_parameter('accel_sign_x', 1.0)
        self.declare_parameter('accel_sign_y', 1.0)
        self.declare_parameter('accel_sign_z', 1.0)

        self.declare_parameter('calibrate_gyro_on_start', True)
        self.declare_parameter('calibration_samples', 300)

        self.bus_num = int(self.get_parameter('bus').value)
        self.address = int(self.get_parameter('address').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)

        self.gyro_sign_x = float(self.get_parameter('gyro_sign_x').value)
        self.gyro_sign_y = float(self.get_parameter('gyro_sign_y').value)
        self.gyro_sign_z = float(self.get_parameter('gyro_sign_z').value)

        self.accel_sign_x = float(self.get_parameter('accel_sign_x').value)
        self.accel_sign_y = float(self.get_parameter('accel_sign_y').value)
        self.accel_sign_z = float(self.get_parameter('accel_sign_z').value)

        self.calibrate_gyro_on_start = bool(
            self.get_parameter('calibrate_gyro_on_start').value
        )
        self.calibration_samples = int(
            self.get_parameter('calibration_samples').value
        )

        # MPU6050 scale factors
        # Accel +/-2g: 16384 LSB/g
        # Gyro +/-250 deg/s: 131 LSB/(deg/s)
        self.accel_scale = 9.80665 / 16384.0
        self.gyro_scale = (math.pi / 180.0) / 131.0

        self.imu = MPU6050(self.bus_num, self.address)

        self.gyro_bias_x = 0.0
        self.gyro_bias_y = 0.0
        self.gyro_bias_z = 0.0

        if self.calibrate_gyro_on_start:
            self.calibrate_gyro()

        self.pub = self.create_publisher(Imu, '/imu/data', 20)

        period = 1.0 / max(self.publish_rate_hz, 1.0)
        self.timer = self.create_timer(period, self.publish_imu)

        self.get_logger().info(
            f'MPU6050 started: bus={self.bus_num}, '
            f'address=0x{self.address:02X}, '
            f'frame_id={self.frame_id}, '
            f'rate={self.publish_rate_hz:.1f} Hz'
        )

    def calibrate_gyro(self):
        self.get_logger().info(
            f'Calibrating gyro with {self.calibration_samples} samples. Keep robot still...'
        )

        sx = 0.0
        sy = 0.0
        sz = 0.0

        for _ in range(self.calibration_samples):
            _, _, _, gx_raw, gy_raw, gz_raw = self.imu.read_raw()

            sx += gx_raw * self.gyro_scale
            sy += gy_raw * self.gyro_scale
            sz += gz_raw * self.gyro_scale

            time.sleep(0.005)

        n = float(self.calibration_samples)
        self.gyro_bias_x = sx / n
        self.gyro_bias_y = sy / n
        self.gyro_bias_z = sz / n

        self.get_logger().info(
            'Gyro bias rad/s: '
            f'x={self.gyro_bias_x:.6f}, '
            f'y={self.gyro_bias_y:.6f}, '
            f'z={self.gyro_bias_z:.6f}'
        )

    def publish_imu(self):
        try:
            ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw = self.imu.read_raw()
        except Exception as e:
            self.get_logger().warn(f'Failed to read MPU6050: {e}')
            return

        ax = self.accel_sign_x * ax_raw * self.accel_scale
        ay = self.accel_sign_y * ay_raw * self.accel_scale
        az = self.accel_sign_z * az_raw * self.accel_scale

        gx = self.gyro_sign_x * ((gx_raw * self.gyro_scale) - self.gyro_bias_x)
        gy = self.gyro_sign_y * ((gy_raw * self.gyro_scale) - self.gyro_bias_y)
        gz = self.gyro_sign_z * ((gz_raw * self.gyro_scale) - self.gyro_bias_z)

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        # MPU6050 has no reliable absolute yaw.
        # Mark orientation as unknown.
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = 0.0
        msg.orientation.w = 1.0
        msg.orientation_covariance[0] = -1.0

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.angular_velocity_covariance = [
            0.0004, 0.0,    0.0,
            0.0,    0.0004, 0.0,
            0.0,    0.0,    0.0004,
        ]

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.linear_acceleration_covariance = [
            0.04, 0.0,  0.0,
            0.0,  0.04, 0.0,
            0.0,  0.0,  0.04,
        ]

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MPU6050Node()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
