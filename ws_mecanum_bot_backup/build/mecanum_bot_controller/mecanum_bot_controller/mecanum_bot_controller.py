import math
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:
    serial = None

from .robot import MecanumRobot, RobotParams


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class MecanumBotController(Node):
    def __init__(self):
        super().__init__('mecanum_bot_controller')

        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)

        # Quan trọng:
        # SLAM / teleop dùng mặc định /cmd_vel
        # NAV2 dùng /cmd_vel_smoothed qua launch param
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_joint_states', True)
        self.declare_parameter('fast_mode', False)

        self.declare_parameter('max_vx_mps', 0.20)
        self.declare_parameter('max_vy_mps', 0.00)
        self.declare_parameter('max_wz_radps', 1.20)

        self.declare_parameter('cmd_vel_timeout_sec', 0.40)
        self.declare_parameter('command_rate_hz', 20.0)

        self.declare_parameter('enc_sign_fl', 1)
        self.declare_parameter('enc_sign_fr', 1)
        self.declare_parameter('enc_sign_rl', 1)
        self.declare_parameter('enc_sign_rr', 1)

        self.serial_port = self.get_parameter('serial_port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value

        self.publish_tf_enabled = bool(self.get_parameter('publish_tf').value)
        self.publish_joint_states_enabled = bool(self.get_parameter('publish_joint_states').value)
        self.fast_mode = bool(self.get_parameter('fast_mode').value)

        self.max_vx_mps = float(self.get_parameter('max_vx_mps').value)
        self.max_vy_mps = float(self.get_parameter('max_vy_mps').value)
        self.max_wz_radps = float(self.get_parameter('max_wz_radps').value)

        self.cmd_vel_timeout_sec = float(self.get_parameter('cmd_vel_timeout_sec').value)
        self.command_rate_hz = float(self.get_parameter('command_rate_hz').value)

        self.enc_signs = [
            int(self.get_parameter('enc_sign_fl').value),
            int(self.get_parameter('enc_sign_fr').value),
            int(self.get_parameter('enc_sign_rl').value),
            int(self.get_parameter('enc_sign_rr').value),
        ]

        self.odom_frame = 'odom'
        self.base_frame = 'base_link'

        params = RobotParams(
            wheel_radius_m=0.050,
            wheel_base_m=0.135,
            track_width_m=0.210,
            counts_per_rev=985.5,
            max_wheel_rpm_init=75.0,
            max_wheel_rpm_fast=87.0,
        )
        self.robot = MecanumRobot(params)

        self.get_logger().info(
            f'Robot params: r={params.wheel_radius_m:.3f} m, '
            f'wheel_base={params.wheel_base_m:.3f} m, '
            f'track_width={params.track_width_m:.3f} m, '
            f'cpr={params.counts_per_rev}, '
            f'max_rpm_init={params.max_wheel_rpm_init}, '
            f'max_rpm_fast={params.max_wheel_rpm_fast}'
        )

        self.get_logger().info(f'Subscribing cmd_vel topic: {self.cmd_vel_topic}')

        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.last_counts: Optional[List[int]] = None
        self.wheel_positions_rad = [0.0, 0.0, 0.0, 0.0]
        self.last_sent_rpm = [0.0, 0.0, 0.0, 0.0]

        self.ser = None

        self.create_subscription(
            Twist,
            self.cmd_vel_topic,
            self.cmd_vel_callback,
            10,
        )

        self.odom_pub = self.create_publisher(Odometry, '/wheel/odometry', 20)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 20)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.connect_serial()

        self.create_timer(1.0 / self.command_rate_hz, self.update)

    def connect_serial(self):
        if serial is None:
            self.get_logger().error(
                'python3-serial is not installed. Install with: sudo apt install python3-serial'
            )
            return

        try:
            self.ser = serial.Serial(
                self.serial_port,
                self.baudrate,
                timeout=0.05,
                write_timeout=0.05,
            )
            time.sleep(2.0)
            self.ser.reset_input_buffer()
            self.get_logger().info(f'Connected serial: {self.serial_port} @ {self.baudrate}')
        except Exception as e:
            self.ser = None
            self.get_logger().error(f'Failed to open serial {self.serial_port}: {e}')

    def cmd_vel_callback(self, msg: Twist):
        self.cmd_vx = clamp(msg.linear.x, -self.max_vx_mps, self.max_vx_mps)

        # Hiện tại NAV chạy kiểu tiến/lùi + quay, không dùng đi ngang.
        self.cmd_vy = clamp(msg.linear.y, -self.max_vy_mps, self.max_vy_mps)

        self.cmd_wz = clamp(msg.angular.z, -self.max_wz_radps, self.max_wz_radps)
        self.last_cmd_time = self.get_clock().now()

    def get_active_cmd(self):
        dt = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if dt > self.cmd_vel_timeout_sec:
            return 0.0, 0.0, 0.0
        return self.cmd_vx, self.cmd_vy, self.cmd_wz

    def send_wheel_command(self, wheel_rpm: List[float]):
        self.last_sent_rpm = wheel_rpm[:]

        if self.ser is None:
            return

        line = 'CMD,{:.3f},{:.3f},{:.3f},{:.3f}\n'.format(
            wheel_rpm[0],
            wheel_rpm[1],
            wheel_rpm[2],
            wheel_rpm[3],
        )

        try:
            self.ser.write(line.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f'Serial write failed: {e}')
            self.ser = None

    def try_read_serial_lines(self):
        lines = []

        if self.ser is None:
            return lines

        try:
            while self.ser.in_waiting > 0:
                raw = self.ser.readline()
                if not raw:
                    break

                line = raw.decode('utf-8', errors='ignore').strip()
                if line:
                    lines.append(line)

        except Exception as e:
            self.get_logger().error(f'Serial read failed: {e}')
            self.ser = None

        return lines

    def handle_enc_packet(self, line: str):
        # Expected:
        # ENC,count_fl,count_fr,count_rl,count_rr,dt_ms
        if not line.startswith('ENC,'):
            return

        parts = line.split(',')

        if len(parts) != 6:
            self.get_logger().warn(f'Bad ENC packet: {line}')
            return

        try:
            counts = [
                int(parts[1]) * self.enc_signs[0],
                int(parts[2]) * self.enc_signs[1],
                int(parts[3]) * self.enc_signs[2],
                int(parts[4]) * self.enc_signs[3],
            ]
            dt_ms = float(parts[5])
        except ValueError:
            self.get_logger().warn(f'Failed to parse ENC packet: {line}')
            return

        if dt_ms <= 0.0:
            return

        dt_sec = dt_ms / 1000.0

        if self.last_counts is None:
            self.last_counts = counts
            self.wheel_positions_rad = self.robot.counts_list_to_wheel_angles_rad(counts)
            return

        delta_counts = [counts[i] - self.last_counts[i] for i in range(4)]

        self.last_counts = counts
        self.wheel_positions_rad = self.robot.counts_list_to_wheel_angles_rad(counts)

        wheel_rad_s = self.robot.delta_counts_list_to_wheel_rad_s(delta_counts, dt_sec)

        vx, vy, wz = self.robot.wheel_rad_s_to_twist(
            wheel_rad_s[0],
            wheel_rad_s[1],
            wheel_rad_s[2],
            wheel_rad_s[3],
        )

        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)

        self.x += (vx * cos_yaw - vy * sin_yaw) * dt_sec
        self.y += (vx * sin_yaw + vy * cos_yaw) * dt_sec
        self.yaw = normalize_angle(self.yaw + wz * dt_sec)

        self.publish_odom(vx, vy, wz)

        if self.publish_joint_states_enabled:
            self.publish_joint_states()

        if self.publish_tf_enabled:
            self.publish_tf()

    def publish_odom(self, vx: float, vy: float, wz: float):
        msg = Odometry()
        now = self.get_clock().now().to_msg()

        msg.header.stamp = now
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation = yaw_to_quaternion(self.yaw)

        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.angular.z = wz

        self.odom_pub.publish(msg)

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.name = [
            'wheel_fl_joint',
            'wheel_fr_joint',
            'wheel_rl_joint',
            'wheel_rr_joint',
        ]

        msg.position = self.wheel_positions_rad

        self.joint_pub.publish(msg)

    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()

        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = yaw_to_quaternion(self.yaw)

        self.tf_broadcaster.sendTransform(t)

    def update(self):
        if self.ser is None:
            return

        vx, vy, wz = self.get_active_cmd()

        wheel_rpm = self.robot.twist_to_wheel_rpm(vx, vy, wz)
        wheel_rpm = self.robot.clamp_wheel_rpm(wheel_rpm, fast_mode=self.fast_mode)

        self.send_wheel_command(wheel_rpm)

        lines = self.try_read_serial_lines()
        for line in lines:
            if line.startswith('ENC,'):
                self.handle_enc_packet(line)

    def destroy_node(self):
        try:
            self.send_wheel_command([0.0, 0.0, 0.0, 0.0])
        except Exception:
            pass

        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MecanumBotController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass

        if rclpy.ok():
            rclpy.shutdown()
