#!/usr/bin/env python3

import math
import struct

import can
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


CAN_ENCODER_ID = 0x020
CAN_IMU_ID = 0x021

LEFT_M_PER_COUNT = 0.00012411   # π×0.234 / 6746 counts/rev × 1.139 (1m calibration 2026-06-11)
RIGHT_M_PER_COUNT = 0.00012624  # π×0.234 / 6633 counts/rev × 1.139 (1m calibration 2026-06-11)

# BNO055 in IMUPLUS mode: Euler yaw = 0° at startup, CW positive (heading convention).
# Gyro Z: CCW positive (confirmed). ENU yaw: East = 0°, CCW positive.
# enu_yaw = radians(initial_heading_deg) - radians(bno055_euler_yaw)
# Set initial_heading_deg to the vehicle's facing direction (ENU degrees) at startup.


def yaw_to_quaternion(yaw_rad):
    qz = math.sin(yaw_rad * 0.5)
    qw = math.cos(yaw_rad * 0.5)
    return 0.0, 0.0, qz, qw


class CanOdomBridge(Node):
    def __init__(self):
        super().__init__('can_odom_bridge')

        self.declare_parameter('can_channel', 'can1')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('initial_heading_deg', 0.0)  # ENU degrees at startup (0=East, 90=North)

        self.can_channel = self.get_parameter('can_channel').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.initial_heading_rad = math.radians(
            self.get_parameter('initial_heading_deg').value
        )

        self.bus = can.interface.Bus(
            channel=self.can_channel,
            interface='socketcan'
        )

        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)

        self.prev_left_count = None
        self.prev_right_count = None

        self.left_count = 0
        self.right_count = 0

        self.x = 0.0
        self.y = 0.0

        self.yaw_deg = 0.0
        self.yaw_rad = 0.0
        self.gyro_z_dps = 0.0
        self.roll_deg = 0.0
        self.pitch_deg = 0.0

        self.last_odom_time = self.get_clock().now()

        self.rx_020_count = 0
        self.rx_021_count = 0

        self.timer = self.create_timer(0.005, self.poll_can)
        self.debug_timer = self.create_timer(1.0, self.print_debug)

        self.get_logger().info(
            f'CAN odom bridge started. channel={self.can_channel}'
        )

    def poll_can(self):
        for _ in range(30):
            msg = self.bus.recv(timeout=0.0)

            if msg is None:
                break

            if msg.is_extended_id:
                continue

            if msg.arbitration_id == CAN_ENCODER_ID and len(msg.data) == 8:
                self.handle_encoder(msg.data)

            elif msg.arbitration_id == CAN_IMU_ID and len(msg.data) == 8:
                self.handle_imu(msg.data)

    def handle_encoder(self, data):
        self.rx_020_count += 1

        left_count = struct.unpack_from('<i', data, 0)[0]
        right_count = struct.unpack_from('<i', data, 4)[0]

        now = self.get_clock().now()

        if left_count == 0 and right_count == 0:
            if self.prev_left_count is not None:
                if self.left_count != 0 or self.right_count != 0 or abs(self.x) > 0.001 or abs(self.y) > 0.001:
                    self.get_logger().warn('Encoder reset detected. Reset wheel odom x, y.')

            self.x = 0.0
            self.y = 0.0
            self.left_count = 0
            self.right_count = 0
            self.prev_left_count = 0
            self.prev_right_count = 0
            self.last_odom_time = now
            return

        if self.prev_left_count is None:
            self.prev_left_count = left_count
            self.prev_right_count = right_count
            self.last_odom_time = now
            self.left_count = left_count
            self.right_count = right_count
            return

        delta_left = left_count - self.prev_left_count
        delta_right = right_count - self.prev_right_count

        if abs(delta_left) > 20000 or abs(delta_right) > 20000:
            self.get_logger().warn(
                f'Encoder jump ignored. dl={delta_left}, dr={delta_right}'
            )
            self.prev_left_count = left_count
            self.prev_right_count = right_count
            self.last_odom_time = now
            self.left_count = left_count
            self.right_count = right_count
            return

        left_dist_m = delta_left * LEFT_M_PER_COUNT
        right_dist_m = delta_right * RIGHT_M_PER_COUNT
        center_dist_m = (left_dist_m + right_dist_m) * 0.5

        dt = (now - self.last_odom_time).nanoseconds * 1e-9
        if dt <= 0.0:
            dt = 0.001

        self.x += center_dist_m * math.cos(self.yaw_rad)
        self.y += center_dist_m * math.sin(self.yaw_rad)

        linear_v = center_dist_m / dt

        self.left_count = left_count
        self.right_count = right_count

        self.prev_left_count = left_count
        self.prev_right_count = right_count
        self.last_odom_time = now

        self.publish_wheel_odom(now, linear_v)
    def handle_imu(self, data):
        self.rx_021_count += 1

        yaw_x100 = struct.unpack_from('<h', data, 0)[0]
        gyro_z_x100 = struct.unpack_from('<h', data, 2)[0]
        roll_x100 = struct.unpack_from('<h', data, 4)[0]
        pitch_x100 = struct.unpack_from('<h', data, 6)[0]

        self.yaw_deg = yaw_x100 / 100.0
        self.gyro_z_dps = gyro_z_x100 / 100.0
        self.roll_deg = roll_x100 / 100.0
        self.pitch_deg = pitch_x100 / 100.0

        self.yaw_rad = self.initial_heading_rad - math.radians(self.yaw_deg)

        now = self.get_clock().now()
        self.publish_imu(now)

    def publish_wheel_odom(self, now, linear_v):
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw_rad)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = linear_v
        odom.twist.twist.angular.z = math.radians(self.gyro_z_dps)

        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.10

        odom.twist.covariance[0] = 0.10
        odom.twist.covariance[35] = 0.10

        self.odom_pub.publish(odom)

    def publish_imu(self, now):
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw_rad)

        imu = Imu()
        imu.header.stamp = now.to_msg()
        imu.header.frame_id = self.imu_frame

        imu.orientation.x = qx
        imu.orientation.y = qy
        imu.orientation.z = qz
        imu.orientation.w = qw

        imu.angular_velocity.x = 0.0
        imu.angular_velocity.y = 0.0
        imu.angular_velocity.z = math.radians(self.gyro_z_dps)

        imu.linear_acceleration.x = 0.0
        imu.linear_acceleration.y = 0.0
        imu.linear_acceleration.z = 0.0

        imu.orientation_covariance[0] = 999.0
        imu.orientation_covariance[4] = 999.0
        imu.orientation_covariance[8] = 0.10

        imu.angular_velocity_covariance[0] = 999.0
        imu.angular_velocity_covariance[4] = 999.0
        imu.angular_velocity_covariance[8] = 0.05

        imu.linear_acceleration_covariance[0] = 999.0
        imu.linear_acceleration_covariance[4] = 999.0
        imu.linear_acceleration_covariance[8] = 999.0

        self.imu_pub.publish(imu)

    def print_debug(self):
        self.get_logger().info(
            f'RX020={self.rx_020_count} RX021={self.rx_021_count} | '
            f'L={self.left_count} R={self.right_count} | '
            f'x={self.x:.3f} y={self.y:.3f} | '
            f'yaw={self.yaw_deg:.2f}deg gz={self.gyro_z_dps:.2f}dps'
        )


def main(args=None):
    rclpy.init(args=args)
    node = CanOdomBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
