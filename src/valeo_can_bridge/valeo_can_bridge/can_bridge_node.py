import math
import struct
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32MultiArray

try:
    import can
except ImportError:  # pragma: no cover - ROS target dependency
    can = None


CAN_CMD_ID = 0x010
CAN_ENCODER_ID = 0x020
CAN_IMU_ID = 0x021


def yaw_to_quaternion(yaw: float):
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def rpy_to_quaternion(roll: float, pitch: float, yaw: float):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return (qx, qy, qz, qw)


def clamp_i16(value: int) -> int:
    return max(-32768, min(32767, value))


def clamp_u8(value: int) -> int:
    return max(0, min(255, value))


class CanBridgeNode(Node):
    def __init__(self):
        super().__init__("can_bridge_node")

        self.declare_parameter("can_channel", "can0")
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("imu_frame_id", "imu_link")
        self.declare_parameter("wheel_circumference_m", 0.80)
        self.declare_parameter("left_count_per_wheel_rev", 748.0)
        self.declare_parameter("right_count_per_wheel_rev", 752.0)
        self.declare_parameter("wheel_track_m", 0.58)
        self.declare_parameter("command_period_ms", 20)
        self.declare_parameter("command_timeout_ms", 1500)
        self.declare_parameter("prefer_gps_heading", True)
        self.declare_parameter("gps_heading_topic", "/gps/heading")
        self.declare_parameter("gps_heading_timeout_ms", 500)
        self.declare_parameter("gps_heading_speed_threshold_mps", 0.5)
        self.declare_parameter("gps_heading_max_accuracy_deg", 15.0)

        self.can_channel = self.get_parameter("can_channel").value
        self.can_bitrate = int(self.get_parameter("can_bitrate").value)
        self.odom_frame_id = self.get_parameter("odom_frame_id").value
        self.base_frame_id = self.get_parameter("base_frame_id").value
        self.imu_frame_id = self.get_parameter("imu_frame_id").value

        wheel_circ = float(self.get_parameter("wheel_circumference_m").value)
        self.left_count_per_wheel_rev = float(self.get_parameter("left_count_per_wheel_rev").value)
        self.right_count_per_wheel_rev = float(self.get_parameter("right_count_per_wheel_rev").value)
        self.left_meter_per_count = wheel_circ / self.left_count_per_wheel_rev
        self.right_meter_per_count = wheel_circ / self.right_count_per_wheel_rev
        self.wheel_track_m = float(self.get_parameter("wheel_track_m").value)
        self.max_encoder_delta_count = max(
            self.left_count_per_wheel_rev,
            self.right_count_per_wheel_rev,
        ) * 0.25
        self.prefer_gps_heading = bool(self.get_parameter("prefer_gps_heading").value)
        self.gps_heading_topic = str(self.get_parameter("gps_heading_topic").value)
        self.gps_heading_timeout_s = max(
            0.0, float(self.get_parameter("gps_heading_timeout_ms").value) / 1000.0
        )
        self.gps_heading_speed_threshold_mps = max(
            0.0, float(self.get_parameter("gps_heading_speed_threshold_mps").value)
        )
        self.gps_heading_max_accuracy_rad = math.radians(max(
            0.0, float(self.get_parameter("gps_heading_max_accuracy_deg").value)
        ))

        self.odom_pub = self.create_publisher(Odometry, "/wheel/odom", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self.create_subscription(Float32MultiArray, "/path_tracker/cmd", self.cmd_callback, 10)
        self.create_subscription(Float32MultiArray, self.gps_heading_topic, self.gps_heading_callback, 10)
        self.create_subscription(Bool, "/ui/estop_request", self.estop_callback, 10)

        self.bus = None
        self.reader_thread: Optional[threading.Thread] = None
        self.running = True

        self.prev_left_count: Optional[int] = None
        self.prev_right_count: Optional[int] = None
        self.prev_odom_time = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.imu_yaw_offset: Optional[float] = None
        self.latest_imu_yaw: Optional[float] = None
        self.latest_gyro_z = 0.0
        self.latest_fused_yaw: Optional[float] = None
        self.imu_to_map_yaw_offset: Optional[float] = None
        self.latest_gps_heading: Optional[float] = None
        self.latest_gps_speed_mps = 0.0
        self.latest_gps_heading_acc_rad = math.inf
        self.latest_gps_heading_stamp = None
        self.alive_counter = 0

        # 0x010 holdover transmit: resend the latest command at a fixed period so
        # the STM32 keeps receiving control frames, but fall back to a stop once
        # the upstream goes stale (never mask the STM32 watchdog by repeating the
        # last live command forever).
        self.command_period_s = max(0.001, int(self.get_parameter("command_period_ms").value) / 1000.0)
        self.command_timeout_s = max(0.0, int(self.get_parameter("command_timeout_ms").value) / 1000.0)
        self._last_cmd = None
        self._last_cmd_time = None
        self._estop_latched = False

        self.open_can()
        self.create_timer(self.command_period_s, self.tx_timer_callback)

    def open_can(self):
        if can is None:
            self.get_logger().error("python-can is not installed. Install it on Jetson before running this node.")
            return

        try:
            self.bus = can.interface.Bus(
                channel=self.can_channel,
                interface="socketcan",
                bitrate=self.can_bitrate,
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to open SocketCAN {self.can_channel}: {exc}")
            return

        self.reader_thread = threading.Thread(target=self.can_reader_loop, daemon=True)
        self.reader_thread.start()
        self.get_logger().info(f"CAN bridge opened on {self.can_channel} at {self.can_bitrate} bps")

    def can_reader_loop(self):
        while self.running and self.bus is not None:
            try:
                msg = self.bus.recv(timeout=0.2)
            except Exception as exc:
                self.get_logger().warning(f"CAN receive error: {exc}")
                continue

            if msg is None or msg.is_extended_id:
                continue

            if msg.arbitration_id == CAN_ENCODER_ID and len(msg.data) == 8:
                self.handle_encoder(bytes(msg.data))
            elif msg.arbitration_id == CAN_IMU_ID and len(msg.data) == 8:
                self.handle_imu(bytes(msg.data))

    def handle_encoder(self, data: bytes):
        left_count, right_count = struct.unpack_from("<ii", data, 0)
        now = self.get_clock().now()

        if self.prev_left_count is None:
            self.prev_left_count = left_count
            self.prev_right_count = right_count
            self.prev_odom_time = now
            return

        dt = (now - self.prev_odom_time).nanoseconds * 1e-9
        if dt <= 0.0:
            dt = 1e-3

        delta_left = left_count - self.prev_left_count
        delta_right = right_count - self.prev_right_count

        if abs(delta_left) > self.max_encoder_delta_count or abs(delta_right) > self.max_encoder_delta_count:
            self.prev_left_count = left_count
            self.prev_right_count = right_count
            self.prev_odom_time = now
            self.x = 0.0
            self.y = 0.0
            if self.latest_fused_yaw is not None:
                self.yaw = self.latest_fused_yaw
            elif self.latest_imu_yaw is not None:
                self.yaw = self.latest_imu_yaw
            else:
                self.yaw = 0.0
            self.get_logger().warning("Encoder count jump/reset detected; wheel odom pose reset")
            self.publish_odom(now, 0.0, 0.0)
            return

        left_dist = delta_left * self.left_meter_per_count
        right_dist = delta_right * self.right_meter_per_count
        delta_s = (left_dist + right_dist) * 0.5
        delta_yaw_enc = (right_dist - left_dist) / self.wheel_track_m

        self.yaw = normalize_angle(self.yaw + delta_yaw_enc)
        self.x += delta_s * math.cos(self.yaw)
        self.y += delta_s * math.sin(self.yaw)

        linear_x = delta_s / dt
        angular_z = self.latest_gyro_z if self.latest_imu_yaw is not None else delta_yaw_enc / dt

        self.prev_left_count = left_count
        self.prev_right_count = right_count
        self.prev_odom_time = now

        self.publish_odom(now, linear_x, angular_z)

    def publish_odom(self, stamp, linear_x: float, angular_z: float):
        msg = Odometry()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.odom_frame_id
        msg.child_frame_id = self.base_frame_id

        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        msg.twist.twist.linear.x = linear_x
        msg.twist.twist.angular.z = angular_z

        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.10
        msg.twist.covariance[0] = 0.10
        msg.twist.covariance[35] = 0.10

        self.odom_pub.publish(msg)

    def gps_heading_callback(self, msg: Float32MultiArray):
        data = list(msg.data)
        if len(data) < 4:
            self.get_logger().warning("/gps/heading requires [yaw_rad, speed_mps, heading_acc_rad, valid]")
            return

        valid = float(data[3]) > 0.5
        if not valid:
            return

        self.latest_gps_heading = normalize_angle(float(data[0]))
        self.latest_gps_speed_mps = max(0.0, float(data[1]))
        self.latest_gps_heading_acc_rad = abs(float(data[2]))
        self.latest_gps_heading_stamp = self.get_clock().now()

    def gps_heading_is_fresh(self, now) -> bool:
        if not self.prefer_gps_heading:
            return False
        if self.latest_gps_heading is None or self.latest_gps_heading_stamp is None:
            return False

        age_s = (now - self.latest_gps_heading_stamp).nanoseconds * 1e-9
        if age_s > self.gps_heading_timeout_s:
            return False
        if self.latest_gps_speed_mps < self.gps_heading_speed_threshold_mps:
            return False
        if self.latest_gps_heading_acc_rad > self.gps_heading_max_accuracy_rad:
            return False
        return True

    def select_heading_yaw(self, now, imu_relative_yaw: float) -> float:
        if self.gps_heading_is_fresh(now):
            gps_yaw = self.latest_gps_heading
            self.imu_to_map_yaw_offset = normalize_angle(gps_yaw - imu_relative_yaw)
            self.latest_fused_yaw = gps_yaw
            return gps_yaw

        if self.prefer_gps_heading and self.imu_to_map_yaw_offset is not None:
            fused_yaw = normalize_angle(imu_relative_yaw + self.imu_to_map_yaw_offset)
            self.latest_fused_yaw = fused_yaw
            return fused_yaw

        self.latest_fused_yaw = imu_relative_yaw
        return imu_relative_yaw

    def handle_imu(self, data: bytes):
        yaw_x100, gyro_z_x100, roll_x100, pitch_x100 = struct.unpack_from("<hhhh", data, 0)

        yaw = math.radians(yaw_x100 / 100.0)
        gyro_z = math.radians(gyro_z_x100 / 100.0)
        roll = math.radians(roll_x100 / 100.0)
        pitch = math.radians(pitch_x100 / 100.0)

        if self.imu_yaw_offset is None:
            self.imu_yaw_offset = yaw
            self.get_logger().info("IMU yaw offset captured; wheel odom yaw starts at 0 rad")

        relative_yaw = normalize_angle(yaw - self.imu_yaw_offset)

        self.latest_imu_yaw = relative_yaw
        self.latest_gyro_z = gyro_z

        now = self.get_clock().now()
        selected_yaw = self.select_heading_yaw(now, relative_yaw)
        msg = Imu()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.imu_frame_id

        qx, qy, qz, qw = rpy_to_quaternion(roll, pitch, selected_yaw)
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw
        msg.angular_velocity.z = gyro_z

        msg.orientation_covariance[0] = 0.05
        msg.orientation_covariance[4] = 0.05
        msg.orientation_covariance[8] = 0.05
        msg.angular_velocity_covariance[8] = 0.02
        msg.linear_acceleration_covariance[0] = -1.0

        self.imu_pub.publish(msg)

    def cmd_callback(self, msg: Float32MultiArray):
        data = list(msg.data)
        if len(data) < 4:
            self.get_logger().warning("/path_tracker/cmd requires [speed_mmps, steering_deg, state, flag]")
            return

        # Store the latest command; the periodic timer holds it over on the bus.
        self._last_cmd = (
            int(round(data[0])),
            int(round(data[1] * 100.0)),
            int(round(data[2])),
            int(round(data[3])),
        )
        self._last_cmd_time = self.get_clock().now()

    def estop_callback(self, msg: Bool):
        requested = bool(msg.data)
        if requested and not self._estop_latched:
            self.get_logger().error("UI E-Stop latched; 0x010 will hold Control_Flag=E_Stop")
        elif not requested and self._estop_latched:
            self.get_logger().warn("UI E-Stop latch cleared by re-arm request")
        self._estop_latched = requested

    def tx_timer_callback(self):
        if self.bus is None:
            return

        if self._estop_latched:
            self.send_control(0, 0, 4, 255)
            return

        if self._last_cmd is None:
            return

        age_s = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        speed_mmps, steering_x100, driving_state, control_flag = self._last_cmd

        if age_s > self.command_timeout_s:
            # Upstream went stale: stop holding over the live command and send a
            # centered stop instead (do not repeat the last live command forever).
            speed_mmps = 0
            steering_x100 = 0
            driving_state = 4

        self.send_control(speed_mmps, steering_x100, driving_state, control_flag)

    def send_control(self, speed_mmps: int, steering_x100: int, driving_state: int, control_flag: int):
        payload = struct.pack(
            "<hhBBBB",
            clamp_i16(speed_mmps),
            clamp_i16(steering_x100),
            clamp_u8(driving_state),
            self.alive_counter,
            clamp_u8(control_flag),
            0,
        )
        self.alive_counter = (self.alive_counter + 1) & 0xFF

        try:
            self.bus.send(can.Message(arbitration_id=CAN_CMD_ID, data=payload, is_extended_id=False))
        except Exception as exc:
            self.get_logger().warning(f"CAN send 0x010 failed: {exc}")

    def destroy_node(self):
        self.running = False
        if self.reader_thread is not None:
            self.reader_thread.join(timeout=1.0)
        if self.bus is not None:
            self.bus.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CanBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
