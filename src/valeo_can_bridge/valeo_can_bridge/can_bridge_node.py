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


def wheel_sample_ok(dt, delta_s, dt_min_s, v_max_mps):
    """휠속 새니타이저 결정. (ok, linear_x) 반환.

    2026-06-21 bag분석: 후반주행 EKF 발산 근원은 엔코더 카운트가 아니라 CAN 콜백 버스트로 인한
    dt 붕괴(1ms, 타임스탬프 역전 dt<0 포함) → linear_x=delta_s/dt 폭발(5~122 m/s, 거리는 정상 ~15mm).
    dt<dt_min_s면 거부, dt 정상이어도 |linear_x|>v_max_mps면 비물리값으로 거부(백스톱).
    """
    if dt < dt_min_s:
        return False, 0.0
    linear_x = delta_s / dt
    return abs(linear_x) <= v_max_mps, linear_x


def launch_boost_mmps(cmd_mmps, wheel_speed_mps, stall_elapsed_s, enable, go_min_mmps,
                      stall_speed_mps, persist_s, max_s, boost_mmps, cooldown_s=0.5):
    """정지마찰(stiction) 깨는 일시 속도부스트 — 발차기 대체. 0x010 송신 직전 적용.

    bag142126: LANE_FOLLOW에서 cmd>0인데 wheel~0가 최장 8.2s(저속 PWM이 정지마찰 못 깸). 부스트 =
    멈춰서 명령은 가라는데 안 움직이면 일시적으로 속도를 올려 더 큰 PWM으로 마찰을 깨고, 움직이면
    상류가 stall_elapsed를 리셋해 정상 복귀.

    bag153603 재현: 1회성 부스트(1.5s 후 포기)가 8회 중 3회만 성공, 5회는 휠 0.00 유지→멈춤(발로
    밀어야 재출발). 사람 발차기는 갈 때까지 반복하므로, 부스트도 'on(max_s)→off(cooldown_s)' 주기로
    계속 재시도한다(단발 포기 금지). 휠이 움직이면 stall 조건이 깨져 자동 종료, 장애물이면 상류 cmd→0
    으로 자동 비활성.

    ★안전: cmd_mmps>=go_min(상류가 이미 '가라'=무장애물·무정지)일 때만 부스트한다 — 정지 의도일
    땐 절대 안 건드림(estop·timeout은 cmd=0이라 자동 제외). 충족조건:
      enable AND cmd>=go_min AND |wheel|<stall_speed(실제 정지) AND stall_elapsed>=persist
      AND 현재 주기 위상이 'on' 구간(off=cooldown 구간엔 쉬며 휠속 피드백 확인).
    반환: 부스트면 max(cmd, boost) mmps(같은 부호), 아니면 cmd 그대로. boost는 cmd 부호 따름."""
    if not (enable and abs(cmd_mmps) >= go_min_mmps
            and abs(wheel_speed_mps) < stall_speed_mps
            and stall_elapsed_s >= persist_s):
        return cmd_mmps
    # persist 이후부터 on(max_s)→off(cooldown_s) 주기를 반복. off 구간은 쉬며 마찰 재정착/피드백 확인.
    phase = (stall_elapsed_s - persist_s) % (max_s + cooldown_s)
    if phase >= max_s:
        return cmd_mmps
    boosted = max(abs(cmd_mmps), abs(boost_mmps))
    return boosted if cmd_mmps >= 0 else -boosted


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
        # 휠속 새니타이저(2026-06-21): dt 붕괴/비물리 속도 프레임을 EKF 입력 전에 거부.
        self.declare_parameter("wheel_dt_min_s", 0.004)  # ESTIMATE: dt 붕괴 거부. nominal 12~20ms
        self.declare_parameter("wheel_v_max_mps", 3.0)   # ESTIMATE: 백스톱. 설계max 1.39(5km/h), 실측 p99.9=2.7
        # 런치부스트(정지마찰 깨기, 발차기 대체): 멈춰서 명령은 가라는데 안 움직이면 일시 속도↑.
        # ★안전: cmd>=go_min(상류가 가라=무장애물)일 때만. estop·timeout(cmd=0)은 자동 제외.
        self.declare_parameter("launch_boost_enable", True)
        self.declare_parameter("launch_go_min_mps", 0.05)      # cmd 이 이상이어야 '가라' 명령
        self.declare_parameter("launch_stall_speed_mps", 0.05)  # 휠 이 미만이면 정지(stall)
        self.declare_parameter("launch_persist_s", 0.3)        # stall 이 시간 지속 후 부스트
        self.declare_parameter("launch_max_s", 1.5)            # 한 펄스의 부스트 on 지속
        self.declare_parameter("launch_cooldown_s", 0.5)       # 펄스 사이 off(쉼) 지속, 후 재시도
        self.declare_parameter("launch_boost_mps", 1.5)        # 부스트 속도(마찰 깰 PWM). ★실차 튜닝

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
        self.wheel_dt_min_s = float(self.get_parameter("wheel_dt_min_s").value)
        self.wheel_v_max_mps = float(self.get_parameter("wheel_v_max_mps").value)
        self.launch_boost_enable = bool(self.get_parameter("launch_boost_enable").value)
        self.launch_go_min_mmps = float(self.get_parameter("launch_go_min_mps").value) * 1000.0
        self.launch_stall_speed_mps = float(self.get_parameter("launch_stall_speed_mps").value)
        self.launch_persist_s = float(self.get_parameter("launch_persist_s").value)
        self.launch_max_s = float(self.get_parameter("launch_max_s").value)
        self.launch_cooldown_s = float(self.get_parameter("launch_cooldown_s").value)
        self.launch_boost_mmps = float(self.get_parameter("launch_boost_mps").value) * 1000.0
        self._wheel_reject_count = 0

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
        self._latest_wheel_speed = 0.0   # 런치부스트 stall 판정용(publish_odom서 갱신)
        self._stall_since = None         # 정지+가라명령 지속 시작 시각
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

        self.prev_left_count = left_count
        self.prev_right_count = right_count
        self.prev_odom_time = now

        # 새니타이저: dt 붕괴/비물리 속도 프레임은 발행 스킵. 위치·yaw·카운트·시간은 위에서
        # 갱신됨(카운트 유효) → EKF는 prediction으로 coast, 가짜속도 미반영.
        ok, linear_x = wheel_sample_ok(
            dt, delta_s, self.wheel_dt_min_s, self.wheel_v_max_mps)
        if not ok:
            self._wheel_reject_count += 1
            if self._wheel_reject_count % 50 == 1:
                self.get_logger().warning(
                    f"wheel odom sanitized (dt collapse/spike); reject#{self._wheel_reject_count}")
            return

        angular_z = self.latest_gyro_z if self.latest_imu_yaw is not None else delta_yaw_enc / dt
        self.publish_odom(now, linear_x, angular_z)

    def publish_odom(self, stamp, linear_x: float, angular_z: float):
        self._latest_wheel_speed = abs(linear_x)   # 런치부스트 stall 판정용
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

        # 런치부스트(정지마찰 깨기): 명령은 '가라'(speed>=go_min, 즉 무장애물·무timeout)인데 휠이
        # 정지면, stall 지속시간 누적 후 일시 속도↑로 마찰을 깬다. 움직이면 stall 타이머 리셋.
        now = self.get_clock().now()
        commanded_go = (abs(speed_mmps) >= self.launch_go_min_mmps
                        and self._latest_wheel_speed < self.launch_stall_speed_mps)
        if commanded_go:
            if self._stall_since is None:
                self._stall_since = now
            stall_elapsed = (now - self._stall_since).nanoseconds * 1e-9
        else:
            self._stall_since = None
            stall_elapsed = 0.0
        boosted = launch_boost_mmps(
            speed_mmps, self._latest_wheel_speed, stall_elapsed,
            self.launch_boost_enable, self.launch_go_min_mmps, self.launch_stall_speed_mps,
            self.launch_persist_s, self.launch_max_s, self.launch_boost_mmps,
            self.launch_cooldown_s)
        if boosted != speed_mmps:
            self.get_logger().warn(
                "런치부스트: cmd %dmm/s 정지마찰(휠%.2f, stall %.1fs) → %dmm/s"
                % (speed_mmps, self._latest_wheel_speed, stall_elapsed, int(boosted)))
        speed_mmps = int(boosted)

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
