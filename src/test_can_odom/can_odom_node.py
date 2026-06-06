#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster
import tf_transformations # pip install transformations 필요
import can
import struct
import math
import threading

class CanOdomNode(Node):
    def __init__(self):
        super().__init__('can_odom_node')

        # --- 파라미터 설정 (로봇 제원에 맞게 수정하세요) ---
        self.declare_parameter('wheel_radius', 0.11)  # 바퀴 반지름 (22cm / 2 = 0.11m)
        self.declare_parameter('wheel_base', 0.5)     # 양 바퀴 사이 거리 (예: 0.5m)
        self.declare_parameter('ticks_per_rev', 6700.0) # 1회전 당 엔코더 펄스 수

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value

        # --- 토픽 및 TF Publisher ---
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # --- 상태 변수 ---
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        self.prev_enc_l = 0
        self.prev_enc_r = 0
        self.is_first_msg = True
        self.last_time = self.get_clock().now()

        # --- CAN 버스 설정 ---
        try:
            self.bus = can.interface.Bus(channel='can0', bustype='socketcan')
            self.get_logger().info("CAN interface 'can0' opened successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to open CAN: {e}")
            return

        # CAN 수신을 위한 백그라운드 스레드 시작
        self.rx_thread = threading.Thread(target=self.can_rx_loop, daemon=True)
        self.rx_thread.start()

    def can_rx_loop(self):
        """CAN 버스에서 메시지를 지속적으로 읽어오는 스레드"""
        while rclpy.ok():
            msg = self.bus.recv(timeout=0.1)
            if msg is not None:
                if msg.arbitration_id == 0x020: # 엔코더 피드백 ID
                    self.process_encoder_msg(msg.data)
                elif msg.arbitration_id == 0x021: # IMU 피드백 ID
                    # 추후 센서 퓨전(robot_localization)을 위해 파싱해 IMU 토픽으로 발행 가능
                    pass

    def process_encoder_msg(self, data):
        """0x020 메시지 파싱 및 Odometry 계산"""
        if len(data) < 6:
            return

        # 구조체 파싱: '<' = Little Endian, 'i' = int32 (4바이트), 'h' = int16 (2바이트)
        current_enc_l, current_enc_r = struct.unpack('<ih', data[:6])

        # 첫 메시지는 변화량(Delta)을 구할 수 없으므로 초기값만 세팅
        if self.is_first_msg:
            self.prev_enc_l = current_enc_l
            self.prev_enc_r = current_enc_r
            self.is_first_msg = False
            self.last_time = self.get_clock().now()
            return

        # 1. Delta 틱 계산
        delta_ticks_l = current_enc_l - self.prev_enc_l
        delta_ticks_r = current_enc_r - self.prev_enc_r

        # [핵심] 16비트인 우측 엔코더의 Overflow(Over/Under) 소프트웨어 보정 로직
        if delta_ticks_r > 32767:
            delta_ticks_r -= 65536
        elif delta_ticks_r < -32768:
            delta_ticks_r += 65536

        # 상태 업데이트
        self.prev_enc_l = current_enc_l
        self.prev_enc_r = current_enc_r

        # 2. 이동 거리 변환 (미터)
        distance_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev
        dist_l = delta_ticks_l * distance_per_tick
        dist_r = delta_ticks_r * distance_per_tick

        # 3. 로봇 중심의 선속도와 각속도 계산을 위한 주행기구학
        dist_center = (dist_l + dist_r) / 2.0
        delta_theta = (dist_r - dist_l) / self.wheel_base

        # 4. 글로벌 위치(Odometry) 누적 업데이트
        self.x += dist_center * math.cos(self.theta + (delta_theta / 2.0))
        self.y += dist_center * math.sin(self.theta + (delta_theta / 2.0))
        self.theta += delta_theta

        # 속도 (Velocity) 계산
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        vx = dist_center / dt if dt > 0 else 0.0
        vth = delta_theta / dt if dt > 0 else 0.0

        # 토픽 및 TF 발행 실행
        self.publish_odometry(current_time, vx, vth)

    def publish_odometry(self, current_time, vx, vth):
        """nav_msgs/Odometry 토픽 및 TF 발행"""
        # 쿼터니언 변환 (Yaw 각도를 Quaternion으로)
        q = tf_transformations.quaternion_from_euler(0, 0, self.theta)

        # 1. TF 발행 (odom -> base_link) - SLAM Toolbox 작동의 핵심!
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(t)

        # 2. Odometry 토픽 발행
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # Pose (위치)
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]

        # Twist (속도)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = vth

        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = CanOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
