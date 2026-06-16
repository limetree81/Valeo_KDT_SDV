#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
import smbus2
import math
import time

class CompassStreamer(Node):
    def __init__(self):
        super().__init__('compass_streamer')

        # 1. AMCL 초기 위치 주입을 위한 Publisher 설정
        self.publisher_ = self.create_publisher(
            PoseWithCovarianceStamped,
            '/initialpose',
            10
        )

        # 2. QMC5883L I2C 버스 및 주소 설정
        self.bus = smbus2.SMBus(7)
        self.address = 0x0D

        # [성공하신 고정 오프셋 값 적용]
        self.x_offset = 2940.0
        self.y_offset = 1416.0

        # 3. 센서 깨우기
        try:
            self.bus.write_byte_data(self.address, 0x09, 0x1D)
            self.get_logger().info("지자계 센서(QMC5883L) 실시간 스트리밍 시작!")
        except Exception as e:
            self.get_logger().error(f"센서 연결 실패: {e}")

        # 4. 타이머 설정: 0.1초(10Hz)마다 주행각을 계속 계산하고 출력하도록 설정
        # (이전 코드와 달리 타이머를 파괴하지 않고 무한 반복합니다)
        self.timer = self.create_timer(0.1, self.stream_orientation)

    def stream_orientation(self):
        try:
            # 센서 데이터 읽기
            data = self.bus.read_i2c_block_data(self.address, 0x00, 6)

            x = data[0] | (data[1] << 8)
            y = data[2] | (data[3] << 8)
            if x > 32767: x -= 65536
            if y > 32767: y -= 65536

            # 보정 적용
            x_calibrated = x - self.x_offset
            y_calibrated = y - self.y_offset

            # 방위각 계산
            heading_rad = math.atan2(y_calibrated, x_calibrated)
            heading_deg = math.degrees(heading_rad)
            if heading_deg < 0:
                heading_deg += 360

            # 5. 터미널 창에 실시간 각도 무한 출력
            print(f"현재 방위각: {heading_deg:6.1f}° | Rad: {heading_rad:.3f} | X: {x_calibrated:5.0f} Y: {y_calibrated:5.0f}", end="\r")

            # 6. ROS 2 토픽 발행 (AMCL이 필요한 경우 실시간으로 동기화)
            msg = PoseWithCovarianceStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'

            msg.pose.pose.position.x = 0.0
            msg.pose.pose.position.y = 0.0
            msg.pose.pose.position.z = 0.0

            msg.pose.pose.orientation.z = math.sin(heading_rad / 2.0)
            msg.pose.pose.orientation.w = math.cos(heading_rad / 2.0)

            msg.pose.covariance[0] = 0.25
            msg.pose.covariance[7] = 0.25
            msg.pose.covariance[35] = 0.06

            self.publisher_.publish(msg)

        except Exception as e:
            print(f"\n데이터 읽기 실패: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = CompassStreamer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n실시간 측정을 종료합니다.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
