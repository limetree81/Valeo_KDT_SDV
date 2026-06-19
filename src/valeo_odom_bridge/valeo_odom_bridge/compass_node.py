#!/usr/bin/env python3
"""compass_node — MicoAir MG-A01 의 QMC5883L 지자기로 절대 방위(yaw) 발행.

I2C(기본 bus7, addr 0x0D)에서 자기장 X/Y를 읽어, 하드아이언 오프셋 보정 후
나침반 헤딩(자북 기준 CW)을 계산하고, 자기편차를 더해 진북 기준으로 바꾼 뒤
ENU yaw(East=0, CCW+)로 변환해 sensor_msgs/Imu(orientation=yaw)로 발행한다.
모니터링용 자북 헤딩(도)은 Float32 로도 발행한다.

캘리브레이션(하드아이언 오프셋/변환)은 tools/mag_calibrate.py 로 구한다.
[2026-06-16 실측] offset=(149.5,-252.5), heading=atan2(-X',-Y'), 폰 195° vs 199.5°.

규약:
  나침반 heading = atan2(-(X-x_off), -(Y-y_off))  [도, 0..360, 자북 CW]
  진북 heading   = 나침반 heading + declination_deg   (동편차 +)
  ENU yaw(도)    = 90 - 진북 heading + yaw_offset_deg  (East=0, CCW+)
                  ※ yaw_offset_deg 기본 90 = 센서 장착 보정(코드에 실제 가산됨).
선언 부호/편차는 실외에서 GPS course heading(진북 ENU의 사실상 ground truth)과
대조해 잠그는 것을 권장(파라미터로 노출).
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

try:
    import smbus2
except ImportError:  # pragma: no cover - HW 의존
    smbus2 = None


def yaw_to_quat_zw(yaw_rad):
    return math.sin(yaw_rad * 0.5), math.cos(yaw_rad * 0.5)


class CompassNode(Node):
    def __init__(self):
        super().__init__('compass_node')

        self.declare_parameter('i2c_bus', 7)
        self.declare_parameter('i2c_addr', 0x0D)
        self.declare_parameter('x_offset', 149.5)        # 하드아이언(캘리브)
        self.declare_parameter('y_offset', -252.5)
        self.declare_parameter('declination_deg', -9.0)  # 대구 자기편차(동편차 +)
        self.declare_parameter('yaw_offset_deg', 90.0)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('yaw_stddev_deg', 5.0)    # EKF 융합용 yaw 표준편차

        self.bus_id = int(self.get_parameter('i2c_bus').value)
        self.addr = int(self.get_parameter('i2c_addr').value)
        self.x_off = float(self.get_parameter('x_offset').value)
        self.y_off = float(self.get_parameter('y_offset').value)
        self.decl = float(self.get_parameter('declination_deg').value)
        self.yaw_offset = math.radians(float(self.get_parameter('yaw_offset_deg').value))
        self.frame_id = self.get_parameter('frame_id').value
        rate = float(self.get_parameter('publish_rate_hz').value)
        yaw_std = math.radians(float(self.get_parameter('yaw_stddev_deg').value))
        self.yaw_var = yaw_std * yaw_std

        self.imu_pub = self.create_publisher(Imu, '/imu/mag', 10)
        self.heading_pub = self.create_publisher(Float32, '/compass/heading_deg', 10)

        if smbus2 is None:
            self.get_logger().error('smbus2 미설치 — compass 비활성')
            self.bus = None
            return
        try:
            self.bus = smbus2.SMBus(self.bus_id)
            self.bus.write_byte_data(self.addr, 0x0B, 0x01)  # set/reset period
            self.bus.write_byte_data(self.addr, 0x09, 0x1D)  # 연속,200Hz,8G,OSR512
            self.get_logger().info(
                'compass_node up: bus=%d addr=0x%02X offset=(%.1f,%.1f) decl=%.1f°'
                % (self.bus_id, self.addr, self.x_off, self.y_off, self.decl))
        except Exception as exc:
            self.get_logger().error('QMC5883L 초기화 실패: %s' % exc)
            self.bus = None
            return

        self.create_timer(1.0 / rate if rate > 0 else 0.05, self._tick)

    def _read_xy(self):
        d = self.bus.read_i2c_block_data(self.addr, 0x00, 6)
        x = d[0] | (d[1] << 8)
        y = d[2] | (d[3] << 8)
        if x > 32767:
            x -= 65536
        if y > 32767:
            y -= 65536
        return x, y

    def _tick(self):
        if self.bus is None:
            return
        try:
            x, y = self._read_xy()
        except OSError as exc:
            self.get_logger().warn('I2C 읽기 실패: %s' % exc, throttle_duration_sec=2.0)
            return
        cx, cy = x - self.x_off, y - self.y_off
        # 자북 헤딩(CW from North): 실측으로 확정된 변환 atan2(-X', -Y')
        heading = (math.degrees(math.atan2(-cx, -cy)) + 360.0) % 360.0
        self.heading_pub.publish(Float32(data=float(heading)))

        # 진북 → ENU yaw(East=0, CCW+)
        enu_yaw = math.radians(90.0 - (heading + self.decl)) + self.yaw_offset
        enu_yaw = math.atan2(math.sin(enu_yaw), math.cos(enu_yaw))
        z, w = yaw_to_quat_zw(enu_yaw)

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation.z = z
        msg.orientation.w = w
        # yaw만 신뢰: roll/pitch 큰 분산, yaw는 파라미터. (행우선 [r,p,y] 대각)
        msg.orientation_covariance = [1e6, 0.0, 0.0,
                                      0.0, 1e6, 0.0,
                                      0.0, 0.0, self.yaw_var]
        msg.angular_velocity_covariance[0] = -1.0     # 미제공
        msg.linear_acceleration_covariance[0] = -1.0  # 미제공
        self.imu_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CompassNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
