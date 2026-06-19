#!/usr/bin/env python3

import math
import struct
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Float32MultiArray
import serial


UBX_SYNC_1 = 0xB5
UBX_SYNC_2 = 0x62

UBX_CLASS_NAV = 0x01
UBX_ID_NAV_PVT = 0x07
UBX_NAV_PVT_LEN = 92


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_deg_north_to_enu_yaw_rad(heading_deg: float) -> float:
    return normalize_angle(math.radians(90.0 - heading_deg))


class UbxFixBridge(Node):
    def __init__(self):
        super().__init__('ubx_fix_bridge')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('frame_id', 'gps_link')

        self.port = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        self.frame_id = self.get_parameter('frame_id').value

        self.fix_pub = self.create_publisher(NavSatFix, '/fix', 10)
        self.heading_pub = self.create_publisher(Float32MultiArray, '/gps/heading', 10)

        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baud,
            timeout=0.01
        )

        # 시작 시 GPS 모듈 설정: 10Hz + SBAS 활성화 후 플래시 저장
        self._configure_module()

        self.buffer = bytearray()
        self.rx_pvt_count = 0
        self.valid_fix_count = 0

        self.timer = self.create_timer(0.005, self.read_serial)
        self.debug_timer = self.create_timer(1.0, self.print_debug)

        self.get_logger().info(
            f'UBX fix bridge started. port={self.port}, baud={self.baud}'
        )

    def _ubx_packet(self, cls, id_, payload):
        body = bytes([cls, id_]) + struct.pack('<H', len(payload)) + payload
        ck_a = ck_b = 0
        for b in body:
            ck_a = (ck_a + b) & 0xFF
            ck_b = (ck_b + ck_a) & 0xFF
        return bytes([0xB5, 0x62]) + body + bytes([ck_a, ck_b])

    def _configure_module(self):
        # UBX-CFG-RATE: measRate=100ms(10Hz), navRate=1, timeRef=1(GPS time)
        rate_pkt = self._ubx_packet(0x06, 0x08, struct.pack('<HHH', 100, 1, 1))
        self.ser.write(rate_pkt)
        time.sleep(0.3)

        # UBX-CFG-SBAS: enable=1, usage=range+diffCorr+integrity(0x07), maxSBAS=3, scanAll
        sbas_pkt = self._ubx_packet(
            0x06, 0x16,
            struct.pack('<BBBBI', 0x01, 0x07, 3, 0x00, 0x00000000)
        )
        self.ser.write(sbas_pkt)
        time.sleep(0.3)

        # UBX-CFG-CFG: save all sections to BBR+Flash+EEPROM
        cfg_pkt = self._ubx_packet(
            0x06, 0x09,
            struct.pack('<IIIB', 0x00000000, 0x0000FFFF, 0x00000000, 0x07)
        )
        self.ser.write(cfg_pkt)
        time.sleep(0.5)

        self.get_logger().info('GPS module configured: 10Hz + SBAS enabled, saved to flash')

    def read_serial(self):
        data = self.ser.read(512)
        if data:
            self.buffer.extend(data)
            self.parse_buffer()

    def parse_buffer(self):
        while True:
            if len(self.buffer) < 8:
                return

            start = self.buffer.find(bytes([UBX_SYNC_1, UBX_SYNC_2]))
            if start < 0:
                self.buffer.clear()
                return

            if start > 0:
                del self.buffer[:start]

            if len(self.buffer) < 6:
                return

            msg_class = self.buffer[2]
            msg_id = self.buffer[3]
            length = self.buffer[4] | (self.buffer[5] << 8)

            total_len = 6 + length + 2
            if len(self.buffer) < total_len:
                return

            packet = self.buffer[:total_len]
            del self.buffer[:total_len]

            if not self.checksum_ok(packet):
                continue

            payload = packet[6:6 + length]

            if msg_class == UBX_CLASS_NAV and msg_id == UBX_ID_NAV_PVT:
                if length == UBX_NAV_PVT_LEN:
                    self.handle_nav_pvt(payload)

    def checksum_ok(self, packet):
        ck_a = 0
        ck_b = 0

        for b in packet[2:-2]:
            ck_a = (ck_a + b) & 0xFF
            ck_b = (ck_b + ck_a) & 0xFF

        return ck_a == packet[-2] and ck_b == packet[-1]

    def handle_nav_pvt(self, p):
        self.rx_pvt_count += 1

        fix_type = p[20]
        flags = p[21]
        num_sv = p[23]

        lon_raw = struct.unpack_from('<i', p, 24)[0]
        lat_raw = struct.unpack_from('<i', p, 28)[0]
        height_msl_raw = struct.unpack_from('<i', p, 36)[0]
        h_acc_raw = struct.unpack_from('<I', p, 40)[0]
        v_acc_raw = struct.unpack_from('<I', p, 44)[0]
        g_speed_raw = struct.unpack_from('<i', p, 60)[0]
        head_mot_raw = struct.unpack_from('<i', p, 64)[0]
        head_acc_raw = struct.unpack_from('<I', p, 72)[0]

        latitude = lat_raw * 1e-7
        longitude = lon_raw * 1e-7
        altitude = height_msl_raw * 0.001

        h_acc_m = h_acc_raw * 0.001
        v_acc_m = v_acc_raw * 0.001
        ground_speed_mps = g_speed_raw * 0.001
        heading_deg = head_mot_raw * 1e-5
        heading_acc_rad = math.radians(head_acc_raw * 1e-5)
        heading_yaw_rad = heading_deg_north_to_enu_yaw_rad(heading_deg)

        gnss_fix_ok = (flags & 0x01) != 0

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.latitude = latitude
        msg.longitude = longitude
        msg.altitude = altitude

        if gnss_fix_ok and fix_type >= 2:
            msg.status.status = NavSatStatus.STATUS_FIX
            self.valid_fix_count += 1
        else:
            msg.status.status = NavSatStatus.STATUS_NO_FIX

        msg.status.service = NavSatStatus.SERVICE_GPS

        msg.position_covariance[0] = h_acc_m * h_acc_m
        msg.position_covariance[4] = h_acc_m * h_acc_m
        msg.position_covariance[8] = v_acc_m * v_acc_m
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self.fix_pub.publish(msg)
        heading_msg = Float32MultiArray()
        heading_msg.data = [
            float(heading_yaw_rad),
            float(ground_speed_mps),
            float(heading_acc_rad),
            1.0 if (gnss_fix_ok and fix_type >= 2) else 0.0,
        ]
        self.heading_pub.publish(heading_msg)

        self.last_fix_type = fix_type
        self.last_num_sv = num_sv
        self.last_lat = latitude
        self.last_lon = longitude
        self.last_h_acc = h_acc_m
        self.last_v_acc = v_acc_m
        self.last_gnss_fix_ok = gnss_fix_ok
        self.last_ground_speed_mps = ground_speed_mps
        self.last_heading_deg = heading_deg
        self.last_heading_acc_deg = math.degrees(heading_acc_rad)

    def print_debug(self):
        fix_type = getattr(self, 'last_fix_type', None)
        num_sv = getattr(self, 'last_num_sv', None)
        lat = getattr(self, 'last_lat', 0.0)
        lon = getattr(self, 'last_lon', 0.0)
        h_acc = getattr(self, 'last_h_acc', 0.0)
        gnss_ok = getattr(self, 'last_gnss_fix_ok', False)
        ground_speed_mps = getattr(self, 'last_ground_speed_mps', 0.0)
        heading_deg = getattr(self, 'last_heading_deg', 0.0)
        heading_acc_deg = getattr(self, 'last_heading_acc_deg', 0.0)

        self.get_logger().info(
            f'RX_PVT={self.rx_pvt_count} VALID={self.valid_fix_count} | '
            f'fix_type={fix_type} gnss_ok={gnss_ok} sv={num_sv} | '
            f'lat={lat:.7f} lon={lon:.7f} hAcc={h_acc:.2f}m | '
            f'gSpeed={ground_speed_mps:.2f}mps headMot={heading_deg:.2f}deg '
            f'headAcc={heading_acc_deg:.2f}deg'
        )


def main(args=None):
    rclpy.init(args=args)
    node = UbxFixBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
