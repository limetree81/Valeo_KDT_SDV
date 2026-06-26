#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""lane_fusion_node: Pi5 좌/우 차선 거리 UDP 수신 -> /lane/center_deviation.

docs/03_architecture.md 네트워크 토폴로지: Pi5가 좌/우 카메라 BEV 차선 측정값을
raw UDP(포트 9001/9002)로 Jetson에 보내고, Jetson의 lane_fusion 노드가 좌/우를
하나의 부호편차로 합쳐 ROS2 토픽 /lane/center_deviation(Float32, signed metres)로
발행한다. navigation-pivot: 횡방향 기준을 차선 중앙에 두고 "중앙선에서 일정 오프셋
우측 유지".

와이어 포맷(정본)은 packet.py가 강제한다: little-endian 12바이트 `<IIhBB`
    seq uint32 / t_ms uint32 / lane_x_mm int16 / confidence uint8 / camera_id uint8
lane_x_mm = 차-측면→차선 거리(mm, 중앙 정렬 시 centered_distance_mm≈1190). 좌/우
거리를 부호편차로 변환하는 융합(신선도/홀드/슬루레이트 클램프)은 lane_fusion.LaneFusion
이 담당한다(udp_receiver.py가 같은 경로의 참조 수신기). 부호: delta>0 = 우드리프트.
"""

import socket
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32

from valeo_system import packet
from valeo_system.lane_fusion import LaneFusion


class LaneFusionNode(Node):
    def __init__(self):
        super().__init__("lane_fusion_node")
        self.declare_parameter("udp_port_left", 9001)
        self.declare_parameter("udp_port_right", 9002)
        # LaneFusion 파라미터 (정본 기본값 = config/common.yaml lane_* 와 동일).
        self.declare_parameter("centered_distance_mm", 1190.0)
        self.declare_parameter("min_conf", 60)
        self.declare_parameter("stale_after_ms", 120.0)
        self.declare_parameter("hold_timeout_ms", 300.0)
        self.declare_parameter("max_lateral_speed_mmps", 1500.0)
        self.declare_parameter("single_side_max_dev_mm", 600.0)  # 단측 발산 클램프(차로 반폭)
        self.declare_parameter("center_offset_m", 0.0)   # 중앙선 우측 오프셋
        self.declare_parameter("publish_rate_hz", 20.0)  # docs: Pi5 20Hz

        port_l = int(self.get_parameter("udp_port_left").value)
        port_r = int(self.get_parameter("udp_port_right").value)
        self.center_offset_m = float(self.get_parameter("center_offset_m").value)

        self._fusion = LaneFusion(
            centered_distance_mm=float(self.get_parameter("centered_distance_mm").value),
            min_conf=int(self.get_parameter("min_conf").value),
            stale_after_ms=float(self.get_parameter("stale_after_ms").value),
            hold_timeout_ms=float(self.get_parameter("hold_timeout_ms").value),
            max_lateral_speed_mmps=float(self.get_parameter("max_lateral_speed_mmps").value),
            single_side_max_dev_mm=float(self.get_parameter("single_side_max_dev_mm").value),
        )
        self._lock = threading.Lock()   # LaneFusion은 비재진입 -> update/estimate 직렬화

        self.pub = self.create_publisher(Float32, "/lane/center_deviation", 10)
        # lane 각도(BEV 기울기 deg, 확장 14B 패킷) — yaw 보조용. 좌/우 신선분 평균 발행.
        #   (구형 12B 패킷이면 angle=0으로 와서 사실상 발행 안 함에 가깝다.)
        self.pub_angle = self.create_publisher(Float32, "/lane/center_angle", 10)
        # 현재 신선한 전방 차선 카메라 수(0..2) — can_uplink가 0x103 Camera_Status로 중계.
        self.pub_cams = self.create_publisher(Int32, "/lane/cameras_online", 10)
        self._ang = {}  # camera_id -> (deg, rx_ms)
        self._min_conf = int(self.get_parameter("min_conf").value)
        self._stale_ms = float(self.get_parameter("stale_after_ms").value)

        self._socks = []
        for port in (port_l, port_r):
            t = threading.Thread(target=self._rx_loop, args=(port,), daemon=True)
            t.start()

        rate = float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(1.0 / rate if rate > 0 else 0.05, self._tick)
        self.get_logger().info(
            "lane_fusion up: UDP %d(L)/%d(R), fmt='%s'(%dB), centered=%.0fmm, "
            "min_conf=%d, offset=%.3f m" % (
                port_l, port_r, packet.PACKET_FMT, packet.PACKET_SIZE,
                self._fusion.centered, self._fusion.min_conf, self.center_offset_m))

    def _now_ms(self):
        # 융합 시간창은 CONSUMER(수신측) 시계 = 패킷 도착 시각으로 비교한다
        # (Pi의 t_ms는 프로세스별이라 카메라 간 비교 불가). lane_fusion.py 참조.
        return time.monotonic() * 1000.0

    def _rx_loop(self, port):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", port))
        self._socks.append(sock)
        while rclpy.ok():
            try:
                data, _ = sock.recvfrom(64)
            except OSError:
                break
            try:
                p = packet.unpack(data)
            except (ValueError, struct.error):
                continue  # 크기/포맷 불일치 패킷은 버린다
            # lane_x_mm = 차-측면→차선 거리(mm). 좌=0/우=1만 융합(후방=2 무시).
            with self._lock:
                self._fusion.update(p["camera_id"], p["lane_x_mm"],
                                    p["confidence"], self._now_ms())
                if p["confidence"] >= self._min_conf and p["camera_id"] in (0, 1):
                    self._ang[p["camera_id"]] = (p["lane_angle_deg"], self._now_ms())

    def _tick(self):
        now_ms = self._now_ms()
        # lane 각도(좌/우 신선 평균) — lateral 추정과 독립으로 발행
        fresh = [d for _cam, (d, t) in self._ang.items() if now_ms - t <= self._stale_ms]
        if fresh:
            am = Float32()
            am.data = float(sum(fresh) / len(fresh))
            self.pub_angle.publish(am)
        with self._lock:
            est = self._fusion.estimate(now_ms)
        # 카메라 생존 수: 이번 추정에 실제로 쓰인 신선 측정 기준(both=2, left/right=1,
        # hold/none=0). delta_mm 조기 반환 전에 매 틱 발행해 둘 다 끊기면 0도 나간다.
        cams = Int32()
        cams.data = {"both": 2, "left": 1, "right": 1}.get(est.source, 0)
        self.pub_cams.publish(cams)
        if est.delta_mm is None:
            return  # 신선/홀드 모두 없음 -> 발행 안 함(제어는 타임아웃 후 자체 유지)

        center_dev_m = est.delta_mm / 1000.0 - self.center_offset_m
        msg = Float32()
        msg.data = float(center_dev_m)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
