#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""lane_fusion_node: Pi5 좌/우 차선 편차 UDP 수신 -> /lane/center_deviation.

docs/03_architecture.md 네트워크 토폴로지: Pi5가 좌/우 카메라 BEV 차선 편차+신뢰도
를 raw UDP(포트 9001/9002, 8바이트/패킷)로 Jetson에 보내고, Jetson의 lane_fusion
노드가 합쳐 ROS2 토픽 /lane/center_deviation(Float32, signed metres)로 발행한다.
navigation-pivot: 횡방향 기준을 황색 중앙선에 두고 "중앙선에서 일정 오프셋 우측 유지".

[확인필요] Pi5 측 패킷 바이트 레이아웃은 미확인이다. 기본 가정은 little-endian
float32 deviation + float32 confidence("<ff", 8바이트). px->m 환산(lane_px_to_m)도
Pi5 BEV 캘리브레이션에 의존하며 기본 0.0(미보정)이면 출력은 0 — 즉 보정이 확정되기
전까지 제어를 흔들지 않는다(안전 기본값). 실제 포맷/환산은 Pi5 담당과 확정할 것.
"""

import socket
import struct
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class LaneFusionNode(Node):
    def __init__(self):
        super().__init__("lane_fusion_node")
        self.declare_parameter("udp_port_left", 9001)
        self.declare_parameter("udp_port_right", 9002)
        self.declare_parameter("packet_format", "<ff")   # deviation, confidence
        self.declare_parameter("px_to_m", 0.0)           # [확인필요] 미보정=0 -> 출력0
        self.declare_parameter("center_offset_m", 0.0)   # 중앙선 우측 오프셋
        self.declare_parameter("publish_rate_hz", 20.0)  # docs: Pi5 20Hz

        self.fmt = self.get_parameter("packet_format").value
        self.px_to_m = float(self.get_parameter("px_to_m").value)
        self.center_offset_m = float(self.get_parameter("center_offset_m").value)
        port_l = int(self.get_parameter("udp_port_left").value)
        port_r = int(self.get_parameter("udp_port_right").value)

        self.pub = self.create_publisher(Float32, "/lane/center_deviation", 10)

        # latest (deviation_px, confidence) per side; None until a packet arrives.
        self._left = None
        self._right = None
        self._lock = threading.Lock()

        self._socks = []
        for port, side in ((port_l, "left"), (port_r, "right")):
            t = threading.Thread(target=self._rx_loop, args=(port, side), daemon=True)
            t.start()

        rate = float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(1.0 / rate if rate > 0 else 0.05, self._tick)
        self.get_logger().info(
            "lane_fusion up: UDP %d(L)/%d(R), fmt='%s', px_to_m=%.4f "
            "(0=미보정), offset=%.3f m" % (port_l, port_r, self.fmt,
                                          self.px_to_m, self.center_offset_m))

    def _rx_loop(self, port, side):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", port))
        self._socks.append(sock)
        size = struct.calcsize(self.fmt)
        while rclpy.ok():
            try:
                data, _ = sock.recvfrom(64)
            except OSError:
                break
            if len(data) < size:
                continue
            dev, conf = struct.unpack(self.fmt, data[:size])
            with self._lock:
                if side == "left":
                    self._left = (dev, conf)
                else:
                    self._right = (dev, conf)

    def _tick(self):
        with self._lock:
            left, right = self._left, self._right
        if left is None and right is None:
            return  # no lane data yet -> publish nothing (controller stays inert)

        # confidence-weighted fusion of the two sides' deviations (in px)
        num = den = 0.0
        for pair in (left, right):
            if pair is not None:
                dev_px, conf = pair
                num += dev_px * conf
                den += conf
        if den <= 0.0:
            return
        dev_px = num / den
        center_dev_m = dev_px * self.px_to_m - self.center_offset_m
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
