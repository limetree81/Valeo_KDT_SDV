#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""landmark_udp_node: Pi 랜드마크(정지선/횡단보도) 통과 이벤트 UDP 수신 -> /landmark/pass.

Pi(jetson_link.py 규약)가 정지선/횡단보도 통과를 검출하면 lane_dev와 **완전히 분리된**
별도 포트(EVENT_PORTS 9011=left/9012=right)로 매직 태그된 이벤트 패킷을 보낸다. 이 노드가
그 패킷을 받아 ROS2 토픽 /landmark/pass(std_msgs/String, 이벤트 종류)로 발행한다.
hd_path_node(item 3)가 이를 받아 종방향 station을 HD맵의 해당 정지선 station으로 부드럽게
리셋한다.

와이어 포맷은 **정본 packet.py**(Pi와 byte-identical 공유 파일)가 강제한다:
  event <4sIIBBBB (16B): magic b"LMK1" / seq u32 / t_ms u32 /
    event_type u8(0=unknown,1=stopline,2=crosswalk) / camera_id u8(0=left,1=right) /
    confidence u8 / flags u8.  packet.is_event()로 lane 패킷과 절대 혼동되지 않는다.

좌/우 카메라가 같은 통과를 둘 다 보고할 수 있고 버스트도 오므로, debounce_s 안에는 같은
종류 이벤트를 한 번만 발행해 station이 여러 번 리셋되지 않게 한다.
"""

import socket
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from valeo_system import packet


class LandmarkUdpNode(Node):
    def __init__(self):
        super().__init__("landmark_udp_node")
        # 정본 EVENT_PORTS = (9011, 9012) (jetson_link.py). lane 포트(9001/9002)와 분리.
        self.declare_parameter("udp_ports", [9011, 9012])
        self.declare_parameter("min_conf", 60)
        # 한 번 통과에 좌/우·버스트로 여러 패킷이 와도 이 시간 안엔 같은 종류 1회만 발행.
        self.declare_parameter("debounce_s", 1.0)
        self.declare_parameter("pass_topic", "/landmark/pass")

        self.ports = [int(p) for p in self.get_parameter("udp_ports").value]
        self.min_conf = int(self.get_parameter("min_conf").value)
        self.debounce_s = float(self.get_parameter("debounce_s").value)

        self._lock = threading.Lock()
        self._last_emit = {}   # event name -> last emit monotonic s

        self.pub = self.create_publisher(String, self.get_parameter("pass_topic").value, 10)
        self._socks = []
        for port in self.ports:
            t = threading.Thread(target=self._rx_loop, args=(port,), daemon=True)
            t.start()
        self.get_logger().info(
            "landmark_udp up: UDP %s, fmt='%s'(%dB, magic %r), min_conf=%d, debounce=%.1fs -> %s"
            % (self.ports, packet.EVENT_FMT, packet.EVENT_SIZE, packet.EVENT_MAGIC,
               self.min_conf, self.debounce_s, self.get_parameter("pass_topic").value))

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
            if not packet.is_event(data):
                continue   # 매직/크기 불일치(lane 패킷 등)는 버린다
            try:
                ev = packet.unpack_event(data)
            except ValueError:
                continue
            if ev["confidence"] < self.min_conf:
                continue
            self._maybe_emit(ev["event"])

    def _maybe_emit(self, name):
        now = time.monotonic()
        with self._lock:
            last = self._last_emit.get(name)
            if last is not None and (now - last) < self.debounce_s:
                return   # debounce: 같은 종류 중복 통과 패킷 무시
            self._last_emit[name] = now
        self.pub.publish(String(data=name))
        self.get_logger().info("landmark pass: %s -> /landmark/pass" % name)


def main(args=None):
    rclpy.init(args=args)
    node = LandmarkUdpNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
