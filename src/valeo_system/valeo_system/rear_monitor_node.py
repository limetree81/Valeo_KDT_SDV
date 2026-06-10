#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""rear_monitor_node: Pi5 후방 모니터 UDP 수신 -> /rear_event.

docs/03_architecture: rear_monitor_bridge | /rear_event | UDP 9003. Pi5 후방
카메라 이벤트를 raw UDP로 받아 ROS2 토픽으로 올린다.

[확인필요] Pi5 후방 패킷 포맷 미확인 — 우선 수신 페이로드를 UTF-8 문자열로 그대로
/rear_event(std_msgs/String)에 싣는다. 실제 포맷은 Pi5 담당과 확정.
"""

import socket
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class RearMonitorNode(Node):
    def __init__(self):
        super().__init__("rear_monitor_node")
        self.declare_parameter("udp_port", 9003)
        self.port = int(self.get_parameter("udp_port").value)
        self.pub = self.create_publisher(String, "/rear_event", 10)
        threading.Thread(target=self._rx_loop, daemon=True).start()
        self.get_logger().info("rear_monitor up: UDP %d -> /rear_event" % self.port)

    def _rx_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", self.port))
        while rclpy.ok():
            try:
                data, _ = sock.recvfrom(256)
            except OSError:
                break
            msg = String()
            msg.data = data.decode("utf-8", errors="replace")
            self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RearMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
