#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""perception_adapter_node: yolo26_detector의 추론지연을 KPI/edge_optimizer 토픽으로 릴레이.

  yolo26_detector(장현근)  : /detections = std_msgs/Float32MultiArray
        data = [class_id, distance_m, angle_deg, confidence, mode_id, latency_ms]

검출(detection) 포맷 합의 결과: 정본은 위 Float32MultiArray 6요소다. can_uplink가
/detections를 이 타입 그대로 직접 구독하므로(하드웨어·SIL 동일) 검출 타입 변환은
불필요하다 — 과거 Int32 변환(/perception/detections_int)은 구독 소비자가 없어
제거했다. 남은 역할은 추론지연 릴레이뿐이다: /detections[5](latency_ms)를
/perception/inference_latency_ms(Float32)로 재발행해 kpi_logger·edge_optimizer가 구독한다.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray


class PerceptionAdapterNode(Node):
    def __init__(self):
        super().__init__("perception_adapter_node")
        self.declare_parameter("in_detections", "/detections")
        self.declare_parameter("out_latency", "/perception/inference_latency_ms")

        in_det = self.get_parameter("in_detections").value
        self.lat_pub = self.create_publisher(
            Float32, self.get_parameter("out_latency").value, 10)
        self.create_subscription(Float32MultiArray, in_det, self._on_det, 10)
        self.get_logger().info("perception_adapter up: %s[5] -> inference_latency_ms" % in_det)

    def _on_det(self, msg):
        d = msg.data
        if not d or len(d) <= 5:
            return
        # data[5]=inference_latency_ms (yolo26_detector layout)
        lat = Float32()
        lat.data = float(d[5])
        self.lat_pub.publish(lat)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
