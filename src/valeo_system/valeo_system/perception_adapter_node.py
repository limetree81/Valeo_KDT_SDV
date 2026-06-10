#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""perception_adapter_node: yolo26_detector 출력 -> 소비자 기대 타입으로 변환.

기존 통합 불일치를 코드 수정 없이 잇는 어댑터다(수정 대신 신규 노드).
  yolo26_detector(장현근)  : /detections = std_msgs/Float32MultiArray
        data = [class_id, distance_m, angle_deg, confidence, mode_id, latency_ms]
        (소스 yolo26_detector.py 라인 132에서 확인 — 손추정 아님)
  소비자(can_uplink·behavior_fsm·edge_optimizer)는:
        /detections = Int32MultiArray, /system_metrics = Float32(추론지연)
  타입이 어긋나 같은 토픽명으로는 DDS가 연결되지 않는다. 어댑터가 yolo 출력을
  구독해 *다른 토픽명*으로 소비자 기대 타입을 재발행하고, 런치가 소비자 구독을
  이 토픽들로 remap한다.

[확인필요] 근본 해결은 yolo26_detector와 소비자 노드의 인터페이스 정렬(장현근↔
송승민)이다. 이 어댑터는 그 전까지의 통합 글루다.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray


class PerceptionAdapterNode(Node):
    def __init__(self):
        super().__init__("perception_adapter_node")
        self.declare_parameter("in_detections", "/detections")
        self.declare_parameter("out_detections_int", "/perception/detections_int")
        self.declare_parameter("out_latency", "/perception/inference_latency_ms")

        in_det = self.get_parameter("in_detections").value
        self.det_pub = self.create_publisher(
            Int32MultiArray, self.get_parameter("out_detections_int").value, 10)
        self.lat_pub = self.create_publisher(
            Float32, self.get_parameter("out_latency").value, 10)
        self.create_subscription(Float32MultiArray, in_det, self._on_det, 10)
        self.get_logger().info("perception_adapter up: %s(Float32MA) -> int+latency" % in_det)

    def _on_det(self, msg):
        d = msg.data
        if not d:
            return
        # data[0]=class_id, data[5]=inference_latency_ms (yolo26_detector layout)
        di = Int32MultiArray()
        di.data = [int(round(d[0]))]
        self.det_pub.publish(di)
        if len(d) > 5:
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
