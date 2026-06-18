#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""edge_optimizer_node: /system_metrics + /jetson/system -> /model_mode.

docs/03_architecture: edge_optimizer | /model_mode | /system_metrics.
project-report §3.5.1/§3.5.2: GPU 부하·추론 지연으로 모델 모드를 단계 전환한다.
  heavy      : 정상 (YOLO26 Heavy)
  light      : GPU>85% AND 추론>150ms
  lidar_only : GPU>95% AND 추론>300ms (AI 배제, LiDAR DBSCAN 단독)

behavior_fsm_node도 같은 임계로 운영모드 FSM을 돌리지만, 그건 안전(정지/MRM)용
이고 이 노드는 인지 모델 해상도/모드 힌트(/model_mode String)를 따로 발행한다
(아키텍처가 둘을 별 노드로 정의). 임계값은 중앙 설정에서 주입 — FSM과 동일하게.

[확인필요] 두 노드가 같은 임계를 쓰되 역할이 다르다. 실제로 yolo 노드가
/model_mode를 구독해 .engine을 swap하도록 연결할지는 장현근과 확정(현재 yolo는
내부 Heavy/Light 로직만 가짐 — project-status).
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String
from diagnostic_msgs.msg import DiagnosticStatus


def _kv(msg):
    return {kv.key: kv.value for kv in msg.values}


class EdgeOptimizerNode(Node):
    def __init__(self):
        super().__init__("edge_optimizer_node")
        self.declare_parameter("to_light_gpu_pct", 85.0)
        self.declare_parameter("to_light_latency_ms", 150.0)
        self.declare_parameter("to_lidar_gpu_pct", 95.0)
        self.declare_parameter("to_lidar_latency_ms", 300.0)
        self.declare_parameter("latency_topic", "/system_metrics")  # Float32 (어댑터 경유)
        self.declare_parameter("eval_period_s", 0.5)

        self.light_gpu = float(self.get_parameter("to_light_gpu_pct").value)
        self.light_lat = float(self.get_parameter("to_light_latency_ms").value)
        self.lidar_gpu = float(self.get_parameter("to_lidar_gpu_pct").value)
        self.lidar_lat = float(self.get_parameter("to_lidar_latency_ms").value)

        self._gpu = None
        self._lat = None

        self.pub = self.create_publisher(String, "/model_mode", 10)
        # 부팅 직후 1회 발행: yolo26_detector가 /model_mode를 구독하므로(모드 없이
        # 시작하지 않게) 초기값을 명시한다. 텔레메트리 도착 전 기본은 heavy(정상).
        self.pub.publish(String(data="heavy"))
        self.create_subscription(DiagnosticStatus, "/jetson/system", self._on_sys, 10)
        self.create_subscription(
            Float32, self.get_parameter("latency_topic").value, self._on_lat, 10)
        self.create_timer(float(self.get_parameter("eval_period_s").value), self._tick)
        self.get_logger().info(
            "edge_optimizer up: light(GPU>%.0f & lat>%.0f) lidar_only(GPU>%.0f & lat>%.0f)"
            % (self.light_gpu, self.light_lat, self.lidar_gpu, self.lidar_lat))

    def _on_sys(self, msg):
        kv = _kv(msg)
        # jetson_telemetry_node가 발행하는 키는 "gpu_percent"다(/jetson/system).
        # 기존 목록엔 그게 없어 _gpu가 영영 None -> /model_mode 미발행 버그였다.
        for key in ("gpu_percent", "gpu", "gpu_pct", "GPU", "gpu_usage"):
            if key in kv:
                try:
                    self._gpu = float(kv[key])
                except ValueError:
                    pass
                break

    def _on_lat(self, msg):
        self._lat = float(msg.data)

    def _tick(self):
        if self._gpu is None or self._lat is None:
            return  # not enough telemetry yet
        if self._gpu > self.lidar_gpu and self._lat > self.lidar_lat:
            mode = "lidar_only"
        elif self._gpu > self.light_gpu and self._lat > self.light_lat:
            mode = "light"
        else:
            mode = "heavy"
        m = String()
        m.data = mode
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = EdgeOptimizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
