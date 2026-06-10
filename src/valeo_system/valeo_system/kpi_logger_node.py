#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""kpi_logger_node: 핵심 KPI 토픽을 CSV로 적재.

docs/03_architecture: kpi_logger | (발행없음) | 전 토픽. 소프트웨어 스택:
"로깅은 rosbag2 + KPI 로거 노드(CSV)".

실제로 발행되는 스칼라 KPI만 구독해 주기적으로 한 줄(타임스탬프 + 최신값)을 CSV에
적는다. 측정되지 않은 값은 적지 않는다(빈 칸) — 임의 수치를 지어내지 않는다
(CLAUDE.md 절대규칙). 어떤 KPI를 더 남길지는 모니터링 UI(김세현)와 확정하면
구독 토픽만 늘리면 된다.

로깅 대상(현재 실제 존재 토픽):
  /path_error(Float32, m)  /route_progress(Float32, m)
  /perception/inference_latency_ms(Float32, ms; 어댑터 경유)
  /current_mode(String)    /behavior_state(String)    /model_mode(String)
"""

import csv
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class KpiLoggerNode(Node):
    def __init__(self):
        super().__init__("kpi_logger_node")
        self.declare_parameter("log_dir", os.path.expanduser("~/valeo_kpi_logs"))
        self.declare_parameter("period_s", 0.5)
        # 시작 시각은 런치에서 주입(노드 내 시계 생성 회피). 미주입 시 빈 접미사.
        self.declare_parameter("run_stamp", "")

        log_dir = os.path.expanduser(self.get_parameter("log_dir").value)
        os.makedirs(log_dir, exist_ok=True)
        stamp = self.get_parameter("run_stamp").value or "run"
        self.path = os.path.join(log_dir, "kpi_%s.csv" % stamp)

        self.cols = ["t_ros", "path_error_m", "route_progress_m",
                     "inference_latency_ms", "current_mode", "behavior_state",
                     "model_mode"]
        self.latest = {c: "" for c in self.cols}

        self._fh = open(self.path, "w", newline="")
        self._csv = csv.writer(self._fh)
        self._csv.writerow(self.cols)
        self._fh.flush()

        self.create_subscription(Float32, "/path_error",
                                 lambda m: self._set("path_error_m", m.data), 10)
        self.create_subscription(Float32, "/route_progress",
                                 lambda m: self._set("route_progress_m", m.data), 10)
        self.create_subscription(Float32, "/perception/inference_latency_ms",
                                 lambda m: self._set("inference_latency_ms", m.data), 10)
        self.create_subscription(String, "/current_mode",
                                 lambda m: self._set("current_mode", m.data), 10)
        self.create_subscription(String, "/behavior_state",
                                 lambda m: self._set("behavior_state", m.data), 10)
        self.create_subscription(String, "/model_mode",
                                 lambda m: self._set("model_mode", m.data), 10)

        self.create_timer(float(self.get_parameter("period_s").value), self._tick)
        self.get_logger().info("kpi_logger up: %s" % self.path)

    def _set(self, key, val):
        self.latest[key] = val

    def _tick(self):
        # ROS time (sim/real)에서 초 단위 타임스탬프 — 노드가 시계를 새로 만들지 않음.
        now = self.get_clock().now().nanoseconds * 1e-9
        self.latest["t_ros"] = "%.3f" % now
        self._csv.writerow([self.latest[c] for c in self.cols])
        self._fh.flush()

    def destroy_node(self):
        try:
            self._fh.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = KpiLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
