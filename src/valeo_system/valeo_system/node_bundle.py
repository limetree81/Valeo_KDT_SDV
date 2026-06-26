#!/usr/bin/env python3
"""node_bundle: 가벼운(오버헤드 지배) ROS 노드 여러 개를 한 프로세스에서 실행.

목적(2026-06-21 CPU 조사): 노드 스프롤(~28 Python 노드)의 per-process 오버헤드(인터프리터 RAM,
DDS 디스커버리, idle executor wakeup)를 줄인다. 가벼운 노드를 한 프로세스 MultiThreadedExecutor로
묶어 RAM·오버헤드를 회수한다.

★한계(반드시 인지):
  - **GIL**: 한 프로세스 내 Python 노드는 GIL을 공유 → CPU 바운드 작업은 병렬화 안 됨. 따라서
    무거운 노드(yolo/occupancy/lidar_clusterer)는 절대 묶지 말 것(별도 프로세스=true 병렬). 가벼운
    오버헤드-지배 노드만 묶어야 이득.
  - **하드웨어/블로킹 금지**: CAN(can_bridge/can_uplink/datum)·시리얼(ubx_fix)·카메라(camera)·
    드라이버(sllidar)는 자체 스레드/블로킹 I/O가 있어 제외.
  - **격리 상실**: 번들 한 노드가 죽으면 같은 프로세스 전부 다운(respawn 격리 X). 안전-크리티컬
    노드(odom_to_ego/hd_path/behavior_fsm/obstacle_reaction/pure_pursuit)는 묶지 않는다.

파라미터: 각 노드는 자기 노드명 네임스페이스로 launch가 주입한 --params-file에서 읽는다.
"""
import rclpy
from rclpy.executors import MultiThreadedExecutor

# POC 대상: 진짜 비-안전·경량 노드만. edge_optimizer는 /model_mode 모드제어(안전 관련)라 제외(격리 유지).
from valeo_system.perception_adapter_node import PerceptionAdapterNode
from valeo_system.kpi_logger_node import KpiLoggerNode


def main(args=None):
    rclpy.init(args=args)
    nodes = [PerceptionAdapterNode(), KpiLoggerNode()]
    ex = MultiThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        for n in nodes:
            n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
