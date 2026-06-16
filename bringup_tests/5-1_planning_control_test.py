#!/usr/bin/env python3
# [5-1] 계획·제어 통합 — reference_path 생성과 제어 명령의 타당성.
#   SIL/실차 어디서나: system_sil.launch.py 또는 system.launch.py 실행 상태에서 확인.
#   합격: /reference_path 생성, /path_tracker/cmd_raw 및 게이트 후 /path_tracker/cmd 발행,
#         조향이 max_steer 이내.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T
import yaml

T.header("5-1", "계획(reference_path) + 제어(cmd_raw→cmd 게이트)")
s = (yaml.safe_load(open(os.path.expanduser("~/ros2_ws/config/common.yaml"))) or {}).get("shared", {})
max_steer = float(s.get("max_steer_deg", 30.0))

T.require_ros()
from nav_msgs.msg import Path
from std_msgs.msg import Float32MultiArray

with T.RosTester("t_5_1_pc") as r:
    if not r.has_topic("/reference_path"):
        T.failed(
            "ROS_NO_TOPIC",
            "/reference_path 없음 — 계획 기준 경로 출력이 없음",
            "1) SIL: ros2 launch valeo_system system_sil.launch.py\n"
            "2) 실차: ros2 launch valeo_system system.launch.py\n"
            "3) hd_map_enabled, map_path, route_link_ids 설정 확인",
        )
    paths = r.collect("/reference_path", Path, seconds=5.0)
    if not paths or len(paths[-1].poses) < 2:
        T.failed("VAL_RANGE", "reference_path가 비었거나 너무 짧음 (route_link_ids/HD맵 확인)")
    T.info("/reference_path 정점 %d개" % len(paths[-1].poses))

    if not r.has_topic("/path_tracker/cmd_raw"):
        T.failed(
            "ROS_NO_TOPIC",
            "/path_tracker/cmd_raw 없음 — pure_pursuit 입력 조건이 충족되지 않음",
            "1) /reference_path가 비어 있지 않은지 확인\n"
            "2) /ego_pose가 들어오는지 확인\n"
            "3) pure_pursuit_node 로그 확인",
        )
    raw_cmds = r.collect("/path_tracker/cmd_raw", Float32MultiArray, seconds=5.0)
    if not raw_cmds:
        T.failed("ROS_NO_MSG", "/path_tracker/cmd_raw 없음 — pure_pursuit가 명령을 못 냄(ego_pose 미수신?)")

    raw_steers = [abs(c.data[1]) for c in raw_cmds if len(c.data) > 1]
    raw_mx = max(raw_steers) if raw_steers else 0.0
    T.info("/path_tracker/cmd_raw %d회, 최대 |조향|=%.1f deg (한계 %.1f)"
           % (len(raw_cmds), raw_mx, max_steer))
    if raw_mx > max_steer + 0.5:
        T.failed("VAL_RANGE", "raw 조향 명령 %.1f가 max_steer_deg(%.1f) 초과 — pure_pursuit 클램프 확인" %
                 (raw_mx, max_steer))

    if not r.has_topic("/path_tracker/cmd"):
        T.failed(
            "WIRING_GAP",
            "/path_tracker/cmd 없음 — 안전 게이트 후 최종 제어 명령 출력이 없음",
            "pure_pursuit_node는 /path_tracker/cmd_raw를 내고 obstacle_reaction_node가 /path_tracker/cmd로 게이트한다",
        )
    cmds = r.collect("/path_tracker/cmd", Float32MultiArray, seconds=5.0)
    if not cmds:
        T.failed("ROS_NO_MSG", "/path_tracker/cmd 없음 — obstacle_reaction_node가 게이트 후 명령을 못 냄")
    steers = [abs(c.data[1]) for c in cmds if len(c.data) > 1]
    mx = max(steers) if steers else 0.0
    T.info("/path_tracker/cmd %d회, 최대 |조향|=%.1f deg (한계 %.1f)" % (len(cmds), mx, max_steer))
    if mx > max_steer + 0.5:
        T.failed("VAL_RANGE", "게이트 후 조향 명령 %.1f가 max_steer_deg(%.1f) 초과 — 게이트/계산 확인" % (mx, max_steer))
    T.passed("경로 생성 + raw 제어 + 안전 게이트 후 명령 타당(조향 한계 이내)")
