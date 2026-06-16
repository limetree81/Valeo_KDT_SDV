#!/usr/bin/env python3
# [5-1] 계획·제어 통합 — reference_path 생성과 제어 명령의 타당성.
#   SIL/실차 어디서나: 시스템이 떠 있는 상태에서 실행.
#   합격: /reference_path 생성, /path_tracker/cmd 발행, 조향이 max_steer 이내.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T
import yaml

T.header("5-1", "계획(reference_path) + 제어(path_tracker/cmd)")
s = (yaml.safe_load(open(os.path.expanduser("~/ros2_ws/config/common.yaml"))) or {}).get("shared", {})
max_steer = float(s.get("max_steer_deg", 30.0))

T.require_ros()
from nav_msgs.msg import Path
from std_msgs.msg import Float32MultiArray

with T.RosTester("t_5_1_pc") as r:
    if not r.has_topic("/reference_path"):
        T.failed("ROS_NO_TOPIC", "/reference_path 없음 — hd_path_node 미기동(또는 hd_map_enabled=false)",
                 "system_sil.launch 또는 system.launch 기동 후 실행")
    paths = r.collect("/reference_path", Path, seconds=2.0)
    if not paths or len(paths[-1].poses) < 2:
        T.failed("VAL_RANGE", "reference_path가 비었거나 너무 짧음 (route_link_ids/HD맵 확인)")
    T.info("/reference_path 정점 %d개" % len(paths[-1].poses))

    if not r.has_topic("/path_tracker/cmd"):
        T.failed("ROS_NO_TOPIC", "/path_tracker/cmd 없음 — pure_pursuit_node 미기동/ego_pose 없음",
                 "ego_pose(3-1)와 reference_path가 모두 있어야 제어가 동작")
    cmds = r.collect("/path_tracker/cmd", Float32MultiArray, seconds=3.0)
    if not cmds:
        T.failed("ROS_NO_MSG", "/path_tracker/cmd 없음 — pure_pursuit가 명령을 못 냄(ego_pose 미수신?)")
    steers = [abs(c.data[1]) for c in cmds if len(c.data) > 1]
    mx = max(steers) if steers else 0.0
    T.info("/path_tracker/cmd %d회, 최대 |조향|=%.1f deg (한계 %.1f)" % (len(cmds), mx, max_steer))
    if mx > max_steer + 0.5:
        T.failed("VAL_RANGE", "조향 명령 %.1f가 max_steer_deg(%.1f) 초과 — 클램프/계산 확인" % (mx, max_steer))
    T.passed("경로 생성 + 제어 명령 타당(조향 한계 이내)")
