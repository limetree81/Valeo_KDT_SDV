#!/usr/bin/env python3
# [4-3] 운영모드 FSM — /current_mode 발행과 페일세이프(센서 끊김→정지).
#   합격: /current_mode 주기 발행. 페일세이프(스캔 끊김→STOP)는 수동/주입 확인.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("4-3", "behavior_fsm 운영모드 + 페일세이프")
T.require_ros()
from std_msgs.msg import String

with T.RosTester("t_4_3_fsm") as r:
    if not r.has_topic("/current_mode"):
        T.failed("ROS_NO_TOPIC", "/current_mode 없음 — behavior_fsm_node 미기동",
                 "ros2 run valeo_can_bridge behavior_fsm_node")
    modes = r.collect("/current_mode", String, seconds=3.0)
    if not modes:
        T.failed("ROS_NO_MSG", "/current_mode 갱신 없음 (입력 /jetson/system·/scan 확인)")
    T.info("/current_mode 최근값: %s (%d회)" % (modes[-1].data, len(modes)))
    # 장애물 입력 미연결 안내(현재 구조상 LANE_FOLLOW 고정 가능)
    if not r.has_topic("/behavior_state"):
        T.info("주의: /behavior_state 없음")
    T.inconclusive(
        "모드 발행은 확인됨. 페일세이프(센서 끊김→정지)와 과부하 전이는 자동 판정 안 함 — "
        "스캔/카메라 입력을 끊거나 부하를 올려 STOP/Light 전이를 사람이 확인하라.",
        "예: /scan 발행 중단 후 fsm_scan_timeout_ms 내 STOP 전이 관찰")
