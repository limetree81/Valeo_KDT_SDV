#!/usr/bin/env python3
# [4-3] 운영모드 FSM — 필요하면 behavior_fsm_node를 자동 실행한다.
#   합격: /current_mode 주기 발행. 페일세이프(스캔 끊김→STOP)는 수동/주입 확인.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("4-3", "behavior_fsm 운영모드 + 페일세이프")
T.require_ros()
from std_msgs.msg import String

with T.RosTester("t_4_3_fsm") as r:
    r.ensure_topic(
        "/current_mode",
        ["ros2", "run", "valeo_can_bridge", "behavior_fsm_node"],
        timeout_s=15.0,
        label="valeo_can_bridge behavior_fsm_node",
        hint="valeo_can_bridge 설치/source 상태와 /scan, /system_metrics 입력 상태 확인",
    )
    timed_modes = r.wait_for_messages(
        "/current_mode",
        String,
        min_count=3,
        timeout_s=15.0,
        label="/current_mode",
        hint="behavior_fsm_node 로그와 /scan, /system_metrics 입력 상태 확인",
    )
    modes = [m for _, m in timed_modes]
    T.info("/current_mode 최근값: %s (%d회)" % (modes[-1].data, len(modes)))
    # 장애물 입력 미연결 안내(현재 구조상 LANE_FOLLOW 고정 가능)
    if not r.has_topic("/behavior_state"):
        T.info("주의: /behavior_state 없음")
    T.inconclusive(
        "모드 발행은 확인됨. 페일세이프(센서 끊김→정지)와 과부하 전이는 자동 판정 안 함 — "
        "스캔/카메라 입력을 끊거나 부하를 올려 STOP/Light 전이를 사람이 확인하라.",
        "예: /scan 발행 중단 후 fsm_scan_timeout_ms 내 STOP 전이 관찰")
