#!/usr/bin/env python3
# [4-2] 차선 추종 파이프라인 — 필요하면 lane_fusion_node를 자동 실행한다.
#   합격: /lane/center_deviation 발행 + px_to_m 보정됨 + use_lane_correction=true.
#   ※ 현재: Pi5 포맷/환산 미보정(px_to_m=0)·use_lane_correction=false면 차선이 조향에 안 들어감(INERT).
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T
import yaml

T.header("4-2", "비전 차선 → /lane/center_deviation → 조향 반영")
s = (yaml.safe_load(open(os.path.expanduser("~/ros2_ws/config/common.yaml"))) or {}).get("shared", {})
px = float(s.get("lane_px_to_m", 0.0))
use = bool(s.get("use_lane_correction", False))
T.info("px_to_m=%s  use_lane_correction=%s" % (px, use))

T.require_ros()
from std_msgs.msg import Float32

with T.RosTester("t_4_2_lane") as r:
    r.ensure_topic(
        "/lane/center_deviation",
        ["ros2", "run", "valeo_system", "lane_fusion_node"],
        timeout_s=15.0,
        label="valeo_system lane_fusion_node",
        hint="valeo_system 설치/source 상태와 UDP 포트 충돌 여부 확인",
    )
    msgs = r.collect("/lane/center_deviation", Float32, seconds=15.0)
    T.info("/lane/center_deviation %d회 (Pi5 UDP 송신 없으면 0회)" % len(msgs))
    if not msgs:
        T.failed("ROS_NO_MSG", "차선 편차 메시지 없음 — Pi5가 UDP(9001/9002)로 안 보내거나 포맷 불일치",
                 "1) Pi5 차선 노드 UDP 송신 확인\n2) Jetson UDP 9001/9002 수신 확인\n3) config lane_packet_format/환산값 확인")
    if px == 0.0 or not use:
        T.failed("CFG_PROBLEM",
                 "차선이 제어에 반영되지 않음: px_to_m=%s(0이면 출력0), use_lane_correction=%s." % (px, use),
                 "Pi5 BEV 캘리브레이션으로 lane_px_to_m 보정 + use_lane_correction:=true")
    T.passed("차선 편차 수신 + 보정·반영 활성")
