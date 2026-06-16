#!/usr/bin/env python3
# [3-2] 프레임/데이텀 정합 — map→odom→base TF 사슬과 datum 설정.
#   합격: TF map→base 조회 가능. datum/오프셋 정합은 사람이 확인(핵심 미해결 과제).
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("3-2", "프레임 사슬(map→odom→base) + datum 정합")
T.require_ros()
import rclpy
from rclpy.node import Node
import tf2_ros

rclpy.init()
node = Node("t_3_2_tf")
buf = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buf, node)

end = time.time() + 3.0
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)

import yaml
s = (yaml.safe_load(open(os.path.expanduser("~/ros2_ws/config/common.yaml"))) or {}).get("shared", {})
fmap, fbase = s.get("frame_map", "map"), s.get("frame_base", "base_link")

ok = buf.can_transform(fmap, fbase, rclpy.time.Time())
node.destroy_node(); rclpy.shutdown()

if not ok:
    T.failed("WIRING_GAP", "%s→%s TF를 조회할 수 없음 — SLAM/EKF/static TF 사슬 미완성" % (fmap, fbase),
             "1) 3-1 위치추정 테스트가 PASS인지 확인\n"
             "2) map→odom, odom→base_link, base_link→laser TF 중 끊긴 구간을 ros2 run tf2_tools view_frames 로 확인")
T.info("%s→%s TF 사슬 존재" % (fmap, fbase))
if s.get("datum_lat") is None:
    T.inconclusive(
        "TF 사슬은 있으나 datum 미설정(첫 GPS fix 자동) — EKF map 원점과 HD 맵 로컬 오프셋 "
        "정합은 자동 판정 불가. ego_pose와 reference_path가 같은 좌표계에 겹치는지 RViz로 확인하라.",
        "config/hw.yaml의 datum_*/map_offset_xy 를 실 datum 기준으로 맞춘 뒤 재확인")
T.passed("TF 사슬 정상 + datum 설정값 존재")
