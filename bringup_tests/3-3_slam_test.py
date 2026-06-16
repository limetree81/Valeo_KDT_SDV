#!/usr/bin/env python3
# [3-3] SLAM 검증 — 오도메트리 기반 slam_toolbox가 지도를 만드는지 + TF 사슬.
#   대상: test_slam_toolbox/slam_launch.py 실행 상태(실 /scan + CAN 오도메트리 필요).
#   합격: /map 갱신 AND TF 사슬 map->odom(slam 출력)·odom->base(오도메트리)·
#         base->laser(정적) 모두 존재. 어느 고리가 끊겼는지 콕 집어 보고한다.
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("3-3", "SLAM(오도메트리 기반) — /map 생성 + TF 사슬")
T.require_ros()
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import OccupancyGrid

import yaml
s = (yaml.safe_load(open(os.path.expanduser(
    "~/ros2_ws/config/common.yaml"))) or {}).get("shared", {})
F_MAP = s.get("frame_map", "map")
F_ODOM = s.get("frame_odom", "odom")
F_BASE = s.get("frame_base", "base_link")
F_LASER = s.get("frame_laser", "laser")

rclpy.init()
node = Node("t_3_3_slam")
buf = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buf, node)
maps = []
node.create_subscription(OccupancyGrid, "/map", lambda m: maps.append(m), 1)

# 디스커버리 + /map 누적 + TF 수신을 위해 ~5초 스핀
end = time.time() + 5.0
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)

topics = dict(node.get_topic_names_and_types())
have_scan_filtered = "/scan_filtered" in topics
have_map = "/map" in topics


def tf_ok(parent, child):
    try:
        return buf.can_transform(parent, child, rclpy.time.Time())
    except Exception:
        return False

m_odom = tf_ok(F_MAP, F_ODOM)
odom_base = tf_ok(F_ODOM, F_BASE)
base_laser = tf_ok(F_BASE, F_LASER)
node.destroy_node()
rclpy.shutdown()

# ---- 판정 (실패 사유를 구체적으로) ----
if not have_scan_filtered:
    T.info("주의: /scan_filtered 없음 — laser_filter 출력 또는 /scan 입력을 확인")
if not have_map:
    T.failed(
        "ROS_NO_TOPIC",
        "/map 없음 — SLAM 지도 출력 토픽을 찾지 못함",
        "1) SLAM launch 실행: ros2 launch test_slam_toolbox slam_launch.py\n"
        "2) /scan 또는 /scan_filtered, odom→base_link TF가 있는지 확인",
    )
if not maps:
    T.failed("ROS_NO_MSG", "/map 갱신 없음 — SLAM이 지도를 못 만듦(스캔/TF 사슬 확인)")
g = maps[-1]
T.info("/map %d회, %dx%d @ %.3fm" % (len(maps), g.info.width, g.info.height, g.info.resolution))
T.info("TF  %s->%s=%s  %s->%s=%s  %s->%s=%s" % (
    F_MAP, F_ODOM, m_odom, F_ODOM, F_BASE, odom_base, F_BASE, F_LASER, base_laser))

missing = []
if not m_odom:
    missing.append("%s->%s (slam_toolbox 위치추정 출력 없음)" % (F_MAP, F_ODOM))
if not odom_base:
    missing.append("%s->%s (오도메트리 TF 없음 — 1-3 CAN odom/IMU와 EKF 출력 확인)" % (F_ODOM, F_BASE))
if not base_laser:
    missing.append("%s->%s (base_link->laser 정적 TF 없음 — 스캔 정합 불가)" % (F_BASE, F_LASER))
if missing:
    T.failed("WIRING_GAP", "TF 사슬 끊김: " + "; ".join(missing),
             "1) 1-1 LiDAR와 1-3 CAN odom/IMU를 먼저 통과\n"
             "2) SLAM launch와 위치추정/TF 출력을 함께 확인")

T.passed("오도메트리 기반 SLAM 동작: /map 생성 + TF 사슬(map->odom->base_link->laser) 완성")
