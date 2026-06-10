#!/usr/bin/env python3
# [4-1] 장애물 파이프라인 — /lidar_obstacles 발행 + '소비자 연결' 여부.
#   합격: /lidar_obstacles 발행 AND 구독자(코스트맵/behavior_fsm 등)가 존재.
#   ※ 현재 알려진 구멍: 구독자가 없으면 '장애물→정지'가 동작하지 않는다(WIRING_GAP).
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("4-1", "장애물 파이프라인 (lidar_clusterer → 정지 연결)")
T.require_ros()
from sensor_msgs.msg import PointCloud2

with T.RosTester("t_4_1_obs") as r:
    if not r.has_topic("/lidar_obstacles"):
        T.failed("ROS_NO_TOPIC", "/lidar_obstacles 없음 — lidar_clusterer 미기동(또는 /scan 없음)",
                 "ros2 run lidar_perception lidar_clusterer_node  (1-1 먼저)")
    pubs = r.publisher_count("/lidar_obstacles")
    subs = r.subscriber_count("/lidar_obstacles")
    T.info("/lidar_obstacles  발행자=%d  구독자=%d" % (pubs, subs))
    msgs = r.collect("/lidar_obstacles", PointCloud2, seconds=2.0)
    T.info("PointCloud2 %d회 수신" % len(msgs))
    if subs == 0:
        T.failed("WIRING_GAP",
                 "장애물 토픽은 나오지만 구독자가 0 — '장애물→정지'가 연결되지 않았다(Tier1 핵심 미연결).",
                 "behavior_fsm/제어 또는 Nav2 코스트맵이 /lidar_obstacles를 구독하도록 연결 필요(인지팀 협의)")
    T.passed("장애물 발행 + 소비자 연결 확인")
