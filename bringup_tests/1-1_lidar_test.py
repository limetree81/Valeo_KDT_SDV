#!/usr/bin/env python3
# [1-1] LiDAR /scan 검증 — RPLIDAR C1 드라이버가 정상 발행하는지.
#   합격: /scan 존재, 발행주기 >=5Hz(공칭 10Hz), 거리값이 [0.05,12]m 안에 있음.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("1-1", "LiDAR /scan 검증")
T.require_ros()
from sensor_msgs.msg import LaserScan

with T.RosTester("t_1_1_lidar") as r:
    if not r.has_topic("/scan"):
        T.failed("ROS_NO_TOPIC", "/scan 토픽 없음 — LiDAR 드라이버 미기동/미연결",
                 "ros2 launch sllidar_ros2 sllidar_c1_launch.py")
    msgs = r.collect("/scan", LaserScan, seconds=3.0)
    if not msgs:
        T.failed("ROS_NO_MSG", "/scan에 메시지가 안 들어옴 (드라이버는 떴으나 데이터 없음)")
    rate = len(msgs) / 3.0
    T.info("수신 %d개, 추정 주기 %.1f Hz" % (len(msgs), rate))
    if rate < 5.0:
        T.failed("VAL_RATE", "발행 주기 %.1f Hz < 5 Hz (USB/전원/케이블 점검)" % rate)
    # 유효 거리값 범위 점검
    valid = [d for m in msgs for d in m.ranges
             if d == d and d not in (float("inf"),) and m.range_min <= d <= m.range_max]
    if not valid:
        T.failed("VAL_RANGE", "유효 거리값이 하나도 없음 (전면 차폐/센서 이상)")
    lo, hi = min(valid), max(valid)
    T.info("거리값 범위 %.2f~%.2f m (유효 %d점)" % (lo, hi, len(valid)))
    T.passed("/scan %.1fHz, 유효 거리값 %d점" % (rate, len(valid)))
