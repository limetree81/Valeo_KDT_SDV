#!/usr/bin/env python3
# [1-5] GPS 검증 — /fix(NavSatFix)와 ENU 변환(/odometry/gps).
#   합격: /fix 수신, status>=0(측위 고정), /odometry/gps 발행.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("1-5", "GPS /fix + ENU(/odometry/gps)")
T.require_ros()
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry

with T.RosTester("t_1_5_gps") as r:
    if not r.has_topic("/fix"):
        T.failed("ROS_NO_TOPIC", "/fix 없음 — ubx_fix_bridge 미기동/포트 확인",
                 "ros2 run valeo_odom_bridge ubx_fix_bridge --ros-args -p port:=/dev/ttyUSB0")
    fixes = r.collect("/fix", NavSatFix, seconds=4.0)
    if not fixes:
        T.failed("ROS_NO_MSG", "/fix 메시지 없음 (GPS 시리얼 데이터 없음)")
    last = fixes[-1]
    T.info("/fix status=%d lat=%.6f lon=%.6f" % (last.status.status, last.latitude, last.longitude))
    if last.status.status < 0:
        T.failed("VAL_RANGE", "측위 미고정(status<0) — 실외/안테나/위성 확보 필요")
    if not r.has_topic("/odometry/gps"):
        T.failed("ROS_NO_TOPIC", "/odometry/gps 없음 — gps_enu_bridge 미기동",
                 "ros2 run valeo_odom_bridge gps_enu_bridge")
    T.passed("GPS 측위 고정(status=%d), ENU 변환 토픽 존재" % last.status.status)
