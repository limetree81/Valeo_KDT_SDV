#!/usr/bin/env python3
# [1-5] GPS 검증 — 필요하면 GPS bridge와 ENU bridge를 자동 실행한다.
#   합격: /fix 수신, status>=0(측위 고정), /odometry/gps 발행.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T
import yaml

T.header("1-5", "GPS /fix + ENU(/odometry/gps)")
try:
    s = (yaml.safe_load(open(os.path.expanduser("~/ros2_ws/config/common.yaml"))) or {}).get("shared", {})
except Exception:
    s = {}
GPS_PORT = os.environ.get("GPS_PORT", s.get("gps_port", "/dev/ttyACM0"))
GPS_BAUD = str(os.environ.get("GPS_BAUD", s.get("gps_baud", 115200)))
T.require_ros()
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry

with T.RosTester("t_1_5_gps") as r:
    r.ensure_topic(
        "/fix",
        ["ros2", "run", "valeo_odom_bridge", "ubx_fix_bridge", "--ros-args",
         "-p", "port:=%s" % GPS_PORT, "-p", "baud:=%s" % GPS_BAUD],
        timeout_s=30.0,
        label="valeo_odom_bridge ubx_fix_bridge",
        hint="1) GPS_PORT/GPS_BAUD 또는 config/common.yaml gps_port/gps_baud 확인\n2) 시리얼 권한 확인\n3) 실외 안테나/위성 확보 확인",
    )
    timed_fixes = r.wait_for_messages(
        "/fix",
        NavSatFix,
        min_count=3,
        timeout_s=30.0,
        label="/fix",
        hint="GPS 시리얼 데이터, 포트/baud, 안테나 상태를 확인",
    )
    fixes = [m for _, m in timed_fixes]
    last = fixes[-1]
    T.info("/fix status=%d lat=%.6f lon=%.6f" % (last.status.status, last.latitude, last.longitude))
    if last.status.status < 0:
        T.failed("VAL_RANGE", "측위 미고정(status<0) — 실외/안테나/위성 확보 필요")
    r.ensure_topic(
        "/odometry/gps",
        ["ros2", "run", "valeo_odom_bridge", "gps_enu_bridge"],
        timeout_s=20.0,
        label="valeo_odom_bridge gps_enu_bridge",
        hint="/fix 수신 상태와 datum 설정 확인",
    )
    r.wait_for_messages(
        "/odometry/gps",
        Odometry,
        min_count=1,
        timeout_s=15.0,
        label="/odometry/gps",
        hint="gps_enu_bridge 로그와 datum 설정 확인",
    )
    T.passed("GPS 측위 고정(status=%d), ENU 변환 토픽 존재" % last.status.status)
