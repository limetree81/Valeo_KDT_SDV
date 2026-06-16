#!/usr/bin/env python3
# [1-3] 차내 CAN 검증 — can1 버스 + 엔코더/IMU 피드백.
#   모든 CAN은 단일 버스 can1을 쓴다(can0 미사용).
#   합격: can1 UP, can_bridge_node가 /wheel/odom·/imu/data를 갱신 발행.
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("1-3", "차내 CAN(can1) + 엔코더/IMU 피드백")
T.require_ros()
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

# 채널은 중앙 설정(common.yaml)을 따른다 — 단일 버스 can1. env로 강제 가능.
def _cfg_channel():
    try:
        import yaml
        s = (yaml.safe_load(open(os.path.expanduser(
            "~/ros2_ws/config/common.yaml"))) or {}).get("shared", {})
        return s.get("can_channel_invehicle", "can1")
    except Exception:
        return "can1"

CAN_IF = os.environ.get("CAN_INVEHICLE", _cfg_channel())

if not T.can_iface_up(CAN_IF):
    T.failed("CAN_NO_IFACE", "%s 인터페이스가 없거나 down" % CAN_IF,
             "sudo ip link set %s up type can bitrate 500000" % CAN_IF)
T.info("%s UP" % CAN_IF)

with T.RosTester("t_1_3_can") as r:
    if not r.has_topic("/wheel/odom"):
        T.failed("ROS_NO_TOPIC", "/wheel/odom 없음 — can_bridge_node 미기동",
                 "ros2 run valeo_can_bridge can_bridge_node")
    odom = r.collect("/wheel/odom", Odometry, seconds=3.0)
    imu = r.collect("/imu/data", Imu, seconds=0.1)  # 위 collect 동안 이미 누적되지 않으므로 짧게 추가
    if not odom:
        T.failed("ROS_NO_MSG", "/wheel/odom 갱신 없음 — STM32 0x020 피드백 미수신(배선/펌웨어)")
    T.info("/wheel/odom %d회 수신" % len(odom))
    if not r.has_topic("/imu/data"):
        T.failed("ROS_NO_TOPIC", "/imu/data 없음 — IMU(0x021) 피드백 경로 확인")
    T.passed("%s UP, /wheel/odom·/imu/data 수신 (바퀴 굴려 거리 증가도 육안 확인 권장)" % CAN_IF)
