#!/usr/bin/env python3
# [1-3] 차내 CAN 검증 — can1 버스 + 엔코더/IMU 피드백.
#   모든 CAN은 단일 버스 can1을 쓴다(can0 미사용).
#   합격: can1 UP, 필요 시 can_odom_bridge 자동 실행, /wheel/odom·/imu/data 갱신 발행.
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
    r.ensure_topic(
        "/wheel/odom",
        ["ros2", "run", "valeo_odom_bridge", "can_odom_bridge", "--ros-args", "-p", "can_channel:=%s" % CAN_IF],
        timeout_s=20.0,
        label="valeo_odom_bridge can_odom_bridge",
        hint="1) can1 UP 상태 확인\n2) STM32가 0x020/0x021을 송신 중인지 candump로 확인\n3) CAN 배선/종단저항 확인",
    )
    if not r.has_topic("/imu/data", timeout_s=10.0):
        T.failed(
            "ROS_NO_TOPIC",
            "/imu/data 없음 — can_odom_bridge IMU(0x021) 경로 확인",
            "candump %s 로 0x021 프레임이 들어오는지 확인" % CAN_IF,
        )

    odom_timed = r.wait_for_messages(
        "/wheel/odom",
        Odometry,
        min_count=3,
        timeout_s=20.0,
        label="/wheel/odom",
        hint="STM32 0x020 피드백, can_channel, DBC/bridge 로그 확인",
    )
    odom = [m for _, m in odom_timed]
    T.info("/wheel/odom %d회 수신" % len(odom))

    imu_timed = r.wait_for_messages(
        "/imu/data",
        Imu,
        min_count=3,
        timeout_s=20.0,
        label="/imu/data",
        hint="STM32 0x021 IMU 피드백, can_channel, DBC/bridge 로그 확인",
    )
    imu = [m for _, m in imu_timed]
    T.info("/imu/data %d회 수신" % len(imu))
    T.passed("%s UP, can_odom_bridge /wheel/odom·/imu/data 수신 (바퀴 굴려 거리 증가도 육안 확인 권장)" % CAN_IF)
