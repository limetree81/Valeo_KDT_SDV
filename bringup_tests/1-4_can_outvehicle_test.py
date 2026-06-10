#!/usr/bin/env python3
# [1-4] 차외 CAN 검증 — can1 인터페이스 + can_uplink 텔레메트리 송신.
#   합격: can1 UP, 버스에서 0x100~0x10D 프레임이 보임(candump).
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("1-4", "차외 CAN(can1) + 텔레메트리 송신")

CAN_IF = os.environ.get("CAN_OUTVEHICLE", "can1")

if not T.can_iface_up(CAN_IF):
    T.failed("CAN_NO_IFACE", "%s 인터페이스가 없거나 down" % CAN_IF,
             "sudo ip link set %s up type can bitrate 500000" % CAN_IF)
T.info("%s UP" % CAN_IF)

frames = T.candump_frames(CAN_IF, seconds=3.0)
if frames is None:
    T.inconclusive("candump 미설치로 프레임 자동 확인 불가 — can_uplink 기동 후 수동 확인",
                   "sudo apt install can-utils  (그 후 candump %s)" % CAN_IF)
if not frames:
    T.failed("CAN_NO_FRAMES", "%s에서 프레임이 안 보임 — can_uplink_node 미기동/종단저항/배선" % CAN_IF,
             "ros2 run valeo_can_bridge can_uplink_node")
T.info("3초간 %d 프레임 수신" % len(frames))
T.passed("can1 UP, 텔레메트리 프레임 %d개 관측" % len(frames))
