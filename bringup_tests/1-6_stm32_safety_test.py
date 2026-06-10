#!/usr/bin/env python3
# [1-6] STM32 안전 검증 — 0x010 액추에이션 / 워치독 / E-Stop.
#   ※ 실제로 모터·서보를 움직이는 위험 테스트다. 기본은 안내만 하고 멈춘다.
#     반드시 '바퀴를 들어 차가 구르지 않는 상태'에서만, CONFIRM_ACTUATE=1 로 실행.
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("1-6", "STM32 액추에이션/워치독/E-Stop (안전 위험 — 수동 확인)")

if os.environ.get("CONFIRM_ACTUATE") != "1":
    T.inconclusive(
        "액추에이션 테스트는 자동 통과 판정하지 않는다. 아래 절차를 사람이 수행·확인하라.",
        "바퀴를 들고 CONFIRM_ACTUATE=1 로 실행. 확인 항목: "
        "(1) 작은 조향 명령에 서보가 해당 방향으로 움직임 "
        "(2) 명령 송신을 끊으면 워치독으로 정지(command_timeout) "
        "(3) UI E-Stop(0x010 flag=255)에서 즉시 정지.")

T.require_ros()
import rclpy
from std_msgs.msg import Float32MultiArray

rclpy.init()
from rclpy.node import Node
node = Node("t_1_6_stm32")
pub = node.create_publisher(Float32MultiArray, "/path_tracker/cmd", 10)
T.info("바퀴 들림 확인 가정. 5초간 조향 +5deg, 속도 0 명령 후 송신 중단(워치독 관찰).")
end = time.time() + 5.0
while time.time() < end:
    m = Float32MultiArray(); m.data = [0.0, 5.0, 2.0, 0.0]  # speed0, steer+5, AUTO, normal
    pub.publish(m); rclpy.spin_once(node, timeout_sec=0.05); time.sleep(0.05)
T.info("송신 중단 — 워치독 정지(command_timeout_ms) 동작을 눈으로 확인하라.")
node.destroy_node(); rclpy.shutdown()
T.inconclusive("명령 송출 완료. 서보 움직임·워치독 정지·E-Stop을 사람이 확인했는지로 합·불 판정하라.")
