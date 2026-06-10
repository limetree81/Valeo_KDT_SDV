#!/usr/bin/env python3
# [6-1] 저속 주행 라이브 모니터 — 합·불 자동판정이 아니라 '감독 주행 중 안전 감시'.
#   주행 중 핵심 토픽을 지켜보다 이상(경로오차 과대, 하트비트 끊김)을 즉시 경고.
#   사람이 E-Stop을 쥔 채로, 이 모니터를 띄워 두고 본다. Ctrl-C로 종료.
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("6-1", "저속 주행 라이브 안전 모니터 (감독용)")
T.require_ros()
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

PATH_ERR_WARN = float(os.environ.get("PATH_ERR_WARN_M", "0.5"))  # 경로오차 경고 임계(m)
HEARTBEAT_TIMEOUT = 1.0

rclpy.init()
node = Node("t_6_1_monitor")
state = {"path_error": None, "mode": None, "last_mode_t": 0.0, "last_path_t": 0.0}


def on_err(m):
    state["path_error"] = m.data; state["last_path_t"] = time.time()
    if abs(m.data) > PATH_ERR_WARN:
        node.get_logger().warn("경로오차 과대: %.3f m (> %.2f)" % (m.data, PATH_ERR_WARN))


def on_mode(m):
    if m.data != state["mode"]:
        node.get_logger().info("모드 전이: %s -> %s" % (state["mode"], m.data))
    state["mode"] = m.data; state["last_mode_t"] = time.time()


node.create_subscription(Float32, "/path_error", on_err, 10)
node.create_subscription(String, "/current_mode", on_mode, 10)
T.info("감시 시작 — 경로오차 경고 임계 %.2f m. E-Stop 손에 쥐고 관찰. Ctrl-C 종료." % PATH_ERR_WARN)
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.time()
        if state["last_mode_t"] and now - state["last_mode_t"] > HEARTBEAT_TIMEOUT:
            node.get_logger().error("behavior_fsm 하트비트 끊김(%.1fs) — 안전 점검!" % (now - state["last_mode_t"]))
            state["last_mode_t"] = now
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node(); rclpy.shutdown()
print("monitor stopped")
sys.exit(2)  # 모니터는 합·불 판정 대상이 아님(NEED_MANUAL)
