#!/usr/bin/env python3
# [1-4] 차외 CAN 검증 — can1 인터페이스 + can_uplink 텔레메트리 송신.
#   합격: can1 UP, 필요 시 can_uplink_node 자동 실행, 버스에서 텔레메트리 프레임이 보임(candump).
import os
import sys
import subprocess
import signal
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testlib as T

T.header("1-4", "차외 CAN(can1) + 텔레메트리 송신")

CAN_IF = os.environ.get("CAN_OUTVEHICLE", "can1")

if not T.can_iface_up(CAN_IF):
    T.failed("CAN_NO_IFACE", "%s 인터페이스가 없거나 down" % CAN_IF,
             "sudo ip link set %s up type can bitrate 500000" % CAN_IF)
T.info("%s UP" % CAN_IF)

T.info("candump 1차 확인: 5초")
frames = T.candump_frames(CAN_IF, seconds=5.0)
if frames is None:
    T.inconclusive("candump 미설치로 프레임 자동 확인 불가 — can_uplink를 직접 실행해 수동 확인",
                   "sudo apt install can-utils  (그 후 candump %s)" % CAN_IF)
if not frames:
    T.info("프레임 없음 — can_uplink_node 자동 실행 후 최대 10초 재확인")
    env = os.environ.copy()
    env.setdefault("ROS_LOG_DIR", "/tmp/ros2_bringup_test_logs")
    os.makedirs(env["ROS_LOG_DIR"], exist_ok=True)
    proc = subprocess.Popen(
        ["ros2", "run", "valeo_can_bridge", "can_uplink_node", "--ros-args",
         "-p", "can_interface:=socketcan", "-p", "can_channel:=%s" % CAN_IF],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        env=env,
        start_new_session=True,
    )
    try:
        time.sleep(2.0)
        if proc.poll() is not None:
            T.failed("NODE_DOWN", "can_uplink_node 자동 실행 프로세스가 종료됨(rc=%s)" % proc.returncode,
                     "valeo_can_bridge 설치/source, python-can, DBC 로드 상태 확인")
        frames = T.candump_frames(CAN_IF, seconds=10.0)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
    if not frames:
        T.failed(
            "CAN_NO_FRAMES",
            "%s에서 프레임이 안 보임 — can_uplink 입력/종단저항/배선 확인" % CAN_IF,
            "1) can_uplink_node는 live 입력이 있는 프레임만 송신함\n2) /wheel/odom, /ego_pose, /system_metrics 등 입력 확인\n3) candump %s 로 버스 프레임 직접 확인" % CAN_IF,
        )
T.info("CAN 프레임 %d개 수신" % len(frames))
T.passed("can1 UP, 텔레메트리 프레임 %d개 관측" % len(frames))
