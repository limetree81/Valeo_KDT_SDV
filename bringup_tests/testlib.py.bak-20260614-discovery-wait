#!/usr/bin/env python3
"""bringup_tests 공용 라이브러리 — 표준 결과/실패코드 + ROS 점검 도우미.

각 테스트 스크립트는 이 모듈을 써서 동일한 형식으로 결과를 출력하고 종료한다.

종료코드 규약 (run_all.sh / CI가 읽음):
    0 = PASS          1 = FAIL          2 = INCONCLUSIVE(수동 확인 필요)

실패 코드(FailCode) — "왜 실패했는지"를 한눈에:
    ENV_NO_ROS      ROS2 환경 미설정 / rclpy import 실패
    ENV_DEPS        파이썬 의존 패키지 없음
    ROS_NO_TOPIC    기대 토픽이 존재하지 않음 (발행 노드 미기동)
    ROS_NO_MSG      토픽은 있으나 제한시간 내 메시지 없음
    ROS_STALE       메시지가 너무 오래됨/끊김
    VAL_RANGE       값이 기대 범위를 벗어남
    VAL_RATE        발행 주기가 기준 미만
    CAN_NO_IFACE    CAN 인터페이스가 down/부재
    CAN_NO_FRAMES   버스에서 프레임이 안 보임
    WIRING_GAP      파이프라인 미연결(발행자만 있고 구독자 없음 등)
    CFG_PROBLEM     설정 값 누락/비현실적
    NODE_DOWN       기대 노드가 떠 있지 않음
    NEED_MANUAL     자동 판정 불가 — 사람이 눈으로 확인해야 함
"""

import subprocess
import sys
import time


# ----- 표준 결과 출력 -------------------------------------------------------

def header(test_id, title):
    print("=" * 60)
    print("[%s] %s" % (test_id, title))
    print("-" * 60)


def _finish(status, code, reason, hint, exit_code):
    print("-" * 60)
    print("RESULT: %s" % status)
    if code:
        print("CODE  : %s" % code)
    if reason:
        print("REASON: %s" % reason)
    if hint:
        print("HINT  : %s" % hint)
    print("=" * 60)
    sys.exit(exit_code)


def passed(reason="", details=None):
    if details:
        for line in details:
            print("  - %s" % line)
    _finish("PASS", "", reason, "", 0)


def failed(code, reason, hint=""):
    _finish("FAIL", code, reason, hint, 1)


def inconclusive(reason, hint=""):
    _finish("INCONCLUSIVE", "NEED_MANUAL", reason, hint, 2)


def info(line):
    print("  %s" % line)


# ----- 환경/CAN 점검 (ROS 불요) --------------------------------------------

def can_iface_up(name):
    """SocketCAN 인터페이스가 존재하고 UP 상태인지."""
    try:
        out = subprocess.run(["ip", "-details", "link", "show", name],
                             capture_output=True, text=True, timeout=5)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return False
    if out.returncode != 0:
        return False
    return "state UP" in out.stdout or "UP" in out.stdout.split("\n")[0]


def candump_frames(channel, seconds=3.0):
    """candump로 일정 시간 프레임을 수집해 개수를 센다(candump 있을 때)."""
    try:
        p = subprocess.run(["candump", "-T", str(int(seconds * 1000)), channel],
                           capture_output=True, text=True, timeout=seconds + 3)
        return [l for l in p.stdout.splitlines() if l.strip()]
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return None


# ----- ROS2 점검 도우미 -----------------------------------------------------

class RosTester:
    """rclpy 노드를 감싼 점검 도우미. with 문으로 쓴다."""

    def __init__(self, name="bringup_test"):
        import rclpy
        from rclpy.node import Node
        self._rclpy = rclpy
        rclpy.init()
        self.node = Node(name)

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.node.destroy_node()
        self._rclpy.shutdown()

    def topic_types(self):
        # 디스커버리에 잠깐 시간을 준다
        self._spin(0.5)
        return dict(self.node.get_topic_names_and_types())

    def has_topic(self, topic):
        return topic in self.topic_types()

    def publisher_count(self, topic):
        return self.node.count_publishers(topic)

    def subscriber_count(self, topic):
        return self.node.count_subscribers(topic)

    def collect(self, topic, msg_type, seconds=3.0):
        """topic에서 seconds 동안 메시지를 모아 리스트로 반환."""
        got = []
        sub = self.node.create_subscription(
            msg_type, topic, lambda m: got.append(m), 10)
        self._spin(seconds)
        self.node.destroy_subscription(sub)
        return got

    def _spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._rclpy.spin_once(self.node, timeout_sec=0.1)


def require_ros():
    """ROS/rclpy 사용 가능 여부. 실패 시 표준 FAIL로 종료."""
    try:
        import rclpy  # noqa: F401
    except Exception as e:
        failed("ENV_NO_ROS",
               "rclpy import 실패 — ROS2 환경이 source되지 않았습니다 (%s)" % e,
               "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash "
               "&& source ~/ros2_ws/install/setup.bash")
