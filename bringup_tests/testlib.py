#!/usr/bin/env python3
"""bringup_tests 공용 라이브러리 — 표준 결과/실패코드 + ROS 점검 도우미.

각 테스트 스크립트는 이 모듈을 써서 동일한 형식으로 결과를 출력하고 종료한다.

종료코드 규약 (run_all.sh / CI가 읽음):
    0 = PASS          1 = FAIL          2 = INCONCLUSIVE(수동 확인 필요)

실패 코드(FailCode) — "왜 실패했는지"를 한눈에:
    ENV_NO_ROS      ROS2 환경 미설정 / rclpy import 실패
    ENV_DEPS        파이썬 의존 패키지 없음
    ROS_NO_TOPIC    자동 실행 후에도 기대 토픽이 존재하지 않음
    ROS_NO_MSG      토픽은 있으나 제한시간 내 메시지 없음
    ROS_STALE       메시지가 너무 오래됨/끊김
    VAL_RANGE       값이 기대 범위를 벗어남
    VAL_RATE        발행 주기가 기준 미만
    CAN_NO_IFACE    CAN 인터페이스가 down/부재
    CAN_NO_FRAMES   버스에서 프레임이 안 보임
    WIRING_GAP      파이프라인 미연결(발행자만 있고 구독자 없음 등)
    CFG_PROBLEM     설정 값 누락/비현실적
    NODE_DOWN       기대 노드 또는 테스트가 실행한 노드가 죽음
    NEED_MANUAL     자동 판정 불가 — 사람이 눈으로 확인해야 함
"""

import subprocess
import sys
import time
import os
import signal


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
        lines = str(hint).splitlines()
        print("HINT  : %s" % lines[0])
        for line in lines[1:]:
            print("        %s" % line)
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
        self._children = []
        rclpy.init()
        self.node = Node(name)

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.stop_children()
        try:
            self.node.destroy_node()
        finally:
            try:
                self._rclpy.shutdown()
            except Exception:
                pass

    def topic_types(self, discovery_seconds=0.5):
        # 디스커버리에 잠깐 시간을 준다
        self._spin(discovery_seconds)
        return dict(self.node.get_topic_names_and_types())

    def has_topic(self, topic, timeout_s=3.0):
        # ROS 2 DDS discovery can lag for a fresh test node. Retry so tests do
        # not fail just because the graph snapshot was taken too early.
        end = time.monotonic() + timeout_s
        while True:
            if topic in self.topic_types(discovery_seconds=0.2):
                return True
            if time.monotonic() >= end:
                return False

    def ensure_topic(self, topic, command, timeout_s=10.0, label=None, hint=""):
        """Start command only when topic is absent, then wait for discovery."""
        if self.has_topic(topic):
            info("%s 발견 — 기존 노드 사용" % topic)
            return False

        name = label or " ".join(command)
        info("%s 없음 — 자동 실행: %s (최대 %.0fs 대기)" % (topic, name, timeout_s))
        env = os.environ.copy()
        env.setdefault("ROS_LOG_DIR", "/tmp/ros2_bringup_test_logs")
        os.makedirs(env["ROS_LOG_DIR"], exist_ok=True)
        proc = subprocess.Popen(
            command,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            env=env,
            start_new_session=True,
        )
        self._children.append((name, proc))
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if proc.poll() is not None:
                failed("NODE_DOWN", "%s 자동 실행 프로세스가 종료됨(rc=%s)" % (name, proc.returncode), hint)
            if self.has_topic(topic, timeout_s=0.5):
                info("%s 발견 — 워밍업/메시지 수신 단계로 진행" % topic)
                return True
        failed("ROS_NO_TOPIC", "%s 자동 실행 후에도 %s 토픽 없음" % (name, topic), hint)

    def stop_children(self):
        for name, proc in reversed(self._children):
            if proc.poll() is not None:
                continue
            info("테스트가 실행한 프로세스 종료: %s" % name)
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=3)
            except Exception:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=2)
                except Exception:
                    os.killpg(proc.pid, signal.SIGKILL)
        self._children = []

    def publisher_count(self, topic):
        return self.node.count_publishers(topic)

    def subscriber_count(self, topic):
        return self.node.count_subscribers(topic)

    def collect(self, topic, msg_type, seconds=3.0):
        """topic에서 seconds 동안 메시지를 모아 리스트로 반환."""
        got = self.collect_timed(topic, msg_type, seconds=seconds)
        return [m for _, m in got]

    def collect_timed(self, topic, msg_type, seconds=3.0, min_count=None):
        """topic에서 메시지와 수신 시각을 모은다. min_count가 차면 일찍 끝낸다."""
        got = []
        sub = self.node.create_subscription(
            msg_type, topic, lambda m: got.append((time.monotonic(), m)), 10)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._rclpy.spin_once(self.node, timeout_sec=0.1)
            if min_count is not None and len(got) >= min_count:
                break
        self.node.destroy_subscription(sub)
        return got

    def wait_for_messages(self, topic, msg_type, min_count=1, timeout_s=10.0, label=None, hint=""):
        """Wait until at least min_count messages arrive, or fail with a useful hint."""
        name = label or topic
        info("%s 메시지 대기: 최소 %d개, 최대 %.0fs" % (name, min_count, timeout_s))
        got = self.collect_timed(topic, msg_type, seconds=timeout_s, min_count=min_count)
        if len(got) < min_count:
            failed(
                "ROS_NO_MSG",
                "%s 메시지 부족: %d/%d개 수신" % (name, len(got), min_count),
                hint,
            )
        return got

    @staticmethod
    def observed_rate(timed_msgs):
        if len(timed_msgs) < 2:
            return 0.0
        span = timed_msgs[-1][0] - timed_msgs[0][0]
        if span <= 0.0:
            return 0.0
        return (len(timed_msgs) - 1) / span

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
