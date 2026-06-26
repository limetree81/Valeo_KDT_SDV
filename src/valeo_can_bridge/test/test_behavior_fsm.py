# SCAFFOLD — 소유자 검토 대기, 하드웨어/토픽 연결 가정, 실차 미검증
"""behavior_fsm_node FSM tests (pure, no hardware/ROS spin).

Synthetic metrics drive the operating-mode and behavior FSMs; time is passed in
as float seconds so cooldown/hysteresis are deterministic.
"""

from valeo_can_bridge.behavior_fsm_node import OperatingModeFSM, BehaviorFSM


# --- operating mode -------------------------------------------------------

def test_normal_to_light_requires_both_thresholds():
    fsm = OperatingModeFSM()
    # only latency over -> no transition
    assert fsm.update(0.0, gpu=50, lat=200, cpu=40, temp=50)[0] == "NORMAL"
    # only gpu over -> no transition
    assert fsm.update(0.1, gpu=90, lat=100, cpu=40, temp=50)[0] == "NORMAL"
    # both over -> LIGHT
    mode, ev = fsm.update(0.2, gpu=90, lat=200, cpu=40, temp=50)
    assert mode == "LIGHT"
    assert ev["event"] == "Fail_Safe_Changed" and ev["reason"] == "GPU_Overload"
    assert ev["level"] == "Light_Overload"


def test_light_to_lidar_only():
    fsm = OperatingModeFSM()
    fsm.update(0.0, gpu=90, lat=200, cpu=40, temp=50)        # -> LIGHT
    mode, _ = fsm.update(0.1, gpu=96, lat=320, cpu=40, temp=50)  # -> LIDAR_ONLY
    assert mode == "LIDAR_ONLY"


def test_unknown_metrics_hold_mode():
    fsm = OperatingModeFSM()
    # gpu unknown -> cannot evaluate escalation -> hold NORMAL
    assert fsm.update(0.0, gpu=None, lat=999, cpu=None, temp=None)[0] == "NORMAL"


def test_recovery_respects_cooldown_and_hysteresis():
    fsm = OperatingModeFSM(cooldown_s=3.0)
    fsm.update(0.0, gpu=90, lat=200, cpu=40, temp=50)   # -> LIGHT at t=0
    # recovery metrics but cooldown not elapsed -> stays LIGHT
    assert fsm.update(1.0, gpu=50, lat=50, cpu=40, temp=50)[0] == "LIGHT"
    # after cooldown -> NORMAL
    assert fsm.update(3.1, gpu=50, lat=50, cpu=40, temp=50)[0] == "NORMAL"


def test_recovery_blocked_when_metric_unknown():
    fsm = OperatingModeFSM(cooldown_s=3.0)
    fsm.update(0.0, gpu=90, lat=200, cpu=40, temp=50)   # -> LIGHT
    # cpu unknown after cooldown -> cannot confirm recovery -> stays LIGHT
    assert fsm.update(5.0, gpu=50, lat=50, cpu=None, temp=50)[0] == "LIGHT"


def test_scan_timeout_forces_stop_disengagement():
    fsm = OperatingModeFSM()
    mode, ev = fsm.update(0.0, gpu=40, lat=50, cpu=40, temp=50, scan_ok=False)
    assert mode == "STOP"
    assert ev["disengaged"] is True
    assert ev["event"] == "Sensor_Fail" and ev["reason"] == "LiDAR_Fail"
    assert ev["level"] == "Emergency_Stop"


def test_camera_fail_forces_lidar_only():
    fsm = OperatingModeFSM()
    mode, ev = fsm.update(0.0, gpu=40, lat=50, cpu=40, temp=50, scan_ok=True, camera_ok=False)
    assert mode == "LIDAR_ONLY"
    assert ev["reason"] == "Camera_Fail"


def test_scan_recovers_after_restore():
    fsm = OperatingModeFSM()
    fsm.update(0.0, gpu=40, lat=50, cpu=40, temp=50, scan_ok=False)  # STOP
    mode, _ = fsm.update(0.1, gpu=40, lat=50, cpu=40, temp=50, scan_ok=True, camera_ok=True)
    assert mode == "NORMAL"


# --- behavior -------------------------------------------------------------

def test_behavior_obstacle_to_nudge_then_resume():
    b = BehaviorFSM()
    assert b.update(obstacle_present=False, obstacle_candidate=True,
                    nudge_possible=True) == "OBSTACLE_STOP"
    assert b.update(obstacle_present=False, obstacle_candidate=True,
                    nudge_possible=True) == "NUDGE"
    assert b.update(obstacle_present=False, obstacle_candidate=False) == "RESUME"
    assert b.update(obstacle_present=False, obstacle_candidate=False) == "LANE_FOLLOW"


def test_behavior_overtake_when_opposite_clear():
    b = BehaviorFSM()
    assert b.update(obstacle_candidate=True, opposite_lane_clear=True) == "OBSTACLE_STOP"
    assert b.update(obstacle_candidate=True, opposite_lane_clear=True) == "OVERTAKE"


def test_behavior_stop_and_wait_when_uncertain():
    b = BehaviorFSM()
    b.update(obstacle_candidate=True)
    # obstacle present, no nudge, opposite not clear -> hold OBSTACLE_STOP
    assert b.update(obstacle_candidate=True, nudge_possible=False,
                    opposite_lane_clear=False) == "OBSTACLE_STOP"


def test_behavior_unknown_input_holds():
    b = BehaviorFSM()
    assert b.update(obstacle_present=None) == "LANE_FOLLOW"


def test_behavior_nudge_full_cycle_with_executor_status():
    """기동 중에는 게이트 미러(False)가 아니라 실행기 진행도가 전이 근거."""
    b = BehaviorFSM()
    assert b.update(obstacle_candidate=True, nudge_possible=True) == "OBSTACLE_STOP"
    assert b.update(obstacle_candidate=True, nudge_possible=True) == "NUDGE"
    # 게이트가 버블 모드로 바뀌어 미러가 False여도 PASS 중에는 NUDGE 유지
    assert b.update(obstacle_present=False, maneuver_status="PASS") == "NUDGE"
    assert b.update(obstacle_present=False, maneuver_status="RETURN") == "RESUME"
    # 복귀 램프 중에는 RESUME 유지, DONE이면 LANE_FOLLOW
    assert b.update(obstacle_present=False, maneuver_status="RETURN") == "RESUME"
    assert b.update(obstacle_present=False, maneuver_status="DONE") == "LANE_FOLLOW"


def test_behavior_nudge_commits_when_executor_present_but_idle():
    """실행기 살아있음(status IDLE)+장애물이 회랑서 잠깐 빠짐(present False)이어도
    grace 동안 NUDGE 유지 → 실행기가 PASS로 진입하면 복귀까지 커밋. 좁은 회랑
    장애물 깜빡임에 기동이 0.2초만에 깨지던 문제(0623 실측) 수정."""
    b = BehaviorFSM(commit_grace_ticks=5)
    b.update(obstacle_candidate=True, nudge_possible=True)           # OBSTACLE_STOP
    assert b.update(obstacle_candidate=True, nudge_possible=True) == "NUDGE"
    # 장애물이 회랑서 빠졌지만 실행기는 IDLE(아직 미시작) — grace 동안 유지(레거시처럼 즉시 RESUME 금지)
    for _ in range(4):
        assert b.update(obstacle_present=False, maneuver_status="IDLE") == "NUDGE"
    # 실행기가 PASS로 진입 → 커밋 확정, 이후 장애물 없어도 RETURN/DONE까지 유지
    assert b.update(obstacle_present=False, maneuver_status="PASS") == "NUDGE"
    for _ in range(10):
        assert b.update(obstacle_present=False, maneuver_status="PASS") == "NUDGE"
    assert b.update(obstacle_present=False, maneuver_status="RETURN") == "RESUME"


def test_behavior_nudge_idle_grace_timeout_breaks_deadlock():
    """실행기가 IDLE에 머물러 끝내 PASS로 못 가고 장애물도 사라졌으면 grace 후 복귀
    (교착 방지)."""
    b = BehaviorFSM(commit_grace_ticks=3)
    b.update(obstacle_candidate=True, nudge_possible=True)           # OBSTACLE_STOP
    assert b.update(obstacle_candidate=True, nudge_possible=True) == "NUDGE"
    assert b.update(obstacle_present=False, maneuver_status="IDLE") == "NUDGE"   # tick1
    assert b.update(obstacle_present=False, maneuver_status="IDLE") == "NUDGE"   # tick2
    assert b.update(obstacle_present=False, maneuver_status="IDLE") == "RESUME"  # tick3 >= grace


def test_behavior_nudge_executor_absent_resumes_immediately():
    """실행기 부재(status 미수신=None)면 레거시 미러 폴백 유지 — 장애물 사라지면 즉시 복귀."""
    b = BehaviorFSM(commit_grace_ticks=5)
    b.update(obstacle_candidate=True, nudge_possible=True)           # OBSTACLE_STOP
    assert b.update(obstacle_candidate=True, nudge_possible=True) == "NUDGE"
    assert b.update(obstacle_present=False) == "RESUME"             # status None → 즉시


def test_behavior_bubble_abort_is_debounced():
    """PASS 중 버블 정지(미러 True)는 2회 연속이어야 기동 중단."""
    b = BehaviorFSM()
    b.update(obstacle_candidate=True, nudge_possible=True)           # OBSTACLE_STOP
    b.update(obstacle_candidate=True, nudge_possible=True)           # NUDGE
    assert b.update(obstacle_present=True, maneuver_status="PASS") == "NUDGE"   # 1회: 유지
    assert b.update(obstacle_present=True, maneuver_status="PASS") == "OBSTACLE_STOP"  # 2회: 중단


def test_behavior_overtake_uses_same_completion_path():
    b = BehaviorFSM()
    assert b.update(obstacle_candidate=True, opposite_lane_clear=True) == "OBSTACLE_STOP"
    assert b.update(obstacle_candidate=True, opposite_lane_clear=True) == "OVERTAKE"
    assert b.update(obstacle_present=False, maneuver_status="PASS") == "OVERTAKE"
    assert b.update(obstacle_present=False, maneuver_status="DONE") == "RESUME"
    assert b.update(obstacle_present=False, maneuver_status="DONE") == "LANE_FOLLOW"


# --- node level (obstacle wiring + persistent event log) -------------------

import pytest
import rclpy
from std_msgs.msg import Bool

from valeo_can_bridge.behavior_fsm_node import BehaviorFsmNode


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros_context, tmp_path):
    n = BehaviorFsmNode()
    n.event_log_path = str(tmp_path / "disengagements.csv")  # isolate the CSV
    n._behaviors = []
    n.mode_pub.publish = lambda m: None
    n.behavior_pub.publish = lambda m: n._behaviors.append(m.data)
    n.event_pub.publish = lambda m: None
    yield n, tmp_path / "disengagements.csv"
    n.destroy_node()


def test_obstacle_input_drives_behavior(node):
    n, _ = node
    n._on_candidate(Bool(data=True))  # gate says: maneuver candidate ahead
    n._evaluate()
    assert n._behaviors[-1] == "OBSTACLE_STOP"
    n._on_candidate(Bool(data=False))  # candidate cleared
    n._evaluate()
    assert n._behaviors[-1] == "RESUME"
    n._evaluate()
    assert n._behaviors[-1] == "LANE_FOLLOW"


def test_stale_obstacle_input_holds_state(node):
    n, _ = node
    n._on_candidate(Bool(data=True))
    n._evaluate()
    assert n._behaviors[-1] == "OBSTACLE_STOP"
    n._last_candidate_t -= 10.0       # input goes stale -> unknown -> hold
    n._evaluate()
    assert n._behaviors[-1] == "OBSTACLE_STOP"


def test_disengagement_event_is_persisted(node):
    n, log_path = node
    n._last_scan_t = n._now_s() - 10.0  # /scan stale -> STOP + disengagement
    n._evaluate()
    text = log_path.read_text()
    assert "Sensor_Fail" in text and "LiDAR_Fail" in text
    assert text.splitlines()[0].startswith("timestamp,")
    assert ",1" in text.splitlines()[1]  # disengaged flag


def test_camera_fail_debounce_smooths_transient_gaps(node):
    """[2026-06-19] camera_ok 실패측 디바운스: 짧은 프레임 두절(<fail_hold)은 LIDAR_ONLY로
    안 떨군다(CPU 포화로 /image_raw가 경계에서 깜빡일 때의 모드 플래핑 방지)."""
    n, _ = node
    n.sensor_recover_hold_s = 0.5
    fh = 0.5
    assert n._debounce_recover("cam", True, 0.0, fail_hold_s=fh) is True
    # 짧은 두절: fail_hold 미만 -> ok 유지(플래핑 안 함)
    assert n._debounce_recover("cam", False, 0.1, fail_hold_s=fh) is True
    assert n._debounce_recover("cam", False, 0.3, fail_hold_s=fh) is True
    # 두절 중 프레임 도착 -> 실패 타이머 리셋
    assert n._debounce_recover("cam", True, 0.4, fail_hold_s=fh) is True
    # 새 두절이 fail_hold 이상 '연속' -> 그때서야 실패(LIDAR_ONLY)
    assert n._debounce_recover("cam", False, 0.5, fail_hold_s=fh) is True
    assert n._debounce_recover("cam", False, 1.05, fail_hold_s=fh) is False
    # 복귀는 recover_hold 안정 요구
    assert n._debounce_recover("cam", True, 1.1, fail_hold_s=fh) is False
    assert n._debounce_recover("cam", True, 1.7, fail_hold_s=fh) is True


def test_scan_fail_is_immediate(node):
    """scan→STOP은 안전상 즉시(fail_hold 기본 0). 카메라와 달리 디바운스하지 않는다."""
    n, _ = node
    assert n._debounce_recover("scan", True, 0.0) is True
    assert n._debounce_recover("scan", False, 0.01) is False
