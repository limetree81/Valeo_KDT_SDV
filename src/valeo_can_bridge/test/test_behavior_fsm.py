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
