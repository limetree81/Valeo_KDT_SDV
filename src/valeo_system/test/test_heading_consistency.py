"""heading 일관성 검출(snap 가중 + 회랑 이탈) 단위테스트.

근거: 2026-06-21 bag 정상주행 실측 — heading_error(채택 중심선 tangent 대비) med 6.5°, p99 25°,
max 31°, >35° 지속 0초. 이탈주행은 >35°가 10초 지속. 임계 full=20°/zero=35°/persist=1.5s.
heading은 읽기만(검출용) — EKF yaw 불변.
"""
import math
import pytest
import rclpy

from valeo_system.odom_to_ego_node import OdomToEgoNode, heading_snap_weight


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_snap_weight_ramp():
    assert heading_snap_weight(0, 20, 35) == 1.0
    assert heading_snap_weight(20, 20, 35) == 1.0
    assert heading_snap_weight(35, 20, 35) == 0.0
    assert heading_snap_weight(60, 20, 35) == 0.0
    assert abs(heading_snap_weight(27.5, 20, 35) - 0.5) < 0.01
    # 정상주행 p99=25°는 여전히 대부분 snap 유지(은폐 유지가 맞는 영역)
    assert heading_snap_weight(25, 20, 35) > 0.6


def _info(err_deg):
    return {"heading_error": math.radians(err_deg), "dist": 0.1, "link_id": "x",
            "correction": 0.0, "current_cte": 0.0, "target_cte": 0.0}


def _node():
    n = OdomToEgoNode()
    n.heading_consistency_enable = True
    n.heading_snap_full_deg = 20.0
    n.heading_snap_zero_deg = 35.0
    n.corridor_departure_persist_s = 1.5
    n.heading_consistency_min_speed_mps = 0.2
    n._wheel_v = 0.5          # 이동중
    n._jump_reject_count = 0  # 측위 건강
    return n


def test_departure_latches_after_persist_and_unsnaps():
    n = _node()
    # 큰 heading 이탈(50°): 즉시 un-snap(w=0 → ego=base), persist 전엔 미latch
    sx, sy = n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(50), 0.0)
    assert not n._corridor_departed
    assert abs(sx) < 1e-6 and abs(sy) < 1e-6   # un-snap: ego == base
    n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(50), 1.0)
    assert not n._corridor_departed            # 1.0s < 1.5s
    n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(50), 1.6)
    assert n._corridor_departed                # 1.6s >= 1.5s
    n.destroy_node()


def test_normal_driving_no_departure_full_snap():
    n = _node()
    sx = 0.0
    for t in range(0, 6):
        sx, _ = n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(15), float(t))
    assert not n._corridor_departed
    assert abs(sx - 2.0) < 1e-6                 # 정상 15° → 완전 snap
    n.destroy_node()


def test_loc_unhealthy_interlock_holds_snap():
    n = _node()
    n._jump_reject_count = n.jump_gate_max_reject_count + 1   # 측위 불건강
    sx = 0.0
    for t in range(0, 3):
        sx, _ = n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(50), float(t))
    assert not n._corridor_departed             # 인터록: 검출 보류
    assert abs(sx - 2.0) < 1e-6                  # full snap 유지(un-snap 안 함)
    n.destroy_node()


def test_stopped_no_departure():
    n = _node()
    n._wheel_v = 0.0                             # 정지: 진행방향 무의미
    for t in range(0, 4):
        n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(50), float(t))
    assert not n._corridor_departed
    n.destroy_node()


def test_hysteresis_release_below_full_deg():
    n = _node()
    n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(50), 0.0)
    n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(50), 2.0)
    assert n._corridor_departed
    # 35°(set)와 20°(release) 사이 30°면 latch 유지
    n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(30), 2.5)
    assert n._corridor_departed
    # full_deg(20°) 미만으로 충분 복귀 → 해제
    n._apply_heading_consistency(0.0, 0.0, 2.0, 0.0, _info(10), 3.0)
    assert not n._corridor_departed
    n.destroy_node()
