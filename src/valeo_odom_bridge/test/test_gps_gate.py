"""idea B 2단계 회전 GPS 게이팅 단위테스트 (순수, ROS 무관).

게이팅 = enable AND turn_active AND 신선(age<=timeout). 미수신/만료/비활성이면 GPS 정상.
fail-safe 방향: 비교기가 죽거나 신호 끊기면 GPS 복원(영구 OFF 방지).
"""
from valeo_odom_bridge.gps_enu_bridge import gps_gate_active, inflate_horizontal_cov

TURN_COV = 1.0e6


# ---- gps_gate_active ----
def test_gate_on_when_enabled_active_fresh():
    assert gps_gate_active(True, True, age_s=0.1, timeout_s=0.5) is True


def test_gate_off_when_disabled():
    # ★기본 OFF: 관측/검증 전엔 enable=False라 절대 안 켜짐
    assert gps_gate_active(False, True, age_s=0.0, timeout_s=0.5) is False


def test_gate_off_when_not_turning():
    assert gps_gate_active(True, False, age_s=0.0, timeout_s=0.5) is False


def test_gate_off_when_stale():
    # turn_active=True지만 신호가 오래됨(비교기 죽음) → fail-safe로 GPS 복원
    assert gps_gate_active(True, True, age_s=0.9, timeout_s=0.5) is False


def test_gate_off_when_never_received():
    assert gps_gate_active(True, True, age_s=None, timeout_s=0.5) is False


def test_gate_on_at_timeout_boundary():
    assert gps_gate_active(True, True, age_s=0.5, timeout_s=0.5) is True


# ---- inflate_horizontal_cov ----
def test_inflate_on_raises_horizontal_only():
    vx, vy = inflate_horizontal_cov(5.0, 5.0, gate=True, turn_cov=TURN_COV)
    assert vx == TURN_COV and vy == TURN_COV


def test_inflate_off_passthrough():
    vx, vy = inflate_horizontal_cov(5.0, 5.0, gate=False, turn_cov=TURN_COV)
    assert vx == 5.0 and vy == 5.0


def test_inflate_keeps_larger_existing_cov():
    # 이미 더 큰 공분산(나쁜 fix)이면 유지(max)
    vx, vy = inflate_horizontal_cov(2.0e6, 5.0, gate=True, turn_cov=TURN_COV)
    assert vx == 2.0e6 and vy == TURN_COV
