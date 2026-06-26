"""idea B 회전 모드 비교기 단위테스트 (순수, ROS 무관).

4셀 truth table + station 불확실성 윈도우. 핵심 검증: route 단독이 못 푸는 두 실패를
잡는가 — (1) 드리프트 mistiming(route는 회전인데 실제 안 돎 → GPS 안 죽임),
(2) 합법/불법 회전 구분(behavior_state로 의도된 회피 면제).
"""
import math

from hd_planning import turn_comparator as tc

ARM = 35.0          # turn_arm_deg
ON = 7.0            # turn_yaw_rate_on_dps (≈0.12 rad/s)
LEFT = 20.0         # 좌회전 yaw-rate (deg/s), > ON
RIGHT = -20.0       # 우회전
TURN = 80.0         # route 순 헤딩변화(회전기대), > ARM
STRAIGHT = 2.0      # route 직진(≈0)


# ---- turn_window_half_m: anchor에서 멀어질수록 윈도우가 넓어진다 ----
def test_window_narrow_near_anchor():
    # 직전 anchor 바로 뒤: base만(드리프트 미미) → 좁음
    h = tc.turn_window_half_m(0.0, base_m=4.0, drift_rate=0.15, win_min_m=4.0, win_max_m=20.0)
    assert h == 4.0


def test_window_widens_with_drift():
    near = tc.turn_window_half_m(0.0, 4.0, 0.15, 4.0, 20.0)
    far = tc.turn_window_half_m(60.0, 4.0, 0.15, 4.0, 20.0)
    assert far > near          # 멀수록 넓음(드리프트 흡수)
    assert math.isclose(far, 4.0 + 0.15 * 60.0)   # 13.0


def test_window_clamped_to_max():
    h = tc.turn_window_half_m(1000.0, 4.0, 0.15, 4.0, 20.0)
    assert h == 20.0           # 무한정 안 넓어짐


def test_window_clamped_to_min():
    h = tc.turn_window_half_m(0.0, 1.0, 0.15, 4.0, 20.0)
    assert h == 4.0


# ---- classify 4셀 ----
def test_straight():
    assert tc.classify(STRAIGHT, 0.0, ARM, ON, "LANE_FOLLOW") == tc.STRAIGHT


def test_turn_dr_when_route_and_actual_agree():
    # route 좌회전 기대 + 실제 좌회전 = TURN_DR(GPS=0 진입)
    assert tc.classify(TURN, LEFT, ARM, ON, "LANE_FOLLOW") == tc.TURN_DR
    # 우회전끼리도 일치
    assert tc.classify(-TURN, RIGHT, ARM, ON, "LANE_FOLLOW") == tc.TURN_DR


def test_drift_wait_route_turn_but_no_actual_rotation():
    """★드리프트 mistiming 방어: station이 일찍 트리거(route는 돌라는데 실제 안 돎)면
    TURN_DR 진입 금지 → GPS를 엉뚱한 물리적 위치에서 죽이지 않는다."""
    assert tc.classify(TURN, 0.0, ARM, ON, "LANE_FOLLOW") == tc.DRIFT_WAIT
    # yaw-rate가 임계 미만이면 여전히 대기
    assert tc.classify(TURN, ON - 1.0, ARM, ON, "LANE_FOLLOW") == tc.DRIFT_WAIT


def test_swerve_departure_when_actual_turn_without_route():
    """route는 직진인데 실제로 돎 = 원치 않은 이탈(인도 진입 등) → failsafe."""
    assert tc.classify(STRAIGHT, LEFT, ARM, ON, "LANE_FOLLOW") == tc.SWERVE_DEPARTURE


def test_swerve_intended_during_avoidance():
    """★합법/불법 구분: 같은 ¬R∧A라도 NUDGE/OVERTAKE 중이면 주차차 회피라 면제."""
    assert tc.classify(STRAIGHT, LEFT, ARM, ON, "NUDGE") == tc.SWERVE_INTENDED
    assert tc.classify(STRAIGHT, LEFT, ARM, ON, "OVERTAKE") == tc.SWERVE_INTENDED
    assert tc.classify(STRAIGHT, LEFT, ARM, ON, "RESUME") == tc.SWERVE_INTENDED


def test_botched_turn_opposite_direction_is_departure():
    """route는 좌회전 기대인데 실제로 우회전 = botched(반대로 꺾음) → 이탈."""
    assert tc.classify(TURN, RIGHT, ARM, ON, "LANE_FOLLOW") == tc.SWERVE_DEPARTURE
    # 단 회피 기동 중이면 면제
    assert tc.classify(TURN, RIGHT, ARM, ON, "OVERTAKE") == tc.SWERVE_INTENDED


def test_boundary_just_below_thresholds_is_straight():
    assert tc.classify(ARM - 0.1, ON - 0.1, ARM, ON, "LANE_FOLLOW") == tc.STRAIGHT
