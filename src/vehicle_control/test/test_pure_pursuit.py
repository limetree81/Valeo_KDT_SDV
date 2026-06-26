# WIP / stub - SIL only, not hardware-verified, pending review
"""Hardware-free unit tests for pure_pursuit geometry.

Covers: look-ahead distance/point selection, curvature sign, steering clamp,
goal stop, cross-track error sign & magnitude, plus the node-level "no ego pose
-> no command" behaviour. Synthetic straight/curved paths and synthetic ego
poses only -- no ROS spin, no hardware.
"""

import math

import pytest

from vehicle_control import pure_pursuit as pp


# --- look-ahead distance --------------------------------------------------

def test_lookahead_matches_doc_anchors():
    # docs/modules/ros2-nav-slam.md: 3 km/h -> 0.4 m, 5 km/h -> 0.7 m
    v3 = 3.0 / 3.6
    v5 = 5.0 / 3.6
    ld3 = pp.lookahead_distance(v3, 0.54, -0.05, 0.4, 1.0)
    ld5 = pp.lookahead_distance(v5, 0.54, -0.05, 0.4, 1.0)
    assert ld3 == pytest.approx(0.40, abs=0.01)
    assert ld5 == pytest.approx(0.70, abs=0.01)


def test_lookahead_clamps_low_and_high():
    assert pp.lookahead_distance(0.0, 0.54, -0.05, 0.4, 1.0) == 0.4   # floor at v=0
    assert pp.lookahead_distance(10.0, 0.54, -0.05, 0.4, 1.0) == 1.0  # cap


# --- look-ahead point selection -------------------------------------------

def test_find_lookahead_point_on_straight():
    path = [(0.0, 0.0), (10.0, 0.0)]
    proj = pp.project_ego(path, 2.0, 0.0)
    pt, reached = pp.find_lookahead_point(path, proj["arclen"], 1.0)
    assert pt == pytest.approx((3.0, 0.0))  # 1 m ahead of station 2
    assert reached is False


def test_find_lookahead_point_clamps_at_end():
    path = [(0.0, 0.0), (10.0, 0.0)]
    proj = pp.project_ego(path, 9.5, 0.0)
    pt, reached = pp.find_lookahead_point(path, proj["arclen"], 1.0)
    assert pt == pytest.approx((10.0, 0.0))
    assert reached is True


# --- curvature sign --------------------------------------------------------

def test_curvature_zero_straight_ahead():
    # ego at origin heading +x, target straight ahead -> no curvature
    kappa, alpha = pp.pursuit_curvature(0.0, 0.0, 0.0, 1.0, 0.0, 1.0)
    assert kappa == pytest.approx(0.0)
    assert alpha == pytest.approx(0.0)


def test_curvature_positive_when_target_left():
    # target to the left (+y) of a +x-heading ego -> left turn -> kappa > 0
    kappa, alpha = pp.pursuit_curvature(0.0, 0.0, 0.0, 1.0, 1.0, math.hypot(1.0, 1.0))
    assert kappa > 0.0
    assert alpha > 0.0


def test_curvature_negative_when_target_right():
    kappa, alpha = pp.pursuit_curvature(0.0, 0.0, 0.0, 1.0, -1.0, math.hypot(1.0, 1.0))
    assert kappa < 0.0
    assert alpha < 0.0


def test_curvature_respects_heading():
    # ego heading +y, target at (0,1) is straight ahead -> zero curvature
    kappa, alpha = pp.pursuit_curvature(0.0, 0.0, math.pi / 2, 0.0, 1.0, 1.0)
    assert kappa == pytest.approx(0.0, abs=1e-9)


# --- steering + clamp ------------------------------------------------------

def test_steering_angle_bicycle():
    # delta = atan(L * kappa)
    assert pp.steering_angle(1.0, 0.5) == pytest.approx(math.atan(0.5))
    assert pp.steering_angle(0.0, 0.5) == pytest.approx(0.0)


def test_steering_sign_follows_curvature():
    assert pp.steering_angle(2.0, 0.5) > 0.0
    assert pp.steering_angle(-2.0, 0.5) < 0.0


def test_clamp_steer():
    m = math.radians(30.0)
    assert pp.clamp_steer(math.radians(80.0), m) == pytest.approx(m)
    assert pp.clamp_steer(math.radians(-80.0), m) == pytest.approx(-m)
    assert pp.clamp_steer(math.radians(10.0), m) == pytest.approx(math.radians(10.0))


# --- goal stop -------------------------------------------------------------

def test_remaining_distance_and_at_goal():
    path = [(0.0, 0.0), (10.0, 0.0)]
    assert pp.remaining_distance(path, 2.0, 0.0) == pytest.approx(8.0)
    assert pp.at_goal(path, 2.0, 0.0, 0.3) is False
    assert pp.at_goal(path, 9.8, 0.0, 0.3) is True   # within 0.3 m of end


def test_at_goal_single_or_degenerate_path():
    assert pp.at_goal([(1.0, 1.0)], 0.0, 0.0, 0.3) is True


# --- cross-track error sign & magnitude -----------------------------------

def test_cross_track_left_positive():
    path = [(0.0, 0.0), (10.0, 0.0)]   # heading +x
    assert pp.cross_track_error(path, 5.0, 0.3) == pytest.approx(0.3)   # left of path
    assert pp.cross_track_error(path, 5.0, -0.3) == pytest.approx(-0.3)  # right of path
    assert pp.cross_track_error(path, 5.0, 0.0) == pytest.approx(0.0)


def test_cross_track_magnitude_on_diagonal():
    path = [(0.0, 0.0), (10.0, 10.0)]  # 45 deg heading
    # point (1, 0) is 1/sqrt(2) to the right of the diagonal
    cte = pp.cross_track_error(path, 1.0, 0.0)
    assert cte == pytest.approx(-1.0 / math.sqrt(2.0), abs=1e-6)


# --- edge cases ------------------------------------------------------------

def test_project_ego_empty_raises():
    with pytest.raises(ValueError):
        pp.project_ego([], 0.0, 0.0)


def test_project_ego_single_vertex():
    proj = pp.project_ego([(2.0, 2.0)], 5.0, 6.0)
    assert proj["arclen"] == 0.0
    assert proj["dist"] == pytest.approx(5.0)


# --- goal-approach speed ramp ----------------------------------------------

def test_approach_speed_full_outside_slow_radius():
    assert pp.approach_speed(5.0, 0.833, 2.0, 0.2) == 0.833


def test_approach_speed_linear_taper_inside():
    assert pp.approach_speed(1.0, 0.833, 2.0, 0.2) == pytest.approx(0.4165)


def test_approach_speed_floors_at_min():
    assert pp.approach_speed(0.1, 0.833, 2.0, 0.2) == 0.2


def test_approach_speed_disabled_with_zero_radius():
    assert pp.approach_speed(0.1, 0.833, 0.0, 0.2) == 0.833


# --- avoidance maneuver geometry --------------------------------------------

def test_maneuver_profile_zero_outside_window():
    f = lambda s: pp.maneuver_offset_profile(s, 2.0, 2.5, 7.0, 2.5, 0.6)
    assert f(1.9) == 0.0
    assert f(2.0) == 0.0
    assert f(9.5) == 0.0
    assert f(12.0) == 0.0


def test_maneuver_profile_holds_full_offset():
    f = lambda s: pp.maneuver_offset_profile(s, 2.0, 2.5, 7.0, 2.5, 0.6)
    assert f(4.5) == pytest.approx(0.6)   # ramp top
    assert f(6.0) == pytest.approx(0.6)   # hold
    assert f(7.0) == pytest.approx(0.6)   # hold end
    assert f(3.25) == pytest.approx(0.3)  # ramp midpoint = half offset
    assert f(8.25) == pytest.approx(0.3)  # return midpoint


def test_maneuver_profile_short_hold_clamped_to_ramp_top():
    # hold_end가 램프 정점보다 앞이어도 정점까지는 올라갔다가 내려온다
    f = lambda s: pp.maneuver_offset_profile(s, 0.0, 2.0, 1.0, 2.0, 0.5)
    assert f(2.0) == pytest.approx(0.5)
    assert f(4.0) == 0.0


def test_offset_path_straight_matches_profile():
    base = [(0.2 * i, 0.0) for i in range(51)]  # 10 m straight, +x
    f = lambda s: pp.maneuver_offset_profile(s, 2.0, 2.5, 7.0, 2.5, 0.6)
    out = pp.offset_path(base, f)
    for (bx, _), (ox, oy) in zip(base, out):
        assert ox == pytest.approx(bx)            # 직선이라 x는 불변
        assert oy == pytest.approx(f(bx))         # 좌(+y) 오프셋 = 프로파일


def test_offset_path_right_side_negative():
    base = [(0.2 * i, 0.0) for i in range(51)]
    f = lambda s: pp.maneuver_offset_profile(s, 2.0, 2.5, 7.0, 2.5, -0.6)
    out = pp.offset_path(base, f)
    assert min(p[1] for p in out) == pytest.approx(-0.6)
    assert max(p[1] for p in out) == pytest.approx(0.0)


# --- robust obstacle distance (ground-speck rejection for maneuver span) ---

def test_robust_obstacle_distance_rejects_single_tick_ground_speck():
    # 실제 차 ~3m로 안정 수신 중 한 틱만 바닥 반사로 0.5m로 튐 → 중앙값은 3m 유지.
    samples = [(0.0, 3.0), (0.05, 3.0), (0.10, 0.5), (0.15, 3.0), (0.20, 3.0)]
    d = pp.robust_obstacle_distance(samples, now_s=0.20, latch_s=1.0)
    assert d == pytest.approx(3.0)


def test_robust_obstacle_distance_rejects_far_outlier_too():
    # 위쪽 헛점(8m)도 거부 → 과대 hold 방지.
    samples = [(0.0, 3.0), (0.05, 3.0), (0.10, 8.0), (0.15, 3.0), (0.20, 3.0)]
    assert pp.robust_obstacle_distance(samples, 0.20, 1.0) == pytest.approx(3.0)


def test_robust_obstacle_distance_window_prunes_old():
    # latch 창 밖(오래된) 표본은 무시; 빈 창이면 None.
    samples = [(0.0, 3.0), (0.05, 3.0)]
    assert pp.robust_obstacle_distance(samples, now_s=2.0, latch_s=1.0) is None


def test_robust_obstacle_distance_tracks_sustained_close():
    # 지속되는 실제 근거리(다수 표본)는 그대로 반영(필터가 진짜를 안 죽임).
    samples = [(0.0, 1.6), (0.05, 1.5), (0.10, 1.5), (0.15, 1.4)]
    assert pp.robust_obstacle_distance(samples, 0.15, 1.0) == pytest.approx(1.5, abs=0.05)


def test_speck_distance_collapses_span_but_median_preserves_it():
    # 회귀 재현: obstacle_dist=0.5면 span이 붕괴(hold창 0, 실제 3m 전 복귀)하지만
    # 중앙값(3m)이면 hold가 차 너머까지 유지된다.
    s0 = 0.0
    args = dict(kind="NUDGE", nudge_off=0.8, overtake_off=1.2, straddle_off=0.9,
                straddle_clear=0.5, ramp_m=2.0, clear_after=0.5, side_sign=1.0)
    _, ramp_speck, hold_speck = pp.maneuver_span(s0, None, 0.5, **args)
    _, _, hold_real = pp.maneuver_span(s0, None, 3.0, **args)
    # 바닥값: hold_end가 ramp_out 꼭대기로 clamp되어 hold 구간이 사라짐(degenerate).
    assert hold_speck <= s0 + ramp_speck + 1e-9
    # 중앙값(3m): hold_end가 실제 차(3m) 너머로 유지.
    assert hold_real >= s0 + 3.0
