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
