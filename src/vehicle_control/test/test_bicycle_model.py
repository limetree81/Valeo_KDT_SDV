# WIP / stub - SIL only, not hardware-verified, pending review
"""Unit checks for the kinematic bicycle integrator (pure, no ROS)."""

import math

import pytest

from vehicle_control import bicycle_model as bm


def test_straight_line_no_steer():
    x, y, th = bm.integrate(0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 1.0)
    assert (x, y) == pytest.approx((1.0, 0.0))
    assert th == pytest.approx(0.0)


def test_heading_follows_orientation():
    # heading +y (pi/2), drive 1 m/s for 1 s -> moves +y
    x, y, th = bm.integrate(0.0, 0.0, math.pi / 2, 1.0, 0.0, 0.5, 1.0)
    assert (x, y) == pytest.approx((0.0, 1.0), abs=1e-9)


def test_left_steer_increases_heading():
    # positive delta (left) -> theta increases
    _, _, th = bm.integrate(0.0, 0.0, 0.0, 1.0, math.radians(20.0), 0.5, 0.1)
    assert th > 0.0


def test_zero_speed_no_motion():
    x, y, th = bm.integrate(3.0, 4.0, 1.2, 0.0, math.radians(30.0), 0.5, 0.1)
    assert (x, y, th) == pytest.approx((3.0, 4.0, 1.2))
