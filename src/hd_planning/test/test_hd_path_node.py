# WIP / stub - SIL only, not hardware-verified, pending review
"""Tests for hd_path_node's longitudinal station dead-reckoning (item 3).

`nearest_landmark_station` is pure and tested directly. The landmark-pass reset
target is tested on a constructed node with synthetic route/landmark state (no
map file dependency for that part; the node ctor needs the HD map, so those
tests skip when it is absent — SIL-on-this-box only).
"""

import os

import pytest
import rclpy
from std_msgs.msg import String

from hd_planning.hd_path_node import nearest_landmark_station, HdPathNode, DEFAULT_MAP_PATH


# ----- pure matching logic ---------------------------------------------------
def test_nearest_landmark_within_window():
    lms = [(12.0, 5), (50.0, 6), (51.0, 7)]
    # center 10, window 8 -> only 12 is in range
    assert nearest_landmark_station(lms, 10.0, 8.0) == (12.0, 5)
    # center 49.5, window 8 -> 50 (nearer than 51)
    assert nearest_landmark_station(lms, 49.5, 8.0) == (50.0, 6)


def test_nearest_landmark_none_outside_window():
    lms = [(12.0, 5), (50.0, 6)]
    assert nearest_landmark_station(lms, 100.0, 8.0) is None
    assert nearest_landmark_station([], 0.0, 8.0) is None


# ----- node-level reset target (needs the HD map for the ctor) ---------------
@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


_HAS_MAP = os.path.exists(DEFAULT_MAP_PATH)


@pytest.mark.skipif(not _HAS_MAP, reason="HD map file absent")
def test_landmark_pass_sets_reset_target_toward_matched_station():
    node = HdPathNode()
    try:
        node._station = 10.0
        node._landmark_stations = [(12.0, 5), (50.0, 6)]
        node._landmark_prior = None
        node.landmark_match_window_m = 8.0
        node._on_landmark_pass(String(data="stop_line"))
        # 통과 이벤트 -> 가장 가까운(12.0) 정지선으로 리셋. 보정 총량 = 12 - 10 = +2.
        assert node._reset_total == pytest.approx(2.0)
        assert node._reset_remaining == pytest.approx(2.0)
    finally:
        node.destroy_node()


@pytest.mark.skipif(not _HAS_MAP, reason="HD map file absent")
def test_landmark_prior_narrows_match_window():
    node = HdPathNode()
    try:
        node._station = 10.0
        node._landmark_stations = [(12.0, 5), (50.0, 6)]
        node.landmark_match_window_m = 8.0
        node._landmark_prior = 48.0   # 정면카메라가 50쪽 정지선이 다가온다고 알림
        node._on_landmark_pass(String(data="stop_line"))
        # prior 48 기준 윈도우 -> 50 매칭(12는 prior에서 멀다). 보정 = 50 - 10 = +40.
        assert node._reset_total == pytest.approx(40.0)
    finally:
        node.destroy_node()
