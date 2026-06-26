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

from hd_planning.hd_path_node import (
    nearest_landmark_station, route_link_spans, current_link_at,
    station_ego_diverged, HdPathNode, DEFAULT_MAP_PATH,
)


# ----- station-ego 발산 재seed 판정 (정지선 핀/DR드리프트 backstop) ---------
def test_station_ego_diverged_triggers_on_large_gap():
    # station 220, ego투영 225 (5m 발산), ego는 route 가까이(0.3m) → 재seed 필요
    assert station_ego_diverged(220.0, 225.0, 0.3, max_div_m=3.0, reseed_max_dist_m=2.0) is True


def test_station_ego_not_diverged_within_normal_dr_error():
    # 1m 차이(정상 DR오차) → 미발동
    assert station_ego_diverged(220.0, 221.0, 0.3, 3.0, 2.0) is False


def test_station_ego_no_reseed_when_ego_offroute():
    # 5m 발산이나 ego가 route서 멀면(3m off) ego투영 부정확 → 보류(GPS튐 보호)
    assert station_ego_diverged(220.0, 225.0, 3.0, 3.0, 2.0) is False


def test_station_ego_div_disabled_when_zero():
    assert station_ego_diverged(220.0, 250.0, 0.0, max_div_m=0.0, reseed_max_dist_m=2.0) is False


# ----- (step3) route 링크 span / current_link 매핑 ---------------------------
def _line(x0, x1, y=0.0, n=11):
    return [(x0 + (x1 - x0) * i / (n - 1), y) for i in range(n)]


def test_route_link_spans_cumulative():
    # 두 링크: A 길이10(0~10), B 길이5(10~15)
    cls = {101: _line(0.0, 10.0), 102: _line(0.0, 5.0)}
    spans = route_link_spans(cls, [101, 102])
    assert spans == [(0.0, 101), (10.0, 102)]


def test_current_link_at_picks_containing_link():
    spans = [(0.0, 101), (10.0, 102)]
    assert current_link_at(spans, 3.0) == 101
    assert current_link_at(spans, 10.0) == 102    # 경계는 다음 링크 시작
    assert current_link_at(spans, 99.0) == 102    # 끝 너머는 마지막 링크
    assert current_link_at([], 5.0) == -1         # fallback(스팬 없음) -> -1


def test_current_link_at_returns_int32_fallback_for_alphanumeric_ids():
    spans = [(0.0, "A223CE004291")]
    assert current_link_at(spans, 3.0) == -1


def test_route_link_spans_skips_missing_or_degenerate():
    cls = {101: _line(0.0, 10.0), 102: [(0.0, 0.0)]}   # 102는 점 1개(degenerate)
    spans = route_link_spans(cls, [101, 102, 999])      # 999 없음
    assert spans == [(0.0, 101)]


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
        node._on_landmark_pass(String(data="stopline"))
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
        node.landmark_reset_forward_max_m = 100.0  # 이 테스트는 prior 매칭 전용 — 전진가드 격리
        node._landmark_prior = 48.0   # 정면카메라가 50쪽 정지선이 다가온다고 알림
        node._on_landmark_pass(String(data="stopline"))
        # prior 48 기준 윈도우 -> 50 매칭(12는 prior에서 멀다). 보정 = 50 - 10 = +40.
        assert node._reset_total == pytest.approx(40.0)
    finally:
        node.destroy_node()


@pytest.mark.skipif(not _HAS_MAP, reason="HD map file absent")
def test_landmark_reset_event_type_gating():
    """crosswalk/unknown 이벤트는 HD에 대응 지오메트리가 없어 station 리셋을 트리거하지 않는다.
    stopline만 리셋한다(기본 landmark_reset_event_types=['stopline'])."""
    node = HdPathNode()
    try:
        node._station = 10.0
        node._landmark_stations = [(12.0, 5)]
        node._landmark_prior = None
        node.landmark_match_window_m = 8.0
        node._on_landmark_pass(String(data="crosswalk"))
        assert node._reset_total == pytest.approx(0.0), "crosswalk가 리셋을 트리거함"
        node._on_landmark_pass(String(data="unknown"))
        assert node._reset_total == pytest.approx(0.0), "unknown이 리셋을 트리거함"
        node._on_landmark_pass(String(data="stopline"))
        assert node._reset_total == pytest.approx(2.0), "stopline이 리셋을 못 함"
    finally:
        node.destroy_node()


@pytest.mark.skipif(not _HAS_MAP, reason="HD map file absent")
def test_landmark_reset_cooldown_blocks_repeat():
    """같은 정지선으로 리셋한 뒤 cooldown(5m) 안에선 재리셋하지 않는다(톱니 루프 차단).
    충분히 멀어지면 다시 허용(out-and-back 재통과)."""
    node = HdPathNode()
    try:
        node._station = 10.0
        node._landmark_stations = [(12.0, 5)]
        node._landmark_prior = None
        node.landmark_match_window_m = 8.0
        node.landmark_reset_cooldown_m = 5.0
        node.landmark_reset_backward_max_m = 100.0  # 이 테스트는 cooldown 전용 — 후진가드 격리
        node._on_landmark_pass(String(data="stopline"))      # 첫 리셋: target 12
        assert node._reset_total == pytest.approx(2.0)
        # slew로 station이 정지선(12) 근처로 이동했다고 가정. 같은 정지선 재이벤트는 무시.
        node._station = 12.0
        node._reset_total = 0.0
        node._reset_remaining = 0.0
        node._on_landmark_pass(String(data="stopline"))
        assert node._reset_total == pytest.approx(0.0), "쿨다운 중인데 재리셋됨(톱니 루프)"
        # 6m 멀어지면(|18-12|>5) 재리셋 허용
        node._station = 18.0
        node._on_landmark_pass(String(data="stopline"))
        assert node._reset_total == pytest.approx(12.0 - 18.0), "쿨다운 해제 후 재리셋 실패"
    finally:
        node.destroy_node()


def test_landmark_reset_backward_yank_rejected():
    """이미 지난 정지선(현재 station보다 backward_max 이상 뒤)으로의 재앵커는 거부한다.
    bag 2026-06-22: 통과한 정지선이 8m 윈도우에 다시 잡혀 station을 5~8m 뒤로 yank하던 버그."""
    node = HdPathNode()
    try:
        node.landmark_match_window_m = 8.0
        node.landmark_reset_cooldown_m = 5.0
        node.landmark_reset_backward_max_m = 3.0
        node._landmark_prior = None
        node._landmark_stations = [(0.0, 90053)]   # route 시작 정지선
        # 차가 station 6 — 이미 지난 정지선(0)이 윈도우(8) 안. 후진 6>3 → 거부.
        node._station = 6.0
        node._reset_total = 0.0
        node._on_landmark_pass(String(data="stopline"))
        assert node._reset_total == pytest.approx(0.0), "통과한 정지선으로 뒤로 yank됨"
        assert node._lm_counts["backward"] == 1
        # 소폭 후진(2m<3)은 허용
        node._landmark_stations = [(4.0, 90053)]
        node._station = 6.0
        node._reset_consumed_lid = None
        node._on_landmark_pass(String(data="stopline"))
        assert node._reset_total == pytest.approx(4.0 - 6.0), "정상 소폭 후진 보정이 거부됨"
    finally:
        node.destroy_node()


# ----- 데모 단발 종방향 리셋 (single-shot) ----------------------------------
class _FakePub:
    """발행된 Δ를 가로채 검증."""
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg.data)


@pytest.mark.skipif(not _HAS_MAP, reason="HD map file absent")
def test_single_shot_fires_once_at_first_onroute_then_latches():
    """단발 모드: 차가 도달한 첫(가장 가까운) on-route 정지선에 ego along-track을 HD 위치로 1회
    직접 앵커하고 latch. 이후 정지선 이벤트는 전부 거부(범용 매칭/forward·backward/쿨다운 미경유)."""
    node = HdPathNode()
    try:
        node.landmark_single_shot_enable = True
        node.landmark_single_shot_arm_window_m = 5.0
        node.ego_lon_reset_enable = True
        node.ego_lon_pub = _FakePub()
        node.route = _line(0.0, 300.0, n=301)
        node._landmark_stations = [(219.5, 90054), (240.62, 90053)]
        node._single_shot_done = False
        # 차가 90054(219.5) 도달: station·ego 모두 ~219
        node._station = 219.0
        node.ego_xy = (219.0, 0.0)
        node._on_landmark_pass(String(data="stopline"))
        assert node._single_shot_done is True
        assert node._station == pytest.approx(219.5)        # 가장 가까운 on-route(90054)로 직접 set
        assert node._anchor_station == pytest.approx(219.5)  # 회전 윈도우 기준점 유지
        assert node._lm_counts["accept"] == 1
        assert len(node.ego_lon_pub.sent) == 1
        assert node.ego_lon_pub.sent[0] == pytest.approx(0.5)  # Δ = 219.5 - ego투영 219.0
        # latch: 이후 이벤트(90053 조기발화 포함)는 전부 거부
        node._station = 233.0
        node.ego_xy = (233.0, 0.0)
        node._on_landmark_pass(String(data="stopline"))
        assert node._lm_counts["accept"] == 1, "latch 후 재발화"
        assert node._lm_counts["latched"] == 1
        assert len(node.ego_lon_pub.sent) == 1
    finally:
        node.destroy_node()


@pytest.mark.skipif(not _HAS_MAP, reason="HD map file absent")
def test_single_shot_not_armed_rejects_early_firing():
    """도착 전 멀리서 조기발화(어느 on-route 정지선과도 arm창 밖)는 한 번뿐인 리셋을 소비하지 않는다.
    90053이 ~7.5m 전(station 233, HD 240.62)에 발화해도 |233-240.62|=7.6>5 → not_armed 거부."""
    node = HdPathNode()
    try:
        node.landmark_single_shot_enable = True
        node.landmark_single_shot_arm_window_m = 5.0
        node.ego_lon_reset_enable = True
        node.ego_lon_pub = _FakePub()
        node.route = _line(0.0, 300.0, n=301)
        node._landmark_stations = [(219.5, 90054), (240.62, 90053)]
        node._single_shot_done = False
        node._station = 233.0          # 90053서 7.6m 전, 90054서 13.5m 후 — 둘 다 arm 밖
        node.ego_xy = (233.0, 0.0)
        node._on_landmark_pass(String(data="stopline"))
        assert node._single_shot_done is False, "arm 밖인데 발화함"
        assert node._lm_counts["accept"] == 0
        assert node._lm_counts["not_armed"] == 1
        assert len(node.ego_lon_pub.sent) == 0
    finally:
        node.destroy_node()


@pytest.mark.skipif(not _HAS_MAP, reason="HD map file absent")
def test_single_shot_delta_is_ego_direct_not_dr():
    """ego 보정 Δ는 station(DR)이 아니라 ego의 route 투영 기준(=ego를 정지선으로 옮기는 양).
    DR(102)과 ego투영(98)이 다를 때 Δ=+2(ego기준)이어야 함(DR기준이면 -2)."""
    node = HdPathNode()
    try:
        node.landmark_single_shot_enable = True
        node.landmark_single_shot_arm_window_m = 5.0
        node.ego_lon_reset_enable = True
        node.ego_lon_pub = _FakePub()
        node.route = _line(0.0, 300.0, n=301)
        node._landmark_stations = [(100.0, 90054)]
        node._single_shot_done = False
        node._station = 102.0          # DR 102 (arm: |102-100|=2<5 OK)
        node.ego_xy = (98.0, 0.0)      # ego 실제 투영 98 → Δ = 100-98 = +2
        node._on_landmark_pass(String(data="stopline"))
        assert node._lm_counts["accept"] == 1
        assert node.ego_lon_pub.sent[0] == pytest.approx(2.0), "Δ가 DR기준(-2)으로 계산됨"
        assert node._station == pytest.approx(100.0)
    finally:
        node.destroy_node()
