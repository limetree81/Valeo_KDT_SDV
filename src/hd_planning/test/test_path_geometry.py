# WIP / stub - SIL only, not hardware-verified, pending review
"""Hardware-free unit tests for path_geometry (pure 2D polyline math).

Covers: nearest projection, arc-length slicing, resample spacing, route_link_ids
ordered chaining, fallback chaining, map_offset application, and empty/single
edge cases. Synthetic polylines and synthetic ego poses only - no ROS, no map
file, no hardware.
"""

import math

import pytest

from hd_planning import path_geometry as geom


def _almost(a, b, tol=1e-6):
    return abs(a - b) <= tol


# --- arc length & offset ---------------------------------------------------

def test_cumulative_arclen_and_length():
    pts = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
    assert geom.cumulative_arclen(pts) == pytest.approx([0.0, 3.0, 7.0])
    assert geom.polyline_length(pts) == pytest.approx(7.0)


def test_apply_offset():
    pts = [(0.0, 0.0), (1.0, 2.0)]
    out = geom.apply_offset(pts, 10.0, -5.0)
    assert out == [(10.0, -5.0), (11.0, -3.0)]
    # offset then project: a query at the shifted location maps to start
    proj = geom.project_point(out, 10.0, -5.0)
    assert proj["dist"] == pytest.approx(0.0)
    assert proj["arclen"] == pytest.approx(0.0)


# --- nearest projection ----------------------------------------------------

def test_project_point_midspan():
    pts = [(0.0, 0.0), (10.0, 0.0)]
    proj = geom.project_point(pts, 4.0, 3.0)
    assert proj["point"] == pytest.approx((4.0, 0.0))
    assert proj["arclen"] == pytest.approx(4.0)
    assert proj["dist"] == pytest.approx(3.0)


def test_project_point_clamps_past_end():
    pts = [(0.0, 0.0), (10.0, 0.0)]
    proj = geom.project_point(pts, 99.0, 0.0)
    assert proj["arclen"] == pytest.approx(10.0)
    assert proj["t"] == pytest.approx(1.0)


def test_project_point_picks_nearest_segment():
    pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    proj = geom.project_point(pts, 11.0, 5.0)
    assert proj["seg"] == 1
    assert proj["point"] == pytest.approx((10.0, 5.0))
    assert proj["arclen"] == pytest.approx(15.0)


def test_project_point_single_vertex():
    proj = geom.project_point([(2.0, 2.0)], 5.0, 6.0)
    assert proj["arclen"] == 0.0
    assert proj["dist"] == pytest.approx(5.0)


def test_project_point_empty_raises():
    with pytest.raises(ValueError):
        geom.project_point([], 0.0, 0.0)


# --- resample spacing ------------------------------------------------------

def test_resample_spacing_uniform():
    pts = [(0.0, 0.0), (10.0, 0.0)]
    out = geom.resample_polyline(pts, 2.0)
    assert out[0] == pytest.approx((0.0, 0.0))
    assert out[-1] == pytest.approx((10.0, 0.0))  # endpoint preserved
    for a, b in zip(out[:-1], out[1:]):
        assert geom._dist(a, b) == pytest.approx(2.0)


def test_resample_keeps_endpoint_on_non_multiple():
    pts = [(0.0, 0.0), (5.0, 0.0)]
    out = geom.resample_polyline(pts, 2.0)
    # stations 0,2,4 then true endpoint 5 appended
    assert out[-1] == pytest.approx((5.0, 0.0))
    assert geom._dist(out[-2], out[-1]) == pytest.approx(1.0)


def test_resample_rejects_nonpositive_spacing():
    with pytest.raises(ValueError):
        geom.resample_polyline([(0.0, 0.0), (1.0, 0.0)], 0.0)


def test_resample_single_and_empty():
    assert geom.resample_polyline([], 0.5) == []
    assert geom.resample_polyline([(1.0, 1.0)], 0.5) == [(1.0, 1.0)]


# --- slicing ---------------------------------------------------------------

def test_slice_basic():
    pts = [(0.0, 0.0), (10.0, 0.0)]
    out = geom.slice_polyline(pts, 2.0, 6.0)
    assert out[0] == pytest.approx((2.0, 0.0))
    assert out[-1] == pytest.approx((6.0, 0.0))


def test_slice_includes_interior_vertices():
    pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    out = geom.slice_polyline(pts, 5.0, 15.0)
    assert out[0] == pytest.approx((5.0, 0.0))
    assert (10.0, 0.0) in [pytest.approx(p) for p in out]
    assert out[-1] == pytest.approx((10.0, 5.0))


def test_slice_swaps_reversed_bounds():
    pts = [(0.0, 0.0), (10.0, 0.0)]
    a = geom.slice_polyline(pts, 6.0, 2.0)
    b = geom.slice_polyline(pts, 2.0, 6.0)
    assert a == pytest.approx(b)


def test_slice_zero_span_is_single_point():
    pts = [(0.0, 0.0), (10.0, 0.0)]
    out = geom.slice_polyline(pts, 4.0, 4.0)
    assert len(out) == 1
    assert out[0] == pytest.approx((4.0, 0.0))


# --- route_link_ids ordered chaining --------------------------------------

def test_chain_by_ids_order_and_join():
    centerlines = {
        10: [(0.0, 0.0), (1.0, 0.0)],
        20: [(1.0, 0.0), (2.0, 0.0)],
        30: [(2.0, 0.0), (3.0, 0.0)],
    }
    chain = geom.chain_by_ids(centerlines, [10, 20, 30])
    assert chain[0] == (0.0, 0.0)
    assert chain[-1] == (3.0, 0.0)
    # coincident joins de-duplicated -> 4 vertices, not 6
    assert len(chain) == 4


def test_chain_by_ids_auto_reverses_segment():
    centerlines = {
        10: [(0.0, 0.0), (1.0, 0.0)],
        20: [(2.0, 0.0), (1.0, 0.0)],  # stored reversed
    }
    chain = geom.chain_by_ids(centerlines, [10, 20])
    assert chain[-1] == (2.0, 0.0)  # segment 20 flipped to continue forward


def test_chain_by_ids_unknown_id_raises():
    with pytest.raises(KeyError):
        geom.chain_by_ids({10: [(0.0, 0.0), (1.0, 0.0)]}, [10, 99])


# --- fallback chaining -----------------------------------------------------

def test_chain_fallback_links_toward_goal():
    centerlines = {
        1: [(0.0, 0.0), (5.0, 0.0)],
        2: [(5.0, 0.0), (10.0, 0.0)],
        3: [(10.0, 0.0), (15.0, 0.0)],
        9: [(0.0, 50.0), (5.0, 50.0)],  # far decoy, must be ignored
    }
    chain = geom.chain_fallback(centerlines, (0.0, 0.0), (15.0, 0.0), threshold=1.0)
    assert chain[0] == pytest.approx((0.0, 0.0))
    assert chain[-1] == pytest.approx((15.0, 0.0))
    assert all(_almost(y, 0.0) for (_, y) in chain)  # decoy excluded


def test_chain_fallback_stops_when_gap_too_large():
    centerlines = {
        1: [(0.0, 0.0), (5.0, 0.0)],
        2: [(20.0, 0.0), (25.0, 0.0)],  # 15 m gap, beyond threshold
    }
    chain = geom.chain_fallback(centerlines, (0.0, 0.0), (25.0, 0.0), threshold=1.0)
    assert chain[-1] == pytest.approx((5.0, 0.0))  # could not reach segment 2


def test_chain_fallback_empty():
    assert geom.chain_fallback({}, (0.0, 0.0), (1.0, 0.0), threshold=1.0) == []


# --- heading ---------------------------------------------------------------

def test_heading_at():
    pts = [(0.0, 0.0), (0.0, 1.0)]
    assert geom.heading_at(pts, 0) == pytest.approx(math.pi / 2)
    assert geom.heading_at(pts, 1) == pytest.approx(math.pi / 2)  # clamps to last seg
    assert geom.heading_at([(0.0, 0.0)], 0) == 0.0


# --- local-window projection (item 6: read-only map-matching) -----------------
def test_project_point_window_prefers_local_over_global_nearest():
    # 두 평행 차선이 겹쳐 보이는 멀티링크 경로: 위(y=0) 차선을 지나다가 GPS 노이즈로
    # 점이 아래(y=0.2) 평행 사본에 더 가깝게 찍혀도, 윈도우가 직전 station 근처(앞쪽
    # 차선)로 투영을 묶어 뒤/평행 사본으로 튀지 않아야 한다.
    pts = [(0.0, 0.0), (10.0, 0.0),           # 앞 차선 (station 0..10)
           (10.0, 0.2), (0.0, 0.2)]            # 되돌아오는 평행 차선 (station 10.2..20.2)
    # 전역 최근접은 아래 사본(station~17)으로 갈 수 있다.
    glob = geom.project_point(pts, 3.0, 0.15)
    win = geom.project_point_window(pts, 3.0, 0.15, 1.0, 8.0)   # 직전 s≈3 근처 윈도우
    assert win["arclen"] < 8.0            # 앞 차선에 머문다
    assert win["arclen"] <= glob["arclen"]


def test_project_point_window_falls_back_when_window_empty():
    pts = [(0.0, 0.0), (10.0, 0.0)]
    # 윈도우가 경로 밖(음수 구간)이면 전역 최근접으로 폴백.
    win = geom.project_point_window(pts, 3.0, 0.0, -100.0, -50.0)
    glob = geom.project_point(pts, 3.0, 0.0)
    assert win["arclen"] == pytest.approx(glob["arclen"])
