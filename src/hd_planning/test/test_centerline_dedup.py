# WIP — 검증, 실차 미검증
"""2018/2023 중복 centerline 정리(레이어 필터) 검증.

이 맵은 같은 도로가 2018판(a3_link, int id)·2023판(a2_link, str id) 두 벌로 중복 수록돼
차로당 후보 centerline이 둘이다. load_hd_map(centerline_layers=[...])로 한 판만 남긴다.
"""

import json
import math
import os
import tempfile

from hd_planning.hd_map_io import load_hd_map
from hd_planning import path_geometry as geom


def _write(tmp, features):
    path = os.path.join(tmp, "m.json")
    with open(path, "w") as f:
        json.dump({"frame": "local_metre_ENU", "enu_origin_wgs84": [0, 0],
                   "enu_origin_epsg5179": [0, 0], "note": "", "features": features}, f)
    return path


# 같은 차로가 2018·2023 두 판으로 중복(좌표 동일) + 노드 + 정지선
_DUP_FEATURES = [
    {"category": "centerline", "type": "line", "layer": "SEC01_2023_a2_link",
     "id": "A223CE004291", "coords": [{"x": 0.0, "y": 0.0}, {"x": 10.0, "y": 0.0}]},
    {"category": "centerline", "type": "line", "layer": "SEC01_2018_a3_link",
     "id": 112524, "coords": [{"x": 0.0, "y": 0.0}, {"x": 10.0, "y": 0.0}]},
    {"category": "node", "type": "point", "layer": "SEC01_2023_a1_node",
     "id": 5, "coords": {"x": 0.0, "y": 0.0}},
    {"category": "stop_line", "type": "line", "layer": "SEC01_2018_a2_stop",
     "id": 900, "coords": [{"x": 5.0, "y": -1.0}, {"x": 5.0, "y": 1.0}]},
]


def test_loader_keeps_all_by_default():
    with tempfile.TemporaryDirectory() as tmp:
        hd = load_hd_map(_write(tmp, _DUP_FEATURES))
    assert len(hd["centerlines"]) == 2, "기본은 두 판 모두 로드(중복 그대로)"
    assert 112524 in hd["centerlines"] and "A223CE004291" in hd["centerlines"]


def test_loader_filter_keeps_only_2023_a2_link():
    with tempfile.TemporaryDirectory() as tmp:
        hd = load_hd_map(_write(tmp, _DUP_FEATURES),
                         centerline_layers=["SEC01_2023_a2_link"])
    ids = list(hd["centerlines"].keys())
    assert ids == ["A223CE004291"], "2023 a2_link 1개만 남아야: %r" % ids
    assert 112524 not in hd["centerlines"], "2018 a3_link(중복)이 제거돼야"
    assert all(isinstance(i, str) for i in ids), "남은 건 2023(문자열 id)뿐"
    # 정지선/노드는 centerline 필터에 영향 없음
    assert 900 in hd["stop_lines"], "정지선은 필터와 무관하게 유지"
    assert 5 in hd["nodes"]


def test_duplicate_makes_projection_ambiguous_filter_resolves():
    """중복이 있으면 같은 차로에 거리 0 후보가 둘 -> 최근접이 어느 판인지 비결정.
    필터하면 후보가 하나라 명확해진다."""
    pt = (5.0, 0.0)  # 공유 차로 위의 점
    with tempfile.TemporaryDirectory() as tmp:
        path = _write(tmp, _DUP_FEATURES)
        dup = load_hd_map(path)["centerlines"]
        one = load_hd_map(path, centerline_layers=["SEC01_2023_a2_link"])["centerlines"]
    # 중복: 두 centerline 모두 거리 ~0 (어느 것에 매핑될지 모호)
    dists = {cid: geom.project_point(pts, *pt)["dist"] for cid, pts in dup.items()}
    near0 = [cid for cid, d in dists.items() if d < 1e-6]
    assert len(near0) == 2, "중복이면 거리0 후보가 둘이어야(모호): %r" % dists
    # 필터: 후보 하나, 2023판
    assert len(one) == 1 and "A223CE004291" in one


def test_real_map_filter_drops_2018_duplicates():
    """실제 맵 스모크(파일 있으면): 전체 1108 -> 2023 a2_link 617, int(2018) id 전무."""
    real = os.path.expanduser("~/ros2_ws/maps/testarea_all_enu.json")
    if not os.path.exists(real):
        return  # 파일 없으면 건너뜀(CI 등)
    full = load_hd_map(real)["centerlines"]
    filt = load_hd_map(real, centerline_layers=["SEC01_2023_a2_link"])["centerlines"]
    assert len(full) == 1108, "전체 centerline 수 변동: %d" % len(full)
    assert len(filt) == 617, "2023 a2_link 수 변동: %d" % len(filt)
    assert all(isinstance(i, str) for i in filt), "필터 후 2018 int id가 남음"
    # 정지선은 유지
    assert len(load_hd_map(real, centerline_layers=["SEC01_2023_a2_link"])["stop_lines"]) == \
        len(load_hd_map(real)["stop_lines"])
