"""init_pose (item 10): survey 5179 -> map frame 변환 부호/값 단위테스트 (ROS 불요 로직)."""

import math

import pytest

from valeo_system.init_pose_node import survey_5179_to_map, yaw_to_quat_zw


def test_survey_5179_to_map_matches_pipeline():
    # 현재 배포값으로 P4 측량점을 map frame으로. (5179 - 맵원점) + map_offset.
    origin = [1106479.972, 1760186.825]   # 맵 enu_origin_epsg5179
    map_offset = [-657.7544, -188.8528]
    p4 = [1107125.81, 1760349.48]
    x, y = survey_5179_to_map(p4, origin, map_offset)
    # (645.838 - 657.7544, 162.655 - 188.8528)
    assert x == pytest.approx(-11.9164, abs=1e-3)
    assert y == pytest.approx(-26.1978, abs=1e-3)


def test_survey_at_origin_is_map_offset():
    # 5179 원점에 놓이면 map frame 좌표 = map_offset 그대로.
    assert survey_5179_to_map([10.0, 20.0], [10.0, 20.0], [3.0, -4.0]) == (3.0, -4.0)


def test_yaw_to_quat_east_and_north():
    z, w = yaw_to_quat_zw(0.0)            # 동쪽
    assert z == pytest.approx(0.0) and w == pytest.approx(1.0)
    z, w = yaw_to_quat_zw(math.pi / 2)   # 북쪽(ENU +y)
    assert z == pytest.approx(math.sin(math.pi / 4))
