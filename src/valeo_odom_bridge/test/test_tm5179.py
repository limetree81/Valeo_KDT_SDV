"""EPSG:5179 (Korea 2000 Unified TM) projection check.

근거: HD 맵 testarea_all_enu.json 헤더에 enu_origin_wgs84 와 enu_origin_epsg5179 가
함께 저장돼 있다. geodetic_to_tm5179(enu_origin_wgs84) 가 저장된 enu_origin_epsg5179 와
일치해야 측위(gps_enu_bridge epsg5179 모델)와 맵이 같은 프레임을 쓴다고 보장된다.
"""
import math

from valeo_odom_bridge.gps_enu_bridge import geodetic_to_tm5179


def test_tm5179_matches_map_stored_origin():
    # testarea_all_enu.json 저장값
    origin_wgs84_lon, origin_wgs84_lat = 128.6789197, 35.8324096
    stored_5179 = (1106479.972, 1760186.825)
    x, y = geodetic_to_tm5179(origin_wgs84_lat, origin_wgs84_lon)
    # 저장 정밀도 mm 수준 → 0.05 m 이내 일치 요구
    assert abs(x - stored_5179[0]) < 0.05, f"easting off by {x - stored_5179[0]:.4f} m"
    assert abs(y - stored_5179[1]) < 0.05, f"northing off by {y - stored_5179[1]:.4f} m"


def test_tm5179_datum_relative_offset_is_constant():
    # epsg5179 모델에서 ego↔맵 정합용 map_offset = -(datum 의 맵-로컬 좌표).
    # 맵-로컬(datum) = TM(datum) - origin5179 이 위치무관 상수임을 확인(같은 투영이므로
    # 두 점의 차가 곧 격자 변위 = 상수 offset 으로 환원 가능).
    origin5179 = (1106479.972, 1760186.825)
    datum_lat, datum_lon = 35.8341190, 128.6862139
    dx, dy = geodetic_to_tm5179(datum_lat, datum_lon)
    map_local_datum = (dx - origin5179[0], dy - origin5179[1])
    # 기대값(스크립트 검증): (656.5x, 197.5x) → map_offset_xy = -(이 값)
    assert abs(map_local_datum[0] - 656.54) < 0.5
    assert abs(map_local_datum[1] - 197.57) < 0.5
