"""stopline_cam 핵심 검출(transverse_band, longest_true_run) 단위테스트.

중앙게이팅 = 흰 픽셀이 트리거 ROI 한 행을 가로질러 연속으로 채워야(span) 정지선. 좌/대향 차로의
옆쪽 선·세로줄·얼룩은 span/커버리지 미달로 배제.
"""
import numpy as np

from valeo_system.stopline_cam_node import transverse_band, longest_true_run

BAND_MIN, SPAN_MIN = 0.40, 0.60


def test_longest_run():
    assert longest_true_run(np.array([0, 1, 1, 1, 0, 1], dtype=bool)) == 3
    assert longest_true_run(np.array([0, 0, 0], dtype=bool)) == 0


def _empty(h=20, w=40):
    return np.zeros((h, w), dtype=bool)


def test_transverse_stopline_detected():
    # 가로 띠: 하단 몇 행이 폭 전체 흰색 → cov·span 모두 높음
    w = _empty()
    w[15:18, :] = True
    cov, span = transverse_band(w)
    assert cov >= BAND_MIN and span >= SPAN_MIN


def test_side_line_rejected_center_gating():
    # 좌측에만 있는 선(좌차로 정지선 모사): 중앙 ROI에서 일부만 채움 → span 미달
    w = _empty()
    w[15:18, 0:10] = True        # 폭 40 중 좌 10칸만(25%)
    cov, span = transverse_band(w)
    assert not (cov >= BAND_MIN and span >= SPAN_MIN)


def test_vertical_stripe_rejected():
    # 세로줄(크로스워크 줄무늬 모사): 한 열만 흰색 → 행 커버리지 낮음
    w = _empty()
    w[:, 20] = True
    cov, span = transverse_band(w)
    assert cov < BAND_MIN


def test_speckle_rejected():
    rng = np.random.default_rng(0)
    w = rng.random((20, 40)) < 0.05   # 5% 잡음
    cov, span = transverse_band(w)
    assert not (cov >= BAND_MIN and span >= SPAN_MIN)


def test_empty_safe():
    assert transverse_band(np.zeros((0, 0), dtype=bool)) == (0.0, 0.0)
