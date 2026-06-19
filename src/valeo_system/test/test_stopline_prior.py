"""item 4: 정지선 거리(스케일=차속) 공식의 부호/스케일 단위테스트 (카메라 불요).

Z = ρ·v·dt / Δρ. 실 영상 임계·검출은 미검증(실 영상 필요) — 여기선 거리 공식만 잠근다.
"""

import pytest

from valeo_system.stopline_prior_node import stopline_distance_from_flow as Z


def test_distance_scales_with_speed():
    # 같은 ρ·Δρ에서 차속 2배면 거리 2배(스케일이 차속으로 복원됨).
    d1 = Z(100.0, 5.0, 1.0, 0.25)
    d2 = Z(100.0, 5.0, 2.0, 0.25)
    assert d2 == pytest.approx(2.0 * d1)


def test_distance_inverse_with_flow():
    # Δρ(접근 속도)가 클수록(가까울수록) 거리 작다.
    near = Z(100.0, 20.0, 1.0, 0.25)
    far = Z(100.0, 2.0, 1.0, 0.25)
    assert near < far


def test_distance_value():
    # Z = ρ·v·dt/Δρ = 100*1.0*0.25/5 = 5.0 m
    assert Z(100.0, 5.0, 1.0, 0.25) == pytest.approx(5.0)


def test_nonphysical_inputs_return_none():
    assert Z(100.0, 0.0, 1.0, 0.25) is None     # Δρ=0 (정지/평행)
    assert Z(100.0, 5.0, 0.0, 0.25) is None     # v=0 (baseline 없음)
    assert Z(-1.0, 5.0, 1.0, 0.25) is None      # ρ<=0 (수평선 위)
    assert Z(100.0, -5.0, 1.0, 0.25) is None    # Δρ<0 (멀어짐)
