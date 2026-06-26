"""휠속 새니타이저(wheel_sample_ok) 단위테스트.

근거: 2026-06-21 bag분석 — 후반주행 EKF 발산 근원은 CAN 콜백 버스트로 인한 dt 붕괴(1ms)로
linear_x=delta_s/dt 폭발(5~122 m/s, 엔코더 거리는 정상 ~15mm). dt게이트+속도백스톱으로 거부.
"""
from valeo_can_bridge.can_bridge_node import wheel_sample_ok

DT_MIN = 0.004
V_MAX = 3.0


def test_normal_frame_passes():
    # 정상: dt=13ms, 거리 10.4mm → v≈0.8 m/s
    ok, v = wheel_sample_ok(0.013, 0.0104, DT_MIN, V_MAX)
    assert ok and abs(v - 0.8) < 0.05


def test_dt_collapse_rejected():
    # dt 붕괴 1.35ms + 정상거리 15mm → v≈11 m/s 폭발. dt게이트가 먼저 거부.
    ok, _ = wheel_sample_ok(0.00135, 0.015, DT_MIN, V_MAX)
    assert not ok


def test_negative_dt_rejected():
    # 타임스탬프 역전(dt<0)도 dt게이트로 거부(기존 dt<=0→1e-3 floor 제거의 대체).
    ok, _ = wheel_sample_ok(-0.2, 0.01, DT_MIN, V_MAX)
    assert not ok


def test_velocity_backstop_rejected():
    # dt 정상(10ms)이지만 거리 과대로 v=5 m/s → 백스톱 거부.
    ok, v = wheel_sample_ok(0.010, 0.05, DT_MIN, V_MAX)
    assert not ok and v == 5.0


def test_real_max_speed_passes():
    # 실측 진짜 최대 ~2.7 m/s(p99.9)는 통과(정상주행 보존).
    ok, v = wheel_sample_ok(0.013, 2.7 * 0.013, DT_MIN, V_MAX)
    assert ok and abs(v - 2.7) < 0.05
