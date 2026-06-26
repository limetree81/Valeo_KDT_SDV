"""연속 주차차 벽 straddle 기동 파라미터 단위테스트 (순수, ROS 무관).

핵심: 벽이 있으면 hold_end가 마지막 차(d_last)까지 가서 차 사이 복귀(weaving)가 없어야 한다.
벽이 없으면 기존 거동(최근접 장애물 기준) 불변.
"""
from vehicle_control.pure_pursuit import maneuver_span, maneuver_offset_profile

# 공통 파라미터
KW = dict(nudge_off=0.6, overtake_off=1.0, straddle_off=0.9, straddle_clear=0.5,
          ramp_m=2.5, clear_after=1.0, side_sign=1.0)


def test_wall_holds_until_last_car():
    # 벽 [3, 12], y_max=-0.3.  s0=0, 최근접 장애물=3m
    d, ramp_out, hold_end = maneuver_span(0.0, (3.0, 12.0, -0.3), 3.0, "NUDGE", **KW)
    assert d == 0.9                       # straddle 오프셋(중앙선)
    assert hold_end == 12.0 + 1.0         # 마지막 차 너머까지 유지(d_last+clear_after)
    assert ramp_out == 2.5                # min(ramp_m, max(1,d_first=3)) = 2.5


def test_wall_offset_grows_if_wall_intrudes():
    # 벽이 차로로 더 들어옴(y_max=0.6) -> 오프셋 = y_max+clear=1.1 > straddle 0.9
    d, _, _ = maneuver_span(0.0, (3.0, 12.0, 0.6), 3.0, "NUDGE", **KW)
    assert abs(d - 1.1) < 1e-9


def test_no_wall_keeps_legacy_behavior():
    # 벽 None -> 기존: hold_end = 최근접 장애물(4) + clear_after(1)
    d, ramp_out, hold_end = maneuver_span(0.0, None, 4.0, "NUDGE", **KW)
    assert d == 0.6                       # nudge 기본 오프셋
    assert hold_end == 4.0 + 1.0
    d_o, _, _ = maneuver_span(0.0, None, 4.0, "OVERTAKE", **KW)
    assert d_o == 1.0                     # overtake 기본


def test_short_wall_uses_legacy_not_straddle():
    # 짧은 벽(길이 0.1 < wall_min_len 1.0)은 단일박스 -> 레거시(nudge), straddle 아님
    d, _, hold_end = maneuver_span(0.0, (6.0, 6.1, -0.3), 6.0, "NUDGE",
                                   wall_min_len=1.0, **KW)
    assert d == 0.6                       # nudge 기본(straddle 0.9 아님)
    assert hold_end == 6.0 + 1.0          # 최근접 장애물 기준(d_last 아님)


def test_right_side_sign():
    kw = dict(KW)
    kw["side_sign"] = -1.0
    d, _, _ = maneuver_span(0.0, (3.0, 12.0, -0.3), 3.0, "NUDGE", **kw)
    assert d == -0.9                      # 우측 회피면 부호 반대


def test_no_weaving_offset_held_between_cars():
    """벽 [3,12] 기동에서 차1 너머(s=6, 차2 앞)에서도 오프셋이 0으로 복귀하지 않아야."""
    s0 = 0.0
    d, ramp_out, hold_end = maneuver_span(s0, (3.0, 12.0, -0.3), 3.0, "NUDGE", **KW)
    off_between = maneuver_offset_profile(6.0, s0, ramp_out, hold_end, KW["ramp_m"], d)
    assert abs(off_between - d) < 1e-9    # 차 사이에서도 풀 오프셋 유지(weaving 없음)
    # 레거시(벽 무시, hold_end=차1+1=4)였다면 s=6은 복귀 구간이라 오프셋 줄어듦 → 대조
    d2, ro2, he2 = maneuver_span(s0, None, 3.0, "NUDGE", **KW)
    off_legacy = maneuver_offset_profile(6.0, s0, ro2, he2, KW["ramp_m"], d2)
    assert off_legacy < d2                # 레거시는 이미 복귀 중(weaving)
