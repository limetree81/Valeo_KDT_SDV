"""연속 주차차 벽 검출 단위테스트 (순수, ROS 무관).

핵심: 3~4대를 하나의 벽 span으로 병합하는가(개별이면 차 사이 weaving). 큰 갭은 분리.
"""
from valeo_can_bridge.wall_detect import detect_right_wall, corridor_clear, forward_obstacle_dist


# ---- forward_obstacle_dist: 바닥/넓은면 반사 거부 ----
def test_forward_dist_real_object():
    # 정중앙 2m에 국소 물체(y -0.2~0.2) → 거리 ~2.0 반환
    pts = [(2.0, y) for y in (-0.2, -0.1, 0.0, 0.1, 0.2)]
    d = forward_obstacle_dist(pts, corridor_half=0.30, x_max=4.0, ground_y_span=2.0, range_tol=0.25)
    assert abs(d - 2.0) < 0.05


def test_forward_dist_rejects_ground_band():
    # 2m에 y가 -5~+9로 넓게 퍼진 바닥반사 → 장애물 아님 → None(그 뒤 아무것도 없으면)
    pts = [(2.0, y / 10.0) for y in range(-50, 91, 5)]   # y -5.0..+9.0
    d = forward_obstacle_dist(pts, 0.30, 4.0, ground_y_span=2.0, range_tol=0.25)
    assert d is None


def test_forward_dist_skips_ground_takes_real_behind():
    # 2m 바닥띠(거부) + 3m 국소 물체 → 3m 반환
    ground = [(2.0, y / 10.0) for y in range(-50, 91, 5)]
    obj = [(3.0, y) for y in (-0.1, 0.0, 0.1)]
    d = forward_obstacle_dist(ground + obj, 0.30, 4.0, 2.0, 0.25)
    assert abs(d - 3.0) < 0.05


def test_forward_dist_disabled_when_span_zero():
    # ground_y_span<=0 이면 바닥거부 비활성(기존 동작=최근접 반환)
    pts = [(2.0, y / 10.0) for y in range(-50, 91, 5)]
    d = forward_obstacle_dist(pts, 0.30, 4.0, ground_y_span=0.0, range_tol=0.25)
    assert d is not None and d < 2.1

# 밴드 파라미터(테스트 공통): 전방 12m, 우측~중앙 y[-1.5, 0.3], 차 사이 갭 3m 병합, 최소 4점
P = dict(x_max=12.0, y_lo=-1.5, y_hi=0.3, gap_merge_m=3.0, min_points=4)


def _car(x0, length=2.0, y=-0.6, n=5):
    """x0에서 시작하는 길이 length의 차 1대(우측 y) 점들."""
    return [(x0 + length * i / (n - 1), y) for i in range(n)]


def test_single_car_is_one_wall():
    w = detect_right_wall(_car(3.0), **P)
    assert w is not None
    d_first, d_last, y_max, n = w
    assert abs(d_first - 3.0) < 1e-6
    assert abs(d_last - 5.0) < 1e-6
    assert abs(y_max - (-0.6)) < 1e-6


def test_three_cars_small_gap_merge_into_one_wall():
    # 차 3대: 3~5, 6.5~8.5, 10~12 (차 사이 갭 1.5m < 3m) -> 한 벽 [3, 12]
    pts = _car(3.0) + _car(6.5) + _car(10.0)
    w = detect_right_wall(pts, **P)
    assert w is not None
    d_first, d_last, y_max, n = w
    assert abs(d_first - 3.0) < 1e-6
    assert abs(d_last - 12.0) < 1e-6     # 마지막 차 끝까지 = 한 벽
    assert n == 15


def test_big_gap_keeps_only_nearest_wall():
    # 차1: 3~5, 차2: 9~11 (갭 4m > 3m) -> 가장 가까운 벽만 [3,5]
    pts = _car(3.0) + _car(9.0)
    w = detect_right_wall(pts, **P)
    assert w is not None
    d_first, d_last, _, _ = w
    assert abs(d_first - 3.0) < 1e-6
    assert abs(d_last - 5.0) < 1e-6      # 차2는 별개 벽이라 미포함


def test_too_few_points_is_none():
    assert detect_right_wall(_car(3.0, n=3), **P) is None   # 3점 < min 4


def test_empty_band_is_none():
    # 모두 좌측(y>0.3, 대향차로) -> 밴드 밖
    assert detect_right_wall([(5.0, 1.0), (6.0, 1.2)], **P) is None


def test_y_max_picks_most_intruding_point():
    # 차가 비스듬히 차로로 삐져나옴: 일부 점 y=-0.2(중앙쪽)
    pts = _car(3.0, y=-0.6) + [(4.0, -0.2)]
    w = detect_right_wall(pts, **P)
    assert abs(w[2] - (-0.2)) < 1e-6     # y_max = 가장 차로로 들어온 점


def test_behind_and_out_of_range_filtered():
    # x<=0(뒤) 와 x>x_max(너무 멈) 제외
    pts = _car(3.0) + [(-1.0, -0.6), (20.0, -0.6)]
    w = detect_right_wall(pts, **P)
    assert abs(w[0] - 3.0) < 1e-6 and abs(w[1] - 5.0) < 1e-6


# ---- corridor_clear: straddle 목표경로 회랑 비었는지 ----
def test_corridor_clear_excludes_right_wall():
    # straddle 회랑 y[0.45,1.35]. 우측 벽(y=-0.6)은 회랑 밖 -> clear(버그 수정의 핵심)
    wall_pts = _car(3.0, y=-0.6) + _car(6.0, y=-0.6)
    assert corridor_clear(wall_pts, x_max=13.0, y_lo=0.45, y_hi=1.35) is True


def test_corridor_blocked_by_oncoming():
    # 대향 장애물(y=0.9)이 straddle 회랑 안 -> not clear
    pts = _car(3.0, y=-0.6) + [(8.0, 0.9)]
    assert corridor_clear(pts, x_max=13.0, y_lo=0.45, y_hi=1.35) is False


def test_corridor_ignores_points_beyond_xmax():
    # 회랑 안이라도 x_max 너머면 무시
    assert corridor_clear([(20.0, 0.9)], x_max=13.0, y_lo=0.45, y_hi=1.35) is True
