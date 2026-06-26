"""연속 주차차 '벽' 검출 (순수, ROS 무관 — SIL 단위테스트용).

데모 시나리오: 좌회전 후 우측 차로에 차가 연속 3~4대 주차. 개별로 피하면 차 사이에서
차로로 복귀하다 다음 차로 weaving한다. 그래서 run 전체를 하나의 종방향 '벽'(span)으로
보고, 한 번 중앙선 straddle로 비켜 마지막 차 너머에서만 복귀해야 한다(설계: avoidance
재설계, eng-note 2026-06-22_wall-detect).

이 모듈은 그 '벽'을 검출만 한다(관측 단계): 전방 우측 밴드의 점을 x로 정렬해 종방향
갭이 작은 점들을 한 벽으로 병합하고, 가장 가까운 벽의 span [d_first, d_last]과 벽이
차로로 가장 많이 들어온 횡extent(y_max)·점수를 돌려준다. 기동(straddle/복귀)은 다음 단계.

좌표계: base_link (x 전방, y 좌측+). 주차차는 우측이라 y<0쪽이 많고, 차로로 삐져나온
가장 왼쪽 점(y_max)이 회피 오프셋 크기를 정한다.
"""


def detect_right_wall(points, x_max, y_lo, y_hi, gap_merge_m, min_points):
    """전방 우측 밴드의 연속 장애물 벽을 하나의 span으로 검출.

    points: iterable of (x, y) (base_link). x_max: 전방 탐색 한계(m).
    밴드: 0 < x <= x_max AND y_lo <= y <= y_hi (주차차 차로, 보통 y_lo<0).
    밴드 점을 x로 정렬, 인접 x-gap <= gap_merge_m 이면 한 벽으로 병합(차 사이 갭<gap_merge면
    3~4대가 한 벽). 가장 가까운(첫) 벽이 점 >= min_points면 반환.

    return (d_first, d_last, y_max, n)  또는  None.
      d_first/d_last: 벽 종방향 근/원 끝(m) — 램프 시작/복귀 지점 결정.
      y_max: 벽이 차로로 가장 들어온 횡위치(m) — straddle 오프셋 크기 결정.
      n: 벽 점 수.
    """
    band = [(float(x), float(y)) for (x, y) in points
            if 0.0 < x <= x_max and y_lo <= y <= y_hi]
    if len(band) < min_points:
        return None
    band.sort()  # x 우선
    group = [band[0]]
    for prev, p in zip(band, band[1:]):
        if p[0] - prev[0] <= gap_merge_m:
            group.append(p)
        else:
            break   # 첫(가장 가까운) 벽까지만 — 그 뒤는 별개 벽
    if len(group) < min_points:
        return None
    d_first = group[0][0]
    d_last = group[-1][0]
    y_max = max(y for _, y in group)
    return (d_first, d_last, y_max, len(group))


def corridor_clear(points, x_max, y_lo, y_hi):
    """x∈(0,x_max], y∈[y_lo,y_hi] 회랑에 점이 하나도 없으면 True(빔).

    회피 클리어런스 재정의용: straddle **목표경로**(중앙선~대향차로, y_lo>0) 회랑을 벽 구간에
    걸쳐 검사한다. 벽(우측 주차차, y<y_lo)은 회랑 밖이라 자연히 제외 — 기존 per-scan 측면
    회랑이 전방 장애물과 겹쳐 영구 False이던 corridor-overlap 버그를 끊는다."""
    for x, y in points:
        if 0.0 < x <= x_max and y_lo <= y <= y_hi:
            return False
    return True


def forward_obstacle_dist(points, corridor_half, x_max, ground_y_span, range_tol):
    """전방 회랑(|y|<=corridor_half, 0<x<=x_max) 최근접 장애물 거리 sqrt(x²+y²). 단, 같은
    거리대(±range_tol)에 y가 ground_y_span 이상 넓게 퍼진 점(바닥/넓은면 반사 = 정중앙 2m
    바닥에 라이다가 닿아 횡으로 −5~+9m 띠로 찍힘)은 장애물 아님 → 건너뛰고 다음 후보.
    실물체는 횡으로 국소(차폭~). 반환 거리 또는 None. ground_y_span<=0 이면 바닥거부 비활성."""
    cand = sorted((x * x + y * y, x, y) for x, y in points
                  if 0.0 < x <= x_max and abs(y) <= corridor_half)
    for d2, x, _y in cand:
        if ground_y_span > 0.0:
            band = [py for px, py in points if abs(px - x) <= range_tol]
            if band and (max(band) - min(band)) > ground_y_span:
                continue   # 바닥/넓은띠 → 장애물 아님
        return d2 ** 0.5
    return None
