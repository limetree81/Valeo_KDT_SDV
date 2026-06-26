# WIP / stub - SIL only, not hardware-verified, pending review
"""Pure Pursuit geometry — pure functions, no ROS, no I/O.

Everything operates on plain lists of ``(x, y)`` float tuples and scalar ego
state ``(x, y, yaw)`` so it can be unit-tested without a workspace build or
hardware. Units: metres / radians in the path frame. The ROS glue (topics,
message packing, units to /path_tracker/cmd) lives in pure_pursuit_node.py.

Sign conventions (documented + tested):
  - cross-track error: positive when the ego is to the LEFT of the path heading.
  - curvature / steering: positive turns left (counter-clockwise).
"""

import math


def _dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def cumulative_arclen(path):
    s = [0.0]
    for i in range(1, len(path)):
        s.append(s[-1] + _dist(path[i - 1], path[i]))
    return s


def lookahead_distance(speed_mps, gain, offset, ld_min, ld_max):
    """Speed-proportional look-ahead Ld, then clamp to [ld_min, ld_max].

    Affine model Ld = gain*v + offset fit to docs/modules/ros2-nav-slam.md
    anchors (3 km/h -> 0.4 m, 5 km/h -> 0.7 m); see the node for the default
    derivation. Clamp keeps Ld positive/bounded at v -> 0 and high speed.
    """
    ld = gain * speed_mps + offset
    return max(ld_min, min(ld_max, ld))


def project_ego(path, ex, ey):
    """Nearest projection of the ego point onto the polyline.

    Returns dict: ``point`` (px,py), ``seg`` index, ``t`` in [0,1], ``arclen``
    (station from start), ``dist`` (unsigned), ``cross_track`` (signed, left +).
    Raises ValueError on an empty path; a single-vertex path has zero arclen.
    """
    if not path:
        raise ValueError("empty path")
    if len(path) == 1:
        return {"point": tuple(path[0]), "seg": 0, "t": 0.0, "arclen": 0.0,
                "dist": _dist(path[0], (ex, ey)), "cross_track": 0.0}
    s = cumulative_arclen(path)
    best = None
    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        if seg2 == 0.0:
            t = 0.0
        else:
            t = ((ex - ax) * dx + (ey - ay) * dy) / seg2
            t = max(0.0, min(1.0, t))
        cx, cy = ax + t * dx, ay + t * dy
        d = math.hypot(ex - cx, ey - cy)
        if best is None or d < best["dist"]:
            seglen = math.sqrt(seg2)
            # signed cross-track via z of (tangent x ego_offset); left positive
            if seglen > 0.0:
                tx, ty = dx / seglen, dy / seglen
            else:
                tx, ty = 1.0, 0.0
            cross = tx * (ey - cy) - ty * (ex - cx)
            best = {"point": (cx, cy), "seg": i, "t": t,
                    "arclen": s[i] + t * seglen, "dist": d, "cross_track": cross}
    return best


def point_at_arclen(path, station):
    """Polyline point at arc-length ``station`` (clamped to [0, total])."""
    if len(path) == 1:
        return tuple(path[0])
    s = cumulative_arclen(path)
    if station <= 0.0:
        return tuple(path[0])
    if station >= s[-1]:
        return tuple(path[-1])
    i = 0
    while i < len(path) - 2 and s[i + 1] < station:
        i += 1
    seg = s[i + 1] - s[i]
    t = 0.0 if seg == 0.0 else (station - s[i]) / seg
    ax, ay = path[i]
    bx, by = path[i + 1]
    return (ax + t * (bx - ax), ay + t * (by - ay))


def find_lookahead_point(path, proj_arclen, ld):
    """Target point one look-ahead ``ld`` ahead of the ego projection.

    Returns ``(point, reached_end)`` where reached_end is True if the target was
    clamped to the path end (ego is within ld of the goal).
    """
    s_total = cumulative_arclen(path)[-1] if len(path) >= 2 else 0.0
    target_station = proj_arclen + ld
    reached_end = target_station >= s_total
    return point_at_arclen(path, target_station), reached_end


def pursuit_curvature(ex, ey, eyaw, tx, ty, ld):
    """Pure Pursuit curvature kappa = 2*sin(alpha)/L (L = 실제 타깃 현거리).

    alpha is the angle of the target in the ego body frame. Returns
    ``(kappa, alpha)``. Positive kappa = left turn. ld must be > 0.

    [2026-06-23 bag분석 수정] 분모는 명령 Ld가 아니라 '실제 타깃 현(chord) 거리'를 쓴다.
    회전 중 select_forward_target이 0.8~1.5m 점이 차 옆/뒤라 앞쪽 ~2m까지 스캔해 타깃을 잡는데,
    분모에 명령 Ld(0.8)을 쓰면 곡률이 target_dist/Ld(중앙값 2배)만큼 과대→조향 폭주→12° 포화→
    안쪽 파고듦이 실측됐다(우조향 포화 35%). 분모를 실제 현거리로 맞춰 정상화. ``ld``는 타깃이
    매우 가까울 때(현거리≈0, 예: 5cm 전방 폴백) kappa 폭발을 막는 하한으로만 남긴다.
    """
    dx, dy = tx - ex, ty - ey
    local_x = math.cos(eyaw) * dx + math.sin(eyaw) * dy
    local_y = -math.sin(eyaw) * dx + math.cos(eyaw) * dy
    alpha = math.atan2(local_y, local_x)
    chord = math.hypot(dx, dy)
    kappa = 2.0 * math.sin(alpha) / max(chord, ld)
    return kappa, alpha


def steering_angle(kappa, wheelbase):
    """Bicycle-model steering: delta = atan(wheelbase * kappa) [rad]."""
    return math.atan(wheelbase * kappa)


def clamp_steer(delta_rad, max_rad):
    return max(-max_rad, min(max_rad, delta_rad))


def cross_track_error(path, ex, ey):
    """Signed lateral deviation of the ego from the path (left positive)."""
    return project_ego(path, ex, ey)["cross_track"]


def remaining_distance(path, ex, ey):
    """Arc length from the ego projection to the path end (the goal)."""
    if len(path) < 2:
        return 0.0
    proj = project_ego(path, ex, ey)
    return max(0.0, cumulative_arclen(path)[-1] - proj["arclen"])


def at_goal(path, ex, ey, goal_radius):
    """True when the ego projection is within goal_radius of the path end."""
    if len(path) < 2:
        return True
    return remaining_distance(path, ex, ey) <= goal_radius


def approach_speed(remaining, v_target, slow_radius, v_min):
    """Goal-approach speed ramp: linear taper inside ``slow_radius``.

    Outside slow_radius -> v_target. Inside, scale linearly with the remaining
    distance but never below v_min (low-speed actuator deadband; the actual
    stop is the at_goal() cut, not this ramp). slow_radius <= 0 disables.
    """
    if slow_radius <= 0.0 or remaining >= slow_radius:
        return v_target
    return max(v_min, v_target * (remaining / slow_radius))


def maneuver_offset_profile(s, s_start, ramp_out, hold_end, ramp_in, d):
    """Lateral offset (left +) at station ``s`` for an avoidance maneuver.

    Cosine ramp 0 -> d over [s_start, s_start+ramp_out], hold d until
    hold_end, cosine ramp back to 0 over [hold_end, hold_end+ramp_in].
    hold_end shorter than the ramp top is clamped up (degenerate short
    maneuver). Peak ramp curvature ~ (d/2)*(pi/ramp)^2 -- a ramp shorter
    than the steering limit allows (max_steer 11 deg -> min turn radius
    3.1 m) just saturates the tracker into a full-lock arc, i.e. the
    physical maximum lateral effort (useful when run-up is short).
    """
    top = s_start + ramp_out
    hold_end = max(hold_end, top)
    if s <= s_start or s >= hold_end + ramp_in:
        return 0.0
    if s < top:
        return d * 0.5 * (1.0 - math.cos(math.pi * (s - s_start) / ramp_out))
    if s <= hold_end:
        return d
    return d * 0.5 * (1.0 + math.cos(math.pi * (s - hold_end) / ramp_in))


def maneuver_span(s0, wall, obstacle_dist, kind, nudge_off, overtake_off,
                  straddle_off, straddle_clear, ramp_m, clear_after, side_sign,
                  wall_min_len=1.0):
    """기동 오프셋 d, 진입램프 ramp_out, hold_end 계산 (순수).

    wall=(d_first, d_last, y_max) 이고 길이(d_last-d_first)>=wall_min_len 이면 **연속 주차차
    벽 모드**: 첫 차 전(d_first)에 straddle 오프셋에 도달해 **마지막 차 너머(d_last+clear_after)
    까지 유지** → 차 사이 복귀(weaving) 방지. 오프셋은 중앙선 straddle(straddle_off)과 벽
    침범(y_max+straddle_clear) 중 큰 값. 짧은 벽/None 이면 기존 거동(최근접 장애물 nudge/overtake).
    반환 (d, ramp_out, hold_end). d 부호는 side_sign(left +1 / right -1).
    """
    use_wall = wall is not None and (wall[1] - wall[0]) >= wall_min_len
    if use_wall:
        d_first, d_last, y_max = wall
        d = max(straddle_off, y_max + straddle_clear)
        reach = max(1.0, d_first)
        hold_far = d_last          # 마지막 차 너머까지 오프셋 유지 → 차 사이 복귀(weaving) 방지
    else:
        d = nudge_off if kind == "NUDGE" else overtake_off
        reach = max(1.0, obstacle_dist)
        hold_far = obstacle_dist
    d *= side_sign
    ramp_out = min(ramp_m, reach)
    hold_end = max(s0 + hold_far + clear_after, s0 + ramp_out)
    return d, ramp_out, hold_end


def robust_obstacle_distance(samples, now_s, latch_s):
    """기동 시작용 전방 장애물 거리: latch_s 창 내 양수 거리들의 중앙값. 빈 창이면 None.

    ``samples`` 는 (t_s, dist>0) 리스트. 바닥/저점 반사가 회랑 안 근거리 점으로 한두 틱
    들어와 거리가 0.x m로 튀어도(그대로 쓰면 maneuver_span의 hold_end·ramp_out이 쪼그라들어
    실제 차에 닿기 전 중심선 복귀 → 충돌) 중앙값이 그 단일틱 outlier를 흡수한다. 위쪽
    outlier(원거리 헛점)도 같이 거부해 과대 hold도 막는다. 지속되는 실제 근거리(다수 표본)는
    그대로 반영된다. 장애물이 좁은 회랑서 잠깐 빠져 -1이 떠도 창의 최근 양수로 커밋한다."""
    win = sorted(d for (t, d) in samples if now_s - t <= latch_s)
    if not win:
        return None
    n = len(win)
    return win[n // 2] if n % 2 else 0.5 * (win[n // 2 - 1] + win[n // 2])


def offset_path(path, offset_fn):
    """Shift each vertex along its LEFT normal by ``offset_fn(arclen)``.

    Tangent per vertex = central difference (one-sided at the ends) so the
    offset polyline stays smooth across segment joins. Returns a new list of
    (x, y); the input is not modified.
    """
    if len(path) < 2:
        return [tuple(p) for p in path]
    s = cumulative_arclen(path)
    n = len(path)
    out = []
    for i in range(n):
        ax, ay = path[max(0, i - 1)]
        bx, by = path[min(n - 1, i + 1)]
        tx, ty = bx - ax, by - ay
        norm = math.hypot(tx, ty)
        if norm == 0.0:
            tx, ty = 1.0, 0.0
        else:
            tx, ty = tx / norm, ty / norm
        d = offset_fn(s[i])
        out.append((path[i][0] - ty * d, path[i][1] + tx * d))
    return out
