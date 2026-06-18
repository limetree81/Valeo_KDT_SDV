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
    """Pure Pursuit curvature kappa = 2*sin(alpha)/Ld.

    alpha is the angle of the target in the ego body frame. Returns
    ``(kappa, alpha)``. Positive kappa = left turn. ld must be > 0.

    NOTE(2026-06-18): 분모를 '실제 현(chord) 거리'로 바꾸는 게 교과서적이지만,
    타깃이 매우 가까울 때(현거리≈0, 예: select_forward_target의 5cm 전방 폴백)
    kappa가 폭발해 불안정해진다. ``ld`` 분모는 곡률을 lookahead 규모로 묶어
    안정화하는 의도된 장치다. 통합테스트(SIL)가 현재 별개 사유(goal-gating vs
    route_link_ids)로 red라 변경을 검증할 수 없어 그대로 둔다. 바꾸려면
    max(chord, 하한) 형태로 하한을 두고 goal-driven SIL로 검증할 것.
    """
    dx, dy = tx - ex, ty - ey
    local_x = math.cos(eyaw) * dx + math.sin(eyaw) * dy
    local_y = -math.sin(eyaw) * dx + math.cos(eyaw) * dy
    alpha = math.atan2(local_y, local_x)
    kappa = 2.0 * math.sin(alpha) / ld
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
