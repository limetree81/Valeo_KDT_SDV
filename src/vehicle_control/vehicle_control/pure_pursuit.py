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
