# WIP / stub - SIL only, not hardware-verified, pending review
"""Pure 2D polyline geometry for HD centerline reference paths.

No ROS, no numpy, no I/O: every function here operates on plain lists of
``(x, y)`` float tuples so it can be unit-tested without a workspace build or
hardware. Units are metres in the ENU plane (see docs/01_conventions.md). The
ROS glue lives in hd_path_node.py.
"""

import bisect
import math


def _dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def cumulative_arclen(points):
    """Cumulative arc length at each vertex; ``s[0] == 0``, len == len(points)."""
    s = [0.0]
    for i in range(1, len(points)):
        s.append(s[-1] + _dist(points[i - 1], points[i]))
    return s


def polyline_length(points):
    if len(points) < 2:
        return 0.0
    return cumulative_arclen(points)[-1]


def apply_offset(points, dx, dy):
    """Translate every vertex by a constant ``(dx, dy)`` offset."""
    return [(x + dx, y + dy) for (x, y) in points]


def _dedup(points, eps=1e-9):
    out = []
    for p in points:
        if not out or _dist(out[-1], p) > eps:
            out.append(tuple(p))
    return out


def _interp_at(points, s, station):
    """Point on the polyline at arc-length ``station`` (clamped to [0, total])."""
    if station <= 0.0:
        return tuple(points[0])
    if station >= s[-1]:
        return tuple(points[-1])
    i = bisect.bisect_right(s, station) - 1
    i = max(0, min(i, len(points) - 2))
    seg = s[i + 1] - s[i]
    t = 0.0 if seg == 0.0 else (station - s[i]) / seg
    ax, ay = points[i]
    bx, by = points[i + 1]
    return (ax + t * (bx - ax), ay + t * (by - ay))


def resample_polyline(points, spacing):
    """Resample to a fixed ``spacing`` (m); endpoints are always preserved.

    Edge cases: 0/1-point inputs and zero-length polylines are returned as-is.
    """
    if spacing <= 0.0:
        raise ValueError("spacing must be > 0")
    if len(points) < 2:
        return [tuple(p) for p in points]
    s = cumulative_arclen(points)
    total = s[-1]
    if total == 0.0:
        return [tuple(points[0])]
    n = int(math.floor(total / spacing))
    stations = [i * spacing for i in range(n + 1)]
    if stations[-1] < total - 1e-9:
        stations.append(total)  # keep the true endpoint
    return [_interp_at(points, s, st) for st in stations]


def project_point(points, px, py):
    """Nearest projection of ``(px, py)`` onto the polyline.

    Returns a dict: ``point`` (proj x,y), ``seg`` (segment index), ``t``
    (0..1 along that segment), ``arclen`` (station from the start), ``dist``.
    """
    if not points:
        raise ValueError("empty polyline")
    if len(points) == 1:
        return {"point": tuple(points[0]), "seg": 0, "t": 0.0,
                "arclen": 0.0, "dist": _dist(points[0], (px, py))}
    s = cumulative_arclen(points)
    best = None
    for i in range(len(points) - 1):
        ax, ay = points[i]
        bx, by = points[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        if seg2 == 0.0:
            t = 0.0
        else:
            t = ((px - ax) * dx + (py - ay) * dy) / seg2
            t = max(0.0, min(1.0, t))
        cx, cy = ax + t * dx, ay + t * dy
        d = math.hypot(px - cx, py - cy)
        if best is None or d < best["dist"]:
            best = {"point": (cx, cy), "seg": i, "t": t,
                    "arclen": s[i] + t * math.sqrt(seg2), "dist": d}
    return best


def project_point_window(points, px, py, s_lo, s_hi):
    """Nearest projection of ``(px, py)`` restricted to a local arc-length window.

    Same return shape as :func:`project_point`, but only segments overlapping the
    station window ``[s_lo, s_hi]`` are considered. This keeps map-matching LOCAL
    (read-only): under GPS noise the global nearest point can jump to a parallel or
    oncoming lane, or backwards onto an earlier loop of a multi-link route; a window
    around the last known station prevents that. Falls back to the global nearest
    when no segment overlaps the window (degenerate/empty window, or first match).
    """
    if len(points) < 2:
        return project_point(points, px, py)
    s = cumulative_arclen(points)
    best = None
    for i in range(len(points) - 1):
        if s[i + 1] < s_lo or s[i] > s_hi:   # segment fully outside the window
            continue
        ax, ay = points[i]
        bx, by = points[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        if seg2 == 0.0:
            t = 0.0
        else:
            t = ((px - ax) * dx + (py - ay) * dy) / seg2
            t = max(0.0, min(1.0, t))
        cx, cy = ax + t * dx, ay + t * dy
        d = math.hypot(px - cx, py - cy)
        if best is None or d < best["dist"]:
            best = {"point": (cx, cy), "seg": i, "t": t,
                    "arclen": s[i] + t * math.sqrt(seg2), "dist": d}
    if best is None:
        return project_point(points, px, py)
    return best


def slice_polyline(points, s0, s1):
    """Sub-polyline between arc-length stations ``s0`` and ``s1`` (clamped).

    ``s0``/``s1`` are swapped if out of order. Interpolated endpoints are
    inserted exactly at the two stations. A zero-length span yields one point.
    """
    if len(points) < 2:
        return [tuple(p) for p in points]
    s = cumulative_arclen(points)
    total = s[-1]
    if s1 < s0:
        s0, s1 = s1, s0
    s0 = max(0.0, min(s0, total))
    s1 = max(0.0, min(s1, total))
    if abs(s1 - s0) < 1e-12:
        return [_interp_at(points, s, s0)]
    out = [_interp_at(points, s, s0)]
    for i in range(len(points)):
        if s0 < s[i] < s1:
            out.append(tuple(points[i]))
    out.append(_interp_at(points, s, s1))
    return _dedup(out)


def chain_by_ids(centerlines, ids, join_eps=1e-6):
    """Concatenate centerlines in the given ``ids`` order into one polyline.

    Order is taken as authoritative; each segment's orientation is auto-chosen
    so its nearer endpoint joins the running tail (the HD file carries no
    from/to-node topology). A coincident join vertex is de-duplicated.
    """
    chain = []
    for cid in ids:
        if cid not in centerlines:
            raise KeyError("route_link_id %r not found in centerlines" % (cid,))
        seg = [tuple(p) for p in centerlines[cid]]
        if not seg:
            continue
        if not chain:
            chain.extend(seg)
            continue
        tail = chain[-1]
        if _dist(tail, seg[-1]) < _dist(tail, seg[0]):
            seg = seg[::-1]
        if _dist(tail, seg[0]) <= join_eps:
            chain.extend(seg[1:])
        else:
            chain.extend(seg)
    return chain


def chain_fallback(centerlines, start_xy, goal_xy, threshold, join_eps=1e-6):
    """Best-effort greedy chaining when no route_link_ids are given.

    Seeds on the centerline nearest to ``start_xy``, orients it toward
    ``goal_xy``, then repeatedly appends an unused centerline whose endpoint is
    within ``threshold`` of the running tail, preferring the one whose far end
    lands closest to the goal. No topology is used, so this is heuristic only
    (callers should log that). Stops when nothing connects, the goal is reached,
    or every centerline is consumed.
    """
    if not centerlines:
        return []
    seed_id, seed_pts = min(
        centerlines.items(),
        key=lambda kv: project_point(kv[1], start_xy[0], start_xy[1])["dist"],
    )
    seed_pts = [tuple(p) for p in seed_pts]
    if len(seed_pts) >= 2 and _dist(seed_pts[0], goal_xy) < _dist(seed_pts[-1], goal_xy):
        seed_pts = seed_pts[::-1]
    chain = list(seed_pts)
    used = {seed_id}
    while len(used) < len(centerlines):
        tail = chain[-1]
        best = None  # (goal_dist_of_far_end, oriented_pts, gap)
        for cid, pts in centerlines.items():
            if cid in used or len(pts) < 1:
                continue
            for oriented in ([tuple(p) for p in pts], [tuple(p) for p in pts][::-1]):
                gap = _dist(tail, oriented[0])
                if gap <= threshold:
                    score = _dist(oriented[-1], goal_xy)
                    if best is None or score < best[0]:
                        best = (score, cid, oriented, gap)
        if best is None:
            break
        _, cid, oriented, gap = best
        used.add(cid)
        if gap <= join_eps:
            chain.extend(oriented[1:])
        else:
            chain.extend(oriented)
        if _dist(chain[-1], goal_xy) < threshold:
            break
    return chain


def heading_at(points, i):
    """Tangent yaw (rad) at vertex ``i``, using the adjacent segment."""
    if len(points) < 2:
        return 0.0
    if i >= len(points) - 1:
        i = len(points) - 2
    ax, ay = points[i]
    bx, by = points[i + 1]
    return math.atan2(by - ay, bx - ax)
