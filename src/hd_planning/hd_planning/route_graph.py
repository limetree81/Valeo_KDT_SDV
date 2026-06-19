# WIP / stub - SIL only, not hardware-verified, pending review
"""Graph routing over HD link centerlines (임의 목적지 라우팅).

The HD file carries no from/to-node topology (see hd_map_io.py), so we
reconstruct a routable graph from geometry alone: each link's two endpoints are
snapped to a junction cluster (grid quantisation by ``eps`` metres), and links
that share a junction are adjacent. ``route_link_ids`` then runs Dijkstra over
that link graph (edge weight = link length) and returns the ordered list of link
ids from the link nearest ``ego`` to the link nearest ``goal``.

The returned id list is fed verbatim to ``path_geometry.chain_by_ids`` to build
the reference polyline, so this module stays pure: no ROS, no I/O, plain
``{id: [(x, y), ...]}`` link dicts and ``(x, y)`` tuples, metres in the ENU plane.

Two adjacency modes:
  - DIRECTED (preferred): pass ``topology = {id: (fromnode, tonode)}`` extracted
    from the NGII a2_link DBF (see maps/route_topology_2023.json). Link L precedes
    M iff ``L.tonode == M.fromnode``, so routes never traverse a one-way link
    against its legal heading.
  - UNDIRECTED (fallback): when no topology is given, the graph is rebuilt from
    geometry alone (endpoint coincidence). Direction is NOT enforced — kept only
    so the router still works if the topology sidecar is missing.
"""

import heapq
import math

from . import path_geometry as geom


def _junction(p, eps):
    """Quantise an endpoint to a junction-cluster key (grid of ``eps`` metres)."""
    return (round(p[0] / eps), round(p[1] / eps))


def _wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _heading_at_projection(points, proj):
    seg = max(0, min(int(proj["seg"]), len(points) - 2))
    ax, ay = points[seg]
    bx, by = points[seg + 1]
    return math.atan2(by - ay, bx - ax)


def build_link_graph(links, eps=1.0):
    """Adjacency over link ids: two links are neighbours if they share a junction.

    Returns ``(adj, endpoints)`` where ``adj[id] -> set(neighbour ids)`` and
    ``endpoints[id] -> (jA, jB)`` junction keys for the link's two ends.
    """
    junction_links = {}   # junction key -> set of link ids touching it
    endpoints = {}
    for lid, pts in links.items():
        if len(pts) < 2:
            continue
        ja = _junction(pts[0], eps)
        jb = _junction(pts[-1], eps)
        endpoints[lid] = (ja, jb)
        junction_links.setdefault(ja, set()).add(lid)
        junction_links.setdefault(jb, set()).add(lid)

    adj = {lid: set() for lid in endpoints}
    for lid, (ja, jb) in endpoints.items():
        for j in (ja, jb):
            for other in junction_links[j]:
                if other != lid:
                    adj[lid].add(other)
    return adj, endpoints


def build_directed_graph(topology, lane_adjacency=None):
    """Directed successors from real node topology, plus lane-change edges.

    ``topology`` maps ``id -> (fromnode, tonode)``; link L precedes M iff
    ``L.tonode == M.fromnode``. ``lane_adjacency`` (optional) maps
    ``id -> [neighbour ids]`` for left/right adjacent lanes (symmetric); these are
    added as edges so a route can switch lanes at a junction. Without them the
    lane-level a2_link graph is almost disjoint chains (avg out-degree ~1, only
    ~12% of the network reachable from a given link); with them ~86% is reachable.
    """
    by_fromnode = {}
    for lid, (fn, tn) in topology.items():
        by_fromnode.setdefault(fn, []).append(lid)
    adj = {}
    for lid, (fn, tn) in topology.items():
        through = set(m for m in by_fromnode.get(tn, ()) if m != lid)
        # Each edge is (neighbour, is_lane_change). Through edges (node-continuous,
        # incl. turns at junctions) are not lane changes; only sideways moves to an
        # adjacent parallel lane are, so a penalty can discourage gratuitous ones.
        edges = [(m, False) for m in through]
        if lane_adjacency:
            for n in lane_adjacency.get(lid, ()):
                if n in topology and n not in through and n != lid:
                    edges.append((n, True))
        adj[lid] = edges
    return adj


def nearest_link(links, pt, heading_rad=None, max_heading_error_rad=None):
    """Id of the link whose polyline passes closest to ``pt`` (perp distance)."""
    best_id, best_d = None, None
    heading_filtered = heading_rad is not None and max_heading_error_rad is not None
    for lid, pts in links.items():
        if len(pts) < 2:
            continue
        proj = geom.project_point(pts, pt[0], pt[1])
        if heading_filtered:
            lane_heading = _heading_at_projection(pts, proj)
            if abs(_wrap_pi(heading_rad - lane_heading)) > max_heading_error_rad:
                continue
        d = proj["dist"]
        if best_d is None or d < best_d:
            best_id, best_d = lid, d
    if best_id is None:
        if heading_filtered:
            raise ValueError("no usable links to snap to after heading gate")
        raise ValueError("no usable links to snap to")
    return best_id


def route_link_ids(links, ego_xy, goal_xy, eps=1.0, topology=None,
                   lane_adjacency=None, lane_penalty=0.0,
                   start_heading_rad=None, start_max_heading_error_rad=None):
    """Ordered link ids from the link nearest ``ego`` to the link nearest ``goal``.

    Dijkstra over the link graph, edge weight = the entered link's length. When
    ``topology`` (``{id: (fromnode, tonode)}``) is given the graph is DIRECTED
    (one-way headings respected), with ``lane_adjacency`` adding lane-change edges;
    otherwise it falls back to the geometry-only UNDIRECTED graph. ``lane_penalty``
    (metres) is added to each lane-change edge so the route prefers staying in lane
    when a through path of similar length exists (turns at junctions are through
    edges and are never penalised). Raises ``ValueError`` if ``goal``'s link is
    unreachable from ``ego``'s link (disconnected, or no legal directed path).
    """
    start = nearest_link(
        links, ego_xy,
        heading_rad=start_heading_rad,
        max_heading_error_rad=start_max_heading_error_rad,
    )
    goal = nearest_link(links, goal_xy)
    if start == goal:
        return [start]

    if topology is not None:
        adj = build_directed_graph(topology, lane_adjacency)
    else:
        # Undirected fallback: normalise to the (neighbour, is_lane_change) shape.
        und, _ = build_link_graph(links, eps)
        adj = {lid: [(m, False) for m in nbrs] for lid, nbrs in und.items()}
    lengths = {lid: geom.polyline_length(pts) for lid, pts in links.items()}

    # cost[lid] = shortest distance to *finish traversing* lid from start.
    dist = {start: 0.0}
    prev = {start: None}
    pq = [(0.0, start)]
    while pq:
        d, lid = heapq.heappop(pq)
        if d > dist.get(lid, float("inf")):
            continue
        if lid == goal:
            break
        for nxt, is_lane in adj.get(lid, ()):  # entering nxt costs its length
            nd = d + lengths.get(nxt, 0.0) + (lane_penalty if is_lane else 0.0)
            if nd < dist.get(nxt, float("inf")):
                dist[nxt] = nd
                prev[nxt] = lid
                heapq.heappush(pq, (nd, nxt))

    if goal not in prev:
        raise ValueError(
            "no route: link %r unreachable from %r (disconnected graph)"
            % (goal, start)
        )
    seq = []
    cur = goal
    while cur is not None:
        seq.append(cur)
        cur = prev[cur]
    seq.reverse()
    return seq
