"""Unit tests for route_graph (pure, synthetic networks — no map file)."""

import math

import pytest

from hd_planning import route_graph as rg


# A small network:  A--B--C along y=0, with branch D going up at the (10,0) junction.
#   A: (0,0)->(10,0)   B: (10,0)->(20,0)   C: (20,0)->(30,0)   D: (10,0)->(10,10)
LINKS = {
    "A": [(0.0, 0.0), (10.0, 0.0)],
    "B": [(10.0, 0.0), (20.0, 0.0)],
    "C": [(20.0, 0.0), (30.0, 0.0)],
    "D": [(10.0, 0.0), (10.0, 10.0)],
}


def test_nearest_link_snaps_to_closest_polyline():
    assert rg.nearest_link(LINKS, (1.0, 0.2)) == "A"
    assert rg.nearest_link(LINKS, (25.0, -0.3)) == "C"
    assert rg.nearest_link(LINKS, (10.2, 8.0)) == "D"


def test_nearest_link_heading_gate_rejects_opposite_direction():
    links = {
        "wrongway_closer": [(10.0, 0.2), (0.0, 0.2)],   # heading west, closer
        "same_dir_farther": [(0.0, 1.0), (10.0, 1.0)],  # heading east
    }
    assert rg.nearest_link(links, (1.0, 0.0)) == "wrongway_closer"
    assert rg.nearest_link(
        links, (1.0, 0.0),
        heading_rad=0.0,
        max_heading_error_rad=math.radians(120.0),
    ) == "same_dir_farther"


def test_graph_adjacency_shares_junctions():
    adj, _ = rg.build_link_graph(LINKS)
    assert adj["A"] == {"B", "D"}      # all touch junction (10,0)
    assert adj["B"] == {"A", "C", "D"}
    assert adj["C"] == {"B"}


def test_route_straight_chain():
    assert rg.route_link_ids(LINKS, (1.0, 0.0), (29.0, 0.0)) == ["A", "B", "C"]


def test_route_onto_branch():
    assert rg.route_link_ids(LINKS, (1.0, 0.0), (10.0, 9.0)) == ["A", "D"]


def test_route_same_link_is_singleton():
    assert rg.route_link_ids(LINKS, (2.0, 0.0), (8.0, 0.0)) == ["A"]


def test_unreachable_goal_raises():
    links = dict(LINKS)
    links["Z"] = [(100.0, 100.0), (110.0, 100.0)]  # disconnected island
    with pytest.raises(ValueError):
        rg.route_link_ids(links, (1.0, 0.0), (105.0, 100.0))


# --- directed routing (real node topology) -------------------------------------
# One-way chain A->B->C with a return loop L (n2 -> n0) closing the cycle.
#   n0=(0,0)  n1=(10,0)  n2=(20,0)
LINKS_D = {
    "A": [(0.0, 0.0), (10.0, 0.0)],
    "B": [(10.0, 0.0), (20.0, 0.0)],
    "L": [(20.0, 0.0), (20.0, -10.0), (0.0, -10.0), (0.0, 0.0)],
}
TOPO_D = {
    "A": ("n0", "n1"),
    "B": ("n1", "n2"),
    "L": ("n2", "n0"),
}


def test_directed_forward_follows_headings():
    assert rg.route_link_ids(LINKS_D, (1.0, 0.0), (19.0, 0.0), topology=TOPO_D) == ["A", "B"]


def test_directed_forces_loop_not_wrongway():
    # ego on B, goal back on A: one-way headings forbid B->A, so it must take the
    # return loop B -> L -> A. The undirected graph would wrongly shortcut [B, A].
    directed = rg.route_link_ids(LINKS_D, (11.0, 0.0), (1.0, 0.0), topology=TOPO_D)
    undirected = rg.route_link_ids(LINKS_D, (11.0, 0.0), (1.0, 0.0))
    assert directed == ["B", "L", "A"]
    assert undirected == ["B", "A"]


def test_directed_wrongway_unreachable_raises():
    # Linear one-way A->B->C, no return: going from C back to A is impossible.
    links = {k: LINKS[k] for k in ("A", "B", "C")}
    topo = {"A": ("n0", "n1"), "B": ("n1", "n2"), "C": ("n2", "n3")}
    with pytest.raises(ValueError):
        rg.route_link_ids(links, (29.0, 0.0), (1.0, 0.0), topology=topo)


# --- lane-change edges (l_linkid / r_linkid) -----------------------------------
# Parallel lane P sits beside A but on its own node chain (m0->m1); the only way
# from A onto P is a lane change. a2_link is lane-level, so without these edges the
# graph is nearly disjoint chains.
LINKS_L = {
    "A": [(0.0, 0.0), (10.0, 0.0)],
    "B": [(10.0, 0.0), (20.0, 0.0)],
    "P": [(0.0, 1.0), (10.0, 1.0)],
}
TOPO_L = {"A": ("n0", "n1"), "B": ("n1", "n2"), "P": ("m0", "m1")}
LANE_L = {"A": ["P"], "P": ["A"]}


def test_lane_change_enables_reach():
    assert rg.route_link_ids(
        LINKS_L, (1.0, 0.0), (1.0, 1.0), topology=TOPO_L, lane_adjacency=LANE_L
    ) == ["A", "P"]


def test_without_lane_change_parallel_lane_unreachable():
    with pytest.raises(ValueError):
        rg.route_link_ids(LINKS_L, (1.0, 0.0), (1.0, 1.0), topology=TOPO_L)


# --- lane-change penalty -------------------------------------------------------
# G is reachable two ways into its fromnode 'nx':
#   via lane change:  A -lane-> P (short) -> G     cost = len(P)+len(G)+penalty
#   staying in lane:  A -> B (long) -> G           cost = len(B)+len(G)
# With no penalty the short lane-change route wins; a big penalty flips it to the
# in-lane route (turns are through edges and stay unpenalised).
LINKS_PEN = {
    "A": [(0.0, 0.0), (10.0, 0.0)],
    "B": [(10.0, 0.0), (30.0, 0.0)],   # long in-lane continuation
    "P": [(0.0, 1.0), (5.0, 1.0)],     # short parallel lane
    "G": [(30.0, 0.0), (40.0, 0.0)],
}
TOPO_PEN = {"A": ("n0", "n1"), "B": ("n1", "nx"), "P": ("pm", "nx"), "G": ("nx", "ng")}
LANE_PEN = {"A": ["P"], "P": ["A"]}


def test_no_penalty_takes_lane_change_shortcut():
    assert rg.route_link_ids(
        LINKS_PEN, (1.0, 0.0), (35.0, 0.0),
        topology=TOPO_PEN, lane_adjacency=LANE_PEN, lane_penalty=0.0,
    ) == ["A", "P", "G"]


def test_high_penalty_stays_in_lane():
    assert rg.route_link_ids(
        LINKS_PEN, (1.0, 0.0), (35.0, 0.0),
        topology=TOPO_PEN, lane_adjacency=LANE_PEN, lane_penalty=20.0,
    ) == ["A", "B", "G"]


# --- multi-candidate start (skip dead-end stub) --------------------------------
# STUB is geometrically nearest to ego but a directed dead-end (its tonode is
# nobody's fromnode), so Dijkstra from it reaches nothing — exactly the field bug
# (start 'A223CE004650' reach=1, goal unreachable). THRU sits 0.3 m away and
# continues to the goal. Mirrors hd_path_node's route_start_candidates fix.
LINKS_STUB = {
    "STUB": [(0.0, 0.0), (10.0, 0.0)],
    "THRU": [(0.0, 0.3), (10.0, 0.3)],
    "NEXT": [(10.0, 0.3), (20.0, 0.3)],
}
TOPO_STUB = {
    "STUB": ("n0", "n_dead"),   # n_dead is nobody's fromnode -> dead end
    "THRU": ("m0", "m1"),
    "NEXT": ("m1", "m2"),
}


def test_single_candidate_snaps_to_deadend_and_fails():
    with pytest.raises(ValueError):
        rg.route_link_ids(
            LINKS_STUB, (1.0, 0.0), (19.0, 0.3),
            topology=TOPO_STUB, start_candidates=1,
        )


def test_multi_candidate_skips_deadend_stub():
    assert rg.route_link_ids(
        LINKS_STUB, (1.0, 0.0), (19.0, 0.3),
        topology=TOPO_STUB, start_candidates=5,
    ) == ["THRU", "NEXT"]


def test_candidate_distance_cap_keeps_nearest_only():
    # tight cap excludes THRU (0.3 m) only if cap < 0.3; with cap below that the
    # nearest (STUB) is still kept as the lone fallback and routing fails again.
    with pytest.raises(ValueError):
        rg.route_link_ids(
            LINKS_STUB, (1.0, 0.0), (19.0, 0.3),
            topology=TOPO_STUB, start_candidates=5, start_candidate_max_m=0.1,
        )
