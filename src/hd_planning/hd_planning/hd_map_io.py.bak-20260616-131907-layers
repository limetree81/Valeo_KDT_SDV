# WIP / stub - SIL only, not hardware-verified, pending review
"""Loader for the ENU HD map JSON (maps/testarea_all_enu.json).

Top-level schema (verified against the actual file, 2026-06-08):
  frame              : "local_metre_ENU"
  enu_origin_wgs84   : [lon, lat]          # map storage anchor, NOT runtime datum
  enu_origin_epsg5179: [x, y]
  note               : str
  feature_count      : int
  features           : [ {category, layer, id, type, coords}, ... ]

We only consume:
  category == "centerline", type == "line"  -> coords: [{x, y}, ...]  (id: int)
  category == "node",       type == "point" -> coords: {x, y}         (id: int, ref only)
Coordinates are already ENU east/north metres relative to enu_origin_wgs84, so
no coordinate transform happens here (see docs/04_navigation-pivot.md). Link
topology (fromnode/tonode) is NOT present in this file.
"""

import json


def load_hd_map(path):
    """Parse the HD map JSON into centerlines/nodes keyed by integer id."""
    with open(path) as f:
        data = json.load(f)

    centerlines = {}
    layers = {}
    nodes = {}
    for feat in data.get("features", []):
        category = feat.get("category")
        if category == "centerline" and feat.get("type") == "line":
            coords = feat.get("coords") or []
            pts = [(float(c["x"]), float(c["y"])) for c in coords]
            if len(pts) >= 2:
                centerlines[feat["id"]] = pts
                layers[feat["id"]] = feat.get("layer")
        elif category == "node" and feat.get("type") == "point":
            c = feat.get("coords") or {}
            if "x" in c and "y" in c:
                nodes[feat["id"]] = (float(c["x"]), float(c["y"]))

    return {
        "frame": data.get("frame"),
        "enu_origin_wgs84": data.get("enu_origin_wgs84"),
        "enu_origin_epsg5179": data.get("enu_origin_epsg5179"),
        "note": data.get("note"),
        "centerlines": centerlines,
        # Source layer per centerline id (e.g. "SEC01_2023_a2_link"). Lets callers
        # restrict graph routing to one consistent, connected link layer.
        "layers": layers,
        "nodes": nodes,
    }
