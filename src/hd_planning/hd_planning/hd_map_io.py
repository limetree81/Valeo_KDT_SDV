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
  category == "stop_line",  type == "line"  -> coords: [{x, y}, ...]  (랜드마크 station 리셋용)
Coordinates are already ENU east/north metres relative to enu_origin_wgs84, so
no coordinate transform happens here (see docs/04_navigation-pivot.md). Link
topology (fromnode/tonode) is NOT present in this file.
"""

import json


def load_hd_map(path, centerline_layers=None):
    """Parse the HD map JSON into centerlines/nodes keyed by id.

    ``centerline_layers`` (iterable of layer names, e.g. ["SEC01_2023_a2_link"]):
    when given, keep ONLY centerlines from those layers. This map ships the SAME
    roads twice — a 2018 edition (``*_a3_link``, ~491 links, integer ids) and a
    2023 edition (``*_a2_link``, ~617 links, string ids) — with geometrically
    overlapping centerlines (212+ endpoint-identical pairs verified 2026-06-19).
    Loading both leaves two candidate centerlines per lane, so a nearest-projection
    or fallback route build can lock onto the wrong edition. Pass the single
    current layer to drop the duplicates. ``None`` = keep all (e.g. for viz).
    Only ``centerline`` features are filtered; nodes/stop_lines are untouched.
    """
    with open(path) as f:
        data = json.load(f)

    keep = set(centerline_layers) if centerline_layers is not None else None
    centerlines = {}
    layers = {}
    nodes = {}
    stop_lines = {}
    for feat in data.get("features", []):
        category = feat.get("category")
        if category == "centerline" and feat.get("type") == "line":
            if keep is not None and feat.get("layer") not in keep:
                continue  # duplicate/old edition (e.g. 2018 a3_link) — skip
            coords = feat.get("coords") or []
            pts = [(float(c["x"]), float(c["y"])) for c in coords]
            if len(pts) >= 2:
                centerlines[feat["id"]] = pts
                layers[feat["id"]] = feat.get("layer")
        elif category == "node" and feat.get("type") == "point":
            c = feat.get("coords") or {}
            if "x" in c and "y" in c:
                nodes[feat["id"]] = (float(c["x"]), float(c["y"]))
        elif category == "stop_line" and feat.get("type") == "line":
            coords = feat.get("coords") or []
            pts = [(float(c["x"]), float(c["y"])) for c in coords]
            if pts:
                stop_lines[feat["id"]] = pts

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
        # 정지선(랜드마크): id -> [(x,y), ...] (라인). 종방향 station DR의 랜드마크 리셋에
        # 쓴다(라인 중점을 경로에 투영 = 그 정지선의 route station).
        "stop_lines": stop_lines,
    }
