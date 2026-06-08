# WIP / stub - SIL only, not hardware-verified, pending review
"""Hardware-free tests for the HD map JSON loader using a synthetic file."""

import json

from hd_planning.hd_map_io import load_hd_map

SYNTH = {
    "frame": "local_metre_ENU",
    "enu_origin_wgs84": [128.6789197, 35.8324096],
    "enu_origin_epsg5179": [1106479.972, 1760186.825],
    "note": "synthetic test map",
    "feature_count": 4,
    "features": [
        {"category": "centerline", "layer": "x", "id": 100, "type": "line",
         "coords": [{"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 0.0}]},
        {"category": "centerline", "layer": "x", "id": 101, "type": "line",
         "coords": [{"x": 1.0, "y": 0.0}, {"x": 2.0, "y": 0.0}]},
        {"category": "node", "layer": "n", "id": 200, "type": "point",
         "coords": {"x": 5.0, "y": 6.0}},
        # degenerate single-point "line" must be dropped (needs >= 2 vertices)
        {"category": "centerline", "layer": "x", "id": 102, "type": "line",
         "coords": [{"x": 9.0, "y": 9.0}]},
    ],
}


def test_load_hd_map(tmp_path):
    p = tmp_path / "synth_enu.json"
    p.write_text(json.dumps(SYNTH))
    hd = load_hd_map(str(p))

    assert hd["frame"] == "local_metre_ENU"
    assert hd["enu_origin_wgs84"] == [128.6789197, 35.8324096]
    # two valid centerlines, degenerate one dropped
    assert set(hd["centerlines"].keys()) == {100, 101}
    assert hd["centerlines"][100] == [(0.0, 0.0), (1.0, 0.0)]
    # node kept as a single (x, y), keyed by int id
    assert hd["nodes"] == {200: (5.0, 6.0)}
