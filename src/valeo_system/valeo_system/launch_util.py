# valeo_system — launch helper. Reads the split central config (common + mode)
# so every node's human-decision parameters come from a known place.
"""Load the central config: common.yaml + a mode overlay (sim.yaml / hw.yaml).

The config is split into three files under ~/ros2_ws/config/:
  common.yaml  — shared baseline (sim and hw both use it; complete key set).
  sim.yaml     — values that differ in simulation (overlaid on common).
  hw.yaml      — values that differ on hardware  (overlaid on common).

The launch files call load_shared(common_path, mode_path); the mode file's
`shared` keys override common's. Editing common changes both modes; editing a
mode file changes only that mode. No rebuild needed (absolute paths read at
launch time).
"""

import os

import yaml

CONFIG_DIR = os.path.expanduser("~/ros2_ws/config")
COMMON_CONFIG = os.path.join(CONFIG_DIR, "common.yaml")
SIM_CONFIG = os.path.join(CONFIG_DIR, "sim.yaml")
HW_CONFIG = os.path.join(CONFIG_DIR, "hw.yaml")


def _load_shared_block(path):
    with open(os.path.expanduser(path), "r") as fh:
        doc = yaml.safe_load(fh) or {}
    return doc.get("shared", {}) or {}


def load_shared(*paths):
    """Merge the `shared` blocks of the given config files, later files winning.

    Pass (common, mode): common provides the full baseline, mode overrides it.
    """
    merged = {}
    for path in paths:
        if path:
            merged.update(_load_shared_block(path))
    if not merged:
        raise RuntimeError("no non-empty 'shared:' block in: %s" % ", ".join(map(str, paths)))
    return merged


def expand(path_value):
    """expanduser for path-like config values (map_path, log_dir, ...)."""
    return os.path.expanduser(path_value) if isinstance(path_value, str) else path_value
