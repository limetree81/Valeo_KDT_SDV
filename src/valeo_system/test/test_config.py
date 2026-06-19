"""Hardware-free guard for the split central config (common + sim/hw overlays).

Checks that:
  - common.yaml carries the complete key set (so any mode merge is complete),
  - merged(common, sim) and merged(common, hw) both have every key the launches
    reference (catches a launch s["foo"] with no config source),
  - the mode overlays only contain known keys (catches typos that would
    silently fail to override).
Runs without ROS.
"""

import os

import yaml

CONFIG_DIR = os.path.expanduser("~/ros2_ws/config")
COMMON = os.path.join(CONFIG_DIR, "common.yaml")
SIM = os.path.join(CONFIG_DIR, "sim.yaml")
HW = os.path.join(CONFIG_DIR, "hw.yaml")

# Every shared key referenced by launch/system.launch.py or system_sil.launch.py.
REQUIRED = {
    "run_mode",
    "wheelbase_m", "max_steer_deg", "max_steer_left_deg", "max_steer_right_deg",
    "wheel_track_m", "wheel_circumference_m",
    "left_count_per_wheel_rev", "right_count_per_wheel_rev", "target_speed_mps", "goal_radius_m",
    "obstacle_stop_distance_m", "obstacle_release_distance_m", "obstacle_confidence_threshold",
    "obstacle_detection_timeout_s",
    "can_interface", "can_channel_invehicle", "can_channel_outvehicle", "can_bitrate",
    "estop_sender",
    "ekf_mode", "ego_pose_source",
    "gps_port", "gps_baud", "magnetic_declination_deg", "yaw_offset_enu_rad",
    "prefer_gps_heading", "gps_heading_timeout_ms", "gps_heading_speed_threshold_mps",
    "gps_heading_max_accuracy_deg",
    "lane_correct_enable", "lane_correct_max_m", "lane_correct_heading_max_error_deg",
    "datum_lat", "datum_lon", "datum_alt",
    "hd_map_enabled", "map_path", "route_link_ids", "routable_layers", "map_offset_xy",
    "initial_pose_xy_yaw",
    "dbscan_eps", "dbscan_min_samples",
    "occupancy_resolution_m", "occupancy_l_occ", "occupancy_l_free", "occupancy_clip",
    "occupancy_size_m",
    "camera_device", "camera_width", "camera_height", "camera_fps",
    "lidar_serial_port", "lidar_serial_baudrate",
    "lane_udp_port_left", "lane_udp_port_right",
    "lane_follow_enable", "lane_dev_sign", "lane_offset_max_m", "lane_offset_alpha",
    "lane_gap_warn_s", "pp_heading_gain", "lane_dev_timeout_s",
    "lane_center_offset_m",
    "lane_centered_distance_mm", "lane_min_conf", "lane_stale_after_ms",
    "lane_hold_timeout_ms", "lane_max_lateral_speed_mmps",
    "maneuver_trigger_distance_m",
    "fsm_to_light_gpu_pct", "fsm_to_light_latency_ms",
    "fsm_to_lidar_gpu_pct", "fsm_to_lidar_latency_ms",
    "fsm_scan_timeout_ms", "fsm_camera_timeout_ms",
    "edge_res_normal", "edge_res_overload", "edge_res_critical",
    "kpi_log_dir", "kpi_log_period_s", "rear_monitor_udp_port",
    "frame_map", "frame_odom", "frame_base", "frame_laser",
}


def _shared(path):
    with open(path) as fh:
        return (yaml.safe_load(fh) or {}).get("shared", {}) or {}


def _merged(*paths):
    out = {}
    for p in paths:
        out.update(_shared(p))
    return out


def test_common_is_complete():
    # common alone must carry every key -> any mode merge is complete.
    missing = REQUIRED - set(_shared(COMMON))
    assert not missing, "common.yaml missing keys: %s" % sorted(missing)


def test_sim_merge_complete():
    missing = REQUIRED - set(_merged(COMMON, SIM))
    assert not missing, "common+sim missing keys: %s" % sorted(missing)


def test_hw_merge_complete():
    missing = REQUIRED - set(_merged(COMMON, HW))
    assert not missing, "common+hw missing keys: %s" % sorted(missing)


def test_overlays_have_no_unknown_keys():
    # a typo in an overlay key would silently fail to override -> guard it.
    for name, path in (("sim.yaml", SIM), ("hw.yaml", HW)):
        unknown = set(_shared(path)) - REQUIRED
        assert not unknown, "%s has unknown keys (typos?): %s" % (name, sorted(unknown))


def test_modes_differ_as_expected():
    sim = _merged(COMMON, SIM)
    hw = _merged(COMMON, HW)
    assert sim["run_mode"] == "sim" and hw["run_mode"] == "hw"
    assert sim["can_interface"] == "virtual" and hw["can_interface"] == "socketcan"


def test_listy_values_have_right_shape():
    c = _shared(COMMON)
    assert len(c["map_offset_xy"]) == 2
    assert len(c["initial_pose_xy_yaw"]) == 3
    assert len(c["route_link_ids"]) >= 1 or c["dynamic_routing"] is True
    assert c["estop_sender"] in ("ui_command", "can_bridge")
    assert c["ekf_mode"] in ("dual", "local_only")
