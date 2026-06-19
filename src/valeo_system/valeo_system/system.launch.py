# ⚠️ DEPRECATED 중복 — setup.py는 launch/*.launch.py만 설치하므로 이 파일은
# 빌드/설치되지 않는다. 정본은 valeo_system/launch/system.launch.py 하나뿐.
# 혼동 방지를 위해 남겨둔 헤더 — 수정은 정본(launch/)에만 할 것.
# valeo_system — HARDWARE master launch (full vehicle stack).
"""Full on-vehicle system per docs (post navigation-pivot architecture):

  sensors      sllidar(/scan), camera_node(/image_raw), GPS(ubx->ENU)
  localization can_bridge_node(/wheel/odom,/imu/data + 0x010 TX) + dual EKF
  perception   yolo26_detector -> adapter, lidar_clusterer, occupancy_grid
  planning     hd_path_node(/reference_path)   [hd_map_enabled gate]
  control      pure_pursuit_node -> /path_tracker/cmd_raw -> obstacle_reaction_node
               -> /path_tracker/cmd -> can_bridge_node(0x010)
  safety       behavior_fsm_node, edge_optimizer
  vision lane  lane_fusion_node(/lane/center_deviation)
  telemetry    can_uplink, ui_command, jetson_telemetry, kpi_logger, rear_monitor

Reuses EXISTING executables and the EXISTING EKF configs in valeo_odom_bridge
(referenced via FindPackageShare, never edited). The in-vehicle odom/IMU + 0x010
command path uses can_bridge_node (송승민); GPS+EKF reuse valeo_odom_bridge. We do
NOT also launch valeo_odom_bridge's can_odom_bridge -- it would double-publish
/wheel/odom and /imu/data.

This launch targets real hardware and cannot be verified on a dev machine. All
human-decision values come from the single central config:
  ~/ros2_ws/config/system_params.yaml  (override with config:=<path>)
"""

import datetime
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from valeo_system.launch_util import load_shared, expand


def _setup(context, *args, **kwargs):
    s = load_shared(LaunchConfiguration("common").perform(context),
                    LaunchConfiguration("config").perform(context))
    odom_share = FindPackageShare("valeo_odom_bridge").perform(context)
    nodes = []

    # ----- sensors --------------------------------------------------------
    nodes.append(Node(
        package="sllidar_ros2", executable="sllidar_node", name="sllidar_node",
        output="screen", parameters=[{
            "channel_type": "serial",
            "serial_port": s["lidar_serial_port"],
            "serial_baudrate": int(s["lidar_serial_baudrate"]),
            "frame_id": s["frame_laser"],
        }]))
    # camera_node hardcodes its device/resolution (no ROS params) -> launch as-is.
    nodes.append(Node(
        package="yolo_tracking", executable="camera_node", name="camera_node",
        output="log"))

    # GPS chain (reused from valeo_odom_bridge)
    nodes.append(Node(
        package="valeo_odom_bridge", executable="ubx_fix_bridge",
        name="ubx_fix_bridge", output="log",
        parameters=[{"port": s["gps_port"], "baud": int(s["gps_baud"])}]))
    nodes.append(Node(
        package="valeo_odom_bridge", executable="gps_enu_bridge",
        name="gps_enu_bridge", output="log",
        parameters=[{
            "coordinate_model": s["gps_coordinate_model"],
            "datum_lat": float(s["datum_lat"]),
            "datum_lon": float(s["datum_lon"]),
            "datum_alt": float(s["datum_alt"]),
            "min_fix_status": int(s["gps_min_fix_status"]),
            "require_known_covariance": bool(s["gps_require_known_covariance"]),
            "min_horizontal_covariance_m2": float(s["gps_min_horizontal_covariance_m2"]),
            "min_vertical_covariance_m2": float(s["gps_min_vertical_covariance_m2"]),
            "default_horizontal_covariance_m2": float(s["gps_default_horizontal_covariance_m2"]),
            "default_vertical_covariance_m2": float(s["gps_default_vertical_covariance_m2"]),
            "max_horizontal_covariance_m2": float(s["gps_max_horizontal_covariance_m2"]),
            "max_vertical_covariance_m2": float(s["gps_max_vertical_covariance_m2"]),
            "max_datum_distance_m": float(s["gps_max_datum_distance_m"]),
        }]))

    # ----- in-vehicle CAN: odom/imu RX + 0x010 command TX -----------------
    nodes.append(Node(
        package="valeo_can_bridge", executable="can_bridge_node",
        name="can_bridge_node", output="screen", parameters=[{
            "can_channel": s["can_channel_invehicle"],
            "can_bitrate": int(s["can_bitrate"]),
            "wheel_track_m": float(s["wheel_track_m"]),
            "wheel_circumference_m": float(s["wheel_circumference_m"]),
            "left_count_per_wheel_rev": float(s["left_count_per_wheel_rev"]),
            "right_count_per_wheel_rev": float(s["right_count_per_wheel_rev"]),
            "command_timeout_ms": int(s.get("can_command_timeout_ms", 1000)),
            "prefer_gps_heading": bool(s["prefer_gps_heading"]),
            "gps_heading_timeout_ms": int(s["gps_heading_timeout_ms"]),
            "gps_heading_speed_threshold_mps": float(s["gps_heading_speed_threshold_mps"]),
            "gps_heading_max_accuracy_deg": float(s["gps_heading_max_accuracy_deg"]),
        }]))

    # ----- localization: dual EKF (reuse valeo_odom_bridge configs) -------
    nodes.append(Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="base_link_to_imu_link",
        arguments=["0", "0", "0", "0", "0", "0",
                   s["frame_base"], "imu_link"]))
    nodes.append(Node(
        package="robot_localization", executable="ekf_node",
        name="ekf_filter_node", output="screen",
        parameters=[os.path.join(odom_share, "config", "ekf_local.yaml")]))
    if s.get("ekf_mode", "dual") == "dual":
        nodes.append(Node(
            package="robot_localization", executable="ekf_node",
            name="ekf_global_node", output="screen",
            parameters=[os.path.join(odom_share, "config", "ekf_global.yaml")],
            remappings=[("odometry/filtered", "/odometry/global")]))

    # EKF Odometry -> /ego_pose(PoseStamped) 브리지: 실차에서 계획/제어 루프를 닫는다
    # (SIL에선 sil_vehicle_sim이 /ego_pose를 냈지만 실차엔 발행자가 없었다).
    nodes.append(Node(
        package="valeo_system", executable="odom_to_ego_node",
        name="odom_to_ego_node", output="log",
        parameters=[{"input_topic": s["ego_pose_source"],
                     "output_topic": "/ego_pose",
                     "gps_lever_forward_m": float(s.get("gps_lever_forward_m", 0.0)),
                     "gps_lever_left_m": float(s.get("gps_lever_left_m", 0.0)),
                     "lane_correct_enable": bool(s.get("lane_correct_enable", True)),
                     "lane_dev_sign": float(s.get("lane_dev_sign", 1.0)),
                     "lane_dev_timeout_s": float(s["lane_dev_timeout_s"]),
                     "lane_gap_hold_s": float(s.get("lane_gap_hold_s", 2.0)),
                     "lane_correct_max_m": float(s.get("lane_correct_max_m", 4.0)),
                     "lane_correct_heading_max_error_deg": float(
                         s.get("lane_correct_heading_max_error_deg",
                               s.get("start_heading_max_error_deg", 90.0))),
                     "map_path": expand(s["map_path"]),
                     "map_offset_xy": [float(v) for v in s["map_offset_xy"]],
                     "routable_layers": list(s.get("routable_layers", ["SEC01_2023_a2_link"]))}]))

    # ----- perception -----------------------------------------------------
    nodes.append(Node(
        package="yolo_tracking", executable="yolo26_detector",
        name="yolo26_detector", output="screen"))
    nodes.append(Node(
        package="valeo_system", executable="perception_adapter_node",
        name="perception_adapter_node", output="log"))
    nodes.append(Node(
        package="lidar_perception", executable="lidar_clusterer_node",
        name="lidar_clusterer", output="log", parameters=[{
            "eps": float(s["dbscan_eps"]),
            "min_samples": int(s["dbscan_min_samples"]),
            "frame_id": s["frame_laser"],
        }]))
    nodes.append(Node(
        package="lidar_perception", executable="occupancy_grid_node",
        name="occupancy_grid", output="log", parameters=[{
            "resolution": float(s["occupancy_resolution_m"]),
            "l_occ": float(s["occupancy_l_occ"]),
            "l_free": float(s["occupancy_l_free"]),
            "clip": float(s["occupancy_clip"]),
            "size_m": float(s["occupancy_size_m"]),
            "frame_id": s["frame_laser"],
        }]))

    # ----- planning (HD gate) ---------------------------------------------
    if s.get("hd_map_enabled", True):
        nodes.append(Node(
            package="hd_planning", executable="hd_path_node", name="hd_path_node",
            output="screen", parameters=[{
                "map_path": expand(s["map_path"]),
                "map_offset_xy": [float(v) for v in s["map_offset_xy"]],
                "route_link_ids": [int(v) for v in s["route_link_ids"]],
                "goal_radius": float(s["goal_radius_m"]),
            }]))
        nodes.append(Node(
            package="hd_planning", executable="hd_map_viz", name="hd_map_viz_node",
            output="log", parameters=[{
                "map_path": expand(s["map_path"]),
                "map_offset_xy": [float(v) for v in s["map_offset_xy"]],
            }]))

    # ----- control --------------------------------------------------------
    nodes.append(Node(
        package="vehicle_control", executable="pure_pursuit_node",
        name="pure_pursuit_node", output="screen", parameters=[{
            "wheelbase_m": float(s["wheelbase_m"]),
            "max_steer_deg": float(s["max_steer_deg"]),
            "target_speed_mps": float(s["target_speed_mps"]),
            "goal_radius": float(s["goal_radius_m"]),
            "slow_radius_m": float(s["pp_slow_radius_m"]),
            "min_speed_mps": float(s["pp_min_speed_mps"]),
            "cte_kp": float(s["pp_cte_kp"]),
            "cte_ki": float(s["pp_cte_ki"]),
            "cte_kd": float(s["pp_cte_kd"]),
            "lookahead_min": float(s["pp_lookahead_min_m"]),
            "lookahead_max": float(s["pp_lookahead_max_m"]),
            "heading_gain": float(s.get("pp_heading_gain", 0.0)),
            "lane_follow_enable": bool(s.get("lane_follow_enable", False)),
            "lane_dev_sign": float(s.get("lane_dev_sign", 1.0)),
            "lane_offset_max_m": float(s.get("lane_offset_max_m", 1.0)),
            "lane_offset_alpha": float(s.get("lane_offset_alpha", 0.2)),
            "lane_gap_warn_s": float(s.get("lane_gap_warn_s", 1.5)),
            "lane_dev_timeout_s": float(s["lane_dev_timeout_s"]),
            "maneuver_side": s["maneuver_side"],
            "maneuver_nudge_offset_m": float(s["maneuver_nudge_offset_m"]),
            "maneuver_overtake_offset_m": float(s["maneuver_overtake_offset_m"]),
            "maneuver_ramp_m": float(s["maneuver_ramp_m"]),
            "maneuver_clear_after_m": float(s["maneuver_clear_after_m"]),
        }]))

    # safety gate: /path_tracker/cmd_raw -> obstacle_reaction -> /path_tracker/cmd(0x010 경로)
    nodes.append(Node(
        package="valeo_can_bridge", executable="obstacle_reaction_node",
        name="obstacle_reaction_node", output="screen", parameters=[{
            "stop_distance_m": float(s["obstacle_stop_distance_m"]),
            "release_distance_m": float(s["obstacle_release_distance_m"]),
            "confidence_threshold": float(s["obstacle_confidence_threshold"]),
            "detection_timeout_s": float(s["obstacle_detection_timeout_s"]),
            "corridor_half_width_m": float(s["obstacle_corridor_half_width_m"]),
            "lidar_timeout_s": float(s["obstacle_lidar_timeout_s"]),
            "maneuver_side": s["maneuver_side"],
            "maneuver_nudge_offset_m": float(s["maneuver_nudge_offset_m"]),
            "maneuver_overtake_offset_m": float(s["maneuver_overtake_offset_m"]),
            "maneuver_nudge_range_m": float(s["maneuver_nudge_range_m"]),
            "maneuver_overtake_range_m": float(s["maneuver_overtake_range_m"]),
            "maneuver_bubble_long_m": float(s["maneuver_bubble_long_m"]),
            "maneuver_bubble_half_m": float(s["maneuver_bubble_half_m"]),
            "maneuver_min_trigger_dist_m": float(s["maneuver_min_trigger_dist_m"]),
        }]))

    # ----- safety ---------------------------------------------------------
    nodes.append(Node(
        package="valeo_can_bridge", executable="behavior_fsm_node",
        name="behavior_fsm_node", output="screen", parameters=[{
            "to_light_gpu": float(s["fsm_to_light_gpu_pct"]),
            "to_light_lat_ms": float(s["fsm_to_light_latency_ms"]),
            "to_lidar_gpu": float(s["fsm_to_lidar_gpu_pct"]),
            "to_lidar_lat_ms": float(s["fsm_to_lidar_latency_ms"]),
            "scan_timeout_ms": float(s["fsm_scan_timeout_ms"]),
            "camera_timeout_ms": float(s["fsm_camera_timeout_ms"]),
            "obstacle_input_timeout_s": float(s["fsm_obstacle_input_timeout_s"]),
            "event_log_path": s["fsm_event_log"],
        }],
        remappings=[("/system_metrics", "/perception/inference_latency_ms")]))
    nodes.append(Node(
        package="valeo_system", executable="edge_optimizer_node",
        name="edge_optimizer_node", output="log", parameters=[{
            "to_light_gpu_pct": float(s["fsm_to_light_gpu_pct"]),
            "to_light_latency_ms": float(s["fsm_to_light_latency_ms"]),
            "to_lidar_gpu_pct": float(s["fsm_to_lidar_gpu_pct"]),
            "to_lidar_latency_ms": float(s["fsm_to_lidar_latency_ms"]),
            "latency_topic": "/perception/inference_latency_ms",
        }]))

    # ----- vision lane ----------------------------------------------------
    nodes.append(Node(
        package="valeo_system", executable="lane_fusion_node",
        name="lane_fusion_node", output="log", parameters=[{
            "udp_port_left": int(s["lane_udp_port_left"]),
            "udp_port_right": int(s["lane_udp_port_right"]),
            "centered_distance_mm": float(s["lane_centered_distance_mm"]),
            "min_conf": int(s["lane_min_conf"]),
            "stale_after_ms": float(s["lane_stale_after_ms"]),
            "hold_timeout_ms": float(s["lane_hold_timeout_ms"]),
            "max_lateral_speed_mmps": float(s["lane_max_lateral_speed_mmps"]),
            "center_offset_m": float(s["lane_center_offset_m"]),
        }]))

    # ----- off-vehicle telemetry / UI / logging ---------------------------
    nodes.append(Node(
        package="valeo_can_bridge", executable="can_uplink_node",
        name="can_uplink_node", output="screen", parameters=[{
            "can_interface": s["can_interface"],
            "can_channel": s["can_channel_outvehicle"],
            "can_bitrate": int(s["can_bitrate"]),
        }]))
    nodes.append(Node(
        package="valeo_can_bridge", executable="ui_command_node",
        name="ui_command_node", output="log", parameters=[{
            "can_interface": s["can_interface"],
            "ui_channel": s["can_channel_outvehicle"],
            "can_bitrate": int(s["can_bitrate"]),
        }]))
    nodes.append(Node(
        package="valeo_can_bridge", executable="jetson_telemetry_node",
        name="jetson_telemetry_node", output="log"))
    nodes.append(Node(
        package="valeo_system", executable="rear_monitor_node",
        name="rear_monitor_node", output="log",
        parameters=[{"udp_port": int(s["rear_monitor_udp_port"])}]))

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    nodes.append(Node(
        package="valeo_system", executable="kpi_logger_node",
        name="kpi_logger_node", output="screen", parameters=[{
            "log_dir": s["kpi_log_dir"],
            "period_s": float(s["kpi_log_period_s"]),
            "run_stamp": stamp,
        }]))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "common",
            default_value="~/ros2_ws/config/common.yaml",
            description="Shared baseline config (sim+hw 공통)."),
        DeclareLaunchArgument(
            "config",
            default_value="~/ros2_ws/config/hw.yaml",
            description="Hardware overlay; overrides common.yaml."),
        OpaqueFunction(function=_setup),
    ])
