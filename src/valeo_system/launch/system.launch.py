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
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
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
    # respawn: v4l2 init이 느리고 글리치성이라 기동 중 죽으면 자동 재기동(인지 입력 보존).
    nodes.append(Node(
        package="yolo_tracking", executable="camera_node", name="camera_node",
        output="log", respawn=True, respawn_delay=2.0))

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
    # 지자기 나침반(QMC5883L I2C) -> /imu/mag (절대 yaw). EKF global imu1로 융합.
    nodes.append(Node(
        package="valeo_odom_bridge", executable="compass_node",
        name="compass_node", output="log", parameters=[{
            "x_offset": float(s.get("compass_x_offset", 149.5)),
            "y_offset": float(s.get("compass_y_offset", -252.5)),
            "declination_deg": float(s["magnetic_declination_deg"]),
            "yaw_offset_deg": float(s.get("compass_yaw_offset_deg", 90.0)),
            "frame_id": "imu_link",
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
            # 0x010 명령 watchdog. 미전달 시 노드 기본 200ms가 적용돼, 제어 명령이
            # 부하로 느려지면 명령 사이를 speed=0으로 메워 stop-go 진동이 난다.
            # common.yaml can_command_timeout_ms를 실제로 노드에 주입한다.
            "command_timeout_ms": int(s.get("can_command_timeout_ms", 1000)),
            "prefer_gps_heading": bool(s["prefer_gps_heading"]),
            "gps_heading_timeout_ms": int(float(s["gps_heading_timeout_ms"])),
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
            # set_pose는 global(map) EKF에만 — init_pose_node(survey)가 여기로 쏜다.
            remappings=[("odometry/filtered", "/odometry/global"),
                        ("set_pose", "/set_pose_global")]))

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

    # 2단계 초기 자세(item 10): auto면 감시만, survey면 측량점+나침반으로 set_pose 고정.
    #   측량점 5179 -> map frame 변환에 맵의 EPSG:5179 원점이 필요 -> 맵 파일에서 읽는다.
    import json as _json
    try:
        with open(expand(s["map_path"])) as _mf:
            _enu_origin_5179 = _json.load(_mf).get("enu_origin_epsg5179", [0.0, 0.0])
    except (OSError, ValueError):
        _enu_origin_5179 = [0.0, 0.0]
    nodes.append(Node(
        package="valeo_system", executable="init_pose_node",
        name="init_pose_node", output="screen",
        parameters=[{"init_mode": str(s.get("init_mode", "auto")),
                     "survey_point_5179": [float(v) for v in s.get("survey_point_5179", [0.0, 0.0])],
                     "enu_origin_5179": [float(v) for v in _enu_origin_5179],
                     "map_offset_xy": [float(v) for v in s["map_offset_xy"]],
                     "init_yaw_rad": float(s.get("init_yaw_rad", float("nan"))),
                     "set_pose_topic": "/set_pose_global"}]))

    # ----- perception -----------------------------------------------------
    # respawn: 기동 중 일시 크래시(GPU 경합·첫 프레임 이상)로 죽어도 자동 재기동.
    # (이전: respawn 없어 한 번 죽으면 세션 내내 /detections 부재 = 인지 마비.)
    nodes.append(Node(
        package="yolo_tracking", executable="yolo26_detector",
        name="yolo26_detector", output="screen", respawn=True, respawn_delay=2.0))
    nodes.append(Node(
        package="valeo_system", executable="perception_adapter_node",
        name="perception_adapter_node", output="log"))
    # 정면 카메라 정지선 거리 prior(item 4): 저주기·sparse flow로 GPU 절약, /model_mode
    #   과부하면 쉰다. /landmark/station_prior 발행 -> hd_path 랜드마크 리셋 윈도우 좁힘.
    nodes.append(Node(
        package="valeo_system", executable="stopline_prior_node",
        name="stopline_prior_node", output="log", respawn=True, respawn_delay=2.0,
        parameters=[{"process_rate_hz": float(s.get("stopline_prior_rate_hz", 4.0))}]))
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
        hd_params = {
            "map_path": expand(s["map_path"]),
            "map_offset_xy": [float(v) for v in s["map_offset_xy"]],
            "dynamic_routing": bool(s.get("dynamic_routing", False)),
            "lane_change_penalty_m": float(s.get("lane_change_penalty_m", 8.0)),
            "start_heading_max_error_deg": float(s.get("start_heading_max_error_deg", 90.0)),
            "goal_radius": float(s["goal_radius_m"]),
            "use_station_dr": bool(s.get("use_station_dr", True)),
            "station_reset_slew_frames": int(s.get("station_reset_slew_frames", 10)),
            "landmark_match_window_m": float(s.get("landmark_match_window_m", 8.0)),
        }
        # Only pass route_link_ids when non-empty: an empty list has no inferable
        # element type and crashes ros2 launch param conversion. Empty -> the node
        # keeps its dynamic-typed [] default and uses dynamic routing.
        rids = [int(v) for v in s["route_link_ids"]]
        if rids:
            hd_params["route_link_ids"] = rids
        nodes.append(Node(
            package="hd_planning", executable="hd_path_node", name="hd_path_node",
            output="screen", parameters=[hd_params]))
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
            "max_steer_left_deg": float(s.get("max_steer_left_deg", s["max_steer_deg"])),
            "max_steer_right_deg": float(s.get("max_steer_right_deg", s["max_steer_deg"])),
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
            "decel_limit_mps2": float(s.get("obstacle_decel_limit_mps2", 1.0)),
            "maneuver_side": s["maneuver_side"],
            "maneuver_nudge_offset_m": float(s["maneuver_nudge_offset_m"]),
            "maneuver_overtake_offset_m": float(s["maneuver_overtake_offset_m"]),
            "maneuver_nudge_range_m": float(s["maneuver_nudge_range_m"]),
            "maneuver_overtake_range_m": float(s["maneuver_overtake_range_m"]),
            "maneuver_bubble_long_m": float(s["maneuver_bubble_long_m"]),
            "maneuver_bubble_half_m": float(s["maneuver_bubble_half_m"]),
            "maneuver_trigger_distance_m": float(s["maneuver_trigger_distance_m"]),
            "maneuver_min_trigger_dist_m": float(s["maneuver_min_trigger_dist_m"]),
        }]))
    nodes.append(Node(
        package="valeo_system", executable="control_debug_node",
        name="control_debug_node", output="log"))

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
    # Pi 랜드마크(정지선/횡단보도) 통과 이벤트 UDP -> /landmark/pass (item 3 station 리셋 소스).
    nodes.append(Node(
        package="valeo_system", executable="landmark_udp_node",
        name="landmark_udp_node", output="log", parameters=[{
            "udp_ports": [int(p) for p in s.get("landmark_udp_ports", [9011, 9012])],
            "min_conf": int(s.get("landmark_min_conf", 60)),
            "debounce_s": float(s.get("landmark_debounce_s", 1.0)),
        }]))

    # ----- off-vehicle telemetry / UI / logging ---------------------------
    nodes.append(Node(
        package="valeo_can_bridge", executable="datum_node",
        name="datum_node", output="screen", parameters=[{
            "datum_mode": "fixed",
            "datum_lat": float(s["datum_lat"]),
            "datum_lon": float(s["datum_lon"]),
            "can_interface": s["can_interface"],
            "can_channel": s["can_channel_outvehicle"],
            "can_bitrate": int(s["can_bitrate"]),
        }]))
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

    # rosbag2 전체 녹화 (-a). 출력 디렉터리는 타임스탬프로 매번 새로 생성.
    if s.get("rosbag_record", False):
        bag_dir = os.path.join(os.path.expanduser(s["kpi_log_dir"]),
                               "rosbag_%s" % stamp)
        exclude_topics = (
            r"^/(image_raw|scan|occupancy_grid|lidar_obstacle_markers|"
            r"hd_map_markers|ego_marker|debug|control_debug|"
            r"pure_pursuit/debug|control_debug_text|jetson/network|"
            r"jetson/hardware)$"
        )
        nodes.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-a", "-x", exclude_topics, "-o", bag_dir],
            name="rosbag_record", output="screen"))

    # debug_udp_bridge: /debug -> UDP 45103 -> UI (tools/ 스크립트 직접 실행).
    if s.get("rosbag_record_debug_bridge", False):
        bridge = os.path.expanduser("~/ros2_ws/tools/debug_udp_bridge.py")
        nodes.append(ExecuteProcess(
            cmd=["python3", bridge], name="debug_udp_bridge", output="log"))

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
