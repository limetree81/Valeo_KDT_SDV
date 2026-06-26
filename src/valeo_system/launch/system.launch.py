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

    # [2026-06-24] manual_teleop:=true 면 자율 제어(pure_pursuit + obstacle_reaction)를
    # 빼서 /path_tracker/cmd 를 비운다. 데모 때 별도 터미널의 ros_teleop.py 가 그 토픽을
    # 직접 publish → can_bridge 가 0x010 단일 송신, can_uplink 가 모니터로 중계.
    manual_teleop = LaunchConfiguration("manual_teleop").perform(context).strip().lower() in (
        "1", "true", "yes", "on")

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
            # idea B 2단계: 회전 중 GPS 게이팅(DR). ★기본 OFF — GO/NO-GO+휠sanitizer 검증 후 true.
            "gps_gate_enable": bool(s.get("gps_gate_enable", False)),
            "gps_turn_covariance_m2": float(s.get("gps_turn_covariance_m2", 1.0e6)),
            "gps_gate_timeout_s": float(s.get("gps_gate_timeout_s", 0.5)),
            "turn_active_topic": s.get("turn_active_topic", "/route/turn_active"),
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
            # 휠속 새니타이저(2026-06-21): dt 붕괴/비물리 속도 프레임 거부 → EKF 발산 방지.
            "wheel_dt_min_s": float(s.get("wheel_dt_min_s", 0.004)),
            "wheel_v_max_mps": float(s.get("wheel_v_max_mps", 3.0)),
            # 런치부스트(정지마찰 깨기, 발차기 대체). ★boost 속도는 실차 튜닝값.
            "launch_boost_enable": bool(s.get("launch_boost_enable", True)),
            "launch_go_min_mps": float(s.get("launch_go_min_mps", 0.05)),
            "launch_stall_speed_mps": float(s.get("launch_stall_speed_mps", 0.05)),
            "launch_persist_s": float(s.get("launch_persist_s", 0.3)),
            "launch_max_s": float(s.get("launch_max_s", 1.5)),
            "launch_cooldown_s": float(s.get("launch_cooldown_s", 0.5)),
            "launch_boost_mps": float(s.get("launch_boost_mps", 1.5)),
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
                     "lane_dev_offset": float(s.get("lane_dev_offset", 0.0)),
                     "lane_dev_timeout_s": float(s["lane_dev_timeout_s"]),
                     "lane_gap_hold_s": float(s.get("lane_gap_hold_s", 2.0)),
                     "lane_correct_max_m": float(s.get("lane_correct_max_m", 4.0)),
                     "lane_correct_slew_rate_mps": float(
                         s.get("lane_correct_slew_rate_mps", 2.0)),
                     "jump_gate_enable": bool(s.get("jump_gate_enable", True)),
                     "jump_gate_v_max_mps": float(s.get("jump_gate_v_max_mps", 1.0)),
                     "jump_gate_margin_m": float(s.get("jump_gate_margin_m", 0.15)),
                     "jump_gate_max_reject_count": int(
                         s.get("jump_gate_max_reject_count", 10)),
                     "jump_gate_wheel_v_max_mps": float(
                         s.get("jump_gate_wheel_v_max_mps", 3.0)),
                     "wheel_odom_topic": s.get("wheel_odom_topic", "/wheel/odom"),
                     "route_constrain_enable": bool(
                         s.get("route_constrain_enable", True)),
                     "topology_path": expand(s.get("topology_path", "")),
                     "reacquire_dist_m": float(s.get("reacquire_dist_m", 3.5)),
                     "reacquire_debounce_s": float(
                         s.get("reacquire_debounce_s", 1.0)),
                     "reacquire_require_trusted_gps": bool(
                         s.get("reacquire_require_trusted_gps", True)),
                     "reacquire_min_speed_mps": float(
                         s.get("reacquire_min_speed_mps", 0.2)),
                     "lane_correct_heading_max_error_deg": float(
                         s.get("lane_correct_heading_max_error_deg",
                               s.get("start_heading_max_error_deg", 90.0))),
                     "map_path": expand(s["map_path"]),
                     "map_offset_xy": [float(v) for v in s["map_offset_xy"]],
                     "routable_layers": list(s.get("routable_layers", ["SEC01_2023_a2_link"])),
                     # heading 일관성 검출(botched-turn/회랑 이탈)
                     "heading_consistency_enable": bool(
                         s.get("heading_consistency_enable", True)),
                     "heading_snap_full_deg": float(s.get("heading_snap_full_deg", 20.0)),
                     "heading_snap_zero_deg": float(s.get("heading_snap_zero_deg", 35.0)),
                     "corridor_departure_persist_s": float(
                         s.get("corridor_departure_persist_s", 1.5)),
                     "heading_consistency_min_speed_mps": float(
                         s.get("heading_consistency_min_speed_mps", 0.2))}]))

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
    # composition_enable면 node_bundle(perception_adapter+kpi_logger)로 묶어 프로세스 오버헤드 절감.
    if not s.get("composition_enable", False):
        nodes.append(Node(
            package="valeo_system", executable="perception_adapter_node",
            name="perception_adapter_node", output="log"))
    # 정면 카메라 정지선 거리 prior(item 4): 저주기·sparse flow로 GPU 절약, /model_mode
    #   과부하면 쉰다. /landmark/station_prior 발행 -> hd_path 랜드마크 리셋 윈도우 좁힘.
    # depth가 station prior를 줄 때(depth_station_prior_enable)는 CV stopline_prior를 끈다
    #   (둘 다 /landmark/station_prior 발행 -> 충돌). depth가 그 역할을 대체.
    if not s.get("depth_station_prior_enable", False):
        nodes.append(Node(
            package="valeo_system", executable="stopline_prior_node",
            name="stopline_prior_node", output="log", respawn=True, respawn_delay=2.0,
            parameters=[{"process_rate_hz": float(s.get("stopline_prior_rate_hz", 4.0))}]))
    # [2026-06-21] 전방 카메라 정지선 통과 백업검출(Pi 정지선의 보험). 중앙게이팅+회전억제로
    #   좌/대향 차로·회전 직후 오검출 방지. /landmark/pass 발행 → hd_path가 Pi와 HD매칭+쿨다운 융합.
    #   거리/네트/캘리브 불필요(경량). 실차 미검증이라 기본 OFF — 검증 후 true.
    if s.get("jetson_stopline_backup_enable", False):
        nodes.append(Node(
            package="valeo_system", executable="stopline_cam_node",
            name="stopline_cam_node", output="log", respawn=True, respawn_delay=2.0,
            parameters=[{
                "white_l_min": int(s.get("stopline_cam_white_l_min", 160)),
                "band_cov_min": float(s.get("stopline_cam_band_cov_min", 0.40)),
                "center_span_min": float(s.get("stopline_cam_center_span_min", 0.60)),
                "turn_yaw_rate_thresh": float(s.get("stopline_cam_turn_yaw_rate", 0.15)),
                "turn_hold_s": float(s.get("stopline_cam_turn_hold_s", 1.0)),
                "process_rate_hz": float(s.get("stopline_cam_rate_hz", 10.0)),
            }]))
    # RT-MonoDepth-S(ms 메트릭) 라이브 종방향 거리 — 필드 테스트용(기본 모니터 전용).
    #   depth_prior_enable로 on/off. station_prior_enable=False면 /perception/depth_forward_m만 발행
    #   (제어/측위 미연결). depth_scale는 KITTI(5.4) 기준이라 필드 보정 대상.
    if s.get("depth_prior_enable", False):
        nodes.append(Node(
            package="valeo_system", executable="depth_prior_node",
            name="depth_prior_node", output="log", respawn=True, respawn_delay=2.0,
            parameters=[{"process_rate_hz": float(s.get("depth_prior_rate_hz", 5.0)),
                         "depth_scale": float(s.get("depth_scale", 5.4)),
                         "station_prior_enable": bool(s.get("depth_station_prior_enable", False)),
                         "onnx_path": s.get("depth_onnx_path",
                                            "~/ros2_ws/RT-MonoDepth/rtmono_ms_640x192.onnx")}]))
    nodes.append(Node(
        package="lidar_perception", executable="lidar_clusterer_node",
        name="lidar_clusterer", output="log", parameters=[{
            "eps": float(s["dbscan_eps"]),
            "min_samples": int(s["dbscan_min_samples"]),
            "frame_id": s["frame_laser"],
            "self_mask_front_m": float(s.get("lidar_self_mask_front_m", 0.5)),
            "self_mask_half_width_m": float(
                s.get("lidar_self_mask_half_width_m", 0.25)),
            "drop_rear_points": bool(s.get("lidar_drop_rear_points", True)),
        }]))
    # [2026-06-21] occupancy_grid는 200×200 grid/scan으로 CPU ~35% 쓰지만 /occupancy_grid를
    #   구독하는 노드가 없다(costmap 미완·TF deferred). 장애물 경로는 /lidar_obstacles→obstacle_reaction.
    #   기본 OFF로 CPU 회수. costmap 사용 시 occupancy_grid_enable=true.
    if s.get("occupancy_grid_enable", False):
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
            "landmark_on_route_max_m": float(s.get("landmark_on_route_max_m", 4.0)),
            "landmark_reset_backward_max_m": float(s.get("landmark_reset_backward_max_m", 3.0)),
            "landmark_reset_forward_max_m": float(s.get("landmark_reset_forward_max_m", 3.0)),
            # 데모 단발 종방향 리셋(첫 on-route 정지선에 1회 직접 앵커 후 latch). 범용 매칭 대체.
            "landmark_single_shot_enable": bool(s.get("landmark_single_shot_enable", True)),
            "landmark_single_shot_arm_window_m": float(s.get("landmark_single_shot_arm_window_m", 3.0)),
            "station_ego_max_div_m": float(s.get("station_ego_max_div_m", 3.0)),
            "ego_lon_reset_enable": bool(s.get("ego_lon_reset_enable", True)),
            # idea B 회전 모드 비교기(관측전용 — turn_active/route_departure 발행만, 소비자 미배선).
            # 임계는 bag 16:24 사전튜닝값. 실차 관측 후 common.yaml에서 재튜닝.
            "turn_mode_enable": bool(s.get("turn_mode_enable", True)),
            "turn_arm_deg": float(s.get("turn_arm_deg", 35.0)),
            "turn_yaw_rate_on_dps": float(s.get("turn_yaw_rate_on_dps", 4.0)),
            "turn_yaw_rate_ema_alpha": float(s.get("turn_yaw_rate_ema_alpha", 0.1)),
            "turn_min_speed_mps": float(s.get("turn_min_speed_mps", 0.05)),
            "turn_window_base_m": float(s.get("turn_window_base_m", 4.0)),
            "turn_window_drift_rate": float(s.get("turn_window_drift_rate", 0.15)),
            "turn_window_max_m": float(s.get("turn_window_max_m", 20.0)),
            "turn_enter_persist_s": float(s.get("turn_enter_persist_s", 0.3)),
            "route_departure_persist_s": float(s.get("route_departure_persist_s", 2.0)),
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
        # [2026-06-21] hd_map_viz는 rviz 마커 발행(13% CPU). 헤드리스 차량엔 불필요 →
        #   viz_debug_enable로 게이트(rviz 디버깅 시에만 true).
        if s.get("viz_debug_enable", False):
            nodes.append(Node(
                package="hd_planning", executable="hd_map_viz", name="hd_map_viz_node",
                output="log", parameters=[{
                    "map_path": expand(s["map_path"]),
                    "map_offset_xy": [float(v) for v in s["map_offset_xy"]],
                }]))

    # ----- control --------------------------------------------------------
    pure_pursuit_node = Node(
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
            "pp_corner_clamp_turn_deg": float(s.get("pp_corner_clamp_turn_deg", 0.0)),
            "pp_corner_clamp_min_ahead_m": float(s.get("pp_corner_clamp_min_ahead_m", 0.5)),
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
            "maneuver_obstacle_latch_s": float(s["maneuver_obstacle_latch_s"]),
            "maneuver_lookahead_min_m": float(s["maneuver_lookahead_min_m"]),
        }])

    # safety gate: /path_tracker/cmd_raw -> obstacle_reaction -> /path_tracker/cmd(0x010 경로)
    obstacle_reaction_node = Node(
        package="valeo_can_bridge", executable="obstacle_reaction_node",
        name="obstacle_reaction_node", output="screen", parameters=[{
            "stop_distance_m": float(s["obstacle_stop_distance_m"]),
            "release_distance_m": float(s["obstacle_release_distance_m"]),
            "confidence_threshold": float(s["obstacle_confidence_threshold"]),
            "detection_timeout_s": float(s["obstacle_detection_timeout_s"]),
            "corridor_half_width_m": float(s["obstacle_corridor_half_width_m"]),
            "yolo_corridor_half_width_m": float(
                s.get("obstacle_yolo_corridor_half_width_m", 0.9)),
            "lidar_timeout_s": float(s["obstacle_lidar_timeout_s"]),
            # 바닥/넓은면 반사 거부(전방 거리 계산): 같은거리대 y퍼짐>span = 바닥 → 장애물 아님.
            "ground_y_span_m": float(s.get("obstacle_ground_y_span_m", 2.0)),
            "ground_range_tol_m": float(s.get("obstacle_ground_range_tol_m", 0.25)),
            "ground_reject_x_max_m": float(s.get("obstacle_ground_reject_x_max_m", 4.0)),
            "decel_limit_mps2": float(s.get("obstacle_decel_limit_mps2", 1.0)),
            "obstacle_stop_enter_hold_s": float(
                s.get("obstacle_stop_enter_hold_s", 0.25)),
            "obstacle_emergency_dist_m": float(
                s.get("obstacle_emergency_dist_m", 1.0)),
            "maneuver_side": s["maneuver_side"],
            "maneuver_nudge_offset_m": float(s["maneuver_nudge_offset_m"]),
            "maneuver_overtake_offset_m": float(s["maneuver_overtake_offset_m"]),
            "maneuver_nudge_range_m": float(s["maneuver_nudge_range_m"]),
            "maneuver_overtake_range_m": float(s["maneuver_overtake_range_m"]),
            "maneuver_bubble_long_m": float(s["maneuver_bubble_long_m"]),
            "maneuver_bubble_half_m": float(s["maneuver_bubble_half_m"]),
            "maneuver_trigger_distance_m": float(s["maneuver_trigger_distance_m"]),
            "maneuver_min_trigger_dist_m": float(s["maneuver_min_trigger_dist_m"]),
            "person_no_avoid_range_m": float(
                s.get("person_no_avoid_range_m", 5.0)),
        }])
    # 수동 teleop이 아니면 자율 제어 두 노드를 활성화. manual_teleop:=true 면 둘 다 제외.
    if not manual_teleop:
        nodes.append(pure_pursuit_node)
        nodes.append(obstacle_reaction_node)
    # [2026-06-21] control_debug는 디버그 텔레메트리(8% CPU). 헤드리스 차량엔 불필요 → 게이트.
    if s.get("viz_debug_enable", False):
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
            "sensor_fail_hold_s": float(s["fsm_sensor_fail_hold_s"]),
            "obstacle_input_timeout_s": float(s["fsm_obstacle_input_timeout_s"]),
            "nudge_commit_grace_ticks": int(s["fsm_nudge_commit_grace_ticks"]),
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
            "single_side_max_dev_mm": float(s.get("lane_single_side_max_dev_mm", 600.0)),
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
    if not s.get("composition_enable", False):
        nodes.append(Node(
            package="valeo_system", executable="kpi_logger_node",
            name="kpi_logger_node", output="screen", parameters=[{
                "log_dir": s["kpi_log_dir"],
                "period_s": float(s["kpi_log_period_s"]),
                "run_stamp": stamp,
            }]))
    else:
        # [2026-06-21 C] 경량 노드 컴포지션(POC): perception_adapter + kpi_logger를 한 프로세스로.
        #   GIL상 CPU 바운드는 병렬화 안 되나(여기 노드는 가벼움) RAM/오버헤드 절감. 안전·무거운 노드 제외.
        import yaml as _yaml
        _bundle_params = {
            "perception_adapter_node": {"ros__parameters": {}},
            "kpi_logger_node": {"ros__parameters": {
                "log_dir": s["kpi_log_dir"],
                "period_s": float(s["kpi_log_period_s"]),
                "run_stamp": stamp,
            }},
        }
        _bf = os.path.join("/tmp", "node_bundle_params_%s.yaml" % stamp)
        with open(_bf, "w") as _f:
            _yaml.safe_dump(_bundle_params, _f)
        nodes.append(Node(
            package="valeo_system", executable="node_bundle",
            name="node_bundle", output="log", parameters=[_bf]))

    # rosbag2 전체 녹화 (-a). 출력 디렉터리는 타임스탬프로 매번 새로 생성.
    if s.get("rosbag_record", False):
        bag_dir = os.path.join(os.path.expanduser(s["kpi_log_dir"]),
                               "rosbag_%s" % stamp)
        # [2026-06-21] 고대역 토픽 추가 제외(CPU·디스크·RAM 절감): lidar_obstacles(PointCloud2),
        #   tf(78Hz TFMessage). 둘 다 KPI 분석 비필수(replay는 ego_pose/odometry 사용).
        exclude_topics = (
            r"^/(image_raw|scan|occupancy_grid|lidar_obstacles|tf|"
            r"lidar_obstacle_markers|"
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
        DeclareLaunchArgument(
            "manual_teleop",
            default_value="false",
            description="true면 pure_pursuit+obstacle_reaction 제외 → ros_teleop.py가 "
                        "/path_tracker/cmd 직접 publish(수동 데모)."),
        OpaqueFunction(function=_setup),
    ])
