# valeo_system — SIL master launch (runnable with NO hardware).
"""Full software-in-the-loop system: planning + control + safety + telemetry.

sil_vehicle_sim stands in for real localization/CAN feedback, so the whole
loop runs on a dev machine without LiDAR/camera/CAN/GPS. Perception nodes
(clusterer/occupancy/yolo) are NOT included here because they need real /scan
and /image_raw -- use system.launch.py on the vehicle for those. The
perception_adapter + edge_optimizer + lane_fusion ARE included so their wiring
is exercised (they simply idle without input).

All human-decision parameters come from the single central config:
  ~/ros2_ws/config/system_params.yaml  (override with config:=<path>)
"""

import datetime
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from valeo_system.launch_util import load_shared, expand


def _setup(context, *args, **kwargs):
    s = load_shared(LaunchConfiguration("common").perform(context),
                    LaunchConfiguration("config").perform(context))
    nodes = []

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
        # 빈 route_link_ids는 ros2 launch 타입 추론 실패 -> 비면 생략(노드 기본값).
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
            "maneuver_obstacle_latch_s": float(s["maneuver_obstacle_latch_s"]),
            "maneuver_lookahead_min_m": float(s["maneuver_lookahead_min_m"]),
        }]))

    # safety gate: pure_pursuit(/path_tracker/cmd_raw) -> obstacle_reaction
    # -> /path_tracker/cmd -> sil_vehicle_sim. /detections 임계 안 장애물이면 speed=0+Stop.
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
        package="vehicle_control", executable="sil_vehicle_sim",
        name="sil_vehicle_sim", output="screen", parameters=[{
            "wheelbase_m": float(s["wheelbase_m"]),
            "initial_pose_xy_yaw": [float(v) for v in s["initial_pose_xy_yaw"]],
        }]))
    nodes.append(Node(
        package="valeo_system", executable="control_debug_node",
        name="control_debug_node", output="log"))

    # off-vehicle telemetry (virtual CAN in SIL)
    nodes.append(Node(
        package="valeo_can_bridge", executable="can_uplink_node",
        name="can_uplink_node", output="screen",
        parameters=[{
            "can_interface": s["can_interface"],
            "can_channel": s["can_channel_outvehicle"],
            "can_bitrate": int(s["can_bitrate"]),
        }],
        remappings=[("/system_metrics", "/perception/inference_latency_ms")]))

    nodes.append(Node(
        package="valeo_can_bridge", executable="ui_command_node",
        name="ui_command_node", output="log",
        parameters=[{
            "can_interface": s["can_interface"],
            "ui_channel": s["can_channel_outvehicle"],
            "can_bitrate": int(s["can_bitrate"]),
        }]))

    nodes.append(Node(
        package="valeo_can_bridge", executable="jetson_telemetry_node",
        name="jetson_telemetry_node", output="log"))

    nodes.append(Node(
        package="valeo_can_bridge", executable="behavior_fsm_node",
        name="behavior_fsm_node", output="screen",
        parameters=[{
            "to_light_gpu": float(s["fsm_to_light_gpu_pct"]),
            "to_light_lat_ms": float(s["fsm_to_light_latency_ms"]),
            "to_lidar_gpu": float(s["fsm_to_lidar_gpu_pct"]),
            "to_lidar_lat_ms": float(s["fsm_to_lidar_latency_ms"]),
            "scan_timeout_ms": float(s["fsm_scan_timeout_ms"]),
            "camera_timeout_ms": float(s["fsm_camera_timeout_ms"]),
            "obstacle_input_timeout_s": float(s["fsm_obstacle_input_timeout_s"]),
            "nudge_commit_grace_ticks": int(s["fsm_nudge_commit_grace_ticks"]),
            "event_log_path": s["fsm_event_log"],
        }],
        remappings=[("/system_metrics", "/perception/inference_latency_ms")]))

    nodes.append(Node(
        package="valeo_system", executable="perception_adapter_node",
        name="perception_adapter_node", output="log"))

    nodes.append(Node(
        package="valeo_system", executable="edge_optimizer_node",
        name="edge_optimizer_node", output="log", parameters=[{
            "to_light_gpu_pct": float(s["fsm_to_light_gpu_pct"]),
            "to_light_latency_ms": float(s["fsm_to_light_latency_ms"]),
            "to_lidar_gpu_pct": float(s["fsm_to_lidar_gpu_pct"]),
            "to_lidar_latency_ms": float(s["fsm_to_lidar_latency_ms"]),
            "latency_topic": "/perception/inference_latency_ms",
        }]))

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
    # 랜드마크 UDP 브리지(/landmark/pass). SIL엔 Pi UDP가 없어 idle이나 배선 유지(실 패킷
    # 주입으로 SIL에서 station 리셋 테스트 가능). hd_path가 /landmark/pass를 구독한다.
    nodes.append(Node(
        package="valeo_system", executable="landmark_udp_node",
        name="landmark_udp_node", output="log", parameters=[{
            "udp_ports": [int(p) for p in s.get("landmark_udp_ports", [9011, 9012])],
            "min_conf": int(s.get("landmark_min_conf", 60)),
            "debounce_s": float(s.get("landmark_debounce_s", 1.0)),
        }]))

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
            default_value="~/ros2_ws/config/sim.yaml",
            description="Simulation overlay; overrides common.yaml."),
        OpaqueFunction(function=_setup),
    ])
