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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from valeo_system.launch_util import load_shared, expand


def _setup(context, *args, **kwargs):
    s = load_shared(LaunchConfiguration("common").perform(context),
                    LaunchConfiguration("config").perform(context))
    nodes = []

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

    nodes.append(Node(
        package="vehicle_control", executable="pure_pursuit_node",
        name="pure_pursuit_node", output="screen", parameters=[{
            "wheelbase_m": float(s["wheelbase_m"]),
            "max_steer_deg": float(s["max_steer_deg"]),
            "target_speed_mps": float(s["target_speed_mps"]),
            "goal_radius": float(s["goal_radius_m"]),
            "use_lane_correction": bool(s["use_lane_correction"]),
            "lane_correction_gain": float(s["lane_correction_gain"]),
        }]))

    nodes.append(Node(
        package="vehicle_control", executable="sil_vehicle_sim",
        name="sil_vehicle_sim", output="screen", parameters=[{
            "wheelbase_m": float(s["wheelbase_m"]),
            "initial_pose_xy_yaw": [float(v) for v in s["initial_pose_xy_yaw"]],
        }]))

    # off-vehicle telemetry (virtual CAN in SIL)
    nodes.append(Node(
        package="valeo_can_bridge", executable="can_uplink_node",
        name="can_uplink_node", output="screen",
        parameters=[{
            "can_interface": s["can_interface"],
            "can_channel": s["can_channel_outvehicle"],
            "can_bitrate": int(s["can_bitrate"]),
        }],
        remappings=[("/detections", "/perception/detections_int"),
                    ("/system_metrics", "/perception/inference_latency_ms")]))

    nodes.append(Node(
        package="valeo_can_bridge", executable="ui_command_node",
        name="ui_command_node", output="log",
        parameters=[{
            "can_interface": s["can_interface"],
            "ui_channel": s["can_channel_outvehicle"],
            "vehicle_channel": s["can_channel_invehicle"]
                if s["estop_sender"] == "ui_command" else s["can_channel_outvehicle"],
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
            "packet_format": s["lane_packet_format"],
            "px_to_m": float(s["lane_px_to_m"]),
            "center_offset_m": float(s["lane_center_offset_m"]),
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
