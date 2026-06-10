# valeo_system — HARDWARE master launch (full vehicle stack).
"""Full on-vehicle system per docs (post navigation-pivot architecture):

  sensors      sllidar(/scan), camera_node(/image_raw), GPS(ubx->ENU)
  localization can_bridge_node(/wheel/odom,/imu/data + 0x010 TX) + dual EKF
  perception   yolo26_detector -> adapter, lidar_clusterer, occupancy_grid
  planning     hd_path_node(/reference_path)   [hd_map_enabled gate]
  control      pure_pursuit_node -> /path_tracker/cmd -> can_bridge_node(0x010)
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
        name="gps_enu_bridge", output="log"))

    # ----- in-vehicle CAN: odom/imu RX + 0x010 command TX -----------------
    nodes.append(Node(
        package="valeo_can_bridge", executable="can_bridge_node",
        name="can_bridge_node", output="screen", parameters=[{
            "can_channel": s["can_channel_invehicle"],
            "can_bitrate": int(s["can_bitrate"]),
            "wheel_track_m": float(s["wheel_track_m"]),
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
                     "output_topic": "/ego_pose"}]))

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
            "use_lane_correction": bool(s["use_lane_correction"]),
            "lane_correction_gain": float(s["lane_correction_gain"]),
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
            "packet_format": s["lane_packet_format"],
            "px_to_m": float(s["lane_px_to_m"]),
            "center_offset_m": float(s["lane_center_offset_m"]),
        }]))

    # ----- off-vehicle telemetry / UI / logging ---------------------------
    nodes.append(Node(
        package="valeo_can_bridge", executable="can_uplink_node",
        name="can_uplink_node", output="screen", parameters=[{
            "can_interface": s["can_interface"],
            "can_channel": s["can_channel_outvehicle"],
            "can_bitrate": int(s["can_bitrate"]),
        }],
        remappings=[("/detections", "/perception/detections_int"),
                    ("/system_metrics", "/perception/inference_latency_ms")]))
    nodes.append(Node(
        package="valeo_can_bridge", executable="ui_command_node",
        name="ui_command_node", output="log", parameters=[{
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
