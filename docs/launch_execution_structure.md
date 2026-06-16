# Launch Execution Structure

현재 워크스페이스의 ROS 2 패키지와 launch 파일 기준 실행 구조도입니다.
기준 소스는 `src/*/launch/*.py`, 각 패키지 `setup.py`의 `console_scripts`,
그리고 노드의 주요 publish/subscribe 선언입니다.

## 패키지/노드 맵

```mermaid
flowchart LR
  subgraph valeo_system
    system_launch["system.launch.py<br/>실차 통합 bringup"]
    system_sil["system_sil.launch.py<br/>SIL 통합 bringup"]
    perception_adapter["perception_adapter_node"]
    edge_optimizer["edge_optimizer_node"]
    lane_fusion["lane_fusion_node"]
    rear_monitor["rear_monitor_node"]
    kpi_logger["kpi_logger_node"]
    odom_to_ego["odom_to_ego_node"]
  end

  subgraph sllidar_ros2
    sllidar_launch["sllidar_*_launch.py"]
    sllidar_node["sllidar_node"]
  end

  subgraph yolo_tracking
    camera_node["camera_node"]
    yolo_detector["yolo26_detector"]
  end

  subgraph valeo_odom_bridge
    odom_full["full_bringup.launch.py"]
    ubx_fix["ubx_fix_bridge"]
    gps_enu["gps_enu_bridge"]
    can_odom["can_odom_bridge"]
  end

  subgraph valeo_can_bridge
    can_launch["can_bridge.launch.py"]
    localization_launch["localization.launch.py"]
    can_bridge["can_bridge_node"]
    can_uplink["can_uplink_node"]
    ui_command["ui_command_node"]
    jetson_telemetry["jetson_telemetry_node"]
    behavior_fsm["behavior_fsm_node"]
    obstacle_reaction["obstacle_reaction_node"]
    datum_node["datum_node"]
  end

  subgraph lidar_perception
    lidar_cluster_launch["lidar_clusterer.launch.py"]
    occupancy_launch["occupancy_grid.launch.py"]
    lidar_clusterer["lidar_clusterer_node"]
    occupancy_grid["occupancy_grid_node"]
  end

  subgraph hd_planning
    hd_path["hd_path_node"]
    hd_map_viz["hd_map_viz"]
  end

  subgraph vehicle_control
    full_sil["full_sil.launch.py"]
    sil_loop["sil_loop.launch.py"]
    pure_pursuit["pure_pursuit_node"]
    sil_vehicle["sil_vehicle_sim"]
  end

  subgraph my_sensors
    robot_launch["robot_launch.py"]
    total_launch["total_launch.py"]
    compass["compass_node"]
    heading["heading_node"]
    ubx_gps["ubx_gps_node"]
    monitor["monitor_node"]
    waypoint["waypoint_node"]
  end

  system_launch --> sllidar_node
  system_launch --> camera_node
  system_launch --> ubx_fix
  system_launch --> gps_enu
  system_launch --> can_bridge
  system_launch --> odom_to_ego
  system_launch --> yolo_detector
  system_launch --> perception_adapter
  system_launch --> lidar_clusterer
  system_launch --> occupancy_grid
  system_launch --> hd_path
  system_launch --> hd_map_viz
  system_launch --> pure_pursuit
  system_launch --> obstacle_reaction
  system_launch --> behavior_fsm
  system_launch --> edge_optimizer
  system_launch --> lane_fusion
  system_launch --> can_uplink
  system_launch --> ui_command
  system_launch --> jetson_telemetry
  system_launch --> rear_monitor
  system_launch --> kpi_logger

  system_sil --> hd_path
  system_sil --> hd_map_viz
  system_sil --> pure_pursuit
  system_sil --> obstacle_reaction
  system_sil --> sil_vehicle
  system_sil --> can_uplink
  system_sil --> ui_command
  system_sil --> jetson_telemetry
  system_sil --> behavior_fsm
  system_sil --> perception_adapter
  system_sil --> edge_optimizer
  system_sil --> lane_fusion
  system_sil --> rear_monitor
  system_sil --> kpi_logger

  odom_full --> can_odom
  odom_full --> ubx_fix
  odom_full --> gps_enu
  odom_full --> ekf_local["robot_localization/ekf_node<br/>ekf_filter_node"]
  odom_full --> ekf_global["robot_localization/ekf_node<br/>ekf_global_node"]

  can_launch --> can_bridge
  can_launch --> datum_node
  can_launch --> can_uplink
  can_launch --> pure_pursuit
  can_launch --> obstacle_reaction
  localization_launch --> ekf_localization["robot_localization/ekf_node"]

  lidar_cluster_launch --> lidar_clusterer
  occupancy_launch --> occupancy_grid
  full_sil --> hd_path
  full_sil --> hd_map_viz
  full_sil --> pure_pursuit
  full_sil --> obstacle_reaction
  full_sil --> sil_vehicle
  full_sil --> can_uplink
  sil_loop --> hd_path
  sil_loop --> pure_pursuit
  sil_loop --> obstacle_reaction
  sil_loop --> sil_vehicle

  sllidar_launch --> sllidar_node
  robot_launch --> compass
  robot_launch --> heading
  total_launch --> compass
  total_launch --> heading
  total_launch --> ubx_gps
  total_launch --> monitor
```

## 실차 통합 실행 흐름

대표 실행:

```bash
ros2 launch valeo_system system.launch.py
```

```mermaid
flowchart TD
  lidar_hw["LiDAR HW"] --> sllidar["sllidar_node"]
  sllidar --> scan["/scan"]

  camera_hw["Camera HW"] --> camera["camera_node"]
  camera --> image["/image_raw"]

  gps_hw["GPS HW"] --> ubx["ubx_fix_bridge"]
  ubx --> fix["/fix"]
  fix --> gps_enu["gps_enu_bridge"]
  gps_enu --> gps_odom["/gps/odom"]

  can_bus_in["In-vehicle CAN"] --> can_bridge["can_bridge_node"]
  can_bridge --> wheel_odom["/wheel/odom"]
  can_bridge --> imu["/imu/data"]

  wheel_odom --> ekf_local["ekf_filter_node"]
  imu --> ekf_local
  gps_odom --> ekf_global["ekf_global_node"]
  ekf_local --> odom_filtered["/odometry/filtered"]
  ekf_global --> odom_global["/odometry/global"]
  odom_filtered --> odom_to_ego["odom_to_ego_node"]
  odom_to_ego --> ego_pose["/ego_pose"]

  image --> yolo["yolo26_detector"]
  model_mode["/model_mode"] --> yolo
  yolo --> detections_raw["/detections"]
  yolo --> metrics_raw["/system_metrics"]
  detections_raw --> adapter["perception_adapter_node"]
  metrics_raw --> adapter
  adapter --> detections_int["/perception/detections_int"]
  adapter --> latency["/perception/inference_latency_ms"]

  scan --> clusterer["lidar_clusterer_node"]
  scan --> occupancy["occupancy_grid_node"]
  clusterer --> lidar_obstacles["/lidar_obstacles"]
  clusterer --> lidar_markers["/lidar_obstacle_markers"]
  occupancy --> occ_grid["/occupancy_grid"]

  goal["/goal_pose"] --> hd_path["hd_path_node"]
  ego_pose --> hd_path
  hd_path --> reference_path["/reference_path"]
  hd_path --> route_progress["/route_progress"]
  hd_map_viz["hd_map_viz"] --> hd_markers["/hd_map_markers"]

  lane_udp["Lane UDP"] --> lane_fusion["lane_fusion_node"]
  lane_fusion --> lane_dev["/lane/center_deviation"]

  reference_path --> pure_pursuit["pure_pursuit_node"]
  ego_pose --> pure_pursuit
  lane_dev --> pure_pursuit
  behavior_state["/behavior_state"] --> pure_pursuit
  obstacle_distance["/obstacle_distance"] --> pure_pursuit
  pure_pursuit --> cmd_raw["/path_tracker/cmd_raw"]
  pure_pursuit --> path_error["/path_error"]
  pure_pursuit --> maneuver_status["/maneuver/status"]

  cmd_raw --> obstacle_reaction["obstacle_reaction_node"]
  detections_raw --> obstacle_reaction
  scan --> obstacle_reaction
  current_mode["/current_mode"] --> obstacle_reaction
  behavior_state --> obstacle_reaction
  obstacle_reaction --> cmd["/path_tracker/cmd"]
  obstacle_reaction --> obstacle_distance
  obstacle_reaction --> stop_active["/obstacle_stop_active"]
  obstacle_reaction --> nudge_possible["/maneuver/nudge_possible"]
  obstacle_reaction --> opposite_clear["/maneuver/opposite_clear"]
  cmd --> can_bridge
  can_bridge --> can_cmd["CAN 0x010 command TX"]

  jetson["jetson_telemetry_node"] --> jetson_system["/jetson/system"]
  jetson --> jetson_network["/jetson/network"]
  jetson --> jetson_hardware["/jetson/hardware"]

  jetson_system --> behavior_fsm["behavior_fsm_node"]
  latency --> behavior_fsm
  scan --> behavior_fsm
  image --> behavior_fsm
  stop_active --> behavior_fsm
  nudge_possible --> behavior_fsm
  opposite_clear --> behavior_fsm
  maneuver_status --> behavior_fsm
  behavior_fsm --> current_mode
  behavior_fsm --> behavior_state
  behavior_fsm --> fail_event["/fail_safe_event"]

  jetson_system --> edge_optimizer["edge_optimizer_node"]
  latency --> edge_optimizer
  edge_optimizer --> model_mode

  ui["ui_command_node"] --> goal
  ui --> estop_can["optional E-stop CAN TX"]

  ego_pose --> can_uplink["can_uplink_node"]
  route_progress --> can_uplink
  path_error --> can_uplink
  behavior_state --> can_uplink
  fail_event --> can_uplink
  detections_int --> can_uplink
  latency --> can_uplink
  wheel_odom --> can_uplink
  jetson_system --> can_uplink
  jetson_network --> can_uplink
  jetson_hardware --> can_uplink
  can_uplink --> off_vehicle_can["Off-vehicle CAN telemetry"]

  rear_udp["Rear UDP"] --> rear_monitor["rear_monitor_node"]
  rear_monitor --> rear_event["/rear_event"]

  path_error --> kpi_logger["kpi_logger_node"]
  route_progress --> kpi_logger
  latency --> kpi_logger
  current_mode --> kpi_logger
  behavior_state --> kpi_logger
  model_mode --> kpi_logger
```

## SIL 통합 실행 흐름

대표 실행:

```bash
ros2 launch valeo_system system_sil.launch.py
```

`system_sil.launch.py`는 실제 LiDAR, 카메라, GPS, CAN RX, EKF를 띄우지 않습니다.
`sil_vehicle_sim`이 `/ego_pose`를 발행해서 planning-control 루프를 닫습니다.

```mermaid
flowchart TD
  goal["/goal_pose"] --> hd_path["hd_path_node"]
  sil_vehicle["sil_vehicle_sim"] --> ego_pose["/ego_pose"]
  ego_pose --> hd_path
  hd_path --> reference_path["/reference_path"]
  hd_path --> route_progress["/route_progress"]
  hd_map_viz["hd_map_viz"] --> hd_markers["/hd_map_markers"]

  lane_udp["Lane UDP, optional"] --> lane_fusion["lane_fusion_node"]
  lane_fusion --> lane_dev["/lane/center_deviation"]

  reference_path --> pure_pursuit["pure_pursuit_node"]
  ego_pose --> pure_pursuit
  lane_dev --> pure_pursuit
  behavior_state["/behavior_state"] --> pure_pursuit
  obstacle_distance["/obstacle_distance"] --> pure_pursuit
  pure_pursuit --> cmd_raw["/path_tracker/cmd_raw"]
  pure_pursuit --> path_error["/path_error"]
  pure_pursuit --> maneuver_status["/maneuver/status"]

  cmd_raw --> obstacle_reaction["obstacle_reaction_node"]
  detections_raw["/detections, if externally provided"] --> obstacle_reaction
  scan["/scan, if externally provided"] --> obstacle_reaction
  current_mode["/current_mode"] --> obstacle_reaction
  behavior_state --> obstacle_reaction
  obstacle_reaction --> cmd["/path_tracker/cmd"]
  obstacle_reaction --> obstacle_distance
  obstacle_reaction --> stop_active["/obstacle_stop_active"]
  obstacle_reaction --> nudge_possible["/maneuver/nudge_possible"]
  obstacle_reaction --> opposite_clear["/maneuver/opposite_clear"]
  cmd --> sil_vehicle

  jetson["jetson_telemetry_node"] --> jetson_system["/jetson/system"]
  jetson --> jetson_network["/jetson/network"]
  jetson --> jetson_hardware["/jetson/hardware"]

  adapter["perception_adapter_node<br/>idles without /detections"] --> detections_int["/perception/detections_int"]
  adapter --> latency["/perception/inference_latency_ms"]

  jetson_system --> behavior_fsm["behavior_fsm_node"]
  latency --> behavior_fsm
  scan --> behavior_fsm
  stop_active --> behavior_fsm
  nudge_possible --> behavior_fsm
  opposite_clear --> behavior_fsm
  maneuver_status --> behavior_fsm
  behavior_fsm --> current_mode
  behavior_fsm --> behavior_state
  behavior_fsm --> fail_event["/fail_safe_event"]

  jetson_system --> edge_optimizer["edge_optimizer_node"]
  latency --> edge_optimizer
  edge_optimizer --> model_mode["/model_mode"]

  ui["ui_command_node"] --> goal

  ego_pose --> can_uplink["can_uplink_node"]
  route_progress --> can_uplink
  path_error --> can_uplink
  behavior_state --> can_uplink
  fail_event --> can_uplink
  detections_int --> can_uplink
  latency --> can_uplink
  jetson_system --> can_uplink
  jetson_network --> can_uplink
  jetson_hardware --> can_uplink
  can_uplink --> virtual_can["virtual/off-vehicle CAN telemetry"]

  rear_udp["Rear UDP, optional"] --> rear_monitor["rear_monitor_node"]
  rear_monitor --> rear_event["/rear_event"]

  path_error --> kpi_logger["kpi_logger_node"]
  route_progress --> kpi_logger
  latency --> kpi_logger
  current_mode --> kpi_logger
  behavior_state --> kpi_logger
  model_mode --> kpi_logger
```

## 독립/보조 launch

```mermaid
flowchart TD
  sllidar_launch["sllidar_ros2/launch/sllidar_*_launch.py"] --> sllidar_node["sllidar_node"]
  sllidar_node --> scan["/scan"]

  lidar_cluster_launch["lidar_perception/lidar_clusterer.launch.py"] --> lidar_clusterer["lidar_clusterer_node"]
  scan --> lidar_clusterer
  lidar_clusterer --> lidar_obstacles["/lidar_obstacles"]
  lidar_clusterer --> lidar_markers["/lidar_obstacle_markers"]

  occupancy_launch["lidar_perception/occupancy_grid.launch.py"] --> occupancy["occupancy_grid_node"]
  scan --> occupancy
  occupancy --> occupancy_grid["/occupancy_grid"]

  odom_full["valeo_odom_bridge/full_bringup.launch.py"] --> can_odom["can_odom_bridge"]
  odom_full --> ubx_fix["ubx_fix_bridge"]
  odom_full --> gps_enu["gps_enu_bridge"]
  odom_full --> ekf_local["ekf_filter_node"]
  odom_full --> ekf_global["ekf_global_node"]
  can_odom --> wheel_odom["/wheel/odom"]
  can_odom --> imu["/imu/data"]
  ubx_fix --> fix["/fix"]
  fix --> gps_enu
  gps_enu --> gps_odom["/gps/odom"]

  can_launch["valeo_can_bridge/can_bridge.launch.py"] --> can_bridge["can_bridge_node"]
  can_launch --> datum["datum_node"]
  can_launch --> can_uplink["can_uplink_node"]
  can_launch --> pure_pursuit["pure_pursuit_node"]
  can_launch --> obstacle_reaction["obstacle_reaction_node"]
  pure_pursuit --> cmd_raw["/path_tracker/cmd_raw"]
  cmd_raw --> obstacle_reaction
  obstacle_reaction --> cmd["/path_tracker/cmd"]
  cmd --> can_bridge

  localization_launch["valeo_can_bridge/localization.launch.py"] --> ekf_single["ekf_filter_node"]

  full_sil["vehicle_control/full_sil.launch.py"] --> hd_path["hd_path_node"]
  full_sil --> hd_map_viz["hd_map_viz"]
  full_sil --> pp_full["pure_pursuit_node"]
  full_sil --> obs_full["obstacle_reaction_node"]
  full_sil --> sim_full["sil_vehicle_sim"]
  full_sil --> uplink_full["can_uplink_node"]

  sil_loop["vehicle_control/sil_loop.launch.py"] --> hd_path_loop["hd_path_node"]
  sil_loop --> pp_loop["pure_pursuit_node"]
  sil_loop --> obs_loop["obstacle_reaction_node"]
  sil_loop --> sim_loop["sil_vehicle_sim"]

  my_robot["my_sensors/robot_launch.py"] --> compass["compass_node"]
  my_robot --> heading["heading_node"]
  compass --> mag["mag_data"]
  mag --> heading
  heading --> heading_topic["heading"]

  my_total["my_sensors/total_launch.py"] --> compass2["compass_node"]
  my_total --> heading2["heading_node"]
  my_total --> ubx_gps["ubx_gps_node"]
  my_total --> monitor["monitor_node"]
  ubx_gps --> gps_fix["gps/fix"]
  heading2 --> heading_topic2["heading"]
  gps_fix --> monitor
  heading_topic2 --> monitor
```

## 메모

- `valeo_system/system.launch.py`가 현재 실차용 최상위 launch입니다.
- `valeo_system/system_sil.launch.py`가 하드웨어 없이 실행 가능한 최상위 SIL launch입니다.
- `valeo_odom_bridge/full_bringup.launch.py`는 자체 CAN odom 브리지를 띄우지만, 실차 통합 launch에서는 `valeo_can_bridge/can_bridge_node`를 사용하므로 중복 실행하지 않습니다.
- `hd_path_node`, `hd_map_viz`는 `hd_map_enabled` 설정이 true일 때만 마스터 launch에서 실행됩니다.
- `system_sil.launch.py`에는 실제 `sllidar_node`, `camera_node`, `yolo26_detector`, `ubx_fix_bridge`, EKF가 포함되지 않습니다.
