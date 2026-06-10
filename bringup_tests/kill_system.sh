#!/usr/bin/env bash
# 유틸 — 백그라운드로 띄운 시스템/테스트 노드를 모두 정리한다.
#   ros2 launch를 '&'로 띄우고 부모만 kill하면 자식 노드가 고아로 남는다.
#   라이브 테스트 후 ROS 그래프를 깨끗이 비울 때 쓴다.
echo "시스템/테스트 노드 정리..."
PIDS=$(ps -ef | grep -E \
  "lib/(valeo_can_bridge|hd_planning|vehicle_control|valeo_system|lidar_perception|sllidar_ros2|yolo_tracking|valeo_odom_bridge)/|robot_localization/ekf_node|static_transform_publisher|ros2 launch valeo_system" \
  | grep -v grep | awk '{print $2}')
n=0
for p in $PIDS; do kill "$p" 2>/dev/null && n=$((n+1)) || true; done
sleep 2
echo "$n개 프로세스에 종료 신호 전송."
left=$(ps -ef | grep -E "lib/(valeo_can_bridge|hd_planning|vehicle_control|valeo_system)/" | grep -v grep | wc -l)
echo "남은 관련 프로세스: $left (0이면 정리 완료)"
