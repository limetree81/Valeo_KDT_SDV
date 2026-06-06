import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 경로 설정
    slam_config = os.path.expanduser('~/ros2_ws/src/test_slam_toolbox/config/mapper_params_online_async.yaml')
    filter_config = os.path.expanduser('~/ros2_ws/src/test_slam_toolbox/config/laser_filter_config.yaml')

    return LaunchDescription([
        # 1. 레이저 필터 노드 (라이다 데이터를 받아서 필터링 후 /scan_filtered 토픽으로 뱉음)
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            parameters=[filter_config],
            remappings=[
                ('scan', '/scan'),                   # 입력: 진짜 라이다 토픽
                ('scan_filtered', '/scan_filtered')  # 출력: 깨끗해진 토픽
            ]
        ),
        # 2. SLAM Toolbox 노드
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config]
        )
    ])
