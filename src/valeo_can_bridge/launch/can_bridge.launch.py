# ⚠️ DEPRECATED — 권위 런치 아님. 정본은 valeo_system/launch/system.launch.py.
# 제어 서브셋만 띄우는 부분 런치다. 전체 시스템 기동에는 쓰지 말 것
# (정본과 동시 실행 시 노드 중복). CAN 브릿지 단독 검증 용도로만 사용.
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    pkg_share = Path(get_package_share_directory("valeo_can_bridge"))
    params = pkg_share / "config" / "vehicle_params.yaml"

    return LaunchDescription([
        Node(
            package="valeo_can_bridge",
            executable="can_bridge_node",
            name="can_bridge_node",
            output="screen",
            parameters=[str(params)],
        ),
        Node(
            package="valeo_can_bridge",
            executable="datum_node",
            name="datum_node",
            output="screen",
        ),
        Node(
            package="valeo_can_bridge",
            executable="can_uplink_node",
            name="can_uplink_node",
            output="screen",
        ),
        # Pipeline: pure_pursuit_node -> /path_tracker/cmd_raw
        #           -> obstacle_reaction_node -> /path_tracker/cmd -> can_bridge_node
        # (pure_pursuit_node publishes /path_tracker/cmd_raw natively; no remap needed)
        Node(
            package="vehicle_control",
            executable="pure_pursuit_node",
            name="pure_pursuit_node",
            output="screen",
            parameters=[{
                "ego_pose_topic": "/odometry/global",
                "wheelbase_m": 0.583,
            }],
        ),
        Node(
            package="valeo_can_bridge",
            executable="obstacle_reaction_node",
            name="obstacle_reaction_node",
            output="screen",
        ),
    ])
