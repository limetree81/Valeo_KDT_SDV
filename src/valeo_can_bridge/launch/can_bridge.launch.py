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
        )
    ])
