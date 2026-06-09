# WIP / stub - SIL only, not hardware-verified, pending review
"""Launch the occupancy_grid node alone.

Assumes a /scan publisher already runs (the sllidar driver, or a bag replay):
    ros2 launch sllidar_ros2 sllidar_a3_launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="lidar_perception",
            executable="occupancy_grid_node",
            name="occupancy_grid",
            output="screen",
            parameters=[{
                # project-report.md §3.4.4 documented constants
                "resolution": 0.05,
                "l_occ": 0.85,
                "l_free": -0.40,
                "clip": 5.0,
                "size_m": 10.0,
                "scan_topic": "/scan",
                "grid_topic": "/occupancy_grid",
                # cross-scan accumulation valid only while static; see node
                # docstring. Set true for a single-scan snapshot when moving.
                "reset_each_scan": False,
            }],
        ),
    ])
