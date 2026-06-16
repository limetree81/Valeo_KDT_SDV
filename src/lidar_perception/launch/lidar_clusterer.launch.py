# WIP / stub - SIL only, not hardware-verified, pending review
"""Launch the lidar_clusterer node alone.

Assumes a /scan publisher already runs (the sllidar driver, or a bag replay).
Run the driver separately, e.g.:
    ros2 launch sllidar_ros2 sllidar_a3_launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="lidar_perception",
            executable="lidar_clusterer_node",
            name="lidar_clusterer",
            output="screen",
            parameters=[{
                # project-report.md §3.4.2 documented constants
                "eps": 0.3,
                "min_samples": 5,
                "scan_topic": "/scan",
                "obstacles_topic": "/lidar_obstacles",          # PointCloud2 (costmap)
                "markers_topic": "/lidar_obstacle_markers",      # MarkerArray (RViz)
            }],
        ),
    ])
