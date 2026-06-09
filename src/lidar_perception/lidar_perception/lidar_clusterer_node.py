# WIP / stub - SIL only, not hardware-verified, pending review
"""lidar_clusterer_node: /scan -> DBSCAN obstacle clusters -> /lidar_obstacles.

Subscribes sensor_msgs/LaserScan on /scan (the sllidar driver's output, frame
"laser"), clusters the 2-D points with DBSCAN(eps=0.3, min_samples=5) using the
hardware-free core in clustering.py, and publishes one CUBE marker per cluster
on /lidar_obstacles.

Ownership / boundary
--------------------
Per docs/project-status.md this node is owned by the perception team
(장현근·노경덕) and was listed "안됨" (no code). This is a SIL scaffold built at
the documented interface (architecture.md: lidar_clusterer | /lidar_obstacles |
/scan) for the owners to review and take over -- the cluster geometry is not
invented (DBSCAN constants are from project-report §3.4.2).

OPEN INTERFACE DECISION (확인 필요)
-----------------------------------
The plan names the topic /lidar_obstacles and the per-obstacle output ("중심
(x,y) + 바운딩 박스") but does NOT fix a ROS message type. This scaffold uses
visualization_msgs/MarkerArray (CUBE per cluster: pose = centroid, scale = bbox)
because it carries exactly center+bbox and is RViz-viewable with no custom msg
package. The downstream consumer is the Nav2 controller / live costmap
(architecture.md), which would more naturally want PointCloud2 or a costmap
layer input -- so the final wire format must be confirmed with the perception
team and 금경훈 (Nav2) before any hardware/integration run. Until then the node
publishes MarkerArray only.
"""

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

from lidar_perception import clustering


class LidarClustererNode(Node):
    def __init__(self):
        super().__init__("lidar_clusterer")

        # --- DBSCAN constants: project-report.md §3.4.2 (do not invent). ---
        self.declare_parameter("eps", 0.3)          # m, doc value
        self.declare_parameter("min_samples", 5)    # doc value

        # --- topics / frame ---
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("obstacles_topic", "/lidar_obstacles")
        # Markers inherit the scan's own frame; default matches the sllidar
        # launch default (frame_id "laser"). Overridden at runtime by the
        # incoming LaserScan header when present.
        self.declare_parameter("frame_id", "laser")

        # --- marker rendering ---
        # No doc value for marker z-thickness/lifetime -> params. 0.3 m height
        # is just a visible box for a ground obstacle; lifetime clears stale
        # markers between scans.
        self.declare_parameter("marker_height_m", 0.3)
        self.declare_parameter("marker_lifetime_s", 0.2)

        self.eps = float(self.get_parameter("eps").value)
        self.min_samples = int(self.get_parameter("min_samples").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.marker_height_m = float(self.get_parameter("marker_height_m").value)
        self.marker_lifetime_s = float(self.get_parameter("marker_lifetime_s").value)

        scan_topic = self.get_parameter("scan_topic").value
        obstacles_topic = self.get_parameter("obstacles_topic").value

        self.pub = self.create_publisher(MarkerArray, obstacles_topic, 10)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)

        self.get_logger().info(
            "lidar_clusterer up: %s -> %s, DBSCAN(eps=%.2f, min_samples=%d)"
            % (scan_topic, obstacles_topic, self.eps, self.min_samples)
        )

    def _on_scan(self, msg):
        frame = msg.header.frame_id or self.frame_id
        points = clustering.scan_to_xy(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max,
        )
        clusters = clustering.cluster_points(points, self.eps, self.min_samples)
        self.pub.publish(self._to_markers(clusters, frame, msg.header.stamp))

    def _to_markers(self, clusters, frame, stamp):
        arr = MarkerArray()

        # A DELETEALL first so a scan with fewer obstacles clears old markers.
        clear = Marker()
        clear.header.frame_id = frame
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        lifetime = rclpy.duration.Duration(seconds=self.marker_lifetime_s).to_msg()
        for i, c in enumerate(clusters):
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = stamp
            m.ns = "lidar_obstacles"
            m.id = i
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = c.cx
            m.pose.position.y = c.cy
            m.pose.position.z = self.marker_height_m / 2.0
            m.pose.orientation.w = 1.0
            # Bbox extents; floor at 5 cm (the docs occupancy cell, §3.4.4) so a
            # tight cluster still renders a visible box.
            m.scale.x = max(c.width, 0.05)
            m.scale.y = max(c.height, 0.05)
            m.scale.z = self.marker_height_m
            m.color.r = 1.0
            m.color.g = 0.2
            m.color.b = 0.0
            m.color.a = 0.6
            m.lifetime = lifetime
            arr.markers.append(m)

        return arr


def main(args=None):
    rclpy.init(args=args)
    node = LidarClustererNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
