# WIP / stub - SIL only, not hardware-verified, pending review
"""lidar_clusterer_node: /scan -> DBSCAN obstacle clusters -> two outputs.

Subscribes sensor_msgs/LaserScan on /scan (the sllidar driver's output, frame
"laser"), clusters the 2-D points with DBSCAN(eps=0.3, min_samples=5) using the
hardware-free core in clustering.py, and publishes:

  /lidar_obstacles         sensor_msgs/PointCloud2       (for the Nav2 costmap)
  /lidar_obstacle_markers  visualization_msgs/MarkerArray (for RViz / debug)

Ownership / boundary
--------------------
Per docs/project-status.md this node is owned by the perception team
(장현근·노경덕) and was listed "안됨" (no code). This is a SIL scaffold built at
the documented interface (architecture.md: lidar_clusterer | /lidar_obstacles |
/scan) for the owners to review and take over -- the cluster geometry is not
invented (DBSCAN constants are from project-report §3.4.2).

OUTPUT FORMATS (확인 필요 — 토픽명/타입 협의 결과)
------------------------------------------------
The plan names the topic /lidar_obstacles and the per-obstacle output ("중심
(x,y) + 바운딩 박스") but does NOT fix a ROS message type. The downstream Nav2
controller / live costmap (architecture.md) wants PointCloud2 (its obstacle
layer marks/clears cells from PointCloud2/LaserScan, not MarkerArray), while a
human debugger wants the discrete centroid+bbox view. So the node publishes
BOTH:
  - /lidar_obstacles = PointCloud2 of the clusters' member points (DBSCAN
    inliers, i.e. /scan with noise removed) -> costmap. z=0 (2-D LiDAR).
  - /lidar_obstacle_markers = MarkerArray, one CUBE per cluster (pose=centroid,
    scale=bbox) -> RViz.
Topic names confirmed with 송승민/팀; final costmap wiring still to be set with
금경훈 (Nav2) before any hardware/integration run.
"""

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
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
        # PointCloud2 (cluster member points) for the costmap.
        self.declare_parameter("obstacles_topic", "/lidar_obstacles")
        # MarkerArray (centroid + bbox per cluster) for RViz / debug.
        self.declare_parameter("markers_topic", "/lidar_obstacle_markers")
        # Outputs inherit the scan's own frame; default matches the sllidar
        # launch default (frame_id "laser"). Overridden at runtime by the
        # incoming LaserScan header when present.
        self.declare_parameter("frame_id", "laser")

        # --- marker rendering ---
        # No doc value for marker z-thickness/lifetime -> params. 0.3 m height
        # is just a visible box for a ground obstacle; lifetime clears stale
        # markers between scans.
        self.declare_parameter("marker_height_m", 0.3)
        self.declare_parameter("marker_lifetime_s", 0.2)
        # Vehicle self-mask in the LiDAR frame: rear returns are irrelevant for
        # forward obstacle stop, and the near centre rectangle is the car body.
        self.declare_parameter("self_mask_front_m", 0.5)
        self.declare_parameter("self_mask_half_width_m", 0.25)
        self.declare_parameter("drop_rear_points", True)

        self.eps = float(self.get_parameter("eps").value)
        self.min_samples = int(self.get_parameter("min_samples").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.marker_height_m = float(self.get_parameter("marker_height_m").value)
        self.marker_lifetime_s = float(self.get_parameter("marker_lifetime_s").value)
        self.self_mask_front_m = float(self.get_parameter("self_mask_front_m").value)
        self.self_mask_half_width_m = float(
            self.get_parameter("self_mask_half_width_m").value)
        self.drop_rear_points = bool(self.get_parameter("drop_rear_points").value)

        scan_topic = self.get_parameter("scan_topic").value
        obstacles_topic = self.get_parameter("obstacles_topic").value
        markers_topic = self.get_parameter("markers_topic").value

        self.cloud_pub = self.create_publisher(PointCloud2, obstacles_topic, 10)
        self.markers_pub = self.create_publisher(MarkerArray, markers_topic, 10)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)

        self.get_logger().info(
            "lidar_clusterer up: %s -> %s (PointCloud2) + %s (MarkerArray), "
            "DBSCAN(eps=%.2f, min_samples=%d), self_mask front=%.2fm half=%.2fm "
            "drop_rear=%s"
            % (scan_topic, obstacles_topic, markers_topic,
               self.eps, self.min_samples, self.self_mask_front_m,
               self.self_mask_half_width_m, self.drop_rear_points)
        )

    def _on_scan(self, msg):
        frame = msg.header.frame_id or self.frame_id
        points = clustering.scan_to_xy(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max,
        )
        points = clustering.filter_self_points(
            points, self.self_mask_front_m, self.self_mask_half_width_m,
            self.drop_rear_points)
        clusters = clustering.cluster_points(points, self.eps, self.min_samples)
        self.cloud_pub.publish(self._to_pointcloud(clusters, frame, msg.header.stamp))
        self.markers_pub.publish(self._to_markers(clusters, frame, msg.header.stamp))

    def _to_pointcloud(self, clusters, frame, stamp):
        # Member points of every cluster (DBSCAN inliers = /scan minus noise),
        # as xyz with z=0 since the LiDAR is 2-D. Feeds the costmap obstacle
        # layer. Empty clusters -> empty cloud (clears nothing on its own).
        header = Header()
        header.frame_id = frame
        header.stamp = stamp
        pts = [(float(x), float(y), 0.0)
               for c in clusters for (x, y) in c.points]
        return point_cloud2.create_cloud_xyz32(header, pts)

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
