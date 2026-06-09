# WIP / stub - SIL only, not hardware-verified, pending review
"""occupancy_grid_node: /scan -> log-odds Bayesian occupancy grid -> /occupancy_grid.

Subscribes sensor_msgs/LaserScan on /scan, integrates each scan into a
persistent log-odds grid (occupied +0.85, free -0.40, clip [-5,+5], cell 5 cm)
using the hardware-free core in occupancy_grid.py, and publishes a
nav_msgs/OccupancyGrid.

Ownership / boundary
--------------------
Per docs/project-status.md the occupancy grid is owned by the perception team
(장현근·노경덕) and was listed "안됨" (no code). SIL scaffold at the documented
spec (project-report §3.4.4) for the owners to review and take over. Reuses the
scan->xy conversion from clustering.py (same package) -- no duplicated geometry.

Output type & topic
-------------------
Output type is the standard nav_msgs/OccupancyGrid (unambiguous, unlike
/lidar_obstacles). The plan does not fix a topic name; default /occupancy_grid.
The docs describe this feeding "Nav2 Costmap / 라이브 코스트맵(회피용)" -- whether
it should instead be wired as a Nav2 costmap layer input is a Nav2 integration
decision for 금경훈 (확인 필요).

Frame caveat (확인 필요)
------------------------
Log-odds accumulates across scans, valid only in a FIXED frame. This node
integrates in the LiDAR frame, so accumulation is correct only while the sensor
is STATIC. For a moving robot the grid must be integrated in a fixed frame
(odom/map TF from localization, 금경훈) -- deferred. Set `reset_each_scan:=true`
to fall back to a single-scan snapshot (no cross-scan accumulation) when moving.
"""

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

from lidar_perception import clustering
from lidar_perception.occupancy_grid import LogOddsGrid


class OccupancyGridNode(Node):
    def __init__(self):
        super().__init__("occupancy_grid")

        # --- log-odds constants: project-report.md §3.4.4 (do not invent). ---
        self.declare_parameter("resolution", 0.05)   # m, doc "셀(5cm)"
        self.declare_parameter("l_occ", 0.85)         # doc "점유 +0.85"
        self.declare_parameter("l_free", -0.40)       # doc "자유 -0.40"
        self.declare_parameter("clip", 5.0)           # doc "클리핑 [-5.0,+5.0]"

        # --- grid window: no doc value -> param. 10 m square around the sensor
        # is a local-costmap-sized window for a low-speed kids' car (확인 필요).
        self.declare_parameter("size_m", 10.0)

        # --- topics / frame ---
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("grid_topic", "/occupancy_grid")
        self.declare_parameter("frame_id", "laser")  # overridden by scan header

        # --- accumulation mode (see frame caveat in module docstring) ---
        self.declare_parameter("reset_each_scan", False)

        self.resolution = float(self.get_parameter("resolution").value)
        self.size_m = float(self.get_parameter("size_m").value)
        self.l_occ = float(self.get_parameter("l_occ").value)
        self.l_free = float(self.get_parameter("l_free").value)
        self.clip = float(self.get_parameter("clip").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.reset_each_scan = bool(self.get_parameter("reset_each_scan").value)

        scan_topic = self.get_parameter("scan_topic").value
        grid_topic = self.get_parameter("grid_topic").value

        self.grid = self._new_grid()

        self.pub = self.create_publisher(OccupancyGrid, grid_topic, 1)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)

        self.get_logger().info(
            "occupancy_grid up: %s -> %s, %.0fm @ %.0fcm, l_occ=%.2f l_free=%.2f "
            "clip=%.1f, reset_each_scan=%s"
            % (scan_topic, grid_topic, self.size_m, self.resolution * 100,
               self.l_occ, self.l_free, self.clip, self.reset_each_scan)
        )

    def _new_grid(self):
        return LogOddsGrid(self.size_m, self.resolution,
                           self.l_occ, self.l_free, self.clip)

    def _on_scan(self, msg):
        frame = msg.header.frame_id or self.frame_id
        if self.reset_each_scan:
            self.grid = self._new_grid()
        points = clustering.scan_to_xy(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max,
        )
        self.grid.integrate_scan(points)
        self.pub.publish(self._to_msg(frame, msg.header.stamp))

    def _to_msg(self, frame, stamp):
        g = OccupancyGrid()
        g.header.frame_id = frame
        g.header.stamp = stamp
        g.info.resolution = self.resolution
        g.info.width = self.grid.size_cells
        g.info.height = self.grid.size_cells
        g.info.origin.position.x = self.grid.origin_m
        g.info.origin.position.y = self.grid.origin_m
        g.info.origin.orientation.w = 1.0
        g.data = self.grid.to_occupancy().flatten().tolist()
        return g


def main(args=None):
    rclpy.init(args=args)
    node = OccupancyGridNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
