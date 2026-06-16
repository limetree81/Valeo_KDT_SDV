# WIP / stub - SIL only, not hardware-verified, pending review
"""hd_map_viz_node: publish the whole HD map as RViz markers (background layer).

Reads every centerline from maps/testarea_all_enu.json with the SAME parser
hd_path_node uses (hd_map_io.load_hd_map + path_geometry.apply_offset) and the
SAME map_offset_xy, so the drawn map lands in the same runtime (pose) frame as
/reference_path and /ego_pose. Each centerline becomes one LINE_STRIP marker on
/hd_map_markers; the array is re-published periodically so a late-joining RViz
still receives it. Optionally draws HD nodes as small spheres.

This is a visualization-only Tier-3 SIL helper (docs/04_navigation-pivot.md):
it never touches the route/ego topics, only paints a static backdrop.
"""

import os

import rclpy
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from hd_planning import path_geometry as geom
from hd_planning.hd_map_io import load_hd_map

# Same default as hd_path_node: the HD file lives outside the workspace (~/maps).
DEFAULT_MAP_PATH = os.path.expanduser("~/maps/testarea_all_enu.json")


class HdMapVizNode(Node):
    def __init__(self):
        super().__init__("hd_map_viz_node")

        # --- parameters (meaning/defaults mirror hd_path_node where shared) ---
        self.declare_parameter("map_path", DEFAULT_MAP_PATH)
        # MUST match the value passed to hd_path_node, or the map and the
        # route/ego drift apart. See hd_path_node for the full rationale.
        self.declare_parameter("map_offset_xy", [0.0, 0.0])
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("line_width", 0.05)
        self.declare_parameter("publish_rate_hz", 1.0)
        self.declare_parameter("draw_nodes", False)

        self.map_path = self.get_parameter("map_path").value
        off = list(self.get_parameter("map_offset_xy").value)
        self.map_offset_xy = (float(off[0]), float(off[1])) if len(off) >= 2 else (0.0, 0.0)
        self.frame_id = self.get_parameter("frame_id").value
        self.line_width = float(self.get_parameter("line_width").value)
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.draw_nodes = bool(self.get_parameter("draw_nodes").value)

        # --- load HD map and apply the map->pose offset once (same as hd_path_node) ---
        hd = load_hd_map(self.map_path)
        dx, dy = self.map_offset_xy
        self.centerlines = {
            cid: geom.apply_offset(pts, dx, dy) for cid, pts in hd["centerlines"].items()
        }
        self.nodes = {
            nid: (x + dx, y + dy) for nid, (x, y) in hd["nodes"].items()
        }

        self.markers = self._build_markers()

        # --- log so the operator can eyeball that this overlaps /reference_path ---
        self.get_logger().info("loaded %d centerlines from %s" % (len(self.centerlines), self.map_path))
        self.get_logger().info("map_offset_xy=%r applied to every vertex" % (self.map_offset_xy,))
        self._log_extent()

        # Reliable QoS (rclpy default depth=10) matches RViz's default subscription.
        self.marker_pub = self.create_publisher(MarkerArray, "/hd_map_markers", 10)

        period = 1.0 / self.publish_rate_hz if self.publish_rate_hz > 0 else 1.0
        self.create_timer(period, self._tick)

    # ----- marker construction (built once; coords are static) -----
    def _build_markers(self):
        arr = MarkerArray()
        grey = ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.8)
        forever = Duration(sec=0, nanosec=0)  # lifetime 0 = permanent

        mid = 0
        for pts in self.centerlines.values():
            m = Marker()
            m.header.frame_id = self.frame_id
            m.ns = "hd_centerline"
            m.id = mid
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = self.line_width
            m.color = grey
            m.pose.orientation.w = 1.0
            m.lifetime = forever
            m.points = [Point(x=float(x), y=float(y), z=0.0) for (x, y) in pts]
            arr.markers.append(m)
            mid += 1

        if self.draw_nodes:
            node_color = ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.8)
            for (x, y) in self.nodes.values():
                m = Marker()
                m.header.frame_id = self.frame_id
                m.ns = "hd_node"
                m.id = mid
                m.type = Marker.SPHERE
                m.action = Marker.ADD
                s = max(self.line_width * 2.0, 0.1)
                m.scale.x = m.scale.y = m.scale.z = s
                m.color = node_color
                m.pose.orientation.w = 1.0
                m.pose.position.x = float(x)
                m.pose.position.y = float(y)
                m.lifetime = forever
                arr.markers.append(m)
                mid += 1

        return arr

    def _log_extent(self):
        xs = [x for pts in self.centerlines.values() for (x, _) in pts]
        ys = [y for pts in self.centerlines.values() for (_, y) in pts]
        if not xs:
            self.get_logger().warn("no centerline vertices to bound")
            return
        self.get_logger().info(
            "marker extent: East[%.2f, %.2f] North[%.2f, %.2f] (pose frame)"
            % (min(xs), max(xs), min(ys), max(ys))
        )

    # ----- republish loop -----
    def _tick(self):
        # Refresh stamps so RViz never times the markers out, then re-send.
        now = self.get_clock().now().to_msg()
        for m in self.markers.markers:
            m.header.stamp = now
        self.marker_pub.publish(self.markers)


def main(args=None):
    rclpy.init(args=args)
    node = HdMapVizNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
