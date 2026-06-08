# WIP / stub - SIL only, not hardware-verified, pending review
"""hd_path_node: publish a lane-centerline reference path from the HD map.

Reads HD centerlines (ENU metres) from maps/testarea_all_enu.json, builds a
route polyline (explicit route_link_ids, or a best-effort fallback chain when
none are given), then on each tick projects the current ego pose and the goal
onto that polyline and publishes the slice between them as a nav_msgs/Path on
/reference_path. Progress along the route is published as a Float32 on
/route_progress.

This is a Tier-3 SIL stub (docs/04_navigation-pivot.md): hardware-free, acts
only when an ego pose actually arrives. The geometry lives in path_geometry.py
and is unit-tested without ROS.
"""

import os

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float32

from hd_planning import path_geometry as geom
from hd_planning.hd_map_io import load_hd_map

# Default HD map location. The file lives outside the workspace (~/maps), so this
# is only a convenience default; set the `map_path` param to override.
DEFAULT_MAP_PATH = os.path.expanduser("~/maps/testarea_all_enu.json")


def yaw_to_quat_zw(yaw):
    """Planar yaw (rad) -> (z, w) of a unit quaternion (x=y=0)."""
    import math
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class HdPathNode(Node):
    def __init__(self):
        super().__init__("hd_path_node")

        # --- parameters (defaults below; values not grounded in docs are noted) ---
        self.declare_parameter("map_path", DEFAULT_MAP_PATH)
        # Constant offset that moves the MAP into the POSE frame, in ENU metres.
        # The HD file's enu_origin_wgs84 is a storage anchor only; the runtime
        # localization datum (first GPS fix, docs/01_conventions.md) is chosen
        # independently. Once the datum is fixed, set this to
        # (enu_origin_wgs84 - datum) expressed in ENU metres; 0 means both share
        # the same origin. Default [0, 0] = identity (no doc value to assume).
        self.declare_parameter("map_offset_xy", [0.0, 0.0])
        # Ordered centerline ids to concatenate into the route. Empty -> fallback
        # chaining (best-effort, no topology in the HD file). Default empty.
        # WIP / stub - SIL only, not hardware-verified.
        # Bug: an empty-list default makes Humble infer PARAMETER_BYTE_ARRAY, so
        # passing route_link_ids:=[<ints>] crashes on a type mismatch at declare.
        # An explicit ParameterDescriptor(type=INTEGER_ARRAY) does NOT fix it here:
        # rclpy re-infers the type from the empty-list value and overrides the
        # descriptor type back to BYTE_ARRAY (verified on this box, Humble). The
        # working fix that keeps the empty default while accepting an INTEGER_ARRAY
        # override is dynamic_typing.
        self.declare_parameter(
            "route_link_ids", [],
            ParameterDescriptor(dynamic_typing=True),
        )
        # Endpoint-proximity threshold (m) for fallback chaining. No doc value;
        # 1.0 m is a loose default for "these two centerlines meet" given the HD
        # link vertices are coarse. Param so it can be tuned per area.
        self.declare_parameter("chain_gap_threshold", 1.0)
        # Reference-path resampling step (m). No doc value; 0.2 m is finer than
        # the low-speed Pure Pursuit look-ahead of 0.4-0.7 m
        # (docs/modules/ros2-nav-slam.md), so the follower always has dense
        # samples to interpolate. Param so it can be tuned.
        self.declare_parameter("resample_spacing", 0.2)
        self.declare_parameter("ego_pose_topic", "/ego_pose")
        # Output frame. REP-105 "map" (docs/01_conventions.md); /goal_pose from
        # ui_command_node is already published in this frame.
        self.declare_parameter("frame_id", "map")
        # Publish rate (Hz). 10 Hz matches the 100 ms 0x10D Ego_Pose / 0x104
        # Route_Status cadence (docs/02_can-interface.md).
        self.declare_parameter("publish_rate_hz", 10.0)

        self.map_path = self.get_parameter("map_path").value
        off = list(self.get_parameter("map_offset_xy").value)
        self.map_offset_xy = (float(off[0]), float(off[1])) if len(off) >= 2 else (0.0, 0.0)
        self.route_link_ids = [int(i) for i in self.get_parameter("route_link_ids").value]
        self.chain_gap_threshold = float(self.get_parameter("chain_gap_threshold").value)
        self.resample_spacing = float(self.get_parameter("resample_spacing").value)
        self.ego_pose_topic = self.get_parameter("ego_pose_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)

        # --- load HD map and apply the map->pose offset once ---
        hd = load_hd_map(self.map_path)
        dx, dy = self.map_offset_xy
        self.centerlines = {
            cid: geom.apply_offset(pts, dx, dy) for cid, pts in hd["centerlines"].items()
        }
        # Log the file's stored frame/origin for verification (datum cross-check).
        self.get_logger().info(
            "HD map loaded: %d centerlines, frame=%r, enu_origin_wgs84=%r"
            % (len(self.centerlines), hd["frame"], hd["enu_origin_wgs84"])
        )
        self.get_logger().info(
            "map_offset_xy=%r applied (map -> pose frame). 0,0 means shared origin."
            % (self.map_offset_xy,)
        )

        # --- runtime state ---
        self.ego_xy = None
        self.goal_xy = None
        self.route = None  # cached resampled route polyline (pose frame)

        if self.route_link_ids:
            self._build_route_from_ids()  # static; independent of ego/goal

        # --- pub/sub ---
        self.path_pub = self.create_publisher(Path, "/reference_path", 10)
        self.progress_pub = self.create_publisher(Float32, "/route_progress", 10)
        self.create_subscription(PoseStamped, self.ego_pose_topic, self._on_ego, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal, 10)

        period = 1.0 / self.publish_rate_hz if self.publish_rate_hz > 0 else 0.1
        self.create_timer(period, self._tick)

    # ----- route construction -----
    def _build_route_from_ids(self):
        try:
            raw = geom.chain_by_ids(self.centerlines, self.route_link_ids)
        except KeyError as exc:
            self.get_logger().error("route_link_ids invalid: %s" % exc)
            self.route = None
            return
        self.route = geom.resample_polyline(raw, self.resample_spacing)
        self.get_logger().info(
            "route from %d route_link_ids: %d vertices, length %.1f m"
            % (len(self.route_link_ids), len(self.route), geom.polyline_length(self.route))
        )

    def _build_route_fallback(self):
        if self.ego_xy is None or self.goal_xy is None:
            return
        raw = geom.chain_fallback(
            self.centerlines, self.ego_xy, self.goal_xy, self.chain_gap_threshold
        )
        if len(raw) < 2:
            self.get_logger().warn("fallback chaining produced no usable route")
            self.route = None
            return
        self.route = geom.resample_polyline(raw, self.resample_spacing)
        self.get_logger().warn(
            "fallback route (best-effort, no HD topology): %d vertices, length %.1f m"
            % (len(self.route), geom.polyline_length(self.route))
        )

    # ----- callbacks -----
    def _on_ego(self, msg):
        self.ego_xy = (msg.pose.position.x, msg.pose.position.y)

    def _on_goal(self, msg):
        self.goal_xy = (msg.pose.position.x, msg.pose.position.y)
        if not self.route_link_ids:
            self.route = None  # rebuild fallback against the new goal

    # ----- main loop -----
    def _tick(self):
        if self.ego_xy is None:
            return  # no ego pose publisher yet -> stay idle
        if self.route is None and not self.route_link_ids:
            self._build_route_fallback()
        if self.route is None or len(self.route) < 2:
            return

        ego_proj = geom.project_point(self.route, self.ego_xy[0], self.ego_xy[1])
        s_ego = ego_proj["arclen"]

        prog = Float32()
        prog.data = float(s_ego)
        self.progress_pub.publish(prog)

        if self.goal_xy is not None:
            s_goal = geom.project_point(self.route, self.goal_xy[0], self.goal_xy[1])["arclen"]
        else:
            s_goal = geom.polyline_length(self.route)  # to the route end

        sliced = geom.slice_polyline(self.route, s_ego, s_goal)
        self.path_pub.publish(self._to_path(sliced))

    def _to_path(self, points):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.frame_id
        for i, (x, y) in enumerate(points):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            z, w = yaw_to_quat_zw(geom.heading_at(points, i))
            ps.pose.orientation.z = z
            ps.pose.orientation.w = w
            path.poses.append(ps)
        return path


def main(args=None):
    rclpy.init(args=args)
    node = HdPathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
