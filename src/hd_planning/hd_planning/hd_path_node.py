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

import json
import os

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float32

from hd_planning import path_geometry as geom
from hd_planning import route_graph as rg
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
        # frame origin is the FIXED system datum (QGIS point in the demo area,
        # docs/decisions/2026-06-10_datum-fixed.md), so this offset is
        # -(datum in HD/json ENU coords). 정본은 ~/ros2_ws/config/common.yaml
        # map_offset_xy — 현재 정본은 common.yaml(런치가 주입). 이 기본값은 파라미터
        # 미주입 시의 폴백이라 정본과 동기 유지한다(datum 바뀌면 오프라인 재계산).
        self.declare_parameter("map_offset_xy", [-659.0465, -189.6926])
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
        # 임의 목적지 라우팅(opt-in). True면 route_link_ids 정적 경로 대신, 목적지가
        # 올 때 ego->goal을 링크 그래프 탐색으로 경로 생성(route_graph). 데모 기본은
        # False(기존 정적 회랑 유지). route_link_ids가 지정되면 그쪽이 우선.
        self.declare_parameter("dynamic_routing", False)
        # 라우팅 그래프로 쓸 링크 레이어(연결성 있는 망 하나로 통일). HD 파일의
        # 2018 a3_link는 조각나 라우팅 불가 — 2023 a2_link가 연결망(분석 2026-06-16).
        self.declare_parameter("routable_layers", ["SEC01_2023_a2_link"])
        # 링크 끝점을 한 교차점으로 묶는 격자 임계(m). 토폴로지 사이드카가 없을 때만
        # 쓰는 지오메트리 폴백용(무방향).
        self.declare_parameter("route_eps_m", 1.0)
        # 방향성 라우팅용 토폴로지 사이드카(NGII a2_link DBF에서 오프라인 추출,
        # id -> [fromnodeid, tonodeid]). 있으면 유향(역주행 차단), 없으면 무방향 폴백.
        # 빈 문자열이면 map_path와 같은 폴더의 route_topology_2023.json을 찾는다.
        self.declare_parameter("route_topology_path", "")
        # 차로변경 간선 추가 비용(m). 불필요한 차선 변경 억제용. 회전(노드 연속)은
        # through 간선이라 패널티 없음. 데모 구간(짧은 회랑+소수 회전)에 맞춘 값.
        self.declare_parameter("lane_change_penalty_m", 8.0)

        self.map_path = self.get_parameter("map_path").value
        off = list(self.get_parameter("map_offset_xy").value)
        self.map_offset_xy = (float(off[0]), float(off[1])) if len(off) >= 2 else (0.0, 0.0)
        self.route_link_ids = [int(i) for i in self.get_parameter("route_link_ids").value]
        self.chain_gap_threshold = float(self.get_parameter("chain_gap_threshold").value)
        self.resample_spacing = float(self.get_parameter("resample_spacing").value)
        self.ego_pose_topic = self.get_parameter("ego_pose_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.dynamic_routing = bool(self.get_parameter("dynamic_routing").value)
        self.routable_layers = set(self.get_parameter("routable_layers").value)
        self.route_eps_m = float(self.get_parameter("route_eps_m").value)
        self.route_topology_path = self.get_parameter("route_topology_path").value
        self.lane_change_penalty_m = float(self.get_parameter("lane_change_penalty_m").value)

        # --- load HD map and apply the map->pose offset once ---
        hd = load_hd_map(self.map_path)
        dx, dy = self.map_offset_xy
        self.centerlines = {
            cid: geom.apply_offset(pts, dx, dy) for cid, pts in hd["centerlines"].items()
        }
        # Links eligible for graph routing: one consistent, connected layer set.
        layers = hd.get("layers", {})
        self.routable_links = {
            cid: pts for cid, pts in self.centerlines.items()
            if layers.get(cid) in self.routable_layers
        }
        # Directed topology (id -> (fromnode, tonode)) + lane-change adjacency for
        # one-way-correct routing. None -> route_graph falls back to the
        # geometry-only undirected graph. Populated by _load_route_topology().
        self.route_topology = None
        self.route_lane_adjacency = None
        if self.dynamic_routing:
            self._load_route_topology()
        # Log the file's stored frame/origin for verification (datum cross-check).
        self.get_logger().info(
            "HD map loaded: %d centerlines, frame=%r, enu_origin_wgs84=%r"
            % (len(self.centerlines), hd["frame"], hd["enu_origin_wgs84"])
        )
        self.get_logger().info(
            "map_offset_xy=%r applied (map -> pose frame). 0,0 means shared origin."
            % (self.map_offset_xy,)
        )
        if self.dynamic_routing:
            mode = "DIRECTED" if self.route_topology else "UNDIRECTED (geometry fallback)"
            self.get_logger().info(
                "dynamic_routing ON: %d routable links from layers=%r, graph=%s"
                % (len(self.routable_links), sorted(self.routable_layers), mode)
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

    def _load_route_topology(self):
        """Populate self.route_topology / self.route_lane_adjacency from the sidecar.

        Leaves them None (and logs) when the file is missing or unreadable, so
        routing degrades to the geometry-only undirected graph rather than failing.
        """
        path = self.route_topology_path
        if not path:
            path = os.path.join(os.path.dirname(self.map_path), "route_topology_2023.json")
        path = os.path.expanduser(path)
        if not os.path.exists(path):
            self.get_logger().warn(
                "route topology not found (%s) -> undirected geometry fallback" % path
            )
            return
        try:
            with open(path) as f:
                data = json.load(f)
            topo = {lid: tuple(ft) for lid, ft in data.get("topology", {}).items()}
            lanes = {lid: list(ns) for lid, ns in data.get("lane_links", {}).items()}
        except (OSError, ValueError) as exc:
            self.get_logger().warn("route topology unreadable (%s): %s" % (path, exc))
            return
        if not topo:
            return
        self.route_topology = topo
        self.route_lane_adjacency = lanes or None
        self.get_logger().info(
            "route topology loaded: %d directed links, %d with lane-change edges"
            % (len(topo), len(lanes))
        )

    def _build_route_dynamic(self):
        """임의 목적지: ego->goal을 링크 그래프 탐색으로 경로 생성(route_graph)."""
        if self.ego_xy is None or self.goal_xy is None:
            return
        if not self.routable_links:
            self.get_logger().warn(
                "dynamic_routing on but no routable links (routable_layers=%r)"
                % (sorted(self.routable_layers),)
            )
            self.route = None
            return
        try:
            ids = rg.route_link_ids(
                self.routable_links, self.ego_xy, self.goal_xy,
                self.route_eps_m, topology=self.route_topology,
                lane_adjacency=self.route_lane_adjacency,
                lane_penalty=self.lane_change_penalty_m,
            )
            raw = geom.chain_by_ids(self.routable_links, ids)
        except (ValueError, KeyError) as exc:
            self.get_logger().warn("dynamic route failed: %s" % exc)
            self.route = None
            return
        self.route = geom.resample_polyline(raw, self.resample_spacing)
        self.get_logger().info(
            "dynamic route: %d links, %d vertices, length %.1f m"
            % (len(ids), len(self.route), geom.polyline_length(self.route))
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
            self.route = None  # rebuild (dynamic routing / fallback) against the new goal

    # ----- main loop -----
    def _tick(self):
        if self.ego_xy is None:
            return  # no ego pose publisher yet -> stay idle
        if self.route is None and not self.route_link_ids:
            if self.dynamic_routing:
                self._build_route_dynamic()
            else:
                self._build_route_fallback()
        if self.route is None or len(self.route) < 2:
            return

        ego_proj = geom.project_point(self.route, self.ego_xy[0], self.ego_xy[1])
        s_ego = ego_proj["arclen"]

        prog = Float32()
        prog.data = float(s_ego)
        self.progress_pub.publish(prog)

        # 목적지 미설정이면 주행 경로를 발행하지 않는다(정지 대기).
        #   목적지(/goal_pose)가 출발 트리거다 — 런치만으로 자동 주행하지 않게 게이팅.
        #   route_progress는 모니터링용이라 위에서 계속 발행한다.
        if self.goal_xy is None:
            return

        # 목표 station은 ego 앞쪽(s_ego 기준)에서만 투영한다. 전역 최근접으로 잡으면
        # 멀티링크/루프/평행차선 경로에서 목표가 ego '뒤' 사본에 락온해 경로가
        # 뒤집히거나 0길이가 될 수 있다(라우트가 멀티링크로 진화 → 실위험). 직선/단일
        # 링크에선 결과가 전역 투영과 동일하다.
        s_goal = self._project_goal_forward(self.goal_xy[0], self.goal_xy[1],
                                            s_min=s_ego - 2.0)

        sliced = geom.slice_polyline(self.route, s_ego, s_goal)
        self.path_pub.publish(self._to_path(sliced))

    def _project_goal_forward(self, px, py, s_min):
        """목표점을 route station >= s_min 구간에서만 최근접 투영한 arclen 반환.
        전역 최근접(geom.project_point)이 ego 뒤쪽 사본에 락온하는 것을 막는다.
        앞쪽 후보가 없으면 전역 투영으로 폴백한다(목표가 ego 뒤일 때)."""
        pts = self.route
        s = geom.cumulative_arclen(pts)
        best_d = None
        best_s = None
        for i in range(len(pts) - 1):
            if s[i + 1] < s_min:        # 세그먼트 전체가 s_min 뒤 -> 건너뜀
                continue
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            t = 0.0 if seg2 == 0.0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg2))
            cx, cy = ax + t * dx, ay + t * dy
            d = ((px - cx) ** 2 + (py - cy) ** 2) ** 0.5
            if best_d is None or d < best_d:
                best_d = d
                best_s = s[i] + t * (seg2 ** 0.5)
        if best_s is None:
            return geom.project_point(pts, px, py)["arclen"]
        return best_s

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
