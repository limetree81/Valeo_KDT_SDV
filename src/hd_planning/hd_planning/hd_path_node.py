# WIP / stub - SIL only, not hardware-verified, pending review
"""hd_path_node: publish a lane-centerline reference path from the HD map.

Reads HD centerlines (ENU metres) from maps/testarea_all_enu.json, builds a
route polyline (explicit route_link_ids, or a best-effort fallback chain when
none are given), then on each tick takes the longitudinal station along that
route and publishes the slice from there to the goal as a nav_msgs/Path on
/reference_path. Progress along the route is published as a Float32 on
/route_progress.

Longitudinal station is dead-reckoned from the wheel encoder (/wheel/odom),
seeded once from the ego projection and corrected by HD stop-line landmark-pass
events (item 3) — so GPS jumps do not move the stop/branch point. The EKF ego is
used only to seed the station and for lateral context, never to snap position.

This is a Tier-3 SIL stub (docs/04_navigation-pivot.md): hardware-free, acts
only when an ego pose actually arrives. The geometry lives in path_geometry.py
and is unit-tested without ROS.
"""

import json
import math
import os

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Float32, String

from hd_planning import path_geometry as geom
from hd_planning import route_graph as rg
from hd_planning.hd_map_io import load_hd_map

# Default HD map location. The file lives outside the workspace (~/maps), so this
# is only a convenience default; set the `map_path` param to override.
DEFAULT_MAP_PATH = os.path.expanduser("~/maps/testarea_all_enu.json")


def yaw_to_quat_zw(yaw):
    """Planar yaw (rad) -> (z, w) of a unit quaternion (x=y=0)."""
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def nearest_landmark_station(landmark_stations, center, window):
    """(station, id) of the landmark nearest ``center`` within ``window`` metres,
    else None. ``landmark_stations`` is a list of ``(station_m, id)``. Pure so the
    station-reset matching is unit-tested without ROS."""
    best = None  # (distance, station, id)
    for s, lid in landmark_stations:
        d = abs(s - center)
        if d <= window and (best is None or d < best[0]):
            best = (d, s, lid)
    return None if best is None else (best[1], best[2])


class HdPathNode(Node):
    def __init__(self):
        super().__init__("hd_path_node")

        # --- parameters (defaults below; values not grounded in docs are noted) ---
        self.declare_parameter("map_path", DEFAULT_MAP_PATH)
        # Constant offset that moves the MAP into the POSE frame, in ENU metres.
        # ★단일 출처 = ~/ros2_ws/config/common.yaml map_offset_xy. 런치가 주입한다.
        #   노드 기본값엔 실제 오프셋을 하드코딩하지 않는다(값이 두 곳에 생겨 stale 위험).
        #   기본 [0.0,0.0] = 오프셋 없음(센티넬). 주입 안 되면 맵이 원점에 찍혀 즉시 티남
        #   → 설정 누락을 조용히 넘기지 않음. (hd_map_viz도 동일 패턴)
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
        # 시작 링크 선택 시 차량 헤딩과 진행방향이 맞는 링크만 후보로 둔다(대향 차로 매칭
        # 방지). [2026-06-19] 90도: 직각을 넘으면 대향 차로로 본다. 방향성 라우트가 1차
        # 방어, 이 게이트는 보조. 정본=common.yaml start_heading_max_error_deg(동기 유지).
        self.declare_parameter("start_heading_max_error_deg", 90.0)
        # 종방향 station(ego 투영)을 직전 station 근처 국소 윈도우에서만 잡는다(전역 최근접
        # 금지). GPS 노이즈로 ego가 평행/대향 차로나 멀티링크 경로의 다른 사본으로 투영이
        # 튀는 것을 막는다. 윈도우 = [last_s - back, last_s + fwd]. 첫 매칭은 전역 폴백.
        # (item 6의 'dead-reckoning 입력 ego'는 종방향 station DR과 함께 Phase 2.)
        self.declare_parameter("station_window_back_m", 5.0)
        self.declare_parameter("station_window_fwd_m", 10.0)
        # 종방향 station dead-reckoning(item 3): 엔코더(/wheel/odom forward 속도)로 경로상
        # 진행거리(station)를 누적한다. 초기값만 ego 투영으로 seed하고, 이후 종방향 진행은
        # station이 끈다(EKF/GPS는 횡·모니터링용). Pi 랜드마크(정지선) 통과 이벤트가 오면
        # 해당 정지선의 HD route station으로 부드럽게(slew) 리셋해 드리프트를 잡는다.
        self.declare_parameter("use_station_dr", True)
        self.declare_parameter("wheel_odom_topic", "/wheel/odom")
        self.declare_parameter("landmark_pass_topic", "/landmark/pass")
        # 정면카메라(item 4)가 추정한 다가오는 정지선의 대략 station(m). 있으면 리셋 매칭
        # 윈도우를 이 값 근처로 좁힌다. 없으면 현재 station 기준으로 매칭.
        self.declare_parameter("landmark_prior_topic", "/landmark/station_prior")
        # 랜드마크 통과 이벤트를 HD 정지선에 매칭할 때 (prior 또는 현재 station) 기준
        # 이 거리 안의 정지선만 후보. 잘못된 먼 정지선으로 리셋하는 것 방지.
        self.declare_parameter("landmark_match_window_m", 8.0)
        # 정지선이 경로에서 이 perp거리 안에 있어야 "이 경로의 랜드마크"로 본다.
        self.declare_parameter("landmark_on_route_max_m", 3.0)
        # 랜드마크 리셋 점프를 이 프레임 수에 걸쳐 부드럽게 흡수(급점프 방지).
        self.declare_parameter("station_reset_slew_frames", 10)
        # 한 wheel-odom 프레임의 변위가 이보다 크면 엔코더 점프/리셋으로 보고 누적 건너뜀
        # (can_bridge가 카운트 점프 시 pose를 0으로 리셋해 발행함).
        self.declare_parameter("odom_jump_reject_m", 1.0)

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
        self.start_heading_max_error_rad = math.radians(
            float(self.get_parameter("start_heading_max_error_deg").value)
        )
        self.station_window_back_m = float(self.get_parameter("station_window_back_m").value)
        self.station_window_fwd_m = float(self.get_parameter("station_window_fwd_m").value)
        self.use_station_dr = bool(self.get_parameter("use_station_dr").value)
        self.landmark_match_window_m = float(self.get_parameter("landmark_match_window_m").value)
        self.landmark_on_route_max_m = float(self.get_parameter("landmark_on_route_max_m").value)
        self.station_reset_slew_frames = max(1, int(self.get_parameter("station_reset_slew_frames").value))
        self.odom_jump_reject_m = float(self.get_parameter("odom_jump_reject_m").value)

        # --- load HD map and apply the map->pose offset once ---
        # routable_layers로 centerline을 걸러 로드한다: 이 맵은 같은 도로가 2018(a3_link)·
        # 2023(a2_link) 두 판으로 중복 수록돼(끝점 동일쌍 212+) 차로당 후보가 둘이라 투영/
        # fallback route가 엉뚱한 판에 락온할 수 있다. 최신 2023 a2_link만 남겨 중복 제거.
        hd = load_hd_map(self.map_path, centerline_layers=self.routable_layers)
        dx, dy = self.map_offset_xy
        self.centerlines = {
            cid: geom.apply_offset(pts, dx, dy) for cid, pts in hd["centerlines"].items()
        }
        # 정지선(랜드마크) 라인도 동일 오프셋으로 pose 프레임에 둔다(station DR 리셋용).
        self.stop_lines = {
            sid: geom.apply_offset(pts, dx, dy) for sid, pts in hd.get("stop_lines", {}).items()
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
        self.ego_yaw = None
        self.goal_xy = None
        self.route = None  # cached resampled route polyline (pose frame)
        self._last_s = None  # last ego station for local-window projection (item 6)
        # 종방향 station DR 상태 (item 3)
        self._station = None        # dead-reckoned route station (m); None=미seed
        self._last_odom_xy = None   # 직전 wheel odom 적분 위치(엔코더 변위 누적용)
        self._reset_total = 0.0     # 진행 중 랜드마크 리셋 총 보정량(m)
        self._reset_remaining = 0.0 # 아직 흡수 안 한 보정량(m)
        self._landmark_stations = None  # [(station_m, id)] 현재 route 기준; None=미계산
        self._landmark_prior = None     # 정면카메라가 준 다가오는 정지선 대략 station(m)

        if self.route_link_ids:
            self._build_route_from_ids()  # static; independent of ego/goal

        # --- pub/sub ---
        self.path_pub = self.create_publisher(Path, "/reference_path", 10)
        self.progress_pub = self.create_publisher(Float32, "/route_progress", 10)
        self.create_subscription(PoseStamped, self.ego_pose_topic, self._on_ego, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal, 10)
        if self.use_station_dr:
            self.create_subscription(
                Odometry, self.get_parameter("wheel_odom_topic").value, self._on_wheel_odom, 10)
            self.create_subscription(
                String, self.get_parameter("landmark_pass_topic").value, self._on_landmark_pass, 10)
            self.create_subscription(
                Float32, self.get_parameter("landmark_prior_topic").value,
                self._on_landmark_prior, 10)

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
        self._last_s = None  # new route -> reset local-window station + DR baseline
        self._station = None
        self._landmark_stations = None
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
                start_heading_rad=self.ego_yaw,
                start_max_heading_error_rad=self.start_heading_max_error_rad,
            )
            raw = geom.chain_by_ids(self.routable_links, ids)
        except (ValueError, KeyError) as exc:
            self.get_logger().warn("dynamic route failed: %s" % exc)
            self.route = None
            return
        self.route = geom.resample_polyline(raw, self.resample_spacing)
        self._last_s = None  # new route -> reset local-window station + DR baseline
        self._station = None
        self._landmark_stations = None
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
        self._last_s = None  # new route -> reset local-window station + DR baseline
        self._station = None
        self._landmark_stations = None
        self.get_logger().warn(
            "fallback route (best-effort, no HD topology): %d vertices, length %.1f m"
            % (len(self.route), geom.polyline_length(self.route))
        )

    # ----- callbacks -----
    def _on_ego(self, msg):
        self.ego_xy = (msg.pose.position.x, msg.pose.position.y)
        self.ego_yaw = yaw_from_quat(msg.pose.orientation)

    def _on_goal(self, msg):
        self.goal_xy = (msg.pose.position.x, msg.pose.position.y)
        if not self.route_link_ids:
            self.route = None  # rebuild (dynamic routing / fallback) against the new goal

    # ----- 종방향 station dead-reckoning (item 3) -----
    def _on_wheel_odom(self, msg):
        """엔코더 적분 위치(/wheel/odom pose)의 프레임 간 변위로 route station을 누적하고,
        진행 중인 랜드마크 리셋 보정을 몇 프레임에 걸쳐 부드럽게 흡수한다. 시간이 아니라
        '이동 거리' 기반이라 비실시간(SIL 수동루프)에서도 sim 변위와 정확히 일치한다.
        station 미seed면 위치만 추적."""
        p = msg.pose.pose.position
        cur = (p.x, p.y)
        if self._station is None or self.route is None:
            self._last_odom_xy = cur
            return
        if self._last_odom_xy is not None:
            ds = math.hypot(cur[0] - self._last_odom_xy[0], cur[1] - self._last_odom_xy[1])
            if ds <= self.odom_jump_reject_m:   # 엔코더 점프/리셋(pose=0) 프레임은 건너뜀
                if msg.twist.twist.linear.x < 0.0:   # 후진이면 station 감소
                    ds = -ds
                self._station += ds
                if self._reset_remaining != 0.0:   # 랜드마크 리셋 흡수(프레임 분할)
                    step = self._reset_total / self.station_reset_slew_frames
                    if abs(step) >= abs(self._reset_remaining):
                        step = self._reset_remaining
                    self._station += step
                    self._reset_remaining -= step
                total = geom.polyline_length(self.route)
                self._station = max(0.0, min(self._station, total))
        self._last_odom_xy = cur

    def _on_landmark_prior(self, msg):
        """정면카메라(item 4)가 추정한 다가오는 정지선의 대략 route station(m)."""
        self._landmark_prior = float(msg.data)

    def _on_landmark_pass(self, msg):
        """Pi 랜드마크(정지선) 통과 이벤트 -> 매칭된 HD 정지선 station으로 부드럽게 리셋.
        매칭 기준점은 prior(있으면) 또는 현재 station, 그 ±window 안의 가장 가까운 정지선."""
        if self._station is None or not self._landmark_stations:
            return
        center = self._landmark_prior if self._landmark_prior is not None else self._station
        match = nearest_landmark_station(
            self._landmark_stations, center, self.landmark_match_window_m)
        if match is None:
            self.get_logger().warn(
                "landmark pass(%s) but no HD stop_line within %.1fm of %.1f -> 리셋 무시"
                % (msg.data, self.landmark_match_window_m, center))
            return
        target, lid = match
        self._reset_total = target - self._station
        self._reset_remaining = self._reset_total
        self._landmark_prior = None   # 소비
        self.get_logger().info(
            "landmark reset: station %.2f -> %.2f m (stop_line %d) over %d frames"
            % (self._station, target, lid, self.station_reset_slew_frames))

    def _compute_landmark_stations(self):
        """현재 route 기준 각 정지선의 station(라인 중점을 경로에 투영). 경로에서 너무 먼
        (perp > landmark_on_route_max_m) 정지선은 다른 경로 것이라 제외. 오름차순 정렬."""
        out = []
        if self.route and len(self.route) >= 2:
            for sid, pts in self.stop_lines.items():
                cx = sum(p[0] for p in pts) / len(pts)
                cy = sum(p[1] for p in pts) / len(pts)
                proj = geom.project_point(self.route, cx, cy)
                if proj["dist"] <= self.landmark_on_route_max_m:
                    out.append((proj["arclen"], sid))
            out.sort()
        self._landmark_stations = out
        if self.use_station_dr:
            self.get_logger().info("route landmarks (stop_line): %d on route" % len(out))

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

        # 종방향 station. ego는 절대 옮기지 않는다(스냅 금지) — station·tangent만 읽는다.
        total = geom.polyline_length(self.route)
        if self.use_station_dr:
            # 종방향 진행은 dead-reckoning station이 끈다(item 3). 초기 1회만 ego 투영으로
            # seed하고, 이후 누적은 /wheel/odom 콜백이, 랜드마크 리셋도 거기서 처리한다.
            if self._station is None:
                seed = (geom.project_point(self.route, self.ego_xy[0], self.ego_xy[1])
                        if self._last_s is None else
                        geom.project_point_window(
                            self.route, self.ego_xy[0], self.ego_xy[1],
                            self._last_s - self.station_window_back_m,
                            self._last_s + self.station_window_fwd_m))
                self._station = seed["arclen"]
                self._last_odom_xy = None  # 다음 odom 프레임부터 변위 누적
            if self._landmark_stations is None:
                self._compute_landmark_stations()
            s_ego = max(0.0, min(self._station, total))
            self._last_s = s_ego
        else:
            # legacy 읽기전용 국소윈도우 투영(item 6, DR 비활성 시).
            if self._last_s is None:
                ego_proj = geom.project_point(self.route, self.ego_xy[0], self.ego_xy[1])
            else:
                ego_proj = geom.project_point_window(
                    self.route, self.ego_xy[0], self.ego_xy[1],
                    self._last_s - self.station_window_back_m,
                    self._last_s + self.station_window_fwd_m)
            s_ego = ego_proj["arclen"]
            self._last_s = s_ego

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
