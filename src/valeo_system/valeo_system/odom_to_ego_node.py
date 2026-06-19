#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""odom_to_ego_node: EKF Odometry -> /ego_pose (PoseStamped).

실차에서 계획(hd_path)·제어(pure_pursuit)·텔레메트리(can_uplink)는 모두 /ego_pose
(PoseStamped)를 구독한다. 실 측위(robot_localization ekf)는 nav_msgs/Odometry를
/odometry/global(map 프레임)로 낸다 — 타입·토픽이 달라 이 노드가 잇는다.

[GPS 안테나 lever-arm] gps_enu_bridge가 안테나 위치를 그대로 base_link로 발행하므로,
안테나가 후축보다 (forward,left)만큼 떨어졌으면 yaw로 회전시켜 빼서 base_link로 복원한다.

비전 횡 측위 보정(lane_correct)은 HD 차로중심선 기준 signed 횡거리와
/lane/center_deviation이 같아지도록 ego 위치를 법선 방향으로 옮긴다. /reference_path가
아직 없을 때도 goal 선택 전 경로 탐색이 같은 차로에서 시작되도록, 보정 기준은 현재
reference path가 아니라 HD map centerline 전체(heading gate 통과 후보)다. 진행방향과
헤딩 각도차가 max_heading_error_rad를 넘는 링크(대향 차로)는 후보에서 배제한다.
"""

import math
import os

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32

from hd_planning import path_geometry as geom
from hd_planning.hd_map_io import load_hd_map


def _yaw_from_quat(q):
    """Planar yaw (rad) from a geometry_msgs quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _heading_at_projection(points, proj):
    seg = max(0, min(int(proj["seg"]), len(points) - 2))
    ax, ay = points[seg]
    bx, by = points[seg + 1]
    return math.atan2(by - ay, bx - ax)


def _lane_corrected_xy(centerlines, x, y, yaw, lane_dev, lane_dev_sign,
                       max_heading_error_rad, max_correction_m):
    """Return xy whose centerline cross-track equals the camera lane deviation.

    Cross-track sign is path-left positive. ``lane_dev_sign`` converts the raw
    camera deviation to the same sign convention. Candidate centerlines whose
    tangent differs from ego yaw by more than ``max_heading_error_rad`` are
    ignored so an oncoming/opposite lane cannot win just because it is closer.
    """
    best = None
    for pts in centerlines.values():
        if len(pts) < 2:
            continue
        proj = geom.project_point(pts, x, y)
        heading = _heading_at_projection(pts, proj)
        if abs(_wrap_pi(yaw - heading)) > max_heading_error_rad:
            continue
        if best is None or proj["dist"] < best["proj"]["dist"]:
            best = {"proj": proj, "heading": heading}
    if best is None:
        return x, y, None

    proj = best["proj"]
    heading = best["heading"]
    nx = -math.sin(heading)  # left normal
    ny = math.cos(heading)
    px, py = proj["point"]
    current_cte = (x - px) * nx + (y - py) * ny
    target_cte = lane_dev_sign * lane_dev
    corr = target_cte - current_cte
    if max_correction_m > 0.0:
        corr = max(-max_correction_m, min(max_correction_m, corr))
    return x + corr * nx, y + corr * ny, {
        "current_cte": current_cte,
        "target_cte": target_cte,
        "correction": corr,
        "dist": proj["dist"],
        "heading_error": _wrap_pi(yaw - heading),
    }


class OdomToEgoNode(Node):
    def __init__(self):
        super().__init__("odom_to_ego_node")
        self.declare_parameter("input_topic", "/odometry/global")
        self.declare_parameter("output_topic", "/ego_pose")
        self.declare_parameter("override_frame_id", "")  # 비우면 입력 헤더 프레임 유지
        # GPS 안테나 lever-arm (안테나가 후축보다 앞+/왼+). 0,0이면 보정 없음. [실측필요]
        self.declare_parameter("gps_lever_forward_m", 0.0)
        self.declare_parameter("gps_lever_left_m", 0.0)
        self.declare_parameter("lane_correct_enable", True)
        self.declare_parameter("lane_center_deviation_topic", "/lane/center_deviation")
        self.declare_parameter("lane_dev_sign", 1.0)
        self.declare_parameter("lane_dev_timeout_s", 0.5)
        # 차선 끊김 시 단기 횡 DR 유지(초): lane_dev가 timeout을 넘겨도 이 시간까지는 마지막
        # lane_dev(차로 내 횡위치)를 유지한 채 ego를 차로중심선에 계속 올린다(GPS 횡 복귀 방지).
        # 초과하면 EKF로 복귀 + 경고. 12V 저속이라 수초 유지는 drift 미미.
        self.declare_parameter("lane_gap_hold_s", 2.0)
        self.declare_parameter("lane_correct_max_m", 4.0)
        self.declare_parameter("lane_correct_heading_max_error_deg", 90.0)
        self.declare_parameter("map_path", "")
        self.declare_parameter("map_offset_xy", [0.0, 0.0])
        self.declare_parameter("routable_layers", ["SEC01_2023_a2_link"])

        self.in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value
        self.frame_override = self.get_parameter("override_frame_id").value
        self.lever_fwd = float(self.get_parameter("gps_lever_forward_m").value)
        self.lever_left = float(self.get_parameter("gps_lever_left_m").value)
        self.lane_correct_enable = bool(self.get_parameter("lane_correct_enable").value)
        self.lane_dev_sign = float(self.get_parameter("lane_dev_sign").value)
        self.lane_dev_timeout_s = float(self.get_parameter("lane_dev_timeout_s").value)
        self.lane_gap_hold_s = float(self.get_parameter("lane_gap_hold_s").value)
        self.lane_correct_max_m = float(self.get_parameter("lane_correct_max_m").value)
        self.lane_heading_max_error_rad = math.radians(
            float(self.get_parameter("lane_correct_heading_max_error_deg").value)
        )
        self._lane_dev = None
        self._lane_dev_stamp = None
        self._gap_warn_stamp = None   # 차선 끊김 경고 throttle
        self._centerlines = {}

        if self.lane_correct_enable:
            self._load_centerlines()

        self.pub = self.create_publisher(PoseStamped, out_topic, 10)
        self.create_subscription(Odometry, self.in_topic, self._on_odom, 10)
        if self.lane_correct_enable:
            topic = self.get_parameter("lane_center_deviation_topic").value
            self.create_subscription(Float32, topic, self._on_lane_dev, 10)
        self.get_logger().info(
            "odom_to_ego up: %s -> %s | lever(fwd=%.3f,left=%.3f) | lane_correct=%s (%d links)"
            % (self.in_topic, out_topic, self.lever_fwd, self.lever_left,
               self.lane_correct_enable, len(self._centerlines)))

    def _load_centerlines(self):
        map_path = os.path.expanduser(str(self.get_parameter("map_path").value))
        if not map_path:
            self.get_logger().warn("lane_correct enabled but map_path is empty")
            return
        off = list(self.get_parameter("map_offset_xy").value)
        dx, dy = (float(off[0]), float(off[1])) if len(off) >= 2 else (0.0, 0.0)
        layers = set(str(v) for v in self.get_parameter("routable_layers").value)
        try:
            hd = load_hd_map(map_path)
        except (OSError, ValueError) as exc:
            self.get_logger().warn("lane_correct map load failed (%s): %s" % (map_path, exc))
            return
        hd_layers = hd.get("layers", {})
        self._centerlines = {
            cid: geom.apply_offset(pts, dx, dy)
            for cid, pts in hd["centerlines"].items()
            if not layers or hd_layers.get(cid) in layers
        }

    def _on_lane_dev(self, msg):
        self._lane_dev = float(msg.data)
        self._lane_dev_stamp = self.get_clock().now()

    def _lane_dev_state(self):
        """차선 횡측위 상태: 'fresh'(신선) | 'hold'(끊김 단기 DR 유지) | 'stale'(포기).

        fresh: 최근 lane_dev(age <= lane_dev_timeout_s) -> 실측으로 보정.
        hold : timeout~lane_gap_hold_s 사이 -> 마지막 lane_dev 유지(횡 DR). GPS 복귀 안 함.
        stale: hold 초과(또는 수신 이력 없음) -> 보정 포기, ego는 EKF 그대로.
        """
        if self._lane_dev is None or self._lane_dev_stamp is None:
            return "stale"
        age_s = (self.get_clock().now() - self._lane_dev_stamp).nanoseconds * 1e-9
        if age_s <= self.lane_dev_timeout_s:
            return "fresh"
        if age_s <= self.lane_gap_hold_s:
            return "hold"
        return "stale"

    def _on_odom(self, msg):
        ps = PoseStamped()
        ps.header = msg.header
        if self.frame_override:
            ps.header.frame_id = self.frame_override
        ps.pose = msg.pose.pose
        yaw = _yaw_from_quat(msg.pose.pose.orientation)
        # lever-arm: 안테나 -> base_link.
        ps.pose.position.x -= (math.cos(yaw) * self.lever_fwd - math.sin(yaw) * self.lever_left)
        ps.pose.position.y -= (math.sin(yaw) * self.lever_fwd + math.cos(yaw) * self.lever_left)
        state = self._lane_dev_state() if self.lane_correct_enable else "stale"
        if self._centerlines and state in ("fresh", "hold"):
            # fresh: 실측 lane_dev로 ego를 차로중심선에 올림. hold: 차선 끊김 동안 마지막
            # lane_dev를 유지(횡 DR) — 차량이 진행하면 centerline 투영점이 따라가 마지막 차로
            # 내 횡위치를 지킨다. 둘 다 GPS 횡은 버린다(차로중심선 기준 보정).
            x, y, _ = _lane_corrected_xy(
                self._centerlines,
                ps.pose.position.x,
                ps.pose.position.y,
                yaw,
                self._lane_dev,
                self.lane_dev_sign,
                self.lane_heading_max_error_rad,
                self.lane_correct_max_m,
            )
            ps.pose.position.x = x
            ps.pose.position.y = y
            if state == "hold":
                self._warn_lane_gap(holding=True)
        elif self.lane_correct_enable and state == "stale" and self._lane_dev is not None:
            # hold 윈도우 초과: 차선 횡측위 포기, ego가 EKF로 복귀(횡 점프 가능 — 경고).
            self._warn_lane_gap(holding=False)
        self.pub.publish(ps)

    def _warn_lane_gap(self, holding):
        """차선 끊김 경고(throttle 2s)."""
        now = self.get_clock().now()
        if (self._gap_warn_stamp is not None
                and (now - self._gap_warn_stamp).nanoseconds * 1e-9 < 2.0):
            return
        self._gap_warn_stamp = now
        if holding:
            self.get_logger().warn(
                "lane gap: 마지막 lane_dev로 횡 DR 유지 중(<= %.1fs)" % self.lane_gap_hold_s)
        else:
            self.get_logger().warn(
                "lane gap > %.1fs: 차선 횡측위 포기, ego EKF 복귀(횡 점프 가능)"
                % self.lane_gap_hold_s)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToEgoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
