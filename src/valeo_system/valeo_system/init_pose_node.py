#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""init_pose_node: 2단계 초기 자세 설정 (item 10).

1순위(자동): 평소 기동 경로 그대로다. GPS로 거친 위치 → hd_path의 헤딩 게이팅으로 시작
링크 특정 → pure_pursuit의 lane_dev 횡추종으로 횡 확정 → (item 4 정면 prior +) 출발 직후
랜드마크 통과로 종방향 station 리셋. 이 노드는 auto 모드에선 아무것도 하지 않는다(감시만).

안전망(survey): 자동이 못 믿을 때(GPS 불량/링크 미특정), 차를 알려진 측량 출발점에 놓고
그 점의 좌표 + 나침반 헤딩으로 EKF(map) 자세를 set_pose로 고정한다(GPS 무시). 측량점은
EPSG:5179 좌표로 주고, 현재 좌표 파이프라인과 동일 변환(5179 → 맵원점기준 ENU → map_offset
적용)을 거쳐 map frame 좌표로 넣는다 — 그래야 ego가 HD맵과 같은 프레임에 선다.

set_pose는 global(map) EKF에만 가야 한다(local odom EKF에 map좌표를 넣으면 odom 프레임이
깨진다). 런치에서 ekf_global_node의 'set_pose'를 이 노드의 set_pose_topic으로 remap한다.

★survey 모드는 차를 물리적으로 그 측량점에 정확히 놓았을 때만 쓴다(아니면 틀린 자세를
고정). 자동 폴백으로 함부로 켜지 않는다 — 운영자가 init_mode:=survey로 명시 선택한다.
"""

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from sensor_msgs.msg import Imu


def survey_5179_to_map(p5179, enu_origin_5179, map_offset):
    """EPSG:5179 좌표 -> map(ego) frame 좌표. 현재 파이프라인과 동일 변환:
    (5179 - 맵원점5179) = 맵저장 ENU, 거기에 map_offset를 더해 pose/ego frame으로.
    (이는 (5179 - datum5179)와 항등 — map_offset = 맵원점5179 - datum5179 이므로.)"""
    enu_x = p5179[0] - enu_origin_5179[0]
    enu_y = p5179[1] - enu_origin_5179[1]
    return (enu_x + map_offset[0], enu_y + map_offset[1])


def yaw_to_quat_zw(yaw):
    """Planar yaw (rad) -> (z, w) of a unit quaternion (x=y=0)."""
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class InitPoseNode(Node):
    def __init__(self):
        super().__init__("init_pose_node")
        self.declare_parameter("init_mode", "auto")          # auto | survey
        # 측량 출발점 EPSG:5179 [x, y]. [확인필요] 실제 점은 운영자가 확정. 예 P4.
        self.declare_parameter("survey_point_5179", [0.0, 0.0])
        # 맵 EPSG:5179 원점 (맵 파일 enu_origin_epsg5179). 런치가 맵에서 읽어 주입.
        self.declare_parameter("enu_origin_5179", [0.0, 0.0])
        self.declare_parameter("map_offset_xy", [0.0, 0.0])
        # 헤딩(map ENU, 0=동/CCW+). 기본 NaN이면 나침반(/imu/mag) 최신값을 쓴다.
        self.declare_parameter("init_yaw_rad", float("nan"))
        self.declare_parameter("compass_topic", "/imu/mag")
        self.declare_parameter("set_pose_topic", "/set_pose_global")
        self.declare_parameter("frame_id", "map")
        # 다른 노드/EKF가 올라온 뒤 쏘도록 약간 지연 후 발행(여러 번 반복 발행).
        self.declare_parameter("publish_delay_s", 2.0)
        self.declare_parameter("publish_repeat", 5)
        self.declare_parameter("position_std_m", 0.5)        # 측량점 신뢰도
        self.declare_parameter("yaw_std_deg", 5.0)
        # auto 모드에서 이 시간 안에 첫 GPS fix(/ego_pose)가 없으면 survey 폴백 안내 경고.
        self.declare_parameter("auto_fix_timeout_s", 20.0)

        self.mode = str(self.get_parameter("init_mode").value)
        self.survey = [float(v) for v in self.get_parameter("survey_point_5179").value]
        self.origin = [float(v) for v in self.get_parameter("enu_origin_5179").value]
        self.map_offset = [float(v) for v in self.get_parameter("map_offset_xy").value]
        self.init_yaw = float(self.get_parameter("init_yaw_rad").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.set_pose_topic = self.get_parameter("set_pose_topic").value
        self.delay = float(self.get_parameter("publish_delay_s").value)
        self.repeat = int(self.get_parameter("publish_repeat").value)
        self.pos_std = float(self.get_parameter("position_std_m").value)
        self.yaw_std = math.radians(float(self.get_parameter("yaw_std_deg").value))
        self.auto_timeout = float(self.get_parameter("auto_fix_timeout_s").value)

        self._compass_yaw = None
        self._ego_seen = False
        self._sent = 0

        self.create_subscription(Imu, self.get_parameter("compass_topic").value,
                                 self._on_compass, 10)

        if self.mode == "survey":
            self.pub = self.create_publisher(PoseWithCovarianceStamped, self.set_pose_topic, 10)
            self._timer = self.create_timer(self.delay, self._emit_survey_pose)
            self.get_logger().warn(
                "init_pose: SURVEY 모드 — %.1fs 후 측량점%s 자세를 %s로 고정(GPS 무시). "
                "차가 그 측량점에 정확히 놓였는지 확인할 것." %
                (self.delay, self.survey, self.set_pose_topic))
        else:
            # auto: 감시만. 첫 fix 없으면 survey 폴백을 안내.
            self.create_subscription(PoseStamped, "/ego_pose", self._on_ego, 10)
            self._timer = self.create_timer(self.auto_timeout, self._auto_watchdog)
            self.get_logger().info("init_pose: AUTO 모드 — GPS+헤딩게이팅+차선+랜드마크로 자동 초기화.")

    def _on_compass(self, msg):
        self._compass_yaw = _yaw_from_quat(msg.orientation)

    def _on_ego(self, msg):
        self._ego_seen = True

    def _auto_watchdog(self):
        if not self._ego_seen:
            self.get_logger().warn(
                "init_pose AUTO: %.0fs 동안 /ego_pose 없음(GPS/EKF 미동작?). 안전망으로 "
                "init_mode:=survey + 차를 측량점에 두고 재기동 권장." % self.auto_timeout)
        self._timer.cancel()

    def _emit_survey_pose(self):
        if self._sent >= self.repeat:
            self._timer.cancel()
            return
        x, y = survey_5179_to_map(self.survey, self.origin, self.map_offset)
        yaw = self.init_yaw
        if math.isnan(yaw):
            if self._compass_yaw is None:
                self.get_logger().warn("init_pose survey: 나침반 yaw 없음, init_yaw_rad도 미설정 -> 대기")
                return
            yaw = self._compass_yaw
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        z, w = yaw_to_quat_zw(yaw)
        msg.pose.pose.orientation.z = z
        msg.pose.pose.orientation.w = w
        cov = [0.0] * 36
        cov[0] = self.pos_std ** 2     # x
        cov[7] = self.pos_std ** 2     # y
        cov[35] = self.yaw_std ** 2    # yaw
        msg.pose.covariance = cov
        self.pub.publish(msg)
        self._sent += 1
        self.get_logger().info(
            "init_pose survey set_pose #%d -> map(%.2f, %.2f) yaw=%.1f deg" %
            (self._sent, x, y, math.degrees(yaw)))


def main(args=None):
    rclpy.init(args=args)
    node = InitPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
