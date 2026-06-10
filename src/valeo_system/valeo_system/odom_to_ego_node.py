#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""odom_to_ego_node: EKF Odometry -> /ego_pose (PoseStamped).

실차에서 계획(hd_path)·제어(pure_pursuit)·텔레메트리(can_uplink)는 모두 /ego_pose
(geometry_msgs/PoseStamped)를 구독한다. 그런데 /ego_pose를 발행하는 것은 SIL의
sil_vehicle_sim뿐이고, 실 위치추정(robot_localization ekf)은 nav_msgs/Odometry를
/odometry/global(map 프레임) / /odometry/filtered(odom 프레임)로 낸다 — 타입·토픽이
달라 실차에서는 루프가 닫히지 않는다. 이 노드가 그 빈틈을 잇는다.

[확인필요] 프레임 정합: ekf_global은 실제 map/ENU 좌표를 내지만, hd_path는
map_offset_xy로 HD 맵을 로컬 프레임으로 옮겨 쓴다. 즉 이 브리지가 토픽/타입은 잇지만,
EKF map 프레임과 hd_path 로컬 프레임이 같은 원점을 쓰도록 datum(0x108)·map_offset을
맞추는 것은 별개의 미해결 과제다(중앙 설정 datum_*/map_offset_xy, 금경훈 협의).
브리지만으로 "정합된 주행"이 보장되지는 않는다.
"""

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


class OdomToEgoNode(Node):
    def __init__(self):
        super().__init__("odom_to_ego_node")
        # map-frame 전역 추정을 기본 소스로 (ekf_global -> /odometry/global).
        self.declare_parameter("input_topic", "/odometry/global")
        self.declare_parameter("output_topic", "/ego_pose")
        self.declare_parameter("override_frame_id", "")  # 비우면 입력 헤더 프레임 유지

        in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value
        self.frame_override = self.get_parameter("override_frame_id").value

        self.pub = self.create_publisher(PoseStamped, out_topic, 10)
        self.create_subscription(Odometry, in_topic, self._on_odom, 10)
        self.get_logger().info(
            "odom_to_ego up: %s (Odometry) -> %s (PoseStamped)" % (in_topic, out_topic))

    def _on_odom(self, msg):
        ps = PoseStamped()
        ps.header = msg.header
        if self.frame_override:
            ps.header.frame_id = self.frame_override
        ps.pose = msg.pose.pose
        self.pub.publish(ps)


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
