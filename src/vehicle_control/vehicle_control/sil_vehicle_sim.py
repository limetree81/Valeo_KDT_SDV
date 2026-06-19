# WIP / stub - SIL only, not hardware-verified, pending review
"""sil_vehicle_sim: minimal kinematic vehicle stand-in to close the SIL loop.

Subscribes the controller command (/path_tracker/cmd), integrates a kinematic
bicycle model, and publishes a virtual ego pose (/ego_pose) so the chain
  hd_path_node -> pure_pursuit_node -> (this sim) -> /ego_pose
runs over the real HD map entirely in software.

THIS IS A LOCALIZATION STAND-IN, NOT REAL LOCALIZATION. The model is perfect
(no sensor noise, no dynamics, no slip); it only exists to verify that the
planning + control nodes compose and converge. Do not read any accuracy claim
into it. On hardware, /ego_pose comes from the ekf (금경훈), not this node.

Command contract matches pure_pursuit_node / can_bridge_node:
  /path_tracker/cmd = std_msgs/Float32MultiArray
    [0] speed   mm/s   -> v = data[0]/1000  (m/s)
    [1] steering deg    -> vehicle command convention: negative = left,
                           positive = right
    [2] Driving_State_Cmd (4 == Stop -> v forced to 0)
    [3] Control_Flag (unused here)
"""

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster

from vehicle_control import bicycle_model

DRIVING_STATE_STOP = 4  # DBC VAL_ 16 Driving_State_Cmd: Stop


def yaw_to_quat_zw(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class SilVehicleSim(Node):
    def __init__(self):
        super().__init__("sil_vehicle_sim")

        # Integration rate. No doc value -> param. 50 Hz is well above the 20 Hz
        # control output (docs/project-report.md) so integration is not the
        # bottleneck in the loop.
        self.declare_parameter("sim_rate_hz", 50.0)
        # Same wheelbase as pure_pursuit_node. UNMEASURED (docs/project-status.md:
        # vehicle_params 값은 실측 미검증). 0.5 m is a kids' ride-on placeholder;
        # MUST be measured before any hardware run. (확인 필요)  Keep identical to
        # the controller's wheelbase_m so the loop is self-consistent in SIL.
        self.declare_parameter("wheelbase_m", 0.61)  # [실측] common.yaml 동기
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("base_frame", "base_link")
        # Initial ego pose [x, y, yaw] in ENU metres. Default [0,0,0] is a neutral
        # placeholder; set it near the chosen route's first centerline vertex
        # (the launch passes a route-appropriate value). No fabricated map coord.
        self.declare_parameter("initial_pose_xy_yaw", [0.0, 0.0, 0.0])

        self.sim_rate_hz = float(self.get_parameter("sim_rate_hz").value)
        self.wheelbase_m = float(self.get_parameter("wheelbase_m").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.base_frame = self.get_parameter("base_frame").value
        ip = list(self.get_parameter("initial_pose_xy_yaw").value)
        self.x = float(ip[0]) if len(ip) > 0 else 0.0
        self.y = float(ip[1]) if len(ip) > 1 else 0.0
        self.theta = float(ip[2]) if len(ip) > 2 else 0.0

        # latest command (m/s, rad, stop)
        self.v_cmd = 0.0
        self.delta_cmd = 0.0
        self.stop = False
        self._v = 0.0   # last applied forward speed (m/s), for the wheel-odom stand-in

        self.ego_pub = self.create_publisher(PoseStamped, "/ego_pose", 10)
        # Encoder stand-in so hd_path_node's longitudinal station dead-reckoning (item 3)
        # closes in SIL. Perfect speed (no slip) -> station == true progress here.
        self.odom_pub = self.create_publisher(Odometry, "/wheel/odom", 10)
        self.marker_pub = self.create_publisher(Marker, "/ego_marker", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Float32MultiArray, "/path_tracker/cmd", self._on_cmd, 10)

        self.dt = 1.0 / self.sim_rate_hz if self.sim_rate_hz > 0 else 0.02
        self.create_timer(self.dt, self._step)

        self.get_logger().warn(
            "sil_vehicle_sim is a LOCALIZATION STAND-IN (perfect kinematic model, "
            "no noise) -- chain verification only. wheelbase=%.3f m (UNMEASURED). "
            "initial pose=(%.2f, %.2f, %.1f deg)"
            % (self.wheelbase_m, self.x, self.y, math.degrees(self.theta))
        )

    def _on_cmd(self, msg):
        data = list(msg.data)
        if len(data) < 4:
            return
        self.v_cmd = data[0] / 1000.0          # mm/s -> m/s
        # Vehicle/CAN command convention is negative=left. The bicycle model uses
        # positive=left, so invert at the command boundary.
        self.delta_cmd = -math.radians(data[1])
        self.stop = int(round(data[2])) == DRIVING_STATE_STOP

    def _step(self):
        v = 0.0 if self.stop else self.v_cmd
        self._v = v
        self.x, self.y, self.theta = bicycle_model.integrate(
            self.x, self.y, self.theta, v, self.delta_cmd, self.wheelbase_m, self.dt
        )
        self._publish()

    def _publish(self):
        now = self.get_clock().now().to_msg()
        z, w = yaw_to_quat_zw(self.theta)

        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = self.frame_id
        pose.pose.position.x = self.x
        pose.pose.position.y = self.y
        pose.pose.orientation.z = z
        pose.pose.orientation.w = w
        self.ego_pub.publish(pose)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x   # integrated pose (encoder stand-in);
        odom.pose.pose.position.y = self.y   # hd_path station DR uses position delta
        odom.twist.twist.linear.x = self._v  # forward speed (sign of motion)
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = self.frame_id
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = z
        tf.transform.rotation.w = w
        self.tf_broadcaster.sendTransform(tf)

        marker = Marker()
        marker.header.stamp = now
        marker.header.frame_id = self.frame_id
        marker.ns = "sil_ego"
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = pose.pose
        marker.scale.x = 0.6  # arrow length (m), RViz visual only
        marker.scale.y = 0.15
        marker.scale.z = 0.15
        marker.color.a = 1.0
        marker.color.r = 0.1
        marker.color.g = 0.8
        marker.color.b = 0.1
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = SilVehicleSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
