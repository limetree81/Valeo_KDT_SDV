# WIP / stub - SIL only, not hardware-verified, pending review
"""pure_pursuit_node: Pure Pursuit path tracker -> STM32 control command.

Subscribes /reference_path (nav_msgs/Path from hd_path_node) and an ego pose
(PoseStamped), runs Pure Pursuit, and publishes the control command on
/path_tracker/cmd as std_msgs/Float32MultiArray. The command layout/units were
read from valeo_can_bridge/can_bridge_node.py (the 0x010 transmitter), NOT
invented:

  data = [speed_mmps, steering_deg, driving_state, control_flag]
    [0] target speed   in mm/s     (can_bridge rounds to int16 Target_Speed_mmps)
    [1] steering angle in DEGREES   (can_bridge multiplies by 100 -> 0.01 deg)
    [2] Driving_State_Cmd  (DBC VAL_: 0 Idle, 2 Autonomous, 4 Stop, ...)
    [3] Control_Flag       (DBC VAL_: 0 Normal, 1 Encoder_Reset, 255 E_Stop)

Also publishes cross-track error on /path_error (Float32, metres; later the
source for 0x102 Path_Error in mm). SIL stub: acts only when an ego pose
actually arrives (no publisher exists yet). Geometry is in pure_pursuit.py and
is unit-tested without ROS.
"""

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float32, Float32MultiArray

from vehicle_control import pure_pursuit as pp

# Driving_State_Cmd values from valeo_project_can.dbc (VAL_ 16 Driving_State_Cmd).
DRIVING_STATE_AUTONOMOUS = 2
DRIVING_STATE_STOP = 4
# Control_Flag value from the DBC (VAL_ 16 Control_Flag): Normal.
CONTROL_FLAG_NORMAL = 0


def yaw_from_quat(q):
    """Planar yaw (rad) from a geometry_msgs quaternion."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class PurePursuitNode(Node):
    def __init__(self):
        super().__init__("pure_pursuit_node")

        # --- look-ahead (speed-proportional), docs/modules/ros2-nav-slam.md ---
        # Anchors there: 3 km/h -> 0.4 m, 5 km/h -> 0.7 m. Affine fit in SI
        # (v in m/s): Ld = 0.54*v - 0.05 (0.833 m/s -> 0.40, 1.389 m/s -> 0.70).
        self.declare_parameter("lookahead_gain", 0.54)     # s (m per m/s), from doc fit
        self.declare_parameter("lookahead_offset", -0.05)  # m, from doc fit
        # Clamp: floor at the 3 km/h doc value so Ld stays positive near v=0;
        # cap a little above the 5 km/h value. No separate doc number -> params.
        self.declare_parameter("lookahead_min", 0.4)       # m (= doc 3 km/h value)
        self.declare_parameter("lookahead_max", 1.0)       # m, margin above 0.7

        # --- speed: operating range is 3~5 km/h (docs/00_project-overview.md).
        # Default to the conservative low end, 3 km/h = 0.833 m/s.
        self.declare_parameter("target_speed_mps", 0.833)

        # --- bicycle model geometry ---
        # WHEELBASE IS UNMEASURED. docs/project-status.md: vehicle_params.yaml
        # values "설정값일 뿐 실측 미검증", to be confirmed by 금경훈/송승민.
        # Note wheel_track_m=0.501 there is TRACK WIDTH (lateral), NOT the
        # longitudinal wheelbase Pure Pursuit needs. 0.5 m below is a rough
        # placeholder for a kids' ride-on car -- MUST be measured before any
        # hardware run.  (확인 필요)
        self.declare_parameter("wheelbase_m", 0.5)
        # Max steering clamp. Mechanical limit unmeasured (확인 필요); manual
        # 0x010 cansend tests reached +-30 deg (~/.bash_history), so 30 deg is a
        # conservative default clamp until the real limit is measured.
        self.declare_parameter("max_steer_deg", 30.0)

        # --- goal stop ---
        # No doc value for the stop radius -> param. 0.3 m is a low-speed stop
        # tolerance (the path end is already the goal projection from hd_path_node).
        self.declare_parameter("goal_radius", 0.3)

        # --- rate: report output is /cmd_vel at 20 Hz (docs/project-report.md). ---
        self.declare_parameter("control_rate_hz", 20.0)

        # --- topics ---
        # ego pose publisher does not exist yet -> node idles until it arrives.
        self.declare_parameter("ego_pose_topic", "/ego_pose")

        # --- lateral vision correction hook (OFF by default) ---
        # lane_fusion is not implemented; /lane/center_deviation is its planned
        # output (docs/project-report.md). Keep off until it exists. When on, a
        # lateral bias is added to steering. Units/sign of the deviation are
        # UNVERIFIED (lane_fusion 미구현) -> treat as metres, confirm later.
        self.declare_parameter("use_lane_correction", False)
        self.declare_parameter("lane_center_deviation_topic", "/lane/center_deviation")
        self.declare_parameter("lane_correction_gain", 0.0)  # rad per m; 0 = inert until tuned

        self.lookahead_gain = float(self.get_parameter("lookahead_gain").value)
        self.lookahead_offset = float(self.get_parameter("lookahead_offset").value)
        self.lookahead_min = float(self.get_parameter("lookahead_min").value)
        self.lookahead_max = float(self.get_parameter("lookahead_max").value)
        self.target_speed_mps = float(self.get_parameter("target_speed_mps").value)
        self.wheelbase_m = float(self.get_parameter("wheelbase_m").value)
        self.max_steer_rad = math.radians(float(self.get_parameter("max_steer_deg").value))
        self.goal_radius = float(self.get_parameter("goal_radius").value)
        self.control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.ego_pose_topic = self.get_parameter("ego_pose_topic").value
        self.use_lane_correction = bool(self.get_parameter("use_lane_correction").value)
        self.lane_correction_gain = float(self.get_parameter("lane_correction_gain").value)

        # --- runtime state ---
        self.path = None     # list of (x, y)
        self.ego = None      # (x, y, yaw)
        self.lane_dev = None  # metres, signed (only if correction enabled)

        # --- pub/sub ---
        self.cmd_pub = self.create_publisher(Float32MultiArray, "/path_tracker/cmd", 10)
        self.error_pub = self.create_publisher(Float32, "/path_error", 10)
        self.create_subscription(Path, "/reference_path", self._on_path, 10)
        self.create_subscription(PoseStamped, self.ego_pose_topic, self._on_ego, 10)
        if self.use_lane_correction:
            topic = self.get_parameter("lane_center_deviation_topic").value
            self.create_subscription(Float32, topic, self._on_lane, 10)
            self.get_logger().info("lane correction ON, subscribing %s" % topic)

        period = 1.0 / self.control_rate_hz if self.control_rate_hz > 0 else 0.05
        self.create_timer(period, self._tick)
        self.get_logger().info(
            "pure_pursuit_node up: wheelbase=%.3f m (UNMEASURED placeholder), "
            "max_steer=%.1f deg, target_speed=%.3f m/s, ego_topic=%s"
            % (self.wheelbase_m, math.degrees(self.max_steer_rad),
               self.target_speed_mps, self.ego_pose_topic)
        )

    # ----- callbacks -----
    def _on_path(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def _on_ego(self, msg):
        yaw = yaw_from_quat(msg.pose.orientation)
        self.ego = (msg.pose.position.x, msg.pose.position.y, yaw)

    def _on_lane(self, msg):
        self.lane_dev = float(msg.data)

    # ----- main loop -----
    def _tick(self):
        if self.ego is None:
            return  # no ego pose yet -> do nothing
        if self.path is None or len(self.path) < 2:
            return  # no usable reference path

        ex, ey, eyaw = self.ego

        # cross-track error for monitoring (later 0x102 Path_Error source)
        cte = pp.cross_track_error(self.path, ex, ey)
        err = Float32()
        err.data = float(cte)
        self.error_pub.publish(err)

        # goal / path-end -> stop
        if pp.at_goal(self.path, ex, ey, self.goal_radius):
            self._publish_cmd(0.0, 0.0, DRIVING_STATE_STOP)
            return

        proj = pp.project_ego(self.path, ex, ey)
        ld = pp.lookahead_distance(self.target_speed_mps, self.lookahead_gain,
                                   self.lookahead_offset, self.lookahead_min,
                                   self.lookahead_max)
        target, _ = pp.find_lookahead_point(self.path, proj["arclen"], ld)
        kappa, _ = pp.pursuit_curvature(ex, ey, eyaw, target[0], target[1], ld)
        delta = pp.steering_angle(kappa, self.wheelbase_m)

        if self.use_lane_correction and self.lane_dev is not None:
            delta += self.lane_correction_gain * self.lane_dev

        delta = pp.clamp_steer(delta, self.max_steer_rad)
        self._publish_cmd(self.target_speed_mps, math.degrees(delta),
                          DRIVING_STATE_AUTONOMOUS)

    def _publish_cmd(self, speed_mps, steering_deg, driving_state):
        msg = Float32MultiArray()
        # data[0] mm/s, data[1] deg, data[2] state, data[3] flag (see module docstring)
        msg.data = [float(speed_mps * 1000.0), float(steering_deg),
                    float(driving_state), float(CONTROL_FLAG_NORMAL)]
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
