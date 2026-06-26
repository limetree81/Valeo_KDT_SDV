#!/usr/bin/env python3
"""Human-readable live monitor for pure pursuit and obstacle gate decisions.

This is a standalone debugging tool. It does not publish commands.

Usage:
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash
    python3 ~/ros2_ws/tools/monitor_pure_pursuit_decisions.py

Optional:
    python3 tools/monitor_pure_pursuit_decisions.py --period 0.5
    python3 tools/monitor_pure_pursuit_decisions.py --corridor-half-width 0.30
"""

import argparse
import math
import os
from dataclasses import dataclass

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, Float32MultiArray, String


def fmt_float(value, unit="", digits=3, missing="--"):
    if value is None:
        return missing
    if isinstance(value, float) and (math.isnan(value) or math.isinf(value)):
        return missing
    return f"{value:.{digits}f}{unit}"


def fmt_age(age):
    if age is None:
        return "--"
    return f"{age:.2f}s"


def cmd_fields(data):
    if data is None or len(data) < 4:
        return None
    return {
        "speed_mmps": float(data[0]),
        "speed_mps": float(data[0]) / 1000.0,
        "steer_deg": float(data[1]),
        "state": int(round(float(data[2]))),
        "flag": int(round(float(data[3]))),
    }


def diag_dict(msg):
    return {kv.key: kv.value for kv in msg.values}


def parse_float(fields, key):
    try:
        return float(fields[key])
    except (KeyError, TypeError, ValueError):
        return None


@dataclass
class Timed:
    value: object = None
    stamp: float = None


class PurePursuitDecisionMonitor(Node):
    def __init__(self, args):
        super().__init__("pure_pursuit_decision_monitor")
        self.args = args
        self._resolve_runtime_params()
        self.start = self.now_sec()

        self.cmd_raw = Timed()
        self.cmd_final = Timed()
        self.pp_debug = Timed()
        self.control_debug = Timed()
        self.path_error = Timed()
        self.lane_dev = Timed()
        self.obstacle_stop = Timed()
        self.obstacle_distance = Timed()
        self.behavior = Timed()
        self.mode = Timed()
        self.maneuver_status = Timed()
        self.nudge = Timed()
        self.opposite = Timed()
        self.detections = Timed()
        self.lidar_front = Timed()
        self.lidar_cluster_count = Timed()

        self.create_subscription(
            Float32MultiArray, "/path_tracker/cmd_raw", self.on_cmd_raw, 10)
        self.create_subscription(
            Float32MultiArray, "/path_tracker/cmd", self.on_cmd_final, 10)
        self.create_subscription(
            DiagnosticStatus, "/pure_pursuit/debug", self.on_pp_debug, 10)
        self.create_subscription(
            DiagnosticStatus, "/control_debug", self.on_control_debug, 10)
        self.create_subscription(Float32, "/path_error", self.on_path_error, 10)
        self.create_subscription(
            Float32, "/lane/center_deviation", self.on_lane_dev, 10)
        self.create_subscription(
            Bool, "/obstacle_stop_active", self.on_obstacle_stop, 10)
        self.create_subscription(
            Float32, "/obstacle_distance", self.on_obstacle_distance, 10)
        self.create_subscription(String, "/behavior_state", self.on_behavior, 10)
        self.create_subscription(String, "/current_mode", self.on_mode, 10)
        self.create_subscription(String, "/maneuver/status", self.on_maneuver, 10)
        self.create_subscription(
            Bool, "/maneuver/nudge_possible", self.on_nudge, 10)
        self.create_subscription(
            Bool, "/maneuver/opposite_clear", self.on_opposite, 10)
        self.create_subscription(
            Float32MultiArray, "/detections", self.on_detections, 10)
        self.create_subscription(
            PointCloud2, "/lidar_obstacles", self.on_lidar_obstacles, 10)

        self.create_timer(args.period, self.print_snapshot)

    def _resolve_runtime_params(self):
        if self.args.corridor_half_width is not None:
            self.args.corridor_source = "cli"
            return

        self.args.corridor_half_width = 0.30
        self.args.corridor_source = "fallback"
        client = self.create_client(
            GetParameters, "/obstacle_reaction_node/get_parameters")
        if not client.wait_for_service(timeout_sec=0.2):
            return

        req = GetParameters.Request()
        req.names = ["corridor_half_width_m"]
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)
        if not future.done() or future.result() is None:
            return
        values = future.result().values
        if not values:
            return
        value = values[0]
        if value.type in (ParameterType.PARAMETER_DOUBLE,
                          ParameterType.PARAMETER_INTEGER):
            self.args.corridor_half_width = (
                float(value.double_value)
                if value.type == ParameterType.PARAMETER_DOUBLE
                else float(value.integer_value)
            )
            self.args.corridor_source = "obstacle_reaction_node"

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_timed(self, holder, value):
        holder.value = value
        holder.stamp = self.now_sec()

    def age(self, holder):
        if holder.stamp is None:
            return None
        return self.now_sec() - holder.stamp

    def on_cmd_raw(self, msg):
        self.set_timed(self.cmd_raw, list(msg.data))

    def on_cmd_final(self, msg):
        self.set_timed(self.cmd_final, list(msg.data))

    def on_pp_debug(self, msg):
        self.set_timed(self.pp_debug, diag_dict(msg))

    def on_control_debug(self, msg):
        fields = diag_dict(msg)
        fields["_message"] = msg.message
        self.set_timed(self.control_debug, fields)

    def on_path_error(self, msg):
        self.set_timed(self.path_error, float(msg.data))

    def on_lane_dev(self, msg):
        self.set_timed(self.lane_dev, float(msg.data))

    def on_obstacle_stop(self, msg):
        self.set_timed(self.obstacle_stop, bool(msg.data))

    def on_obstacle_distance(self, msg):
        self.set_timed(self.obstacle_distance, float(msg.data))

    def on_behavior(self, msg):
        self.set_timed(self.behavior, msg.data)

    def on_mode(self, msg):
        self.set_timed(self.mode, msg.data)

    def on_maneuver(self, msg):
        self.set_timed(self.maneuver_status, msg.data)

    def on_nudge(self, msg):
        self.set_timed(self.nudge, bool(msg.data))

    def on_opposite(self, msg):
        self.set_timed(self.opposite, bool(msg.data))

    def on_detections(self, msg):
        data = list(msg.data)
        det = {
            "raw": data,
            "class_id": None,
            "distance_m": None,
            "angle_deg": 0.0,
            "confidence": None,
            "mode": None,
            "latency_ms": None,
        }
        if len(data) >= 1:
            det["class_id"] = int(round(float(data[0])))
        if len(data) >= 2:
            det["distance_m"] = float(data[1])
        if len(data) >= 3:
            det["angle_deg"] = float(data[2])
        if len(data) >= 4:
            det["confidence"] = float(data[3])
        if len(data) >= 5:
            det["mode"] = float(data[4])
        if len(data) >= 6:
            det["latency_ms"] = float(data[5])
        self.set_timed(self.detections, det)

    def on_lidar_obstacles(self, msg):
        best = None
        count = 0
        for point in point_cloud2.read_points(
                msg, field_names=("x", "y"), skip_nans=True):
            x = float(point[0])
            y = float(point[1])
            if x <= 0.0:
                continue
            if abs(y) <= self.args.corridor_half_width:
                count += 1
                d = math.hypot(x, y)
                if best is None or d < best:
                    best = d
        self.set_timed(self.lidar_front, best)
        self.set_timed(self.lidar_cluster_count, count)

    def yolo_in_corridor(self):
        det = self.detections.value
        if not det:
            return False
        dist = det.get("distance_m")
        cls_id = det.get("class_id")
        conf = det.get("confidence")
        if cls_id is None or cls_id < 0 or dist is None or dist <= 0.0:
            return False
        if conf is not None and conf < self.args.yolo_confidence:
            return False
        angle = math.radians(det.get("angle_deg") or 0.0)
        x = dist * math.cos(angle)
        y = dist * math.sin(angle)
        return x > 0.0 and abs(y) <= self.args.corridor_half_width

    def obstacle_sources(self):
        now = self.now_sec()
        sources = []
        if (self.lidar_front.stamp is not None
                and now - self.lidar_front.stamp <= self.args.lidar_timeout
                and self.lidar_front.value is not None):
            sources.append(("LiDAR", float(self.lidar_front.value)))
        if (self.detections.stamp is not None
                and now - self.detections.stamp <= self.args.yolo_timeout
                and self.yolo_in_corridor()):
            sources.append(("YOLO", float(self.detections.value["distance_m"])))
        sources.sort(key=lambda item: item[1])
        return sources

    def status_line(self, label, holder):
        return f"{label:<22} age={fmt_age(self.age(holder)):<7} value={holder.value}"

    def print_snapshot(self):
        if self.args.no_clear is False and os.isatty(1):
            os.system("clear")

        raw = cmd_fields(self.cmd_raw.value)
        final = cmd_fields(self.cmd_final.value)
        ppd = self.pp_debug.value or {}
        ctrld = self.control_debug.value or {}
        sources = self.obstacle_sources()
        closest_src = sources[0][0] if sources else "--"
        closest_d = sources[0][1] if sources else None
        det = self.detections.value or {}

        print("Pure Pursuit Decision Monitor")
        print(f"elapsed={self.now_sec() - self.start:.1f}s  "
              f"period={self.args.period:.2f}s  "
              f"corridor_half_width={self.args.corridor_half_width:.2f}m "
              f"({self.args.corridor_source})")
        print("=" * 78)

        print("[1] State / Freshness")
        print(f"mode={self.mode.value or '--'} ({fmt_age(self.age(self.mode))})  "
              f"behavior={self.behavior.value or '--'} ({fmt_age(self.age(self.behavior))})  "
              f"maneuver={self.maneuver_status.value or '--'} "
              f"({fmt_age(self.age(self.maneuver_status))})")
        print(f"cmd_raw age={fmt_age(self.age(self.cmd_raw))}  "
              f"cmd_final age={fmt_age(self.age(self.cmd_final))}  "
              f"pp_debug age={fmt_age(self.age(self.pp_debug))}")
        print()

        print("[2] Reference Path Geometry")
        print(f"cte={fmt_float(parse_float(ppd, 'cte_m'), 'm')}  "
              f"path_error_topic={fmt_float(self.path_error.value, 'm')} "
              f"({fmt_age(self.age(self.path_error))})")
        print(f"remaining={fmt_float(parse_float(ppd, 'remaining_m'), 'm')}  "
              f"proj_s={fmt_float(parse_float(ppd, 'proj_s_m'), 'm')}  "
              f"lookahead={fmt_float(parse_float(ppd, 'lookahead_m'), 'm')}")
        print(f"target=({fmt_float(parse_float(ppd, 'target_x_m'), 'm')}, "
              f"{fmt_float(parse_float(ppd, 'target_y_m'), 'm')})")
        print()

        print("[3] Steering Decision")
        print(f"pure_pursuit bicycle steer="
              f"{fmt_float(parse_float(ppd, 'pp_steer_deg'), 'deg', 2)}")
        print(f"cte_pid_trim={fmt_float(parse_float(ppd, 'pid_trim_deg'), 'deg', 2)}  "
              f"lane_trim={fmt_float(parse_float(ppd, 'lane_trim_deg'), 'deg', 2)}  "
              f"final_steer={fmt_float(parse_float(ppd, 'final_steer_deg'), 'deg', 2)}")
        print(f"lane_dev={fmt_float(self.lane_dev.value, 'm')} "
              f"({fmt_age(self.age(self.lane_dev))})")
        print()

        print("[4] Speed / Command Output")
        if raw:
            print(f"raw:   speed={raw['speed_mmps']:.0f}mm/s "
                  f"({raw['speed_mps']:.3f}m/s)  "
                  f"steer={raw['steer_deg']:.2f}deg  "
                  f"state={raw['state']} flag={raw['flag']}")
        else:
            print("raw:   --")
        if final:
            print(f"final: speed={final['speed_mmps']:.0f}mm/s "
                  f"({final['speed_mps']:.3f}m/s)  "
                  f"steer={final['steer_deg']:.2f}deg  "
                  f"state={final['state']} flag={final['flag']}")
        else:
            print("final: --")
        print(f"control_reason={ctrld.get('reason', ctrld.get('_message', '--'))}  "
              f"obstacle_stop={self.obstacle_stop.value} "
              f"({fmt_age(self.age(self.obstacle_stop))})")
        print()

        print("[5] Obstacle Decision Inputs")
        print(f"effective closest source={closest_src}  "
              f"distance={fmt_float(closest_d, 'm')}")
        print(f"obstacle_distance_topic={fmt_float(self.obstacle_distance.value, 'm')} "
              f"({fmt_age(self.age(self.obstacle_distance))})")
        print(f"LiDAR front corridor min={fmt_float(self.lidar_front.value, 'm')}  "
              f"points_in_corridor={self.lidar_cluster_count.value}  "
              f"age={fmt_age(self.age(self.lidar_front))}")
        print(f"YOLO cls={det.get('class_id', '--')}  "
              f"dist={fmt_float(det.get('distance_m'), 'm')}  "
              f"angle={fmt_float(det.get('angle_deg'), 'deg', 1)}  "
              f"conf={fmt_float(det.get('confidence'), '', 2)}  "
              f"in_front_corridor={self.yolo_in_corridor()}  "
              f"age={fmt_age(self.age(self.detections))}")
        print(f"nudge_possible={self.nudge.value} "
              f"({fmt_age(self.age(self.nudge))})  "
              f"opposite_clear={self.opposite.value} "
              f"({fmt_age(self.age(self.opposite))})")
        print()

        print("[6] Quick Interpretation")
        notes = []
        if raw is None:
            notes.append("No /path_tracker/cmd_raw yet: pure_pursuit is idle "
                         "(missing ego_pose/reference_path or at startup).")
        if final and raw and abs(final["speed_mmps"] - raw["speed_mmps"]) > 1.0:
            notes.append("Final speed differs from raw: obstacle gate or safety "
                         "logic modified the command.")
        if parse_float(ppd, "final_steer_deg") is not None:
            steer = abs(parse_float(ppd, "final_steer_deg"))
            if steer >= self.args.steer_saturation_deg:
                notes.append("Steering near saturation: path curvature, yaw, "
                             "CTE/lane gain, or physical steering limit may dominate.")
        if self.obstacle_stop.value:
            notes.append(f"Obstacle stop active. Closest classified source: "
                         f"{closest_src}.")
        if self.lane_dev.value is None:
            notes.append("No lane correction input received yet.")
        if not notes:
            notes.append("No obvious gate override detected in the latest snapshot.")
        for note in notes:
            print(f"- {note}")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Monitor pure pursuit, lane trim, obstacle sources, and final commands.")
    parser.add_argument("--period", type=float, default=0.5,
                        help="Screen refresh period in seconds. Default: 0.5")
    parser.add_argument("--corridor-half-width", type=float, default=None,
                        help=("Front corridor half width for LiDAR/YOLO source classification. "
                              "Default: read obstacle_reaction_node once, fallback 0.30"))
    parser.add_argument("--yolo-confidence", type=float, default=0.4,
                        help="Minimum YOLO confidence treated as valid. Default: 0.4")
    parser.add_argument("--yolo-timeout", type=float, default=0.5,
                        help="YOLO freshness timeout in seconds. Default: 0.5")
    parser.add_argument("--lidar-timeout", type=float, default=1.0,
                        help="LiDAR freshness timeout in seconds. Default: 1.0")
    parser.add_argument("--steer-saturation-deg", type=float, default=10.5,
                        help="Warn when abs(final_steer_deg) is above this value.")
    parser.add_argument("--no-clear", action="store_true",
                        help="Do not clear the terminal between snapshots.")
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = PurePursuitDecisionMonitor(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
