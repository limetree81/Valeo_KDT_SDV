#!/usr/bin/env python3
"""Live monitor for lane-based localization correction.

This is a standalone debugging tool. It does not publish commands or modify the
running stack.

Usage:
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 tools/monitor_lane_localization.py
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def project_left_normal(path, px, py):
    if len(path) < 2:
        return None
    best = None
    arclen = 0.0
    best_s = 0.0
    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        if seg2 <= 0.0:
            continue
        seglen = math.sqrt(seg2)
        t = ((px - ax) * dx + (py - ay) * dy) / seg2
        t = max(0.0, min(1.0, t))
        cx, cy = ax + t * dx, ay + t * dy
        dist = math.hypot(px - cx, py - cy)
        if best is None or dist < best[0]:
            nx, ny = -dy / seglen, dx / seglen
            best = (dist, cx, cy, nx, ny)
            best_s = arclen + t * seglen
        arclen += seglen
    if best is None:
        return None
    dist, cx, cy, nx, ny = best
    signed_lat = (px - cx) * nx + (py - cy) * ny
    return {
        "x": cx,
        "y": cy,
        "nx": nx,
        "ny": ny,
        "lat": signed_lat,
        "abs_lat": abs(signed_lat),
        "s": best_s,
        "dist": dist,
    }


class Timed:
    def __init__(self):
        self.value = None
        self.t = None

    def set(self, value):
        self.value = value
        self.t = time.monotonic()

    def age(self):
        if self.t is None:
            return None
        return time.monotonic() - self.t


def fmt_age(age):
    if age is None:
        return "never"
    if age < 1.0:
        return "%.0fms" % (age * 1000.0)
    return "%.1fs" % age


def fmt_float(value, unit="", width=8):
    if value is None or not math.isfinite(value):
        return " " * (width - 3) + "n/a"
    return f"{value:{width}.3f}{unit}"


def input_state(timed, stale_after_s=None):
    age = timed.age()
    if timed.value is None:
        return "MISSING"
    if stale_after_s is not None and age is not None and age > stale_after_s:
        return "STALE"
    return "OK"


def param_value_to_python(value):
    if value.type == ParameterType.PARAMETER_BOOL:
        return value.bool_value
    if value.type == ParameterType.PARAMETER_INTEGER:
        return value.integer_value
    if value.type == ParameterType.PARAMETER_DOUBLE:
        return value.double_value
    if value.type == ParameterType.PARAMETER_STRING:
        return value.string_value
    if value.type == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return list(value.double_array_value)
    if value.type == ParameterType.PARAMETER_INTEGER_ARRAY:
        return list(value.integer_array_value)
    return None


class LaneLocalizationMonitor(Node):
    PARAM_NAMES = [
        "lane_correct_enable",
        "lane_correct_timeout_s",
        "lane_correct_alpha",
        "lane_correct_max_rate_mps",
        "lane_correct_max_m",
        "lane_dev_sign",
        "gps_lever_forward_m",
        "gps_lever_left_m",
        "input_topic",
    ]

    def __init__(self, args):
        super().__init__("lane_localization_monitor")
        self.args = args
        self.raw = Timed()
        self.ego = Timed()
        self.lane = Timed()
        self.path = Timed()
        self.params = {}
        self.param_client = self.create_client(GetParameters, args.odom_node + "/get_parameters")
        self.pending_param_request = None

        self.create_subscription(Odometry, args.raw_topic, self.on_raw, 10)
        self.create_subscription(PoseStamped, args.ego_topic, self.on_ego, 10)
        self.create_subscription(Float32, args.lane_topic, self.on_lane, 10)
        self.create_subscription(Path, args.path_topic, self.on_path, 10)

        self.create_timer(args.period, self.print_status)
        self.create_timer(1.0, self.poll_params)

    def on_raw(self, msg):
        self.raw.set({
            "x": msg.pose.pose.position.x,
            "y": msg.pose.pose.position.y,
            "yaw": yaw_from_quat(msg.pose.pose.orientation),
            "frame": msg.header.frame_id,
        })

    def on_ego(self, msg):
        self.ego.set({
            "x": msg.pose.position.x,
            "y": msg.pose.position.y,
            "yaw": yaw_from_quat(msg.pose.orientation),
            "frame": msg.header.frame_id,
        })

    def on_lane(self, msg):
        self.lane.set(float(msg.data))

    def on_path(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.path.set({"points": pts, "frame": msg.header.frame_id})

    def poll_params(self):
        if self.pending_param_request is not None:
            if not self.pending_param_request.done():
                return
            try:
                result = self.pending_param_request.result()
                self.params = {
                    name: param_value_to_python(value)
                    for name, value in zip(self.PARAM_NAMES, result.values)
                }
            except Exception as exc:
                self.params = {"error": str(exc)}
            self.pending_param_request = None

        if not self.param_client.service_is_ready():
            self.param_client.wait_for_service(timeout_sec=0.0)
            return
        req = GetParameters.Request()
        req.names = self.PARAM_NAMES
        self.pending_param_request = self.param_client.call_async(req)

    def correction_vector(self):
        if self.raw.value is None or self.ego.value is None:
            return None
        dx = self.ego.value["x"] - self.raw.value["x"]
        dy = self.ego.value["y"] - self.raw.value["y"]
        return dx, dy, math.hypot(dx, dy)

    def projection(self, pose):
        if self.path.value is None or pose is None:
            return None
        return project_left_normal(self.path.value["points"], pose["x"], pose["y"])

    def status_flags(self, lane_age, corr_mag, ego_proj, raw_lat, ego_lat, residual):
        flags = []
        enable = self.params.get("lane_correct_enable")
        timeout = self.params.get("lane_correct_timeout_s", 0.5)
        if enable is False:
            flags.append("OFF:param")
        elif enable is True:
            flags.append("ON:param")
        else:
            flags.append("param:unknown")
        if self.raw.value is None:
            flags.append("NO_RAW")
        if self.ego.value is None:
            flags.append("NO_EGO")
        if self.path.value is None:
            flags.append("NO_PATH")
        if self.lane.value is None:
            flags.append("NO_LANE")
        elif lane_age is not None and lane_age > float(timeout):
            flags.append("LANE_STALE")
        if corr_mag is not None and corr_mag < 0.01 and enable is True:
            flags.append("CORR_ZERO")
        if corr_mag is not None and corr_mag >= self.args.large_correction_m:
            flags.append("LARGE_SHIFT")
        if raw_lat is not None and abs(raw_lat) >= self.args.large_correction_m:
            flags.append("RAW_FAR_FROM_PATH")
        if residual is not None and abs(residual) <= self.args.residual_ok_m:
            flags.append("LANE_MATCHED")
        if raw_lat is not None and ego_lat is not None:
            if abs(raw_lat) >= self.args.large_correction_m and abs(ego_lat) < abs(raw_lat) * 0.5:
                flags.append("GPS_DRIFT_MASKED_BY_LANE")
        if ego_proj is None and self.path.value is not None:
            flags.append("PATH_EMPTY")
        return " ".join(flags)

    def print_status(self):
        raw = self.raw.value
        ego = self.ego.value
        lane_age = self.lane.age()
        path_age = self.path.age()
        corr = self.correction_vector()
        if corr is None:
            dx = dy = corr_mag = None
        else:
            dx, dy, corr_mag = corr

        raw_proj = self.projection(raw)
        ego_proj = self.projection(ego)
        raw_lat = None if raw_proj is None else raw_proj["lat"]
        ego_lat = None if ego_proj is None else ego_proj["lat"]

        lane_raw = self.lane.value
        lane_sign = self.params.get("lane_dev_sign")
        lane_left = None
        if lane_raw is not None and isinstance(lane_sign, (int, float)):
            lane_left = float(lane_sign) * lane_raw
        residual = None
        if ego_lat is not None and lane_left is not None:
            residual = ego_lat - lane_left

        if not self.args.no_clear:
            print("\033[2J\033[H", end="")

        print("Lane Localization Monitor")
        print("time=%s  odom_node=%s" % (
            time.strftime("%H:%M:%S"),
            self.args.odom_node,
        ))
        print()
        timeout = float(self.params.get("lane_correct_timeout_s", 0.5))
        print("Inputs")
        print("  GPS/EKF raw pose       %-7s  %s" % (
            input_state(self.raw), self.args.raw_topic))
        print("  corrected ego pose     %-7s  %s" % (
            input_state(self.ego), self.args.ego_topic))
        print("  camera lane offset     %-7s  %s" % (
            input_state(self.lane, timeout), self.args.lane_topic))
        print("  active reference path  %-7s  %s  points=%s" % (
            input_state(self.path),
            self.args.path_topic,
            "n/a" if self.path.value is None else len(self.path.value["points"]),
        ))
        if self.args.show_age:
            print("  ages: raw=%s ego=%s lane=%s path=%s" % (
                fmt_age(self.raw.age()), fmt_age(self.ego.age()),
                fmt_age(lane_age), fmt_age(path_age)))
        print()
        print("Runtime parameters that matter")
        if "error" in self.params:
            print("  error:", self.params["error"])
        elif not self.params:
            print("  waiting for parameter service...")
        else:
            print("  lane_correct_enable      %r" % self.params.get("lane_correct_enable"))
            print("  lane_dev_sign            %r  (camera value * this = left-positive lane offset)" %
                  self.params.get("lane_dev_sign"))
            print("  max correction           %rm" % self.params.get("lane_correct_max_m"))
            print("  max correction rate      %rm/s" % self.params.get("lane_correct_max_rate_mps"))
            print("  lever arm fwd,left       %r, %r m" % (
                self.params.get("gps_lever_forward_m"),
                self.params.get("gps_lever_left_m"),
            ))
        print()
        print("Applied localization shift: corrected ego - GPS/EKF raw")
        print("  map_dx=%s  map_dy=%s  shift_size=%s" % (
            fmt_float(dx, "m"),
            fmt_float(dy, "m"),
            fmt_float(corr_mag, "m"),
        ))
        print()
        print("Lane/path comparison, left-positive metres")
        print("  GPS/EKF raw vs reference path       %s" % fmt_float(raw_lat, "m"))
        print("  corrected ego vs reference path     %s" % fmt_float(ego_lat, "m"))
        print("  camera raw lane offset              %s" % fmt_float(lane_raw, "m"))
        print("  camera lane offset after sign       %s" % fmt_float(lane_left, "m"))
        print("  mismatch: corrected ego - camera    %s" % fmt_float(residual, "m"))
        print()
        print("Plain reading")
        print("  %s" % self.plain_reading(raw_lat, ego_lat, lane_left, residual, corr_mag))
        print()
        print("Status flags")
        print("  " + self.status_flags(lane_age, corr_mag, ego_proj, raw_lat, ego_lat, residual))
        print()
        print("Meaning")
        print("  GPS/EKF raw vs reference path    = where GPS/EKF says the car is relative to the chosen HD path.")
        print("  corrected ego vs reference path  = where /ego_pose is after odom_to_ego correction.")
        print("  camera lane offset after sign    = what the camera says relative to the visible lane center.")
        print("  mismatch                         = near 0 only means ego was forced to match camera laterally.")
        print("                                     It does NOT prove the chosen HD path is the real lane.")

    def plain_reading(self, raw_lat, ego_lat, lane_left, residual, corr_mag):
        if self.raw.value is None or self.ego.value is None:
            return "waiting for raw and corrected ego poses."
        if self.path.value is None:
            return "no /reference_path yet, so lane_correct cannot prove anything."
        if self.lane.value is None:
            return "no camera lane value yet."
        if raw_lat is None or ego_lat is None:
            return "path projection failed."
        parts = []
        if corr_mag is not None and corr_mag >= self.args.large_correction_m:
            parts.append(
                "Large %.2fm correction is active; GPS/EKF and corrected ego disagree strongly." % corr_mag
            )
        if abs(raw_lat) >= self.args.large_correction_m:
            parts.append(
                "GPS/EKF is %.2fm from the selected HD path, so the selected path may be an adjacent/wrong lane or GPS is drifting hard." % raw_lat
            )
        if residual is not None and abs(residual) <= self.args.residual_ok_m:
            parts.append(
                "Corrected ego matches the camera lane offset (%.3fm residual)." % residual
            )
        if parts:
            return " ".join(parts)
        return (
            "Correction is small and corrected ego does not show a large camera/path mismatch."
        )


def parse_args():
    parser = argparse.ArgumentParser(
        description="Monitor odom_to_ego lane localization correction without modifying the stack."
    )
    parser.add_argument("--period", type=float, default=0.5)
    parser.add_argument("--raw-topic", default="/odometry/global")
    parser.add_argument("--ego-topic", default="/ego_pose")
    parser.add_argument("--lane-topic", default="/lane/center_deviation")
    parser.add_argument("--path-topic", default="/reference_path")
    parser.add_argument("--odom-node", default="/odom_to_ego_node")
    parser.add_argument(
        "--large-correction-m", type=float, default=2.0,
        help="Warn when raw path error or applied correction exceeds this value."
    )
    parser.add_argument(
        "--residual-ok-m", type=float, default=0.10,
        help="Treat corrected-ego-vs-camera residual below this as matched."
    )
    parser.add_argument("--show-age", action="store_true")
    parser.add_argument("--no-clear", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = LaneLocalizationMonitor(args)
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
