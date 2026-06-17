#!/usr/bin/env python3
"""Monitor all odometry-related ROS 2 topics.

Run:
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 tools/monitor_odometry_topics.py

The monitor always lists the known odometry candidates below, subscribes to
every nav_msgs/msg/Odometry topic it discovers, and reports name-matched
non-Odometry topics such as topics containing "odom".
"""

import argparse
import math
import os
import sys
from dataclasses import dataclass

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


ODOMETRY_TYPE = "nav_msgs/msg/Odometry"
DEFAULT_ODOMETRY_TOPICS = (
    "/wheel/odom",
    "/odometry/gps",
    "/odometry/filtered",
    "/odometry/global",
    "/odom",
)


@dataclass
class TopicState:
    topic_type: str
    expected: bool = False
    count: int = 0
    first_seen_sec: float = 0.0
    last_seen_sec: float = 0.0
    frame_id: str = ""
    child_frame_id: str = ""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw_deg: float = 0.0
    linear_x: float = 0.0
    angular_z: float = 0.0


class OdometryTopicMonitor(Node):
    def __init__(
        self,
        refresh_period_sec,
        print_period_sec,
        include_name_match,
        expected_topics,
    ):
        super().__init__("odometry_topic_monitor")
        self.include_name_match = include_name_match
        self.states = {}
        self.subscriptions_by_topic = {}
        self.related_non_odom = {}

        for topic_name in expected_topics:
            self.subscribe_to_odom(topic_name, expected=True)

        self.create_timer(refresh_period_sec, self.refresh_topics)
        self.create_timer(print_period_sec, self.print_snapshot)
        self.refresh_topics()

    def subscribe_to_odom(self, topic_name, expected=False):
        if topic_name not in self.states:
            self.states[topic_name] = TopicState(
                topic_type=ODOMETRY_TYPE,
                expected=expected,
            )
        elif expected:
            self.states[topic_name].expected = True

        if topic_name not in self.subscriptions_by_topic:
            self.subscriptions_by_topic[topic_name] = self.create_subscription(
                Odometry,
                topic_name,
                lambda msg, topic=topic_name: self.on_odom(topic, msg),
                10,
            )
            label = "expected" if expected else "discovered"
            self.get_logger().info(
                f"subscribed ({label}): {topic_name} ({ODOMETRY_TYPE})"
            )

    def refresh_topics(self):
        for topic_name, topic_types in self.get_topic_names_and_types():
            is_odom_type = ODOMETRY_TYPE in topic_types
            is_name_match = "odom" in topic_name.lower()

            if is_odom_type:
                self.subscribe_to_odom(topic_name)
            elif self.include_name_match and is_name_match:
                self.related_non_odom[topic_name] = ", ".join(topic_types)

        live_topics = {name for name, _ in self.get_topic_names_and_types()}
        for topic_name in list(self.related_non_odom):
            if topic_name not in live_topics:
                del self.related_non_odom[topic_name]

    def on_odom(self, topic_name, msg):
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        state = self.states[topic_name]
        if state.count == 0:
            state.first_seen_sec = now_sec

        state.count += 1
        state.last_seen_sec = now_sec
        state.frame_id = msg.header.frame_id
        state.child_frame_id = msg.child_frame_id
        state.x = msg.pose.pose.position.x
        state.y = msg.pose.pose.position.y
        state.z = msg.pose.pose.position.z
        state.yaw_deg = quaternion_to_yaw_deg(msg.pose.pose.orientation)
        state.linear_x = msg.twist.twist.linear.x
        state.angular_z = msg.twist.twist.angular.z

    def print_snapshot(self):
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        clear_screen()
        print("Odometry topic monitor")
        print("======================")
        print("Known topics stay listed even before the first message arrives.")
        print("")

        if self.states:
            print(
                f"{'topic':<28} {'state':<10} {'frames':<19} {'age':>6} {'hz':>6} "
                f"{'x':>9} {'y':>9} {'yaw':>8} {'vx':>8} {'wz':>8}"
            )
            print("-" * 122)
            for topic_name in sorted(self.states):
                state = self.states[topic_name]
                if state.count == 0:
                    status = "--"
                    frames = "--"
                    age = "--"
                    hz = "--"
                    x = y = yaw = vx = wz = "--"
                else:
                    status = "rx"
                    frames = f"{state.frame_id}->{state.child_frame_id}"
                    age = f"{now_sec - state.last_seen_sec:.2f}"
                    span = max(state.last_seen_sec - state.first_seen_sec, 1e-9)
                    hz = f"{state.count / span:.1f}" if state.count > 1 else "--"
                    x = f"{state.x:.3f}"
                    y = f"{state.y:.3f}"
                    yaw = f"{state.yaw_deg:.1f}"
                    vx = f"{state.linear_x:.3f}"
                    wz = f"{state.angular_z:.3f}"

                print(
                    f"{topic_name:<28} {status:<10} {frames:<19.19} {age:>6} {hz:>6} "
                    f"{x:>9} {y:>9} {yaw:>8} {vx:>8} {wz:>8}"
                )
        else:
            print("No nav_msgs/msg/Odometry topics discovered yet.")

        if self.related_non_odom:
            print("")
            print("Name-matched non-Odometry topics")
            print("--------------------------------")
            for topic_name in sorted(self.related_non_odom):
                print(f"{topic_name}: {self.related_non_odom[topic_name]}")

        print("")
        print("Ctrl-C to exit.")
        sys.stdout.flush()


def quaternion_to_yaw_deg(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def clear_screen():
    if sys.stdout.isatty():
        os.system("clear")


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Monitor all discovered ROS 2 odometry-related topics."
    )
    parser.add_argument(
        "--refresh-period",
        type=float,
        default=1.0,
        help="ROS graph rediscovery period in seconds. Default: 1.0",
    )
    parser.add_argument(
        "--print-period",
        type=float,
        default=1.0,
        help="Screen update period in seconds. Default: 1.0",
    )
    parser.add_argument(
        "--odom-only",
        action="store_true",
        help="Hide non-Odometry topics whose names contain 'odom'.",
    )
    parser.add_argument(
        "--expected-topic",
        action="append",
        default=[],
        help=(
            "Extra Odometry topic to always list even if it has no publisher. "
            "Can be used more than once."
        ),
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None)
    node = OdometryTopicMonitor(
        refresh_period_sec=args.refresh_period,
        print_period_sec=args.print_period,
        include_name_match=not args.odom_only,
        expected_topics=unique_topics(
            list(DEFAULT_ODOMETRY_TOPICS) + args.expected_topic
        ),
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def unique_topics(topic_names):
    seen = set()
    ordered = []
    for topic_name in topic_names:
        if not topic_name:
            continue
        normalized = topic_name if topic_name.startswith("/") else f"/{topic_name}"
        if normalized in seen:
            continue
        seen.add(normalized)
        ordered.append(normalized)
    return ordered


if __name__ == "__main__":
    main(sys.argv[1:])
