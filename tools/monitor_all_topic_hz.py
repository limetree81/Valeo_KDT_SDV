#!/usr/bin/env python3
"""Monitor and optionally record Hz for every published ROS 2 topic.

Run live:
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 tools/monitor_all_topic_hz.py

Record CSV while running a launch or ros2 bag play:
    python3 tools/monitor_all_topic_hz.py --csv /tmp/topic_hz.csv
    python3 tools/monitor_all_topic_hz.py --duration 60 --csv /tmp/topic_hz.csv

The script is standalone. It is not wired into any launch file.
"""

import argparse
import csv
import os
import re
import sys
from collections import deque
from dataclasses import dataclass, field

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message


DEFAULT_EXCLUDE_REGEX = r"^/(rosout|parameter_events)$"


@dataclass
class TopicState:
    topic_type: str
    count: int = 0
    first_seen_sec: float = 0.0
    last_seen_sec: float = 0.0
    window_times: deque = field(default_factory=deque)
    error: str = ""


class AllTopicHzMonitor(Node):
    def __init__(
        self,
        refresh_period_sec,
        print_period_sec,
        window_sec,
        csv_path,
        csv_period_sec,
        include_regex,
        exclude_regex,
    ):
        super().__init__("all_topic_hz_monitor")
        self.window_sec = window_sec
        self.include_re = re.compile(include_regex) if include_regex else None
        self.exclude_re = re.compile(exclude_regex) if exclude_regex else None
        self.states = {}
        self.subscriptions_by_topic = {}
        self.start_sec = self.now_sec()

        self.csv_file = None
        self.csv_writer = None
        if csv_path:
            self.csv_file = open(csv_path, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(
                [
                    "time_sec",
                    "elapsed_sec",
                    "topic",
                    "type",
                    "state",
                    "publishers",
                    "count",
                    "total_hz",
                    "window_hz",
                    "last_age_sec",
                ]
            )
            self.csv_file.flush()
            self.get_logger().info(f"recording topic Hz CSV: {csv_path}")

        self.create_timer(refresh_period_sec, self.refresh_topics)
        self.create_timer(print_period_sec, self.print_snapshot)
        if self.csv_writer:
            self.create_timer(csv_period_sec, self.write_csv_snapshot)
        self.refresh_topics()

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def refresh_topics(self):
        for topic_name, topic_types in self.get_topic_names_and_types():
            if not self.should_monitor(topic_name):
                continue
            if not topic_types:
                continue
            if len(topic_types) > 1:
                self.ensure_state(
                    topic_name,
                    ",".join(topic_types),
                    error="multiple types on one topic",
                )
                continue
            self.subscribe_to_topic(topic_name, topic_types[0])

    def should_monitor(self, topic_name):
        if self.include_re and not self.include_re.search(topic_name):
            return False
        if self.exclude_re and self.exclude_re.search(topic_name):
            return False
        return True

    def ensure_state(self, topic_name, topic_type, error=""):
        if topic_name not in self.states:
            self.states[topic_name] = TopicState(topic_type=topic_type, error=error)
        elif error:
            self.states[topic_name].error = error
        return self.states[topic_name]

    def subscribe_to_topic(self, topic_name, topic_type):
        state = self.ensure_state(topic_name, topic_type)
        if topic_name in self.subscriptions_by_topic or state.error:
            return

        try:
            msg_type = get_message(topic_type)
        except (AttributeError, ModuleNotFoundError, ValueError) as exc:
            state.error = f"type import failed: {exc}"
            self.get_logger().warn(f"skip {topic_name} ({topic_type}): {state.error}")
            return

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        try:
            self.subscriptions_by_topic[topic_name] = self.create_subscription(
                msg_type,
                topic_name,
                lambda msg, topic=topic_name: self.on_message(topic),
                qos,
            )
        except Exception as exc:
            state.error = f"subscription failed: {exc}"
            if rclpy.ok():
                self.get_logger().warn(
                    f"skip {topic_name} ({topic_type}): {state.error}"
                )
            return
        self.get_logger().info(f"subscribed: {topic_name} ({topic_type})")

    def on_message(self, topic_name):
        now_sec = self.now_sec()
        state = self.states[topic_name]
        if state.count == 0:
            state.first_seen_sec = now_sec
        state.count += 1
        state.last_seen_sec = now_sec
        state.window_times.append(now_sec)
        self.prune_window(state, now_sec)

    def prune_window(self, state, now_sec):
        cutoff = now_sec - self.window_sec
        while state.window_times and state.window_times[0] < cutoff:
            state.window_times.popleft()

    def metrics_for(self, topic_name, now_sec):
        state = self.states[topic_name]
        self.prune_window(state, now_sec)
        publisher_count = self.count_publishers(topic_name)

        if state.error:
            return state, "error", publisher_count, "", "", ""
        if state.count == 0:
            return state, "--", publisher_count, "", "", ""

        total_span = max(state.last_seen_sec - state.first_seen_sec, 1e-9)
        total_hz = (state.count - 1) / total_span if state.count > 1 else 0.0

        if len(state.window_times) > 1:
            window_span = max(state.window_times[-1] - state.window_times[0], 1e-9)
            window_hz = (len(state.window_times) - 1) / window_span
        else:
            window_hz = 0.0

        last_age = now_sec - state.last_seen_sec
        return state, "rx", publisher_count, total_hz, window_hz, last_age

    def print_snapshot(self):
        now_sec = self.now_sec()
        clear_screen()
        print("All topic Hz monitor")
        print("====================")
        print(f"Window: {self.window_sec:.1f}s. Ctrl-C to exit.")
        print("")

        if not self.states:
            print("No matching published topics discovered yet.")
            sys.stdout.flush()
            return

        print(
            f"{'topic':<42} {'type':<34} {'state':<7} {'pub':>3} "
            f"{'count':>8} {'hz_win':>8} {'hz_total':>9} {'age':>7}"
        )
        print("-" * 126)
        for topic_name in sorted(self.states):
            state, status, publishers, total_hz, window_hz, last_age = self.metrics_for(
                topic_name, now_sec
            )
            if status == "error":
                count = "--"
                hz_win = "--"
                hz_total = "--"
                age = "--"
            elif status == "--":
                count = "--"
                hz_win = "--"
                hz_total = "--"
                age = "--"
            else:
                count = str(state.count)
                hz_win = f"{window_hz:.2f}"
                hz_total = f"{total_hz:.2f}"
                age = f"{last_age:.2f}"

            print(
                f"{topic_name:<42.42} {state.topic_type:<34.34} {status:<7} "
                f"{publishers:>3} {count:>8} {hz_win:>8} {hz_total:>9} {age:>7}"
            )
            if state.error:
                print(f"  error: {state.error}")

        sys.stdout.flush()

    def write_csv_snapshot(self):
        now_sec = self.now_sec()
        elapsed_sec = now_sec - self.start_sec
        for topic_name in sorted(self.states):
            state, status, publishers, total_hz, window_hz, last_age = self.metrics_for(
                topic_name, now_sec
            )
            self.csv_writer.writerow(
                [
                    f"{now_sec:.6f}",
                    f"{elapsed_sec:.6f}",
                    topic_name,
                    state.topic_type,
                    status,
                    publishers,
                    state.count,
                    f"{total_hz:.6f}" if total_hz != "" else "",
                    f"{window_hz:.6f}" if window_hz != "" else "",
                    f"{last_age:.6f}" if last_age != "" else "",
                ]
            )
        self.csv_file.flush()

    def destroy_node(self):
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None
        super().destroy_node()


def clear_screen():
    if sys.stdout.isatty():
        os.system("clear")


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Monitor and record Hz for all published ROS 2 topics."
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
        "--window",
        type=float,
        default=5.0,
        help="Rolling Hz window in seconds. Default: 5.0",
    )
    parser.add_argument(
        "--csv",
        default="",
        help="Write periodic Hz snapshots to this CSV path.",
    )
    parser.add_argument(
        "--csv-period",
        type=float,
        default=1.0,
        help="CSV snapshot period in seconds. Default: 1.0",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Stop after this many seconds. 0 means run until Ctrl-C. Default: 0",
    )
    parser.add_argument(
        "--include-regex",
        default="",
        help="Only monitor topics whose names match this regex.",
    )
    parser.add_argument(
        "--exclude-regex",
        default=DEFAULT_EXCLUDE_REGEX,
        help=(
            "Skip topics whose names match this regex. "
            f"Default: {DEFAULT_EXCLUDE_REGEX}"
        ),
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    rclpy.init(args=None)
    node = AllTopicHzMonitor(
        refresh_period_sec=args.refresh_period,
        print_period_sec=args.print_period,
        window_sec=args.window,
        csv_path=args.csv,
        csv_period_sec=args.csv_period,
        include_regex=args.include_regex,
        exclude_regex=args.exclude_regex,
    )
    try:
        if args.duration > 0.0:
            end_sec = node.start_sec + args.duration
            while rclpy.ok() and node.now_sec() < end_sec:
                rclpy.spin_once(node, timeout_sec=0.1)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])
