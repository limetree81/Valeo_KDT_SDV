# SCAFFOLD — 소유자 검토 대기, 하드웨어/토픽 연결 가정, 실차 미검증
"""behavior_fsm_node — operating-mode + behavior state machine (scaffold).

Implements the report §3.5.2 "운영모드 상태기계 + MRM":
  - Operating mode: NORMAL(Heavy) -> LIGHT(overload) -> LIDAR_ONLY -> STOP,
    driven by GPU/inference load (with hysteresis + cooldown) and sensor health.
  - Behavior:      LANE_FOLLOW -> OBSTACLE_STOP -> NUDGE/OVERTAKE -> RESUME.
  - Publishes /current_mode, /behavior_state, /fail_safe_event and logs every
    AUTO->STOP disengagement.

All numeric thresholds come from report §3.5.2 (verified in docs/project-report.md)
and are exposed as parameters. Values NOT specified in the report are parameters
defaulted conservatively and flagged "확인 필요". Inputs that have no live topic
are treated as unknown (None) — the FSM holds rather than inventing a value.

The DBC (can/valeo_project_can.dbc) is the source of truth for Event/Reason/Level
codes; this node resolves names<->ints via CanCodec, never hand-copied tables.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from sensor_msgs.msg import LaserScan, Image
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue

from valeo_can_bridge.can_codec import CanCodec


# Mode <-> DBC Fail_Safe_Level_Event name (codes resolved from DBC at runtime).
MODE_LEVEL_NAME = {
    "NORMAL": "Heavy_Normal",
    "LIGHT": "Light_Overload",
    "LIDAR_ONLY": "LiDAR_Only",
    "STOP": "Emergency_Stop",
}
_MODE_RANK = {"NORMAL": 1, "LIGHT": 2, "LIDAR_ONLY": 3, "STOP": 4}


class OperatingModeFSM:
    """Pure FSM (no ROS). Time is passed in as float seconds for testability."""

    def __init__(self, to_light_gpu=85.0, to_light_lat_ms=150.0,
                 to_lidar_gpu=95.0, to_lidar_lat_ms=300.0,
                 recover_gpu=60.0, recover_cpu=55.0, recover_temp_c=70.0,
                 recover_lat_ms=90.0, cooldown_s=3.0):
        self.to_light_gpu = to_light_gpu
        self.to_light_lat_ms = to_light_lat_ms
        self.to_lidar_gpu = to_lidar_gpu
        self.to_lidar_lat_ms = to_lidar_lat_ms
        self.recover_gpu = recover_gpu
        self.recover_cpu = recover_cpu
        self.recover_temp_c = recover_temp_c
        self.recover_lat_ms = recover_lat_ms
        self.cooldown_s = cooldown_s

        self.mode = "NORMAL"        # final mode (load + sensor floor)
        self.load_mode = "NORMAL"   # load-driven mode only
        self._last_load_tx = None

    def _recover_ok(self, gpu, cpu, temp, lat):
        if None in (gpu, cpu, temp, lat):
            return False  # cannot confirm recovery without all metrics
        return (gpu < self.recover_gpu and cpu < self.recover_cpu
                and temp < self.recover_temp_c and lat < self.recover_lat_ms)

    def _cooldown_ok(self, now):
        return self._last_load_tx is None or (now - self._last_load_tx) >= self.cooldown_s

    def _set_load(self, mode, now):
        if mode != self.load_mode:
            self.load_mode = mode
            self._last_load_tx = now

    def update(self, now, gpu=None, cpu=None, temp=None, lat=None,
               scan_ok=None, camera_ok=None):
        # --- load-driven mode (metrics): escalation immediate, recovery gated ---
        if gpu is not None and lat is not None:
            if self.load_mode == "NORMAL" and gpu > self.to_light_gpu and lat > self.to_light_lat_ms:
                self._set_load("LIGHT", now)
            elif self.load_mode == "LIGHT" and gpu > self.to_lidar_gpu and lat > self.to_lidar_lat_ms:
                self._set_load("LIDAR_ONLY", now)
            elif self.load_mode in ("LIGHT", "LIDAR_ONLY") \
                    and self._recover_ok(gpu, cpu, temp, lat) and self._cooldown_ok(now):
                self._set_load("LIGHT" if self.load_mode == "LIDAR_ONLY" else "NORMAL", now)

        # --- sensor floor (safety, immediate) ---
        floor = "NORMAL"
        if scan_ok is False:
            floor = "STOP"
        elif camera_ok is False:
            floor = "LIDAR_ONLY"

        # final mode = more restrictive of load and sensor floor
        final = max(self.load_mode, floor, key=lambda m: _MODE_RANK[m])

        event = None
        if final != self.mode:
            event = self._make_event(self.mode, final, gpu, lat, scan_ok, camera_ok)
            self.mode = final
        return self.mode, event

    def _make_event(self, prev, new, gpu, lat, scan_ok, camera_ok):
        level_name = MODE_LEVEL_NAME[new]
        if new == "STOP":
            return {"event": "Sensor_Fail", "reason": "LiDAR_Fail",
                    "level": level_name, "from": prev, "to": new, "disengaged": True}
        if camera_ok is False and new == "LIDAR_ONLY" and _MODE_RANK[self.load_mode] < 3:
            return {"event": "Sensor_Fail", "reason": "Camera_Fail",
                    "level": level_name, "from": prev, "to": new, "disengaged": False}
        if _MODE_RANK[new] > _MODE_RANK[prev]:
            return {"event": "Fail_Safe_Changed", "reason": "GPU_Overload",
                    "level": level_name, "from": prev, "to": new, "disengaged": False}
        return {"event": "Fail_Safe_Changed", "reason": "None",
                "level": level_name, "from": prev, "to": new, "disengaged": False}


class BehaviorFSM:
    """LANE_FOLLOW -> OBSTACLE_STOP -> NUDGE/OVERTAKE -> RESUME (report §3.5.2)."""

    def __init__(self):
        self.state = "LANE_FOLLOW"

    def update(self, obstacle_present=None, opposite_lane_clear=None, nudge_possible=None):
        if self.state == "RESUME":
            self.state = "LANE_FOLLOW"
            return self.state
        if obstacle_present is None:
            return self.state  # unknown -> hold (no fabrication)
        if self.state == "LANE_FOLLOW":
            if obstacle_present:
                self.state = "OBSTACLE_STOP"
        elif self.state == "OBSTACLE_STOP":
            if not obstacle_present:
                self.state = "RESUME"
            elif nudge_possible:
                self.state = "NUDGE"
            elif opposite_lane_clear:
                self.state = "OVERTAKE"
            # else: stop-and-wait (hold)
        elif self.state in ("NUDGE", "OVERTAKE"):
            if not obstacle_present:
                self.state = "RESUME"
        return self.state


class BehaviorFsmNode(Node):
    def __init__(self):
        super().__init__("behavior_fsm_node")

        # Thresholds from report §3.5.2 (verified). Sensor timeouts also §3.5.2.
        self.declare_parameter("to_light_gpu", 85.0)
        self.declare_parameter("to_light_lat_ms", 150.0)
        self.declare_parameter("to_lidar_gpu", 95.0)
        self.declare_parameter("to_lidar_lat_ms", 300.0)
        self.declare_parameter("recover_gpu", 60.0)
        self.declare_parameter("recover_cpu", 55.0)
        self.declare_parameter("recover_temp_c", 70.0)
        self.declare_parameter("recover_lat_ms", 90.0)
        self.declare_parameter("cooldown_s", 3.0)
        self.declare_parameter("scan_timeout_ms", 500.0)    # §3.5.2: /scan 500ms -> stop
        self.declare_parameter("camera_timeout_ms", 200.0)  # §3.5.2: camera 200ms -> LiDAR only
        self.declare_parameter("eval_period_s", 0.1)
        self.declare_parameter("camera_topic", "/image_raw")  # 확인 필요: 실제 카메라 토픽명
        self.declare_parameter("dbc_path", "")

        g = lambda n: self.get_parameter(n).value
        self.mode_fsm = OperatingModeFSM(
            to_light_gpu=g("to_light_gpu"), to_light_lat_ms=g("to_light_lat_ms"),
            to_lidar_gpu=g("to_lidar_gpu"), to_lidar_lat_ms=g("to_lidar_lat_ms"),
            recover_gpu=g("recover_gpu"), recover_cpu=g("recover_cpu"),
            recover_temp_c=g("recover_temp_c"), recover_lat_ms=g("recover_lat_ms"),
            cooldown_s=g("cooldown_s"),
        )
        self.behavior_fsm = BehaviorFSM()
        self.scan_timeout_s = g("scan_timeout_ms") / 1000.0
        self.camera_timeout_s = g("camera_timeout_ms") / 1000.0

        self.codec = CanCodec(g("dbc_path") or None)
        self._name_to_code = self._build_code_maps()

        # Cached inputs (None = no data yet).
        self._gpu = None
        self._cpu = None
        self._temp = None
        self._lat = None
        self._last_scan_t = None
        self._last_camera_t = None

        self.mode_pub = self.create_publisher(String, "/current_mode", 10)
        self.behavior_pub = self.create_publisher(String, "/behavior_state", 10)
        self.event_pub = self.create_publisher(DiagnosticStatus, "/fail_safe_event", 10)

        self.create_subscription(DiagnosticStatus, "/jetson/system", self._on_system, 10)
        self.create_subscription(Float32, "/system_metrics", self._on_metrics, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(Image, g("camera_topic"), self._on_camera, 10)

        self.get_logger().info(
            "behavior_fsm_node (SCAFFOLD): obstacle/lane inputs have no source yet "
            "-> behavior holds LANE_FOLLOW; mode driven by /jetson/system + /scan."
        )
        self.create_timer(g("eval_period_s"), self._evaluate)

    def _build_code_maps(self):
        msg = self.codec.message("Fail_Safe_Event")
        out = {}
        for sig in msg.signals:
            if sig.choices:
                out[sig.name] = {str(v): int(k) for k, v in sig.choices.items()}
        return out

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- input callbacks ---------------------------------------------------

    def _on_system(self, msg: DiagnosticStatus):
        for kv in msg.values:
            try:
                val = float(kv.value)
            except (ValueError, TypeError):
                continue
            if kv.key == "gpu_percent":
                self._gpu = val
            elif kv.key == "cpu_percent":
                self._cpu = val
            elif kv.key == "gpu_temp_c":
                self._temp = val

    def _on_metrics(self, msg: Float32):
        self._lat = msg.data

    def _on_scan(self, _msg: LaserScan):
        self._last_scan_t = self._now_s()

    def _on_camera(self, _msg: Image):
        self._last_camera_t = self._now_s()

    # --- evaluation --------------------------------------------------------

    def _sensor_ok(self, last_t, timeout_s):
        if last_t is None:
            return None  # never received -> unknown (not a failure)
        return (self._now_s() - last_t) <= timeout_s

    def _evaluate(self):
        now = self._now_s()
        scan_ok = self._sensor_ok(self._last_scan_t, self.scan_timeout_s)
        camera_ok = self._sensor_ok(self._last_camera_t, self.camera_timeout_s)

        mode, event = self.mode_fsm.update(
            now, gpu=self._gpu, cpu=self._cpu, temp=self._temp, lat=self._lat,
            scan_ok=scan_ok, camera_ok=camera_ok,
        )
        self.mode_pub.publish(String(data=mode))

        if event is not None:
            self._publish_event(event)
            if event["disengaged"]:
                self.get_logger().warn(
                    f"DISENGAGEMENT AUTO->{event['to']}: event={event['event']} "
                    f"reason={event['reason']}"
                )

        # Behavior inputs have no live source yet -> unknown -> holds LANE_FOLLOW.
        behavior = self.behavior_fsm.update(obstacle_present=None)
        self.behavior_pub.publish(String(data=behavior))

    def _publish_event(self, event):
        msg = DiagnosticStatus(name="fail_safe_event")
        ev_code = self._name_to_code.get("Event_Code", {}).get(event["event"])
        rs_code = self._name_to_code.get("Reason_Code", {}).get(event["reason"])
        lv_code = self._name_to_code.get("Fail_Safe_Level_Event", {}).get(event["level"])
        pairs = {
            "event_name": event["event"], "event_code": ev_code,
            "reason_name": event["reason"], "reason_code": rs_code,
            "level_name": event["level"], "level_code": lv_code,
            "from_mode": event["from"], "to_mode": event["to"],
            "disengaged": int(event["disengaged"]),
        }
        msg.values = [KeyValue(key=k, value=str(v)) for k, v in pairs.items()]
        self.event_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorFsmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
