"""can_uplink_node — outbound (Jetson -> PC_UI) CAN transmitter.

Sends the off-vehicle frames defined for the `Jeston` node in the DBC
(0x100..0x10D, 0x1FF) using the shared CanCodec. Frames are transmitted at their
DBC GenMsgCycleTime with a per-frame Alive counter that increments each send.

Honesty rule: a frame is only put on the bus when it has at least one live input
signal, and only if every required signal can be encoded in range. Signals with
no data source stay at 0 and are documented as such; frames with no source at all
are not transmitted (we do not invent values). See worklog / eng-notes.
"""

import math
from collections import defaultdict

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32, Int32MultiArray
from diagnostic_msgs.msg import DiagnosticStatus

from valeo_can_bridge.can_codec import CanCodec

try:
    import can
except ImportError:  # pragma: no cover - ROS target dependency
    can = None


def _clamp(lo: int, hi: int, value) -> int:
    return max(lo, min(hi, int(round(value))))


def _quat_to_yaw_deg(qx, qy, qz, qw) -> float:
    """Planar yaw (deg, range -180..180) from a quaternion. WIP / stub - SIL only,
    not hardware-verified."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


# All off-vehicle frames this node is responsible for (DBC `Jeston` senders).
# Frames not in FRAME_BUILDERS have no input source yet -> intentionally unsent.
TARGET_FRAMES = [
    "Obstacle_Detection",   # 0x100
    "Vehicle_Status",       # 0x101
    "Realtime_KPI",         # 0x102
    "System_Resource",      # 0x103
    "Route_Status",         # 0x104
    "Hardware_Info",        # 0x105
    "Planning_Status",      # 0x106
    "Perception_Validation",  # 0x107
    "Map_Datum",            # 0x108
    "Network_Status",       # 0x109
    "Localization_Status",  # 0x10A
    "Behavior_State",       # 0x10B
    "Map_Info",             # 0x10C
    "Ego_Pose",             # 0x10D
    "Fail_Safe_Event",      # 0x1FF
]


class CanUplinkNode(Node):
    def __init__(self):
        super().__init__("can_uplink_node")

        self.declare_parameter("can_interface", "socketcan")
        self.declare_parameter("can_channel", "can1")  # single CANable bus (in/out shared)
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("dbc_path", "")  # empty -> bundled package DBC

        self.interface = self.get_parameter("can_interface").value
        self.channel = self.get_parameter("can_channel").value
        self.bitrate = int(self.get_parameter("can_bitrate").value)
        dbc_path = self.get_parameter("dbc_path").value

        self.codec = CanCodec(dbc_path or None)
        self.bus = None
        self._alive = defaultdict(int)
        self._warned = set()
        self._last_tx = {}

        # Cached latest inputs (None / empty = no data received yet).
        self._vehicle_speed_mps = None
        self._infer_latency_ms = None
        self._last_class_id = None
        self._jetson_system = {}    # ram_percent, swap_percent, cpu_percent, gpu_percent, gpu_temp_c
        self._jetson_network = {}   # wifi_rssi_dbm, network_status
        self._jetson_hardware = {}  # jetson_model, orin_memory_gb
        # WIP / stub - SIL only, not hardware-verified: new localization/KPI inputs.
        self._ego_pose = None       # (x_m, y_m, yaw_deg) from /ego_pose
        self._route_progress_m = None  # /route_progress (m)
        self._path_error_m = None   # /path_error (m); DBC Path_Error is in mm

        # Frames we have a live input source for.
        self.frame_builders = {
            "Vehicle_Status": self._build_vehicle_status,
            "Realtime_KPI": self._build_realtime_kpi,
            "Obstacle_Detection": self._build_obstacle_detection,
            "System_Resource": self._build_system_resource,
            "Hardware_Info": self._build_hardware_info,
            "Network_Status": self._build_network_status,
            # WIP / stub - SIL only, not hardware-verified.
            "Ego_Pose": self._build_ego_pose,
            "Route_Status": self._build_route_status,
        }
        self.frames = {}
        for name in self.frame_builders:
            cyc = self.codec.cycle_time_ms(name)
            self.frames[name] = {
                "cycle_s": (cyc / 1000.0) if cyc else 0.1,
                "counter": self.codec.counter_signal(name),
                "builder": self.frame_builders[name],
            }

        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel_odom, 10)
        self.create_subscription(Float32, "/system_metrics", self._on_system_metrics, 10)
        self.create_subscription(Int32MultiArray, "/detections", self._on_detections, 10)
        self.create_subscription(DiagnosticStatus, "/jetson/system", self._on_jetson_system, 10)
        self.create_subscription(DiagnosticStatus, "/jetson/network", self._on_jetson_network, 10)
        self.create_subscription(DiagnosticStatus, "/jetson/hardware", self._on_jetson_hardware, 10)
        # WIP / stub - SIL only, not hardware-verified: localization/route/KPI inputs.
        self.create_subscription(PoseStamped, "/ego_pose", self._on_ego_pose, 10)
        self.create_subscription(Float32, "/route_progress", self._on_route_progress, 10)
        self.create_subscription(Float32, "/path_error", self._on_path_error, 10)

        unsourced = [n for n in TARGET_FRAMES if n not in self.frame_builders]
        self.get_logger().info(
            "can_uplink_node: no input source yet for " + ", ".join(unsourced)
        )

        self.open_bus()
        self.create_timer(0.02, self._tick)  # 20ms master tick (covers 20/100/1000ms)

    def open_bus(self):
        if can is None:
            self.get_logger().error("python-can is not installed.")
            return
        try:
            self.bus = can.interface.Bus(
                channel=self.channel, interface=self.interface, bitrate=self.bitrate
            )
            self.get_logger().info(f"uplink CAN opened on {self.channel} @ {self.bitrate}")
        except Exception as exc:
            self.get_logger().error(f"Failed to open {self.channel}: {exc}")

    # --- input callbacks ---------------------------------------------------

    def _on_wheel_odom(self, msg: Odometry):
        self._vehicle_speed_mps = msg.twist.twist.linear.x

    def _on_system_metrics(self, msg: Float32):
        self._infer_latency_ms = msg.data

    def _on_detections(self, msg: Int32MultiArray):
        if msg.data:
            self._last_class_id = int(msg.data[0])

    @staticmethod
    def _kv_to_dict(msg: DiagnosticStatus) -> dict:
        out = {}
        for kv in msg.values:
            try:
                out[kv.key] = float(kv.value)
            except (ValueError, TypeError):
                pass
        return out

    def _on_jetson_system(self, msg: DiagnosticStatus):
        self._jetson_system = self._kv_to_dict(msg)

    def _on_jetson_network(self, msg: DiagnosticStatus):
        self._jetson_network = self._kv_to_dict(msg)

    def _on_jetson_hardware(self, msg: DiagnosticStatus):
        self._jetson_hardware = self._kv_to_dict(msg)

    # WIP / stub - SIL only, not hardware-verified.
    def _on_ego_pose(self, msg: PoseStamped):
        p = msg.pose.position
        q = msg.pose.orientation
        self._ego_pose = (p.x, p.y, _quat_to_yaw_deg(q.x, q.y, q.z, q.w))

    def _on_route_progress(self, msg: Float32):
        self._route_progress_m = msg.data

    def _on_path_error(self, msg: Float32):
        self._path_error_m = msg.data

    # --- frame builders (return None when no live data) --------------------

    def _build_vehicle_status(self):
        if self._vehicle_speed_mps is None:
            return None
        sig = self.codec.zeros("Vehicle_Status")
        sig["Vehicle_Speed"] = float(self._vehicle_speed_mps)
        return sig  # Steering_Angle/Driving_State/Yolo_Mode/Control_Enable: no data (0)

    def _build_realtime_kpi(self):
        sysd = self._jetson_system
        has_kpi = (
            self._infer_latency_ms is not None
            or self._path_error_m is not None
            or any(k in sysd for k in ("gpu_percent", "cpu_percent", "gpu_temp_c"))
        )
        if not has_kpi:
            return None
        sig = self.codec.zeros("Realtime_KPI")
        if self._infer_latency_ms is not None:
            sig["Inference_Latency"] = _clamp(0, 65535, self._infer_latency_ms)
        if "gpu_percent" in sysd:
            sig["Gpu_Usage"] = _clamp(0, 100, sysd["gpu_percent"])
        if "cpu_percent" in sysd:
            sig["CPU_Usage"] = _clamp(0, 100, sysd["cpu_percent"])
        if "gpu_temp_c" in sysd:
            sig["Gpu_Temperature"] = _clamp(0, 125, sysd["gpu_temp_c"])
        if self._path_error_m is not None:
            # WIP / stub - SIL only, not hardware-verified. DBC Path_Error is mm
            # (scale 1); hand the codec the physical mm value, no manual packing.
            sig["Path_Error"] = self._path_error_m * 1000.0
        return sig

    def _build_obstacle_detection(self):
        # /detections gives only [class_id, x_px, y_px]; Obstacle_Distance/Angle/
        # Confidence have no source and Fail_Safe_Level is range 1..4 (cannot be 0).
        # We will not fabricate a fail-safe level or a distance -> frame not sent.
        return None

    def _build_system_resource(self):
        sysd = self._jetson_system
        if "ram_percent" not in sysd and "swap_percent" not in sysd:
            return None
        sig = self.codec.zeros("System_Resource")
        if "ram_percent" in sysd:
            sig["Ram_Usage"] = _clamp(0, 100, sysd["ram_percent"])
        if "swap_percent" in sysd:
            sig["Swap_Usage"] = _clamp(0, 100, sysd["swap_percent"])
        return sig  # Session_Rate/Bus_Load/Can_Loss_Rate/Pi5_Status/Camera_Status: no data (0)

    def _build_hardware_info(self):
        hw = self._jetson_hardware
        if not hw:
            return None
        sig = self.codec.zeros("Hardware_Info")
        if "jetson_model" in hw:
            sig["Jetson_Model"] = _clamp(0, 255, hw["jetson_model"])
        if "orin_memory_gb" in hw:
            sig["Orin_Memory_GB"] = _clamp(0, 255, hw["orin_memory_gb"])
        return sig

    def _build_network_status(self):
        net = self._jetson_network
        if not net:
            return None
        sig = self.codec.zeros("Network_Status")
        if "wifi_rssi_dbm" in net:
            sig["Wifi_Rssi_dBm"] = _clamp(-128, 127, net["wifi_rssi_dbm"])
        if "network_status" in net:
            sig["Network_Status"] = _clamp(0, 3, net["network_status"])
        return sig  # Wifi_Ping_ms/Network_Loss_Rate: no data (0)

    # WIP / stub - SIL only, not hardware-verified.
    def _build_ego_pose(self):
        if self._ego_pose is None:
            return None
        x, y, yaw_deg = self._ego_pose
        sig = self.codec.zeros("Ego_Pose")
        # Physical values straight to the codec; DBC scale (0.01 m, 0.1 deg) applies.
        # Ego_X/Ego_Y are NOT clamped: the DBC range is +-327 m around the
        # localization datum, so an out-of-range pose means ego is too far from the
        # datum and must be referenced to a nearer one. We let codec.encode raise
        # (strict) and surface it via _try_send's "encode failed" warning rather
        # than silently clamping. Ego_Counter is incremented by _try_send.
        sig["Ego_X"] = float(x)
        sig["Ego_Y"] = float(y)
        sig["Ego_Yaw"] = float(yaw_deg)  # atan2 already in [-180, 180]
        return sig

    # WIP / stub - SIL only, not hardware-verified.
    def _build_route_status(self):
        if self._route_progress_m is None:
            return None
        sig = self.codec.zeros("Route_Status")
        sig["Route_Progress"] = float(self._route_progress_m)  # physical m, DBC scale 0.1
        return sig  # Amcl_Error/Mission_Success/Route_State: no source -> 0 placeholder

    # --- transmit ----------------------------------------------------------

    def _try_send(self, name: str) -> bool:
        spec = self.frames[name]
        sig = spec["builder"]()
        if sig is None:
            return False
        counter = spec["counter"]
        if counter is not None:
            sig[counter] = self._alive[name]
        try:
            frame_id, data = self.codec.encode(name, sig)
        except Exception as exc:
            if name not in self._warned:
                self.get_logger().warning(f"{name} not sent (encode failed): {exc}")
                self._warned.add(name)
            return False
        try:
            self.bus.send(can.Message(arbitration_id=frame_id, data=data, is_extended_id=False))
        except Exception as exc:
            self.get_logger().warning(f"CAN send {name} failed: {exc}")
            return False
        if counter is not None:
            self._alive[name] = (self._alive[name] + 1) & 0xFF
        return True

    def _tick(self):
        if self.bus is None:
            return
        now = self.get_clock().now()
        for name, spec in self.frames.items():
            last = self._last_tx.get(name)
            due = last is None or (now - last).nanoseconds * 1e-9 >= spec["cycle_s"] - 1e-3
            if due and self._try_send(name):
                self._last_tx[name] = now

    def destroy_node(self):
        if self.bus is not None:
            self.bus.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CanUplinkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
