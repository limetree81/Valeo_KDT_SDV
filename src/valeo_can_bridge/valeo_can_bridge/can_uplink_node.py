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
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32, Float32MultiArray, Int32, String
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
        # 0x100 LiDAR 하트비트: /lidar_obstacles가 이 시간 안에 안 오면 LiDAR 두절로 보고
        #   하트비트 송신 중단(생존을 지어내지 않음). [확인필요] 실 스캔율 보고 튜닝.
        self.declare_parameter("lidar_heartbeat_timeout_s", 0.5)

        self.interface = self.get_parameter("can_interface").value
        self.channel = self.get_parameter("can_channel").value
        self.bitrate = int(self.get_parameter("can_bitrate").value)
        dbc_path = self.get_parameter("dbc_path").value
        self._lidar_hb_timeout_s = float(
            self.get_parameter("lidar_heartbeat_timeout_s").value)

        self.codec = CanCodec(dbc_path or None)
        self.bus = None
        self._alive = defaultdict(int)
        self._warned = set()
        self._last_tx = {}
        # 0x103 Bus_Load/Can_Loss_Rate 산출용 TX 회계 — 이 노드 송신분 한정.
        #   주의: 차내 프레임(can_bridge)·수신은 못 본다 → Bus_Load는 '업링크 TX 부하
        #   추정치'(전체 버스 점유율의 하한). 측정값이며 지어낸 값 아님.
        self._tx_attempts = 0
        self._tx_failures = 0
        self._tx_bits = 0
        self._busload_t0 = None  # 마지막 산출 시각(첫 build 때 설정)

        # Cached latest inputs (None / empty = no data received yet).
        self._vehicle_speed_mps = None
        self._steering_cmd_deg = None       # /path_tracker/cmd data[1] (deg, -=left)
        self._driving_state = None          # /path_tracker/cmd data[2] (DBC Driving_State enum)
        self._control_enable = None         # /path_tracker/cmd data[3] (control_flag → Enable)
        self._infer_latency_ms = None
        self._last_class_id = None
        self._detection_distance_m = None   # float, meters
        self._detection_angle_deg = None    # float, deg (yolo data[2])
        self._detection_confidence = None   # float, 0..100 %
        self._detection_fail_safe = None    # int, 1..4 (mode_level; mapping TBD)
        self._lidar_last_seen = None        # /lidar_obstacles 마지막 수신(0x100 하트비트 생존)
        self._yolo_mode = None              # str: "heavy"/"light"/"lidar_only"
        self._jetson_system = {}    # ram_percent, swap_percent, cpu_percent, gpu_percent, gpu_temp_c
        self._jetson_network = {}   # wifi_rssi_dbm, network_status
        self._jetson_hardware = {}  # jetson_model, orin_memory_gb
        # WIP / stub - SIL only, not hardware-verified: new localization/KPI inputs.
        self._ego_pose = None       # (x_m, y_m, yaw_deg) from /ego_pose
        self._route_progress_m = None  # /route_progress (m)
        self._path_error_m = None   # /path_error (m); DBC Path_Error is in mm
        self._lane_dev_m = None     # /lane/center_deviation (m, signed; +우드리프트) -> 0x10A Loc_Lane_Dev(mm)
        self._lane_last_seen = None  # /lane 마지막 수신 시각(신선도; stale이면 0x10A 미송신=UI no data)
        self._lane_fresh_timeout_s = 0.5  # lane 20Hz·fusion hold 0.3s보다 여유
        self._cams_online = None       # /lane/cameras_online (신선 전방 카메라 수 0..2)
        self._cams_last_seen = None    # 그 토픽 마지막 수신 시각(신선도 게이팅용)
        self._behavior_state = None  # /behavior_state name (behavior_fsm_node)
        # DBC VAL_ Behavior_Mode: name -> code (never hand-copied).
        self._behavior_code = {}
        for sig in self.codec.message("Behavior_State").signals:
            if sig.name == "Behavior_Mode" and sig.choices:
                self._behavior_code = {str(v): int(k) for k, v in sig.choices.items()}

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
            "Behavior_State": self._build_behavior_state,
            "Localization_Status": self._build_localization_status,
        }
        # 0x1FF는 이벤트 프레임(GenMsgCycleTime 0) — 주기 송신이 아니라
        # /fail_safe_event 수신 즉시 1회 송신한다(아래 _on_fail_safe_event).
        self.frames = {}
        for name in self.frame_builders:
            cyc = self.codec.cycle_time_ms(name)
            self.frames[name] = {
                "cycle_s": (cyc / 1000.0) if cyc else 0.1,
                "counter": self.codec.counter_signal(name),
                "builder": self.frame_builders[name],
            }

        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel_odom, 10)
        # 조향 명령(0x010 송신값과 동일 소스)을 0x101 Steering_Angle로 그대로 중계.
        self.create_subscription(Float32MultiArray, "/path_tracker/cmd",
                                 self._on_path_tracker_cmd, 10)
        self.create_subscription(Float32, "/system_metrics", self._on_system_metrics, 10)
        self.create_subscription(Float32MultiArray, "/detections", self._on_detections, 10)
        self.create_subscription(PointCloud2, "/lidar_obstacles", self._on_lidar_obstacles, 10)
        self.create_subscription(String, "/yolo_mode", self._on_yolo_mode, 10)
        self.create_subscription(DiagnosticStatus, "/jetson/system", self._on_jetson_system, 10)
        self.create_subscription(DiagnosticStatus, "/jetson/network", self._on_jetson_network, 10)
        self.create_subscription(DiagnosticStatus, "/jetson/hardware", self._on_jetson_hardware, 10)
        # WIP / stub - SIL only, not hardware-verified: localization/route/KPI inputs.
        self.create_subscription(PoseStamped, "/ego_pose", self._on_ego_pose, 10)
        self.create_subscription(Float32, "/route_progress", self._on_route_progress, 10)
        self.create_subscription(Float32, "/path_error", self._on_path_error, 10)
        # 라즈베리(Pi5) 차선편차: lane_fusion_node가 Pi UDP를 받아 발행 -> 0x10A로 UI 중계.
        self.create_subscription(Float32, "/lane/center_deviation", self._on_lane_dev, 10)
        self.create_subscription(Int32, "/lane/cameras_online", self._on_cams_online, 10)
        self.create_subscription(String, "/behavior_state", self._on_behavior_state, 10)
        self.create_subscription(DiagnosticStatus, "/fail_safe_event",
                                 self._on_fail_safe_event, 10)

        handled = set(self.frame_builders) | {"Fail_Safe_Event"}
        unsourced = [n for n in TARGET_FRAMES if n not in handled]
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

    def _on_yolo_mode(self, msg: String):
        self._yolo_mode = msg.data

    def _on_lidar_obstacles(self, msg: PointCloud2):
        # 내용은 보지 않는다 — 도착 자체가 'LiDAR 파이프라인 생존'이다(0x100 하트비트 게이트).
        # lidar_clusterer는 매 스캔 발행(장애물 없으면 빈 클라우드)하므로 생존 신호로 유효.
        self._lidar_last_seen = self.get_clock().now()

    def _lidar_alive(self, now) -> bool:
        if self._lidar_last_seen is None:
            return False
        return (now - self._lidar_last_seen).nanoseconds * 1e-9 <= self._lidar_hb_timeout_s

    def _on_detections(self, msg: Float32MultiArray):
        # layout: [class_id, distance_m, angle_deg, confidence, mode_level, latency]
        if len(msg.data) < 5:
            return
        self._last_class_id = int(msg.data[0])
        self._detection_distance_m = float(msg.data[1])
        self._detection_angle_deg = float(msg.data[2])
        self._detection_confidence = float(msg.data[3])
        level = int(msg.data[4])
        self._detection_fail_safe = max(1, min(4, level)) if level >= 1 else 1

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

    def _on_path_tracker_cmd(self, msg: Float32MultiArray):
        # layout: [speed_mmps, steering_deg, driving_state, control_flag]
        # steering_deg는 차량/CAN 규약(음수=좌, 양수=우). 0x101 Steering_Angle로 중계.
        if len(msg.data) >= 2:
            self._steering_cmd_deg = float(msg.data[1])
        # data[2] Driving_State: pure_pursuit가 DBC 열거형 그대로 발행
        # (2=Autonomous, 4=Stop …) → 0x101 Driving_State로 중계. UI의 런/경로계획
        # 지표는 이 AUTO 전이를 봐야 채워지므로, 0 placeholder 대신 실값을 넘긴다.
        if len(msg.data) >= 3:
            self._driving_state = int(msg.data[2])
        # data[3] control_flag: NORMAL(0)=정상 제어중 → Control_Enable=Enable(1),
        # 그 외(고장/E-stop)=Disable(0). 값을 지어내지 않고 플래그를 그대로 해석.
        if len(msg.data) >= 4:
            self._control_enable = 1 if int(msg.data[3]) == 0 else 0

    def _on_route_progress(self, msg: Float32):
        self._route_progress_m = msg.data

    def _on_path_error(self, msg: Float32):
        self._path_error_m = msg.data

    def _on_lane_dev(self, msg: Float32):
        self._lane_dev_m = msg.data
        self._lane_last_seen = self.get_clock().now()

    def _on_cams_online(self, msg: Int32):
        # lane_fusion이 센 신선 전방 카메라 수(0..2). 값 자체가 신선도이므로 수신 시각만 기록.
        self._cams_online = int(msg.data)
        self._cams_last_seen = self.get_clock().now()

    def _on_behavior_state(self, msg: String):
        self._behavior_state = msg.data

    def _on_fail_safe_event(self, msg: DiagnosticStatus):
        """0x1FF Fail_Safe_Event — event-driven tx (DBC GenMsgCycleTime 0).

        behavior_fsm_node가 /fail_safe_event에 코드(KeyValue)를 실어 보낸다.
        코드가 하나라도 없으면(=DBC 외 값) 프레임을 지어내지 않고 건너뛴다.
        """
        if self.bus is None:
            return
        kv = {v.key: v.value for v in msg.values}
        try:
            codes = {name: int(kv[key]) for name, key in (
                ("Event_Code", "event_code"),
                ("Reason_Code", "reason_code"),
                ("Fail_Safe_Level_Event", "level_code"))}
        except (KeyError, ValueError):
            if "Fail_Safe_Event" not in self._warned:
                self.get_logger().warning(
                    f"Fail_Safe_Event not sent (missing/non-DBC code): {kv}")
                self._warned.add("Fail_Safe_Event")
            return
        sig = self.codec.zeros("Fail_Safe_Event")
        sig.update(codes)
        sig["Timestamp_ms"] = int(self.get_clock().now().nanoseconds / 1e6) & 0xFFFFFFFF
        sig["Event_Counter"] = self._alive["Fail_Safe_Event"]
        if self._encode_and_send("Fail_Safe_Event", sig):
            self._alive["Fail_Safe_Event"] = (self._alive["Fail_Safe_Event"] + 1) & 0xFF

    # --- frame builders (return None when no live data) --------------------

    # DBC Yolo_Mode: 0=Off, 1=YOLO26s_FP32, 2=YOLO26s_FP16, 3=YOLO26s_INT8,
    #   4=YOLO26n_INT8, 5=LiDAR_Only
    # [2026-06-22] 실차 엔진을 FP16으로 전환(heavy=sFP16, light=nFP16). detector의
    #   /yolo_mode 문자열엔 정밀도가 없어 여기서 코드를 고정한다. heavy→2(FP16).
    #   light(YOLO26n FP16)는 DBC에 대응 enum이 없어 heavy와 같은 2로 보낸다
    #   → 정밀도는 FP16으로 정확히 표시되나 모니터 모델명은 light에서도 YOLO26s로 뜸(허용).
    #   INT8 되돌리기: {"heavy": 3, "light": 4}.
    _YOLO_MODE_MAP = {"heavy": 2, "light": 2, "lidar_only": 5}

    def _build_vehicle_status(self):
        if self._vehicle_speed_mps is None:
            return None
        sig = self.codec.zeros("Vehicle_Status")
        sig["Vehicle_Speed"] = float(self._vehicle_speed_mps)
        sig["Yolo_Mode"] = self._YOLO_MODE_MAP.get(self._yolo_mode, 0)
        if self._steering_cmd_deg is not None:
            # DBC Steering_Angle 스케일 0.1° — codec이 인코딩하므로 deg 원값을 넣는다.
            sig["Steering_Angle"] = self._steering_cmd_deg
        if self._driving_state is not None:
            sig["Driving_State"] = self._driving_state
        if self._control_enable is not None:
            sig["Control_Enable"] = self._control_enable
        # cmd 미수신 시 Driving_State/Control_Enable은 codec 기본 0(Idle/Disable) 유지.
        return sig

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
            # 다른 KPI 신호와 동일하게 clamp: Path_Error가 DBC 범위(±32767mm)를 넘어도
            # 프레임 전체를 드롭하지 않는다(범위 초과 시 max 포화 = UI에서 이상치로 해석).
            sig["Path_Error"] = _clamp(-32768, 32767, self._path_error_m * 1000.0)
        return sig

    def _build_obstacle_detection(self):
        # YOLO 단안 감지가 있으면 그 내용으로 채운다(기존 동작).
        if self._detection_distance_m is not None and self._detection_distance_m >= 0:
            sig = self.codec.zeros("Obstacle_Detection")
            sig["Class_Id"] = self._last_class_id or 0
            sig["Obstacle_Distance"] = self._detection_distance_m
            sig["Obstacle_Angle"] = self._detection_angle_deg or 0.0  # yolo data[2] 단안 방위
            sig["Confidence"] = (self._detection_confidence or 0.0) * 100.0  # 0~1 → 0~100%
            sig["Fail_Safe_Level"] = self._detection_fail_safe or 1  # 1=heavy,2=light,3=LiDAR_only
            return sig
        # YOLO 감지 없음 — /lidar_obstacles가 살아 있으면 20ms 'clear' 하트비트.
        #   clear 표식 = Confidence=0 (UI 합의: Confidence==0 → 유효 장애물 없음).
        #   Class_Id=0은 clear 마커로 쓰지 않는다(0은 유효 클래스일 수 있음).
        #   LiDAR 두절이면 생존을 지어내지 않고 미송신(None) — Alive_Counter 멈춤으로 UI가 감지.
        if self._lidar_alive(self.get_clock().now()):
            sig = self.codec.zeros("Obstacle_Detection")
            sig["Fail_Safe_Level"] = 1  # DBC 범위 [1|4], 0 불가 — clear=정상(1)
            return sig  # Class_Id/Obstacle_Distance/Obstacle_Angle/Confidence = 0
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
        # Bus_Load / Can_Loss_Rate — 이 노드의 실제 TX 회계에서 산출(마지막 산출 후 누적분).
        #   Bus_Load = 업링크 TX 비트율 / 버스속도 = '업링크 송신 부하 추정치'(차내 프레임·
        #   수신 미포함 → 전체 버스 점유율의 하한). 전체 점유율은 socketcan 통계/HW
        #   카운터가 필요 — 데모 후 과제. TODO(post-demo).
        now = self.get_clock().now()
        if self._busload_t0 is not None:
            dt = (now - self._busload_t0).nanoseconds * 1e-9
            if dt > 0:
                bus_load_pct = (self._tx_bits / dt) / self.bitrate * 100.0
                sig["Bus_Load"] = _clamp(0, 100, bus_load_pct)
                if self._tx_attempts > 0:
                    loss_pct = self._tx_failures / self._tx_attempts * 100.0
                    sig["Can_Loss_Rate"] = max(0.0, min(25.5, loss_pct))  # DBC scale 0.1%
        self._busload_t0 = now
        self._tx_bits = 0
        self._tx_attempts = 0
        self._tx_failures = 0
        # Pi5_Status (DBC VAL_ 259: 0 No_Data/1 Online/2 Timeout/3 Error).
        #   Pi5는 차선거리를 UDP(9001/9002)로 lane_fusion에 보내고 그게 /lane/center_deviation
        #   으로 나온다. 그 신선도를 Pi 생존 프록시로 사용: 미수신=No_Data, 신선=Online,
        #   받다가 끊김=Timeout. (★ Online이 되려면 Pi가 실제로 송신해야 함 = 리포트 ②)
        if self._lane_last_seen is None:
            sig["Pi5_Status"] = 0  # No_Data
        else:
            lane_age = (now - self._lane_last_seen).nanoseconds * 1e-9
            sig["Pi5_Status"] = 1 if lane_age <= self._lane_fresh_timeout_s else 2  # Online/Timeout
        # Camera_Status (DBC bitflag, UI는 set-bit 수 = 온라인 카메라 대수). lane_fusion이
        #   per-camera UDP 신선도로 센 수(0..2)를 비트로: n대 → 하위 n비트(1대 0b1, 2대 0b11).
        #   토픽이 stale/미수신이면 0(no data) — 값 지어내지 않음.
        if (self._cams_online is not None and self._cams_last_seen is not None
                and (now - self._cams_last_seen).nanoseconds * 1e-9 <= self._lane_fresh_timeout_s):
            n = max(0, min(8, self._cams_online))
            sig["Camera_Status"] = (1 << n) - 1
        return sig  # Session_Rate: no data (0)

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

    def _build_behavior_state(self):
        """0x10B — /behavior_state(String)를 DBC Behavior_Mode 코드로."""
        if self._behavior_state is None:
            return None
        code = self._behavior_code.get(self._behavior_state)
        if code is None:  # DBC VAL_에 없는 이름 — 지어내지 않고 미송신
            if "Behavior_State" not in self._warned:
                self.get_logger().warning(
                    f"Behavior_State not sent (unknown state '{self._behavior_state}')")
                self._warned.add("Behavior_State")
            return None
        sig = self.codec.zeros("Behavior_State")
        sig["Behavior_Mode"] = code
        return sig

    def _build_localization_status(self):
        """0x10A — 라즈베리(Pi5) 차선편차 + alive 카운터를 PC_UI로 중계.

        /lane/center_deviation(m, +우드리프트)을 Loc_Lane_Dev(mm)로, Loc_Counter를
        매 송신마다 증가(0..255)시켜 UI가 '데이터 살아있음'을 판정한다. lane 수신 전엔
        값을 지어내지 않고 미송신(None). Loc_Mode/Loc_Quality(측위 소스/품질)는 UI 의미
        합의 전이라 0 placeholder로 둔다(이번 범위=lane+alive).
        """
        if self._lane_dev_m is None or self._lane_last_seen is None:
            return None
        # lane이 stale(Pi 무송신/끊김)이면 미송신 -> Loc_Counter 멈춤 -> UI가 'no data' 정확 판정.
        # (lane_fusion도 무데이터시 발행을 멈추므로 동일 의미.) 끊긴 값을 살아있는 척 보내지 않는다.
        age_s = (self.get_clock().now() - self._lane_last_seen).nanoseconds * 1e-9
        if age_s > self._lane_fresh_timeout_s:
            return None
        sig = self.codec.zeros("Localization_Status")
        sig["Loc_Lane_Dev"] = _clamp(-32768, 32767, self._lane_dev_m * 1000.0)
        return sig  # Loc_Counter: 송신 루프가 자동 증가 / Loc_Mode·Loc_Quality: 소스 미정 -> 0 placeholder

    # --- transmit ----------------------------------------------------------

    def _encode_and_send(self, name: str, sig) -> bool:
        try:
            frame_id, data = self.codec.encode(name, sig)
        except Exception as exc:
            if name not in self._warned:
                self.get_logger().warning(f"{name} not sent (encode failed): {exc}")
                self._warned.add(name)
            return False
        # TX 회계: bus.send 시도/실패/비트수 (0x103 Bus_Load/Can_Loss_Rate 산출용).
        self._tx_attempts += 1
        try:
            self.bus.send(can.Message(arbitration_id=frame_id, data=data, is_extended_id=False))
        except Exception as exc:
            self._tx_failures += 1
            self.get_logger().warning(f"CAN send {name} failed: {exc}")
            return False
        # 표준 11비트 프레임 ≈ 47비트 오버헤드 + 8*len (비트스터핑 제외, 근사치).
        self._tx_bits += 47 + 8 * len(data)
        return True

    def _try_send(self, name: str) -> bool:
        spec = self.frames[name]
        sig = spec["builder"]()
        if sig is None:
            return False
        counter = spec["counter"]
        if counter is not None:
            sig[counter] = self._alive[name]
        if not self._encode_and_send(name, sig):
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
