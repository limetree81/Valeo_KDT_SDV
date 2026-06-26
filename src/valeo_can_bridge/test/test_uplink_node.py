"""can_uplink_node tests over a python-can virtual bus (in-process, no root/vcan).

The virtual interface delivers messages between Bus instances on the same channel
within one process, so we never open a real SocketCAN device.
"""

import time

import can
import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32, Float32MultiArray, Int32, Int32MultiArray

from valeo_can_bridge.can_codec import CanCodec
from valeo_can_bridge.can_uplink_node import CanUplinkNode

CHANNEL = "uplink_test"


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node_and_rx(monkeypatch):
    monkeypatch.setattr(CanUplinkNode, "open_bus", lambda self: None)
    n = CanUplinkNode()
    n.bus = can.interface.Bus(interface="virtual", channel=CHANNEL, receive_own_messages=False)
    rx = can.interface.Bus(interface="virtual", channel=CHANNEL)
    yield n, rx, CanCodec()
    rx.shutdown()
    n.bus.shutdown()
    n.bus = None  # avoid double shutdown in destroy_node
    n.destroy_node()


def test_realtime_kpi_carries_real_latency(node_and_rx):
    n, rx, c = node_and_rx
    n._on_system_metrics(Float32(data=12.0))
    assert n._try_send("Realtime_KPI") is True
    msg = rx.recv(timeout=1.0)
    assert msg is not None and msg.arbitration_id == 0x102
    name, dec = c.decode(msg.arbitration_id, msg.data)
    assert dec["Inference_Latency"] == 12
    assert dec["Gpu_Usage"] == 0 and dec["CPU_Usage"] == 0  # no data -> 0


def test_localization_status_not_sent_without_lane_data(node_and_rx):
    n, rx, _ = node_and_rx
    # /lane/center_deviation 미수신 -> 0x10A 값 지어내지 않고 미송신.
    assert n._try_send("Localization_Status") is False
    assert rx.recv(timeout=0.2) is None


def test_localization_status_relays_raspberry_lane_dev(node_and_rx):
    n, rx, c = node_and_rx
    # 라즈베리(Pi5) 차선편차 0.16 m -> 0x10A Loc_Lane_Dev 160 mm + alive 카운터.
    n._on_lane_dev(Float32(data=0.16))
    assert n._try_send("Localization_Status") is True
    msg = rx.recv(timeout=1.0)
    assert msg is not None and msg.arbitration_id == 0x10A
    _, dec = c.decode(0x10A, msg.data)
    assert dec["Loc_Lane_Dev"] == 160
    # 두 번째 송신에서 alive 카운터 증가 = UI가 '데이터 살아있음' 판정.
    first = dec["Loc_Counter"]
    assert n._try_send("Localization_Status") is True
    msg2 = rx.recv(timeout=1.0)
    assert c.decode(0x10A, msg2.data)[1]["Loc_Counter"] == (first + 1) & 0xFF


def test_vehicle_status_carries_real_speed(node_and_rx):
    n, rx, c = node_and_rx
    odom = Odometry(); odom.twist.twist.linear.x = 0.53
    n._on_wheel_odom(odom)
    assert n._try_send("Vehicle_Status") is True
    msg = rx.recv(timeout=1.0)
    assert msg.arbitration_id == 0x101
    assert c.decode(0x101, msg.data)[1]["Vehicle_Speed"] == 0.53


def test_vehicle_status_relays_driving_state_and_control_enable(node_and_rx):
    # /path_tracker/cmd가 driving_state/control_flag를 싣고 오는데 0x101이 0
    # placeholder로 송신되던 회귀(= UI 런/경로계획 지표가 영영 NO DATA)를 잡는다.
    n, rx, c = node_and_rx
    odom = Odometry(); odom.twist.twist.linear.x = 0.42
    n._on_wheel_odom(odom)
    # layout: [speed_mmps, steering_deg, driving_state, control_flag]
    # driving_state=2 (Autonomous, DBC enum), control_flag=0 (NORMAL → Enable).
    n._on_path_tracker_cmd(Float32MultiArray(data=[420.0, -3.0, 2.0, 0.0]))
    assert n._try_send("Vehicle_Status") is True
    msg = rx.recv(timeout=1.0)
    assert msg is not None and msg.arbitration_id == 0x101
    _, dec = c.decode(0x101, msg.data)
    assert dec["Driving_State"] == "Autonomous"   # was stuck at 0=Idle
    assert dec["Control_Enable"] == "Enable"       # NORMAL flag → Enable


def test_system_resource_camera_status_counts_online_cams(node_and_rx):
    # lane_fusion이 센 신선 카메라 수(2) -> 0x103 Camera_Status 비트수=2. 항상 0이던 회귀 차단.
    n, rx, c = node_and_rx
    n._jetson_system = {"ram_percent": 40.0}
    n._on_cams_online(Int32(data=2))
    assert n._try_send("System_Resource") is True
    msg = rx.recv(timeout=1.0)
    assert msg is not None and msg.arbitration_id == 0x103
    _, dec = c.decode(0x103, msg.data)
    assert bin(int(dec["Camera_Status"])).count("1") == 2   # UI popcount = 2 cameras online


def test_system_resource_camera_status_zero_without_cams(node_and_rx):
    # /lane/cameras_online 미수신 -> Camera_Status 0(no data), 지어내지 않음.
    n, rx, c = node_and_rx
    n._jetson_system = {"ram_percent": 40.0}
    assert n._try_send("System_Resource") is True
    msg = rx.recv(timeout=1.0)
    _, dec = c.decode(0x103, msg.data)
    assert int(dec["Camera_Status"]) == 0


def test_no_input_means_no_frame(node_and_rx):
    n, rx, _ = node_and_rx
    # No /system_metrics received yet -> builder returns None -> nothing sent.
    assert n._try_send("Realtime_KPI") is False
    assert rx.recv(timeout=0.2) is None


def test_obstacle_detection_not_sent_without_safety_fields(node_and_rx):
    n, rx, _ = node_and_rx
    n._on_detections(Int32MultiArray(data=[2, 100, 200]))  # class_id received
    # Fail_Safe_Level (1..4) and distance/angle have no source -> frame not sent.
    assert n._try_send("Obstacle_Detection") is False
    assert rx.recv(timeout=0.2) is None


def test_obstacle_detection_lidar_heartbeat_when_clear(node_and_rx):
    n, rx, c = node_and_rx
    # YOLO 감지 없음. /lidar_obstacles 도착 = LiDAR 생존 -> clear 하트비트 송신.
    n._on_lidar_obstacles(PointCloud2())
    assert n._try_send("Obstacle_Detection") is True
    msg = rx.recv(timeout=1.0)
    assert msg is not None and msg.arbitration_id == 0x100
    _, dec = c.decode(0x100, msg.data)
    assert dec["Confidence"] == 0          # clear 표식
    assert dec["Obstacle_Distance"] == 0
    assert dec["Fail_Safe_Level"] == 1     # DBC [1|4], clear=1


def test_system_resource_bus_load_and_loss(node_and_rx):
    n, _rx, _c = node_and_rx
    n._jetson_system = {"ram_percent": 40.0, "swap_percent": 0.0}
    # 1st build primes the TX window (t0 set) -> compute block skipped, stays 0.
    sig1 = n._build_system_resource()
    assert sig1["Can_Loss_Rate"] == 0
    # Set window TX accounting, then 2nd build computes from it.
    n._tx_bits, n._tx_attempts, n._tx_failures = 5000, 100, 5
    time.sleep(0.05)
    sig2 = n._build_system_resource()
    assert 0 <= sig2["Bus_Load"] <= 100
    assert sig2["Can_Loss_Rate"] == pytest.approx(5.0, abs=0.01)  # 5/100 = 5%


def test_pi5_status_reflects_lane_liveness(node_and_rx):
    n, _rx, _c = node_and_rx
    n._jetson_system = {"ram_percent": 40.0, "swap_percent": 0.0}
    # Pi 미수신 -> No_Data(0): UI '라즈베리' 패널이 no data
    assert n._build_system_resource()["Pi5_Status"] == 0
    # Pi가 차선데이터 송신(lane_fusion /lane/center_deviation 수신) -> Online(1)
    n._on_lane_dev(Float32(data=0.1))
    assert n._build_system_resource()["Pi5_Status"] == 1


def test_alive_counter_increments(node_and_rx):
    n, rx, c = node_and_rx
    n._on_system_metrics(Float32(data=5.0))
    n._try_send("Realtime_KPI")
    n._try_send("Realtime_KPI")
    a0 = c.decode(0x102, rx.recv(timeout=1.0).data)[1]["Alive_Counter_102"]
    a1 = c.decode(0x102, rx.recv(timeout=1.0).data)[1]["Alive_Counter_102"]
    assert (int(a1) - int(a0)) & 0xFF == 1
