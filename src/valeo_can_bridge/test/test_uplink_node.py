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
from std_msgs.msg import Float32, Int32MultiArray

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


def test_vehicle_status_carries_real_speed(node_and_rx):
    n, rx, c = node_and_rx
    odom = Odometry(); odom.twist.twist.linear.x = 0.53
    n._on_wheel_odom(odom)
    assert n._try_send("Vehicle_Status") is True
    msg = rx.recv(timeout=1.0)
    assert msg.arbitration_id == 0x101
    assert c.decode(0x101, msg.data)[1]["Vehicle_Speed"] == 0.53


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


def test_alive_counter_increments(node_and_rx):
    n, rx, c = node_and_rx
    n._on_system_metrics(Float32(data=5.0))
    n._try_send("Realtime_KPI")
    n._try_send("Realtime_KPI")
    a0 = c.decode(0x102, rx.recv(timeout=1.0).data)[1]["Alive_Counter_102"]
    a1 = c.decode(0x102, rx.recv(timeout=1.0).data)[1]["Alive_Counter_102"]
    assert (int(a1) - int(a0)) & 0xFF == 1
