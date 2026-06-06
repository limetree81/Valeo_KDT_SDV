"""can_uplink_node telemetry frames (0x103/0x105/0x109 + 0x102 GPU/CPU/temp)
over a python-can virtual bus (in-process, no root/vcan)."""

import can
import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue

from valeo_can_bridge.can_codec import CanCodec
from valeo_can_bridge.can_uplink_node import CanUplinkNode

CHANNEL = "uplink_telemetry_test"


def status(name, **kv):
    msg = DiagnosticStatus(name=name)
    msg.values = [KeyValue(key=k, value=str(v)) for k, v in kv.items()]
    return msg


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
    n.bus = None
    n.destroy_node()


def test_system_resource_carries_ram_swap(node_and_rx):
    n, rx, c = node_and_rx
    n._on_jetson_system(status("jetson_system", ram_percent=43, swap_percent=1, cpu_percent=20))
    assert n._try_send("System_Resource") is True
    _, dec = c.decode(0x103, rx.recv(timeout=1.0).data)
    assert dec["Ram_Usage"] == 43
    assert dec["Swap_Usage"] == 1
    assert str(dec["Pi5_Status"]) == "No_Data"   # no data -> 0 (choice 0)
    assert dec["Camera_Status"] == 0             # no data -> 0


def test_realtime_kpi_gpu_cpu_temp(node_and_rx):
    n, rx, c = node_and_rx
    n._on_jetson_system(status("jetson_system", cpu_percent=20, gpu_percent=30, gpu_temp_c=44))
    assert n._try_send("Realtime_KPI") is True
    _, dec = c.decode(0x102, rx.recv(timeout=1.0).data)
    assert dec["Gpu_Usage"] == 30
    assert dec["CPU_Usage"] == 20
    assert dec["Gpu_Temperature"] == 44
    assert dec["Inference_Latency"] == 0     # /system_metrics not received -> 0


def test_hardware_info_model_and_memory(node_and_rx):
    n, rx, c = node_and_rx
    n._on_jetson_hardware(status("jetson_hardware", jetson_model=1, orin_memory_gb=8))
    assert n._try_send("Hardware_Info") is True
    _, dec = c.decode(0x105, rx.recv(timeout=1.0).data)
    assert str(dec["Jetson_Model"]) == "Orin"
    assert dec["Orin_Memory_GB"] == 8


def test_network_status_rssi(node_and_rx):
    n, rx, c = node_and_rx
    n._on_jetson_network(status("jetson_network", wifi_rssi_dbm=-61, network_status=1))
    assert n._try_send("Network_Status") is True
    _, dec = c.decode(0x109, rx.recv(timeout=1.0).data)
    assert dec["Wifi_Rssi_dBm"] == -61
    assert str(dec["Network_Status"]) == "Online"
    assert dec["Wifi_Ping_ms"] == 0          # no data -> 0


def test_no_telemetry_means_no_frames(node_and_rx):
    n, rx, _ = node_and_rx
    assert n._try_send("System_Resource") is False
    assert n._try_send("Hardware_Info") is False
    assert n._try_send("Network_Status") is False
    assert rx.recv(timeout=0.2) is None
