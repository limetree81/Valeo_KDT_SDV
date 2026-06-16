# WIP — SIL/단위테스트 수준, 실차 미검증
"""can_uplink_node 0x10B Behavior_State (periodic) + 0x1FF Fail_Safe_Event
(event-driven) over a python-can virtual bus (in-process, no root/vcan)."""

import can
import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from std_msgs.msg import String

from valeo_can_bridge.can_codec import CanCodec
from valeo_can_bridge.can_uplink_node import CanUplinkNode

CHANNEL = "uplink_behavior_test"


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


def _event_msg(event_code, reason_code, level_code):
    msg = DiagnosticStatus(name="fail_safe_event")
    msg.values = [KeyValue(key=k, value=str(v)) for k, v in (
        ("event_code", event_code), ("reason_code", reason_code),
        ("level_code", level_code))]
    return msg


def test_behavior_state_not_sent_without_input(node_and_rx):
    n, _, _ = node_and_rx
    assert n._try_send("Behavior_State") is False  # no /behavior_state yet


def test_behavior_state_encodes_dbc_mode(node_and_rx):
    n, rx, c = node_and_rx
    n._on_behavior_state(String(data="OBSTACLE_STOP"))
    assert n._try_send("Behavior_State") is True
    _, dec = c.decode(0x10B, rx.recv(timeout=1.0).data)
    assert str(dec["Behavior_Mode"]) == "OBSTACLE_STOP"


def test_behavior_state_unknown_name_not_sent(node_and_rx):
    n, _, _ = node_and_rx
    n._on_behavior_state(String(data="WARP_DRIVE"))
    assert n._try_send("Behavior_State") is False  # not in DBC VAL_ -> no fabrication


def test_fail_safe_event_sent_on_event(node_and_rx):
    n, rx, c = node_and_rx
    # Sensor_Fail(3) / LiDAR_Fail(3) / Emergency_Stop(4) — codes as the FSM puts them.
    n._on_fail_safe_event(_event_msg(3, 3, 4))
    frame = rx.recv(timeout=1.0)
    assert frame.arbitration_id == 0x1FF
    _, dec = c.decode(0x1FF, frame.data)
    assert str(dec["Event_Code"]) == "Sensor_Fail"
    assert str(dec["Reason_Code"]) == "LiDAR_Fail"
    assert str(dec["Fail_Safe_Level_Event"]) == "Emergency_Stop"
    assert dec["Event_Counter"] == 0
    # counter increments per event
    n._on_fail_safe_event(_event_msg(1, 1, 2))
    _, dec2 = c.decode(0x1FF, rx.recv(timeout=1.0).data)
    assert dec2["Event_Counter"] == 1


def test_fail_safe_event_missing_code_not_sent(node_and_rx):
    n, rx, _ = node_and_rx
    msg = DiagnosticStatus(name="fail_safe_event")
    msg.values = [KeyValue(key="event_code", value="None")]  # FSM이 코드 못 찾은 경우
    n._on_fail_safe_event(msg)
    assert rx.recv(timeout=0.2) is None
