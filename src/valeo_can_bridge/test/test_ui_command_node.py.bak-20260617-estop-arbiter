"""ui_command_node tests over a python-can virtual bus (in-process, no root/vcan)."""

import can
import pytest
import rclpy

from valeo_can_bridge.can_codec import CanCodec
from valeo_can_bridge.ui_command_node import UiCommandNode

VEHICLE_CHANNEL = "ui_estop_test"


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(UiCommandNode, "open_buses", lambda self: None)
    n = UiCommandNode()
    n.estop_bus = can.interface.Bus(
        interface="virtual", channel=VEHICLE_CHANNEL, receive_own_messages=False
    )
    yield n
    n.estop_bus.shutdown()
    n.estop_bus = None
    n.destroy_node()


def test_estop_command_emits_0x010_estop(node):
    c = CanCodec()
    veh_rx = can.interface.Bus(interface="virtual", channel=VEHICLE_CHANNEL)

    sig = c.zeros("UI_Command"); sig["Estop_Command"] = 1
    fid, data = c.encode("UI_Command", sig)
    node.handle_frame(fid, data)  # what the reader thread would call

    msg = veh_rx.recv(timeout=1.0)
    veh_rx.shutdown()
    assert msg is not None and msg.arbitration_id == 0x010
    name, dec = c.decode(0x010, msg.data)
    assert name == "STM32_Control_Command"
    assert str(dec["Control_Flag"]) == "E_Stop"
    assert dec["Target_Speed_mmps"] == 0
    assert str(dec["Driving_State_Cmd"]) == "Stop"


def test_normal_command_does_not_estop(node):
    c = CanCodec()
    veh_rx = can.interface.Bus(interface="virtual", channel=VEHICLE_CHANNEL)

    sig = c.zeros("UI_Command"); sig["Estop_Command"] = 0
    fid, data = c.encode("UI_Command", sig)
    node.handle_frame(fid, data)

    msg = veh_rx.recv(timeout=0.2)
    veh_rx.shutdown()
    assert msg is None


def test_reserved_command_id_4_does_not_estop(node):
    c = CanCodec()
    veh_rx = can.interface.Bus(interface="virtual", channel=VEHICLE_CHANNEL)

    sig = c.zeros("UI_Command")
    sig["Command_Id"] = 4
    sig["Estop_Command"] = 0
    fid, data = c.encode("UI_Command", sig)
    node.handle_frame(fid, data)

    msg = veh_rx.recv(timeout=0.2)
    veh_rx.shutdown()
    assert msg is None


def test_goal_pose_built_from_frame(node):
    c = CanCodec()
    sig = c.zeros("UI_Goal_Pose")
    sig.update({"Goal_X_m": 1.5, "Goal_Y_m": -2.0, "Goal_Yaw_deg": 90.0, "Goal_Valid_Flag": 1})
    _, data = c.encode("UI_Goal_Pose", sig)
    _, dec = c.decode(0x201, data)

    pose = node.goal_pose_from_signals(dec)
    assert pose.header.frame_id == "map"
    assert abs(pose.pose.position.x - 1.5) < 1e-6
    assert abs(pose.pose.position.y + 2.0) < 1e-6
    # yaw 90deg -> qz=sin(45)=0.7071, qw=cos(45)=0.7071
    assert abs(pose.pose.orientation.z - 0.70710678) < 1e-6
    assert abs(pose.pose.orientation.w - 0.70710678) < 1e-6
