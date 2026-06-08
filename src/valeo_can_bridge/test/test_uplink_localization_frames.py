"""can_uplink_node localization/route/KPI frames newly sourced from
/ego_pose (0x10D), /route_progress (0x104) and /path_error (0x102).

WIP / stub - SIL only, not hardware-verified. Synthetic inputs are encoded
through the builders and decoded back with the shared can_codec to check the
round-trip stays within DBC scale resolution. Same in-process virtual bus
pattern as test_uplink_telemetry_frames.py (no root/vcan)."""

import math

import can
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32

from valeo_can_bridge.can_codec import CanCodec
from valeo_can_bridge.can_uplink_node import CanUplinkNode

CHANNEL = "uplink_localization_test"


def pose(x, y, yaw_deg):
    msg = PoseStamped()
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    half = math.radians(yaw_deg) * 0.5
    msg.pose.orientation.z = math.sin(half)
    msg.pose.orientation.w = math.cos(half)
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


def test_ego_pose_roundtrip(node_and_rx):
    n, rx, c = node_and_rx
    n._on_ego_pose(pose(12.34, -5.67, 90.0))
    assert n._try_send("Ego_Pose") is True
    _, dec = c.decode(0x10D, rx.recv(timeout=1.0).data)
    assert abs(dec["Ego_X"] - 12.34) <= 0.01     # scale 0.01 m
    assert abs(dec["Ego_Y"] - (-5.67)) <= 0.01
    assert abs(dec["Ego_Yaw"] - 90.0) <= 0.1     # scale 0.1 deg
    assert dec["Ego_Counter"] == 0               # first send


def test_ego_counter_increments(node_and_rx):
    n, rx, c = node_and_rx
    n._on_ego_pose(pose(1.0, 2.0, 0.0))
    assert n._try_send("Ego_Pose") is True
    assert n._try_send("Ego_Pose") is True
    rx.recv(timeout=1.0)
    _, dec = c.decode(0x10D, rx.recv(timeout=1.0).data)
    assert dec["Ego_Counter"] == 1               # second send


def test_route_progress_roundtrip(node_and_rx):
    n, rx, c = node_and_rx
    n._on_route_progress(Float32(data=42.5))
    assert n._try_send("Route_Status") is True
    _, dec = c.decode(0x104, rx.recv(timeout=1.0).data)
    assert abs(dec["Route_Progress"] - 42.5) <= 0.1   # scale 0.1 m
    # Fields with no source stay at the 0 placeholder (not invented).
    assert dec["Amcl_Error"] == 0
    assert dec["Mission_Success"] == 0
    assert dec["Route_State"] == 0


def test_path_error_roundtrip_m_to_mm(node_and_rx):
    n, rx, c = node_and_rx
    n._on_path_error(Float32(data=0.123))        # metres in -> DBC Path_Error is mm
    assert n._try_send("Realtime_KPI") is True
    _, dec = c.decode(0x102, rx.recv(timeout=1.0).data)
    assert dec["Path_Error"] == 123              # mm, scale 1
    assert abs(dec["Path_Error"] / 1000.0 - 0.123) <= 0.001  # back to m within 1 mm


def test_no_localization_means_no_frames(node_and_rx):
    n, rx, _ = node_and_rx
    assert n._try_send("Ego_Pose") is False
    assert n._try_send("Route_Status") is False
    assert rx.recv(timeout=0.2) is None


def test_ego_pose_out_of_range_is_surfaced_not_clamped(node_and_rx):
    # Ego_X DBC range is +-327 m around the datum. A pose beyond it must NOT be
    # silently clamped: codec.encode raises (strict), _try_send reports it and
    # drops the frame. That is the signal that ego needs a nearer datum.
    n, rx, _ = node_and_rx
    n._on_ego_pose(pose(500.0, 0.0, 0.0))        # 500 m > 327 m
    assert n._try_send("Ego_Pose") is False      # encode failed -> not sent
    assert rx.recv(timeout=0.2) is None
