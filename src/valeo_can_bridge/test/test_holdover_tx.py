"""Hardware-free tests for the 0x010 holdover transmit logic.

These run without a CAN bus: the node is constructed (SocketCAN open fails on a
dev machine, so self.bus stays None), then we swap in a FakeBus and drive
tx_timer_callback() directly. No ROS spin, no real hardware.
"""

import struct

import pytest
import rclpy
from rclpy.duration import Duration

from valeo_can_bridge.can_bridge_node import CanBridgeNode, CAN_CMD_ID


class FakeBus:
    def __init__(self):
        self.sent = []

    def send(self, msg):
        self.sent.append(msg)

    def recv(self, timeout=None):
        return None

    def shutdown(self):
        pass


def decode_0x010(payload: bytes):
    speed, steering_x100, state, alive, flag, _reserved = struct.unpack("<hhBBBB", payload)
    return {
        "speed_mmps": speed,
        "steering_x100": steering_x100,
        "state": state,
        "alive": alive,
        "flag": flag,
    }


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(monkeypatch):
    # Keep the test hardware-free and deterministic: never open a real SocketCAN
    # interface (this machine actually has can0 up).
    monkeypatch.setattr(CanBridgeNode, "open_can", lambda self: None)
    n = CanBridgeNode()
    n.bus = FakeBus()
    n.command_timeout_s = 0.2
    yield n
    n.destroy_node()


def test_fresh_command_is_held_over(node):
    """A recent command is resent verbatim (speed preserved)."""
    node._last_cmd = (500, 1500, 2, 0)  # 500 mm/s, 15.00 deg, Autonomous, Normal
    node._last_cmd_time = node.get_clock().now()

    node.tx_timer_callback()

    assert len(node.bus.sent) == 1
    msg = node.bus.sent[0]
    assert msg.arbitration_id == CAN_CMD_ID
    decoded = decode_0x010(bytes(msg.data))
    assert decoded["speed_mmps"] == 500
    assert decoded["steering_x100"] == 1500


def test_stale_command_emits_stop(node):
    """When the upstream is older than the timeout, a speed-0 stop state goes out."""
    node._last_cmd = (500, 1500, 2, 0)
    node._last_cmd_time = node.get_clock().now() - Duration(seconds=1.0)

    node.tx_timer_callback()

    assert len(node.bus.sent) == 1, "a stop frame must still be transmitted"
    decoded = decode_0x010(bytes(node.bus.sent[0].data))
    assert decoded["speed_mmps"] == 0, "stale upstream must command speed 0"
    assert decoded["steering_x100"] == 0, "stale upstream must release steering to center"
    assert decoded["state"] == 4, "stale upstream must emit stop state"
    assert decoded["state"] == 4, "stale upstream must publish Stop state"


def test_estop_latch_emits_estop_without_prior_command(node):
    node._estop_latched = True

    node.tx_timer_callback()

    assert len(node.bus.sent) == 1
    decoded = decode_0x010(bytes(node.bus.sent[0].data))
    assert decoded["speed_mmps"] == 0
    assert decoded["steering_x100"] == 0
    assert decoded["state"] == 4
    assert decoded["flag"] == 255


def test_estop_latch_overrides_fresh_command(node):
    node._last_cmd = (500, 1500, 2, 0)
    node._last_cmd_time = node.get_clock().now()
    node._estop_latched = True

    node.tx_timer_callback()

    decoded = decode_0x010(bytes(node.bus.sent[0].data))
    assert decoded["speed_mmps"] == 0
    assert decoded["steering_x100"] == 0
    assert decoded["state"] == 4
    assert decoded["flag"] == 255


def test_estop_latch_can_be_cleared_by_rearm_request(node):
    from std_msgs.msg import Bool

    node._estop_latched = True
    node.estop_callback(Bool(data=False))

    assert node._estop_latched is False


def test_no_command_sends_nothing(node):
    """Before any command arrives, the timer must not transmit."""
    node.tx_timer_callback()
    assert node.bus.sent == []


def test_alive_counter_increments_each_send(node):
    node._last_cmd = (500, 0, 2, 0)
    node._last_cmd_time = node.get_clock().now()

    node.tx_timer_callback()
    node.tx_timer_callback()

    a0 = decode_0x010(bytes(node.bus.sent[0].data))["alive"]
    a1 = decode_0x010(bytes(node.bus.sent[1].data))["alive"]
    assert (a1 - a0) & 0xFF == 1
