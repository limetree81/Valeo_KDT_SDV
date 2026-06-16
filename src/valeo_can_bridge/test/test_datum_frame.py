"""datum_node Map_Datum (0x108) over a python-can virtual bus (in-process, no
root/vcan). Verifies the fixed HD-ENU datum encodes and round-trips to the input
lat/lon within the DBC's 1e-7 deg resolution."""

import can
import pytest
import rclpy

from valeo_can_bridge.can_codec import CanCodec
from valeo_can_bridge.datum_node import (
    DatumNode,
    DATUM_LAT_DEFAULT,
    DATUM_LON_DEFAULT,
)

CHANNEL = "datum_frame_test"


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node_and_rx(monkeypatch):
    # Do not let the node touch a real socketcan bus during the test.
    monkeypatch.setattr(DatumNode, "open_bus", lambda self: None)
    rx = can.interface.Bus(channel=CHANNEL, interface="virtual")
    node = DatumNode()
    node.bus = can.interface.Bus(channel=CHANNEL, interface="virtual")
    yield node, rx
    node.destroy_node()
    rx.shutdown()


def test_datum_roundtrip(node_and_rx):
    node, rx = node_and_rx
    node._tick()
    msg = rx.recv(timeout=1.0)
    assert msg is not None, "no Map_Datum frame received"

    codec = CanCodec()
    name, sig = codec.decode(msg.arbitration_id, msg.data)
    assert name == "Map_Datum"
    assert msg.arbitration_id == 0x108

    # Exact integer encoding (deg * 1e7, scale 1).
    assert int(sig["Origin_Latitude_1e7"]) == round(DATUM_LAT_DEFAULT * 1e7)
    assert int(sig["Origin_Longitude_1e7"]) == round(DATUM_LON_DEFAULT * 1e7)

    # Recovered degrees within the 1e-7 deg (~1.1 cm) resolution.
    lat_r = int(sig["Origin_Latitude_1e7"]) / 1e7
    lon_r = int(sig["Origin_Longitude_1e7"]) / 1e7
    assert abs(lat_r - DATUM_LAT_DEFAULT) <= 1e-7
    assert abs(lon_r - DATUM_LON_DEFAULT) <= 1e-7
