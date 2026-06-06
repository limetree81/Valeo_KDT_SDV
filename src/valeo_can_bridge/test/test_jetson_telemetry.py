"""jetson_telemetry_node tests (no hardware; parsers are pure, node uses psutil)."""

import pytest
import rclpy

from valeo_can_bridge.jetson_telemetry_node import (
    JetsonTelemetryNode,
    parse_tegrastats,
    parse_proc_wireless,
)


def test_parse_tegrastats_gpu_and_temp():
    line = ("06-06-2026 22:00:00 RAM 3456/7604MB SWAP 0/3802MB "
            "CPU [12%@1500,5%@1500] GR3D_FREQ 37% CPU@45C GPU@43.5C tj@46C")
    out = parse_tegrastats(line)
    assert out["gpu_percent"] == 37.0
    assert out["gpu_temp_c"] == 43.5
    assert out["cpu_temp_c"] == 45.0


def test_parse_tegrastats_missing_fields():
    out = parse_tegrastats("RAM 100/7604MB SWAP 0/3802MB")
    assert "gpu_percent" not in out and "gpu_temp_c" not in out


def test_parse_proc_wireless_rssi():
    text = (
        "Inter-| sta-|   Quality        |   Discarded packets\n"
        " face | tus | link level noise |  nwid  crypt   frag\n"
        "wlP1p1s0: 0000   49.  -61.  -256        0      0      0\n"
    )
    out = parse_proc_wireless(text)
    assert out["wlP1p1s0"] == -61


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(monkeypatch):
    # Do not spawn the real tegrastats subprocess in tests.
    monkeypatch.setattr(JetsonTelemetryNode, "_start_tegrastats", lambda self: None)
    n = JetsonTelemetryNode()
    yield n
    n.destroy_node()


def test_system_status_has_psutil_keys(node):
    keys = {kv.key for kv in node._build_system_status().values}
    # psutil is present on this machine -> these are real measurements.
    assert {"ram_percent", "swap_percent", "cpu_percent"}.issubset(keys)
    # tegrastats stubbed off -> GPU keys absent (no data, not faked).
    assert "gpu_percent" not in keys


def test_hardware_status_reports_measured_memory(node):
    kv = {k.key: k.value for k in node._build_hardware_status().values}
    assert "orin_memory_gb" in kv
    assert int(kv["orin_memory_gb"]) >= 1   # measured from psutil total, not invented
    assert "jetson_model" in kv
