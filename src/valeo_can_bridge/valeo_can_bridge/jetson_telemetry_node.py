"""jetson_telemetry_node — publishes only values measured on the Jetson itself.

No other-teammate topics are required. Sources:
  - psutil: RAM%, Swap%, CPU%
  - tegrastats (if runnable): GPU usage%, GPU temperature
  - /proc/net/wireless: Wi-Fi RSSI (dBm)
  - /proc/device-tree/model + psutil: Jetson model, total memory (GB)

Published as diagnostic_msgs/DiagnosticStatus key/value pairs on /jetson/system,
/jetson/network, /jetson/hardware. A key is present ONLY when actually measured;
a missing key means "no data" (never a fabricated number). The existing
/system_metrics topic (owned by the YOLO node) is not touched.
"""

import os
import re
import subprocess
import threading

import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue

try:
    import psutil
except ImportError:  # pragma: no cover
    psutil = None


def parse_tegrastats(line: str) -> dict:
    """Extract GPU usage% and temperatures from one tegrastats line."""
    out = {}
    m = re.search(r"GR3D_FREQ\s+(\d+)%", line)
    if m:
        out["gpu_percent"] = float(m.group(1))
    m = re.search(r"\bGPU@([0-9.]+)C", line)
    if m:
        out["gpu_temp_c"] = float(m.group(1))
    m = re.search(r"\bCPU@([0-9.]+)C", line)
    if m:
        out["cpu_temp_c"] = float(m.group(1))
    return out


def parse_proc_wireless(text: str) -> dict:
    """Return {iface: rssi_dbm} from /proc/net/wireless contents."""
    out = {}
    for line in text.splitlines():
        if ":" not in line:
            continue
        iface, _, rest = line.partition(":")
        cols = rest.split()
        # columns: status link level noise ... ; level is index 2
        if len(cols) >= 3:
            try:
                out[iface.strip()] = int(float(cols[2].rstrip(".")))
            except ValueError:
                pass
    return out


class JetsonTelemetryNode(Node):
    def __init__(self):
        super().__init__("jetson_telemetry_node")

        self.declare_parameter("system_period_s", 0.5)
        self.declare_parameter("network_period_s", 1.0)
        self.declare_parameter("hardware_period_s", 5.0)

        self.sys_pub = self.create_publisher(DiagnosticStatus, "/jetson/system", 10)
        self.net_pub = self.create_publisher(DiagnosticStatus, "/jetson/network", 10)
        self.hw_pub = self.create_publisher(DiagnosticStatus, "/jetson/hardware", 10)

        # tegrastats-sourced values (None until a line is parsed).
        self._gpu_percent = None
        self._gpu_temp_c = None
        self._tegrastats_proc = None
        self._tegrastats_ok = False

        if psutil is None:
            self.get_logger().error("psutil not installed; RAM/Swap/CPU will be 'no data'")
        else:
            psutil.cpu_percent(interval=None)  # prime the delta-based reading

        self._start_tegrastats()

        self.create_timer(self.get_parameter("system_period_s").value, self._publish_system)
        self.create_timer(self.get_parameter("network_period_s").value, self._publish_network)
        self.create_timer(self.get_parameter("hardware_period_s").value, self._publish_hardware)

    # --- tegrastats ---------------------------------------------------------

    def _start_tegrastats(self):
        try:
            self._tegrastats_proc = subprocess.Popen(
                ["tegrastats", "--interval", "1000"],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
            )
        except Exception as exc:
            self.get_logger().warning(f"tegrastats unavailable; GPU = no data ({exc})")
            return
        threading.Thread(target=self._tegrastats_loop, daemon=True).start()

    def _tegrastats_loop(self):
        for line in self._tegrastats_proc.stdout:
            parsed = parse_tegrastats(line)
            if "gpu_percent" in parsed:
                self._gpu_percent = parsed["gpu_percent"]
                self._tegrastats_ok = True
            if "gpu_temp_c" in parsed:
                self._gpu_temp_c = parsed["gpu_temp_c"]

    # --- builders (only measured keys are added) ----------------------------

    def _build_system_status(self) -> DiagnosticStatus:
        msg = DiagnosticStatus(name="jetson_system")
        if psutil is not None:
            vm = psutil.virtual_memory()
            sm = psutil.swap_memory()
            _kv(msg, "ram_percent", vm.percent)
            _kv(msg, "swap_percent", sm.percent)
            _kv(msg, "cpu_percent", psutil.cpu_percent(interval=None))
        if self._gpu_percent is not None:
            _kv(msg, "gpu_percent", self._gpu_percent)
        if self._gpu_temp_c is not None:
            _kv(msg, "gpu_temp_c", self._gpu_temp_c)
        return msg

    def _build_network_status(self) -> DiagnosticStatus:
        msg = DiagnosticStatus(name="jetson_network")
        try:
            with open("/proc/net/wireless") as f:
                rssi = parse_proc_wireless(f.read())
        except OSError:
            rssi = {}
        if rssi:
            # First associated wireless interface.
            _kv(msg, "wifi_rssi_dbm", next(iter(rssi.values())))
            _kv(msg, "network_status", 1)  # Online (interface associated)
        return msg

    def _build_hardware_status(self) -> DiagnosticStatus:
        msg = DiagnosticStatus(name="jetson_hardware")
        try:
            with open("/proc/device-tree/model") as f:
                model = f.read().replace("\x00", "").strip()
            _kv(msg, "jetson_model", 1 if "Orin" in model else 0)
        except OSError:
            pass
        if psutil is not None:
            _kv(msg, "orin_memory_gb", round(psutil.virtual_memory().total / 1e9))
        return msg

    def _publish_system(self):
        self.sys_pub.publish(self._build_system_status())

    def _publish_network(self):
        self.net_pub.publish(self._build_network_status())

    def _publish_hardware(self):
        self.hw_pub.publish(self._build_hardware_status())

    def destroy_node(self):
        if self._tegrastats_proc is not None:
            self._tegrastats_proc.terminate()
        super().destroy_node()


def _kv(msg: DiagnosticStatus, key: str, value):
    msg.values.append(KeyValue(key=key, value=str(value)))


def main(args=None):
    rclpy.init(args=args)
    node = JetsonTelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
