"""datum_node — broadcasts the fixed system coordinate origin as Map_Datum (0x108).

The whole system shares ONE fixed datum. It is NOT the HD-map storage anchor
(enu_origin_wgs84 in testarea_all_enu.json) -- that point sits ~1.7 km from the
driving area, which overflows 0x10D Ego_X/Y (int16 x 0.01 m, +-327 m). Instead
the datum is a point inside the driving area, picked in QGIS at the centre of
the demo area: lat 35.8341190, lon 128.6862139 (= ENU ~(658, 190) m
relative to the HD json origin; see the offset note below).
This node puts that single origin on CAN at 1 Hz so the PC_UI (and any other
datum consumer) anchors to exactly the same point the GPS/EKF localization uses.
See docs/decisions/2026-06-10_datum-fixed.md.

Scope of meaning: real-vehicle / GPS localization only. In SIL there is no
navsat and sil_vehicle_sim emits /ego_pose directly, so the datum has no effect
there. This node is the proper real-vehicle / multi-map path; for a demo
fallback the UI may hardcode the same constant and behave identically (the datum
is fixed, so a hardcoded copy and this broadcast are equivalent).

DBC contract — Map_Datum (0x108), GenMsgCycleTime 1000 ms (1 Hz):
  Origin_Latitude_1e7  : int32 signed, unit deg_1e-7, scale 1  -> raw = deg * 1e7
  Origin_Longitude_1e7 : int32 signed, unit deg_1e-7, scale 1
Resolution 1e-7 deg ~= 1.1 cm (well below any localization need). The default
lat/lon encode to exact int32 values (358341190 / 1286862139) and round-trip
with zero error -- see test/test_datum_frame.py.

This node is a separate node (not a can_uplink builder) on purpose:
  - can_uplink only emits a frame when it has a *live input source* and never
    invents values; the datum is a static config constant, not a live input, so
    it would violate that node's documented contract.
  - the datum is a localization anchor that must be available independently of
    the telemetry uplink stack, with its own can1 default, so localization
    (금경훈) can bring it up alongside the EKF without the whole uplink node.
"""

import rclpy
from rclpy.node import Node

from valeo_can_bridge.can_codec import CanCodec

try:
    import can
except ImportError:  # pragma: no cover - ROS target dependency
    can = None


# Fixed datum (WGS84), picked in QGIS at the centre of the demo driving area.
# 정본은 ~/ros2_ws/config/common.yaml datum_lat/lon — 동기 유지.
# 측위·맵 정합은 HD맵과 동일 투영(EPSG:5179)으로 한다(gps_coordinate_model=epsg5179).
# datum 을 EPSG:5179 로 투영 후 맵 origin5179 를 빼면 datum 의 맵-로컬 좌표
# (656.5411, 197.5677) = 기하 정합값의 기준점이다. 실제 적용 map_offset_xy 는
# common.yaml 단일 출처(기하값 + 맵 georef 보정)이며 런치가 주입한다 — 여기에 값을
# 하드코딩하지 않는다. (구 ecef_enu 기준 [-659.0465,-189.6926]은 투영 불일치로 폐기.)
# 위 datum lat/lon 의 7 decimals == 0x108 1e-7 deg resolution
# (encodes to 358341190 / 1286862139).
DATUM_LAT_DEFAULT = 35.8341190
DATUM_LON_DEFAULT = 128.6862139

INT32_MIN = -2147483648
INT32_MAX = 2147483647


class DatumNode(Node):
    def __init__(self):
        super().__init__("datum_node")

        # gps_first_fix is intentionally NOT implemented yet (see TODO below).
        self.declare_parameter("datum_mode", "fixed")
        self.declare_parameter("datum_lat", DATUM_LAT_DEFAULT)
        self.declare_parameter("datum_lon", DATUM_LON_DEFAULT)
        self.declare_parameter("can_interface", "socketcan")
        self.declare_parameter("can_channel", "can1")
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("dbc_path", "")  # empty -> bundled package DBC

        self.mode = self.get_parameter("datum_mode").value
        self.lat = float(self.get_parameter("datum_lat").value)
        self.lon = float(self.get_parameter("datum_lon").value)
        self.interface = self.get_parameter("can_interface").value
        self.channel = self.get_parameter("can_channel").value
        self.bitrate = int(self.get_parameter("can_bitrate").value)

        # TODO(datum_mode="gps_first_fix"): subscribe /fix (sensor_msgs/NavSatFix)
        # and latch the first valid fix as the datum instead of the fixed param.
        # Not implemented now -- only "fixed" is supported. Note gps_enu_bridge
        # already latches its own first fix internally; a future gps_first_fix
        # mode here would mirror that single origin onto 0x108.
        if self.mode != "fixed":
            self.get_logger().warning(
                f'datum_mode="{self.mode}" not implemented; falling back to "fixed".'
            )

        self.codec = CanCodec(self.get_parameter("dbc_path").value or None)

        # Encode to the DBC's 1e7-degree integer and range-check up front so a
        # bad datum is a loud error, not a silently shifted map.
        self.lat_1e7 = int(round(self.lat * 1e7))
        self.lon_1e7 = int(round(self.lon * 1e7))
        for label, value in (("lat", self.lat_1e7), ("lon", self.lon_1e7)):
            if not (INT32_MIN <= value <= INT32_MAX):
                self.get_logger().error(
                    f"datum {label}*1e7={value} out of int32 range; "
                    "Map_Datum will fail to encode."
                )

        self.bus = None
        self.open_bus()

        cyc = self.codec.cycle_time_ms("Map_Datum")  # DBC: 1000 ms
        self.period_s = (cyc / 1000.0) if cyc else 1.0
        self.create_timer(self.period_s, self._tick)

        self.get_logger().info(
            f"datum_node: Map_Datum(0x108) lat={self.lat:.7f} lon={self.lon:.7f} "
            f"(lat_1e7={self.lat_1e7}, lon_1e7={self.lon_1e7}) "
            f"@ {1.0 / self.period_s:.0f}Hz on {self.channel}"
        )

    def open_bus(self):
        if can is None:
            self.get_logger().error("python-can is not installed.")
            return
        try:
            self.bus = can.interface.Bus(
                channel=self.channel, interface=self.interface, bitrate=self.bitrate
            )
            self.get_logger().info(f"datum CAN opened on {self.channel} @ {self.bitrate}")
        except Exception as exc:
            self.get_logger().error(f"Failed to open {self.channel}: {exc}")

    def _tick(self):
        if self.bus is None:
            return
        sig = self.codec.zeros("Map_Datum")
        sig["Origin_Latitude_1e7"] = self.lat_1e7
        sig["Origin_Longitude_1e7"] = self.lon_1e7
        try:
            frame_id, data = self.codec.encode("Map_Datum", sig)
        except Exception as exc:
            self.get_logger().warning(f"Map_Datum not sent (encode failed): {exc}")
            return
        try:
            self.bus.send(
                can.Message(arbitration_id=frame_id, data=data, is_extended_id=False)
            )
        except Exception as exc:
            self.get_logger().warning(f"CAN send Map_Datum failed: {exc}")

    def destroy_node(self):
        if self.bus is not None:
            self.bus.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DatumNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
