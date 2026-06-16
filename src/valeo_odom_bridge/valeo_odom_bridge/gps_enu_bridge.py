#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import NavSatFix, NavSatStatus
from nav_msgs.msg import Odometry


WGS84_A_M = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def geodetic_to_ecef(lat_deg, lon_deg, alt_m):
    lat_rad = math.radians(lat_deg)
    lon_rad = math.radians(lon_deg)
    sin_lat = math.sin(lat_rad)
    cos_lat = math.cos(lat_rad)
    sin_lon = math.sin(lon_rad)
    cos_lon = math.cos(lon_rad)
    prime_vertical = WGS84_A_M / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (prime_vertical + alt_m) * cos_lat * cos_lon
    y = (prime_vertical + alt_m) * cos_lat * sin_lon
    z = (prime_vertical * (1.0 - WGS84_E2) + alt_m) * sin_lat
    return x, y, z


def ecef_delta_to_enu(dx, dy, dz, lat0_rad, lon0_rad):
    sin_lat0 = math.sin(lat0_rad)
    cos_lat0 = math.cos(lat0_rad)
    sin_lon0 = math.sin(lon0_rad)
    cos_lon0 = math.cos(lon0_rad)
    east_m = -sin_lon0 * dx + cos_lon0 * dy
    north_m = (
        -sin_lat0 * cos_lon0 * dx
        - sin_lat0 * sin_lon0 * dy
        + cos_lat0 * dz
    )
    up_m = (
        cos_lat0 * cos_lon0 * dx
        + cos_lat0 * sin_lon0 * dy
        + sin_lat0 * dz
    )
    return east_m, north_m, up_m


def geodetic_to_enu(lat_deg, lon_deg, alt_m, lat0_deg, lon0_deg, alt0_m):
    x0, y0, z0 = geodetic_to_ecef(lat0_deg, lon0_deg, alt0_m)
    x, y, z = geodetic_to_ecef(lat_deg, lon_deg, alt_m)
    return ecef_delta_to_enu(
        x - x0,
        y - y0,
        z - z0,
        math.radians(lat0_deg),
        math.radians(lon0_deg),
    )


class GpsEnuBridge(Node):
    def __init__(self):
        super().__init__('gps_enu_bridge')

        self.declare_parameter('fix_topic', '/fix')
        self.declare_parameter('odom_topic', '/odometry/gps')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('earth_radius_m', 6378137.0)
        self.declare_parameter('coordinate_model', 'ecef_enu')
        self.declare_parameter('datum_lat', 35.8341190)
        self.declare_parameter('datum_lon', 128.6862139)
        self.declare_parameter('datum_alt', 0.0)
        self.declare_parameter('min_fix_status', int(NavSatStatus.STATUS_FIX))
        self.declare_parameter('require_known_covariance', True)
        self.declare_parameter('min_horizontal_covariance_m2', 0.01)
        self.declare_parameter('min_vertical_covariance_m2', 0.04)
        self.declare_parameter('default_horizontal_covariance_m2', 4.0)
        self.declare_parameter('default_vertical_covariance_m2', 9.0)
        self.declare_parameter('max_horizontal_covariance_m2', 25.0)
        self.declare_parameter('max_vertical_covariance_m2', 100.0)
        self.declare_parameter('max_datum_distance_m', 5000.0)

        self.fix_topic = self.get_parameter('fix_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.earth_radius_m = float(self.get_parameter('earth_radius_m').value)
        self.coordinate_model = str(self.get_parameter('coordinate_model').value)
        self.min_fix_status = int(self.get_parameter('min_fix_status').value)
        self.require_known_covariance = bool(self.get_parameter('require_known_covariance').value)
        self.min_horizontal_covariance_m2 = float(
            self.get_parameter('min_horizontal_covariance_m2').value
        )
        self.min_vertical_covariance_m2 = float(
            self.get_parameter('min_vertical_covariance_m2').value
        )
        self.default_horizontal_covariance_m2 = float(
            self.get_parameter('default_horizontal_covariance_m2').value
        )
        self.default_vertical_covariance_m2 = float(
            self.get_parameter('default_vertical_covariance_m2').value
        )
        self.max_horizontal_covariance_m2 = float(
            self.get_parameter('max_horizontal_covariance_m2').value
        )
        self.max_vertical_covariance_m2 = float(
            self.get_parameter('max_vertical_covariance_m2').value
        )
        self.max_datum_distance_m = float(self.get_parameter('max_datum_distance_m').value)

        datum_lat = float(self.get_parameter('datum_lat').value)
        datum_lon = float(self.get_parameter('datum_lon').value)
        datum_alt = float(self.get_parameter('datum_alt').value)

        if datum_lat != 0.0 and datum_lon != 0.0:
            self.datum_lat = datum_lat
            self.datum_lon = datum_lon
            self.lat0_rad = math.radians(datum_lat)
            self.lon0_rad = math.radians(datum_lon)
            self.alt0_m = datum_alt
            self.datum_set = True
            self.get_logger().info(
                f'Datum fixed: lat={datum_lat:.7f}, lon={datum_lon:.7f}, alt={datum_alt:.2f}'
            )
        else:
            self.datum_set = False
            self.datum_lat = 0.0
            self.datum_lon = 0.0
            self.lat0_rad = 0.0
            self.lon0_rad = 0.0
            self.alt0_m = 0.0
            self.get_logger().info('First valid GPS fix will be used as datum.')

        self.last_east_m = 0.0
        self.last_north_m = 0.0
        self.rx_count = 0
        self.valid_count = 0
        self.reject_status_count = 0
        self.reject_coord_count = 0
        self.reject_cov_count = 0
        self.reject_range_count = 0

        self.fix_sub = self.create_subscription(
            NavSatFix,
            self.fix_topic,
            self.fix_callback,
            10
        )

        self.odom_pub = self.create_publisher(
            Odometry,
            self.odom_topic,
            10
        )

        self.debug_timer = self.create_timer(1.0, self.print_debug)

        self.get_logger().info(
            f'GPS ENU bridge started. input={self.fix_topic}, output={self.odom_topic}'
        )

    def _enu_from_fix(self, msg):
        if self.coordinate_model == 'equirectangular':
            lat_rad = math.radians(msg.latitude)
            lon_rad = math.radians(msg.longitude)
            d_lat = lat_rad - self.lat0_rad
            d_lon = lon_rad - self.lon0_rad
            east_m = d_lon * math.cos(self.lat0_rad) * self.earth_radius_m
            north_m = d_lat * self.earth_radius_m
            up_m = msg.altitude - self.alt0_m
            return east_m, north_m, up_m

        if self.coordinate_model == 'ecef_enu':
            return geodetic_to_enu(
                msg.latitude,
                msg.longitude,
                msg.altitude,
                self.datum_lat,
                self.datum_lon,
                self.alt0_m,
            )

        raise ValueError(f'Unsupported coordinate_model: {self.coordinate_model}')

    def _extract_covariance(self, msg):
        if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            if self.require_known_covariance:
                return None
            return (
                self.default_horizontal_covariance_m2,
                self.default_horizontal_covariance_m2,
                self.default_vertical_covariance_m2,
            )

        raw_x = float(msg.position_covariance[0])
        raw_y = float(msg.position_covariance[4])
        raw_z = float(msg.position_covariance[8])
        if (
            not math.isfinite(raw_x)
            or not math.isfinite(raw_y)
            or not math.isfinite(raw_z)
            or raw_x <= 0.0
            or raw_y <= 0.0
            or raw_z <= 0.0
            or raw_x > self.max_horizontal_covariance_m2
            or raw_y > self.max_horizontal_covariance_m2
            or raw_z > self.max_vertical_covariance_m2
        ):
            return None

        return (
            max(raw_x, self.min_horizontal_covariance_m2),
            max(raw_y, self.min_horizontal_covariance_m2),
            max(raw_z, self.min_vertical_covariance_m2),
        )

    def fix_callback(self, msg):
        self.rx_count += 1

        if msg.status.status < self.min_fix_status:
            self.reject_status_count += 1
            return

        if (
            not math.isfinite(msg.latitude)
            or not math.isfinite(msg.longitude)
            or not math.isfinite(msg.altitude)
            or abs(msg.latitude) < 1e-9
            or abs(msg.longitude) < 1e-9
        ):
            self.reject_coord_count += 1
            return

        if not self.datum_set:
            self.datum_lat = msg.latitude
            self.datum_lon = msg.longitude
            self.lat0_rad = math.radians(msg.latitude)
            self.lon0_rad = math.radians(msg.longitude)
            self.alt0_m = msg.altitude
            self.datum_set = True

            self.get_logger().warn(
                f'DATUM SET | lat={msg.latitude:.7f}, lon={msg.longitude:.7f}, alt={msg.altitude:.2f}m'
            )

        gps_cov = self._extract_covariance(msg)
        if gps_cov is None:
            self.reject_cov_count += 1
            return

        east_m, north_m, up_m = self._enu_from_fix(msg)
        if math.hypot(east_m, north_m) > self.max_datum_distance_m:
            self.reject_range_count += 1
            return

        self.last_east_m = east_m
        self.last_north_m = north_m
        self.valid_count += 1

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id

        odom.pose.pose.position.x = east_m
        odom.pose.pose.position.y = north_m
        odom.pose.pose.position.z = up_m

        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = 0.0
        odom.pose.pose.orientation.w = 1.0

        gps_var_x, gps_var_y, gps_var_z = gps_cov

        odom.pose.covariance[0] = gps_var_x
        odom.pose.covariance[7] = gps_var_y
        odom.pose.covariance[14] = gps_var_z

        odom.pose.covariance[21] = 999999.0
        odom.pose.covariance[28] = 999999.0
        odom.pose.covariance[35] = 999999.0

        odom.twist.covariance[0] = 999999.0
        odom.twist.covariance[7] = 999999.0
        odom.twist.covariance[14] = 999999.0
        odom.twist.covariance[21] = 999999.0
        odom.twist.covariance[28] = 999999.0
        odom.twist.covariance[35] = 999999.0

        self.odom_pub.publish(odom)

    def print_debug(self):
        if not self.datum_set:
            self.get_logger().info(
                f'RX_FIX={self.rx_count} VALID={self.valid_count} | waiting for valid GPS fix'
            )
            return

        self.get_logger().info(
            f'RX_FIX={self.rx_count} VALID={self.valid_count} | '
            f'E={self.last_east_m:.2f}m N={self.last_north_m:.2f}m | '
            f'REJECT(status={self.reject_status_count}, coord={self.reject_coord_count}, '
            f'cov={self.reject_cov_count}, range={self.reject_range_count})'
        )


def main(args=None):
    rclpy.init(args=args)

    node = GpsEnuBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
