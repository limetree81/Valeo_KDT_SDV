#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import NavSatFix, NavSatStatus
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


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


# --- EPSG:5179 (Korea 2000 / Unified CS, Transverse Mercator on GRS80) ---
# HD 맵(testarea_all_enu.json)이 이 투영의 격자좌표(enu_origin_epsg5179)로 만들어졌다.
# 측위를 같은 투영으로 내야 맵과 ENU 프레임이 일치한다(ECEF-ENU와는 자오선수렴 회전
# +스케일로 어긋나 위치의존 m단위 오차 발생 — 검증 결과 실차 정합 실패의 근본원인).
GRS80_A_M = 6378137.0
GRS80_F = 1.0 / 298.257222101
GRS80_E2 = GRS80_F * (2.0 - GRS80_F)
TM5179_LAT0 = math.radians(38.0)
TM5179_LON0 = math.radians(127.5)
TM5179_K0 = 0.9996
TM5179_X0 = 1000000.0
TM5179_Y0 = 2000000.0


def geodetic_to_tm5179(lat_deg, lon_deg):
    """WGS84/GRS80 lat,lon(deg) -> EPSG:5179 easting,northing(m). Returns (x, y)."""
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    e2 = GRS80_E2
    ep2 = e2 / (1.0 - e2)
    a = GRS80_A_M
    N = a / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
    T = math.tan(lat) ** 2
    C = ep2 * math.cos(lat) ** 2
    A = (lon - TM5179_LON0) * math.cos(lat)

    def meridian_arc(phi):
        return a * (
            (1 - e2 / 4 - 3 * e2 ** 2 / 64 - 5 * e2 ** 3 / 256) * phi
            - (3 * e2 / 8 + 3 * e2 ** 2 / 32 + 45 * e2 ** 3 / 1024) * math.sin(2 * phi)
            + (15 * e2 ** 2 / 256 + 45 * e2 ** 3 / 1024) * math.sin(4 * phi)
            - (35 * e2 ** 3 / 3072) * math.sin(6 * phi)
        )

    M = meridian_arc(lat)
    M0 = meridian_arc(TM5179_LAT0)
    x = TM5179_X0 + TM5179_K0 * N * (
        A + (1 - T + C) * A ** 3 / 6
        + (5 - 18 * T + T ** 2 + 72 * C - 58 * ep2) * A ** 5 / 120
    )
    y = TM5179_Y0 + TM5179_K0 * (
        M - M0 + N * math.tan(lat) * (
            A ** 2 / 2 + (5 - T + 9 * C + 4 * C ** 2) * A ** 4 / 24
            + (61 - 58 * T + T ** 2 + 600 * C - 330 * ep2) * A ** 6 / 720
        )
    )
    return x, y


# --- idea B 2단계 회전 GPS 게이팅 (순수, ROS 무관 — 단위테스트용) ---
def gps_gate_active(enable, turn_active, age_s, timeout_s):
    """회전 중 GPS 게이팅을 적용할지. enable AND turn_active AND 신선(age<=timeout).
    age_s=None(미수신)이면 fail-safe로 False(GPS 복원)."""
    return bool(enable and turn_active and age_s is not None and age_s <= timeout_s)


def inflate_horizontal_cov(var_x, var_y, gate, turn_cov):
    """게이트 ON이면 수평 공분산을 turn_cov로 인플레(EKF가 GPS 무시=DR). 수직 불변."""
    if gate:
        return max(var_x, turn_cov), max(var_y, turn_cov)
    return var_x, var_y


class GpsEnuBridge(Node):
    def __init__(self):
        super().__init__('gps_enu_bridge')

        self.declare_parameter('fix_topic', '/fix')
        self.declare_parameter('odom_topic', '/odometry/gps')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('earth_radius_m', 6378137.0)
        # 기본값 epsg5179 = HD맵과 동일 투영(hd_path map_offset_xy 기본값과 한 쌍).
        # 배포는 common.yaml(gps_coordinate_model)이 주입. ecef_enu/equirectangular도 선택 가능.
        self.declare_parameter('coordinate_model', 'epsg5179')
        self.declare_parameter('datum_lat', 35.8341190)
        self.declare_parameter('datum_lon', 128.6862139)
        self.declare_parameter('datum_alt', 0.0)
        self.declare_parameter('min_fix_status', int(NavSatStatus.STATUS_FIX))
        self.declare_parameter('require_known_covariance', True)
        # [2026-06-19] EKF가 비-RTK GPS 과신 방지: 측정 공분산 하한 0.01(σ0.1m)→3.0(σ≈1.7m).
        #   정본=common.yaml gps_min_horizontal_covariance_m2(런치 주입, 노드 기본값과 동기).
        self.declare_parameter('min_horizontal_covariance_m2', 3.0)
        self.declare_parameter('min_vertical_covariance_m2', 0.04)
        self.declare_parameter('default_horizontal_covariance_m2', 4.0)
        self.declare_parameter('default_vertical_covariance_m2', 9.0)
        self.declare_parameter('max_horizontal_covariance_m2', 25.0)
        self.declare_parameter('max_vertical_covariance_m2', 100.0)
        self.declare_parameter('max_datum_distance_m', 5000.0)

        # --- idea B 2단계: 회전 중 GPS 게이팅(공분산 인플레=DR) ----------------------------
        # hd_path 비교기의 /route/turn_active가 True인 동안 GPS 수평 공분산을 거대값으로 올려
        # EKF가 GPS를 무시하고 IMU+휠로 coast(dead-reckon)하게 한다(회전 중 GPS 튐 차단).
        # ★기본 OFF — 관측 bag GO/NO-GO + 휠 sanitizer 라이브검증 통과 전엔 켜지 않는다(액추에이션).
        self.declare_parameter('gps_gate_enable', False)
        # 게이팅 시 적용할 수평 공분산(m²). 1e6 → σ=1000m, EKF 기여 ≈ 0.
        self.declare_parameter('gps_turn_covariance_m2', 1.0e6)
        self.declare_parameter('turn_active_topic', '/route/turn_active')
        # turn_active 신선도 타임아웃(s). 이 시간 내 갱신 없으면 미수신=게이트 해제(fail-safe:
        # 비교기가 죽어도 GPS가 영구히 꺼지지 않게 — 안전방향은 GPS 복원).
        self.declare_parameter('gps_gate_timeout_s', 0.5)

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

        # idea B 2단계 게이팅 파라미터/상태
        self.gps_gate_enable = bool(self.get_parameter('gps_gate_enable').value)
        self.gps_turn_covariance_m2 = float(self.get_parameter('gps_turn_covariance_m2').value)
        self.turn_active_topic = self.get_parameter('turn_active_topic').value
        self.gps_gate_timeout_s = float(self.get_parameter('gps_gate_timeout_s').value)
        self._turn_active = False
        self._turn_active_stamp = None   # 마지막 turn_active 수신 시각
        self._gate_on = False            # 현재 게이팅 적용 여부(전환 로깅용)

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

        # 회전 게이팅 신호(hd_path 비교기). 게이팅 활성 시에만 구독.
        if self.gps_gate_enable:
            self.create_subscription(
                Bool, self.turn_active_topic, self._on_turn_active, 10)
            self.get_logger().warn(
                'GPS 회전 게이팅 ON: %s=True 동안 수평 cov→%.0e m² (DR). timeout=%.1fs'
                % (self.turn_active_topic, self.gps_turn_covariance_m2, self.gps_gate_timeout_s))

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

        if self.coordinate_model == 'epsg5179':
            # HD 맵과 동일 투영(EPSG:5179)으로 내고 datum 기준 상대좌표화.
            # 맵도 EPSG:5179이므로 ego↔맵 차이는 순수 상수(datum의 격자좌표 - 맵원점)
            # 가 되어 hd_path의 map_offset_xy로 위치의존 잔차 없이 완전 정합된다.
            x, y = geodetic_to_tm5179(msg.latitude, msg.longitude)
            x0, y0 = geodetic_to_tm5179(self.datum_lat, self.datum_lon)
            return x - x0, y - y0, msg.altitude - self.alt0_m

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

    def _on_turn_active(self, msg):
        self._turn_active = bool(msg.data)
        self._turn_active_stamp = self.get_clock().now()

    def _gate_active(self):
        """현재 GPS 게이팅을 적용해야 하는가(순수 gps_gate_active에 신선도 위임)."""
        age = (None if self._turn_active_stamp is None else
               (self.get_clock().now() - self._turn_active_stamp).nanoseconds * 1e-9)
        return gps_gate_active(
            self.gps_gate_enable, self._turn_active, age, self.gps_gate_timeout_s)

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

        # idea B 2단계: 회전 중이면 수평 공분산을 인플레해 EKF가 GPS를 무시(IMU+휠 DR).
        # 수직(z)은 그대로 — 회전과 무관. 전환 시 1회 로깅(bag에 게이팅 구간 표시).
        gate = self._gate_active()
        gps_var_x, gps_var_y = inflate_horizontal_cov(
            gps_var_x, gps_var_y, gate, self.gps_turn_covariance_m2)
        if gate != self._gate_on:
            self._gate_on = gate
            self.get_logger().info(
                'GPS 게이트 %s (회전 %s) → 수평 cov=%.0e'
                % ('ON' if gate else 'OFF', 'IN' if gate else 'OUT',
                   gps_var_x if gate else self.min_horizontal_covariance_m2))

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
