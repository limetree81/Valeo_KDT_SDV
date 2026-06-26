#!/usr/bin/env python3
# valeo_system — NEW integration node (does not modify any existing package).
"""odom_to_ego_node: EKF Odometry -> /ego_pose (PoseStamped).

실차에서 계획(hd_path)·제어(pure_pursuit)·텔레메트리(can_uplink)는 모두 /ego_pose
(PoseStamped)를 구독한다. 실 측위(robot_localization ekf)는 nav_msgs/Odometry를
/odometry/global(map 프레임)로 낸다 — 타입·토픽이 달라 이 노드가 잇는다.

[GPS 안테나 lever-arm] gps_enu_bridge가 안테나 위치를 그대로 base_link로 발행하므로,
안테나가 후축 중심(base_link)보다 (forward,left)만큼 떨어졌으면 yaw로 회전시켜
빼서 Pure Pursuit 제어 기준점인 후륜축 중심으로 복원한다.

비전 횡 측위 보정(lane_correct)은 HD 차로중심선 기준 signed 횡거리와
/lane/center_deviation이 같아지도록 ego 위치를 법선 방향으로 옮긴다. 진행방향과 헤딩
각도차가 max_heading_error_rad를 넘는 링크(대향 차로)는 후보에서 배제한다(heading gate).

[안정화 2가지]
(1) 입력 GPS 점프 게이트(_jump_gate): /odometry/global이 정지 중 GPS 멀티패스로 한 틱에
    수 m 텔레포트하면 물리한계로 clamp한다(per-step 점프를 한계 이하로 자름).
(2) sticky + 종방향 topology 후보 제약(_select_candidates): 매 틱 전체에서 nearest를 다시
    고르지 않고, 직전 채택 링크와 그 종방향 이웃 서브셋에서만 고른다. GPS가 튀어도 같은방향
    평행 옆차로로 갈아타지(사각형 oscillation) 못한다. 재획득(전체)은 초기·lane gap 경계
    직후에만 허용. heading gate는 tie-break/대향 가드로 유지.
"""

import math
import os

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32, Bool, Int32

from hd_planning import path_geometry as geom
from hd_planning.hd_map_io import load_hd_map


def _yaw_from_quat(q):
    """Planar yaw (rad) from a geometry_msgs quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def slew_offset(prev, target, max_step):
    """prev 오프셋에서 target 오프셋 방향으로 한 스텝 최대 ``max_step``(m)만 이동.

    lane_correct가 더하는 횡보정 오프셋의 프레임간 변화율을 제한한다. base(EKF) 운동에는
    적용하지 않으므로 실제 차량 이동(전/후진·재배치)은 그대로 통과하고, 중심선 전환·lane_dev
    급변·fresh↔stale 토글로 생기는 인위적 횡 텔레포트만 부드럽게 흡수한다.
    """
    dx = target[0] - prev[0]
    dy = target[1] - prev[1]
    mag = math.hypot(dx, dy)
    if max_step > 0.0 and mag > max_step:
        s = max_step / mag
        dx *= s
        dy *= s
    return prev[0] + dx, prev[1] + dy


def heading_snap_weight(heading_err_deg, full_deg, zero_deg):
    """heading 일관성 → 차로보정 snap 가중 [0,1].

    채택 중심선 tangent와 ego yaw의 각도차로 보정 강도를 정한다. full_deg 이하면 1.0(완전 snap:
    "이 차로를 추종 중"이 맞음), zero_deg 이상이면 0.0(un-snap: ego를 중심선에 박지 않고 base(EKF)를
    그대로 보여 실제 이탈을 드러냄), 그 사이는 선형. 임계는 정상주행 실측 기반(2026-06-21 bag:
    정상 med 6.5°, p99 25°, max 31°, >35° 지속 0초).
    """
    e = abs(heading_err_deg)
    if e <= full_deg:
        return 1.0
    if e >= zero_deg or zero_deg <= full_deg:
        return 0.0
    return (zero_deg - e) / (zero_deg - full_deg)


def _heading_at_projection(points, proj):
    seg = max(0, min(int(proj["seg"]), len(points) - 2))
    ax, ay = points[seg]
    bx, by = points[seg + 1]
    return math.atan2(by - ay, bx - ax)


def _lane_corrected_xy(centerlines, x, y, yaw, lane_dev, lane_dev_sign,
                       max_heading_error_rad, max_correction_m):
    """Return xy whose centerline cross-track equals the camera lane deviation.

    Cross-track sign is path-left positive. ``lane_dev_sign`` converts the raw
    camera deviation to the same sign convention. Candidate centerlines whose
    tangent differs from ego yaw by more than ``max_heading_error_rad`` are
    ignored so an oncoming/opposite lane cannot win just because it is closer.
    """
    best = None
    for cid, pts in centerlines.items():
        if len(pts) < 2:
            continue
        proj = geom.project_point(pts, x, y)
        heading = _heading_at_projection(pts, proj)
        if abs(_wrap_pi(yaw - heading)) > max_heading_error_rad:
            continue
        if best is None or proj["dist"] < best["proj"]["dist"]:
            best = {"cid": cid, "proj": proj, "heading": heading}
    if best is None:
        return x, y, None

    proj = best["proj"]
    heading = best["heading"]
    nx = -math.sin(heading)  # left normal
    ny = math.cos(heading)
    px, py = proj["point"]
    current_cte = (x - px) * nx + (y - py) * ny
    target_cte = lane_dev_sign * lane_dev
    corr = target_cte - current_cte
    if max_correction_m > 0.0:
        corr = max(-max_correction_m, min(max_correction_m, corr))
    return x + corr * nx, y + corr * ny, {
        "current_cte": current_cte,
        "target_cte": target_cte,
        "correction": corr,
        "dist": proj["dist"],
        "heading_error": _wrap_pi(yaw - heading),
        "link_id": best["cid"],   # 채택 중심선 id (sticky 링크 추적용)
    }


class OdomToEgoNode(Node):
    def __init__(self):
        super().__init__("odom_to_ego_node")
        self.declare_parameter("input_topic", "/odometry/global")
        self.declare_parameter("output_topic", "/ego_pose")
        self.declare_parameter("override_frame_id", "")  # 비우면 입력 헤더 프레임 유지
        # GPS 안테나 lever-arm (후륜축 중심 기준 앞+/왼+).
        # 실측: 차량중심 기준 GPS 앞 0.18m/우 0.13m, 후륜축 뒤 0.33m -> 앞 0.51m/왼 -0.13m.
        self.declare_parameter("gps_lever_forward_m", 0.51)
        self.declare_parameter("gps_lever_left_m", -0.13)
        self.declare_parameter("lane_correct_enable", True)
        self.declare_parameter("lane_center_deviation_topic", "/lane/center_deviation")
        self.declare_parameter("lane_dev_sign", 1.0)
        # lane_dev 바이어스 보정(m): 차를 차로중심에 놨는데 lane_dev가 0이 아닌 상수로 읽히면
        # (카메라 장착 오프셋·검출 비대칭) ego가 그만큼 옆으로 매핑됨. 보정 = lane_dev - offset.
        # bag171318: median lane_dev=-0.12(우 0.12m 치우침). 정적 측정값으로 set(기본 0=무보정).
        self.declare_parameter("lane_dev_offset", 0.0)
        self.declare_parameter("lane_dev_timeout_s", 0.5)
        # 차선 끊김 시 단기 횡 DR 유지(초): lane_dev가 timeout을 넘겨도 이 시간까지는 마지막
        # lane_dev(차로 내 횡위치)를 유지한 채 ego를 차로중심선에 계속 올린다(GPS 횡 복귀 방지).
        # 초과하면 EKF로 복귀 + 경고. 12V 저속이라 수초 유지는 drift 미미.
        self.declare_parameter("lane_gap_hold_s", 2.0)
        self.declare_parameter("lane_correct_max_m", 4.0)
        # 차로보정 오프셋 변화율 제한(m/s). lane_correct가 매 프레임 절대좌표로 재계산되어
        # 중심선 전환·lane_dev 급변·fresh↔stale 토글 때 ego가 최대 lane_correct_max_m만큼
        # 즉시 텔레포트(replay 분석: /ego_pose 점프 최대 ~4m, EKF는 매끄러움)하던 것을, 보정
        # 오프셋만 이 속도로 슬루해 흡수한다. base(EKF) 운동은 무제한 통과. <=0이면 비활성(즉시).
        self.declare_parameter("lane_correct_slew_rate_mps", 2.0)
        self.declare_parameter("lane_correct_heading_max_error_deg", 90.0)
        # 차선 두절(stale, hold 초과)에서 EKF/GPS로 복귀하는 대신 HD 차로중심선에 map-matching으로
        # ego 횡위치를 계속 유지한다. 두절의 대부분은 차선이 원래 없는 구간(교차로/회전/횡단보도
        # 통과)이라, 그동안 raw GPS 드리프트를 따라가 출렁이던 것을 막는다. 마지막 lane_dev(차로 내
        # 횡위치)를 유지한 채 진행. 가드(map_match_max_m)보다 가까운 헤딩게이팅 중심선이 있을 때만
        # 적용; 없으면(차로 이탈/개활지) 기존대로 EKF 복귀. SIL(rosbag replay) 검증: 움직이는 stale
        # 커버리지 57~85%, 드리프트 상쇄 p50 1.2~1.4m, 차로 점핑 0%. 실차 미검증.
        self.declare_parameter("lane_gap_map_match_enable", True)
        self.declare_parameter("lane_gap_map_match_max_m", 3.5)
        self.declare_parameter("map_path", "")
        self.declare_parameter("map_offset_xy", [0.0, 0.0])
        self.declare_parameter("routable_layers", ["SEC01_2023_a2_link"])
        # --- (1단계) 입력 GPS 점프 게이트: /odometry/global 진입부에서 직전 채택 위치 대비
        #   변위가 물리한계(=max(v_max, 최근 wheel_v)*dt + margin)를 넘으면 한계로 clamp한다(raw로
        #   한 틱에 한계만큼만 전진). 정지 중 GPS 멀티패스 수 m 텔레포트를 per-step 한계 이하로 자른다.
        #   clamp는 항상 target으로 수렴하므로 영구 정지가 없다. max_reject_count 초과 연속 clamp는
        #   지속 불일치로 WARN만(텔레포트성 강제채택 안 함 — >100cm 점프 재유입 방지).
        self.declare_parameter("jump_gate_enable", True)
        self.declare_parameter("jump_gate_v_max_mps", 1.0)        # ESTIMATE: 실차 튜닝 필요
        self.declare_parameter("jump_gate_margin_m", 0.15)        # bag근거: 이동중 global per-tick 잔차 p99 5~8cm → 적정
        self.declare_parameter("jump_gate_max_reject_count", 10)  # ESTIMATE: 실차 튜닝 필요
        # bag발견: /wheel/odom twist.x에 비현실 스파이크(120157·143317서 31~33 m/s, 엔코더 글리치).
        #   게이트 한계가 max(v_max, wheel_v)*dt+margin이라 스파이크가 한계를 키워 GPS 점프를 통과시킴.
        #   게이트에 쓰는 wheel_v를 물리상한으로 clamp(실측 최대 ~2.2 m/s + 여유). 비활성하려면 크게.
        self.declare_parameter("jump_gate_wheel_v_max_mps", 3.0)  # bag근거(실측 max 2.2)+여유
        self.declare_parameter("wheel_odom_topic", "/wheel/odom")
        # --- (2단계) sticky + 종방향 topology 후보 제약: 직전 채택 링크+종방향 이웃 서브셋에서만
        #   중심선 선택(평행 옆차로 snap 방지 목적). [2026-06-21 기본 OFF로 되돌림] 이유: 회전/저속
        #   구간에서 ±90° 헤딩게이트(ego yaw 기준)가 반대/교차 링크를 허용 → sticky가 그걸 락해
        #   ego를 반대차선으로 ~4m 끌어당기는 회귀를 실데이터(190943 bag 100~200s, ablation으로 확인)
        #   에서 유발. 이득(failure B 평행차로)은 SIL에서만 보이고 필드 재현 거의 없음(flip≤2 전부
        #   회전 artifact). 재도입은 헤딩게이트를 ego yaw가 아닌 sticky 링크 heading 기준으로 고친 뒤.
        self.declare_parameter("route_constrain_enable", False)
        self.declare_parameter("topology_path", "")
        self.declare_parameter("reacquire_dist_m", 3.5)           # ESTIMATE: 실차 튜닝 필요
        # 재획득 디바운스(초): (i) 차선 gap이 이 시간 이상 지속된 후 복귀할 때만 전체 재획득을
        #   트리거(짧은 flicker는 sticky 유지). (ii) 전체 중심선 스캔(ACQUIRE)을 이 간격당 최대
        #   1회로 제한 -> 차선에서 멀어 'lost'가 지속돼도 매 틱 전체 스캔하지 않는다(EKF 폴백).
        self.declare_parameter("reacquire_debounce_s", 1.0)       # ESTIMATE: 실차 튜닝 필요
        # 조건 기반 재획득(전체 스캔) 게이팅. (A) GPS 신뢰 시에만: 점프 게이트가 clamp 중이면
        #   위치를 못 믿으므로 전체 재획득 보류(나쁜 GPS로 옆차로 오선택 차단 — 핵심).
        #   (B) 이동 중에만: 정지(휠 v < min_speed) 중엔 현재 링크 고수(지터로 재선택 방지).
        #   (C) 빈도 backstop = reacquire_debounce_s. 전부 보류 시 sticky 유지 또는 EKF 폴백.
        self.declare_parameter("reacquire_require_trusted_gps", True)
        self.declare_parameter("reacquire_min_speed_mps", 0.2)    # ESTIMATE: 실차 튜닝 필요
        # --- heading 일관성 검출(botched-turn/회랑 이탈): 채택 중심선 tangent와 ego yaw 불일치로
        #   (1) snap 가중 스케일(은폐 방지), (2) 지속 이탈 플래그(/localization/corridor_departure).
        #   임계는 2026-06-21 bag 정상주행 실측 기반(med 6.5°, p99 25°, max 31°, >35° 지속 0s vs
        #   이탈주행 >35° 10s 지속). heading은 읽기만(검출용) — EKF yaw 불변.
        self.declare_parameter("heading_consistency_enable", True)
        self.declare_parameter("heading_snap_full_deg", 20.0)   # 이하=완전 snap(정상 p95)
        self.declare_parameter("heading_snap_zero_deg", 35.0)   # 이상=un-snap(정상은 지속 도달 0)
        self.declare_parameter("corridor_departure_persist_s", 1.5)  # >zero_deg 지속 시 이탈 latch
        self.declare_parameter("heading_consistency_min_speed_mps", 0.2)
        # (B) 정지선 리셋 ego 종방향 반영: hd_path의 /localization/ego_lon_correction(Δ,m,+전진)을
        # 현재 헤딩 방향으로 slew 적용. lane_correct(법선)와 직교(접선)라 안 싸움. jump_gate 미간섭
        # (출력 ego에만 가산, 입력 게이트와 별개). slew 상한<jump_gate 마진이라 텔레포트 안 보임.
        self.declare_parameter("ego_lon_reset_enable", True)
        self.declare_parameter("ego_lon_slew_max_m", 0.1)   # per-tick 적용 상한(m)
        self.declare_parameter("ego_lon_cap_m", 5.0)         # 누적 종방향 보정 절대 상한(런어웨이 방지)

        self.in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value
        self.frame_override = self.get_parameter("override_frame_id").value
        self.lever_fwd = float(self.get_parameter("gps_lever_forward_m").value)
        self.lever_left = float(self.get_parameter("gps_lever_left_m").value)
        self.lane_correct_enable = bool(self.get_parameter("lane_correct_enable").value)
        self.lane_dev_sign = float(self.get_parameter("lane_dev_sign").value)
        self.lane_dev_offset = float(self.get_parameter("lane_dev_offset").value)
        self.lane_dev_timeout_s = float(self.get_parameter("lane_dev_timeout_s").value)
        self.lane_gap_hold_s = float(self.get_parameter("lane_gap_hold_s").value)
        self.lane_correct_max_m = float(self.get_parameter("lane_correct_max_m").value)
        self.lane_correct_slew_rate_mps = float(
            self.get_parameter("lane_correct_slew_rate_mps").value)
        self.lane_heading_max_error_rad = math.radians(
            float(self.get_parameter("lane_correct_heading_max_error_deg").value)
        )
        self.lane_gap_map_match_enable = bool(
            self.get_parameter("lane_gap_map_match_enable").value)
        self.lane_gap_map_match_max_m = float(
            self.get_parameter("lane_gap_map_match_max_m").value)
        self.jump_gate_enable = bool(self.get_parameter("jump_gate_enable").value)
        self.jump_gate_v_max_mps = float(self.get_parameter("jump_gate_v_max_mps").value)
        self.jump_gate_margin_m = float(self.get_parameter("jump_gate_margin_m").value)
        self.jump_gate_max_reject_count = int(
            self.get_parameter("jump_gate_max_reject_count").value)
        self.jump_gate_wheel_v_max_mps = float(
            self.get_parameter("jump_gate_wheel_v_max_mps").value)
        self.route_constrain_enable = bool(
            self.get_parameter("route_constrain_enable").value)
        self.reacquire_dist_m = float(self.get_parameter("reacquire_dist_m").value)
        self.reacquire_debounce_s = float(self.get_parameter("reacquire_debounce_s").value)
        self.reacquire_require_trusted_gps = bool(
            self.get_parameter("reacquire_require_trusted_gps").value)
        self.reacquire_min_speed_mps = float(
            self.get_parameter("reacquire_min_speed_mps").value)
        self.heading_consistency_enable = bool(
            self.get_parameter("heading_consistency_enable").value)
        self.heading_snap_full_deg = float(self.get_parameter("heading_snap_full_deg").value)
        self.heading_snap_zero_deg = float(self.get_parameter("heading_snap_zero_deg").value)
        self.ego_lon_reset_enable = bool(self.get_parameter("ego_lon_reset_enable").value)
        self.ego_lon_slew_max_m = float(self.get_parameter("ego_lon_slew_max_m").value)
        self.ego_lon_cap_m = float(self.get_parameter("ego_lon_cap_m").value)
        self.corridor_departure_persist_s = float(
            self.get_parameter("corridor_departure_persist_s").value)
        self.heading_consistency_min_speed_mps = float(
            self.get_parameter("heading_consistency_min_speed_mps").value)
        self._lane_dev = None
        self._lane_dev_stamp = None
        self._gap_warn_stamp = None   # 차선 끊김 경고 throttle
        self._centerlines = {}
        self._cl_bbox = {}            # cid -> (xmin,ymin,xmax,ymax) 근접 prefilter용
        self._cand_radius_m = 30.0    # ego 주변 이 반경 bbox 중심선만 투영(617 전체 회피, 속도)
        self._corr_x = 0.0            # 누적 적용 중인 차로보정 오프셋(슬루 대상)
        self._corr_y = 0.0
        self._prev_stamp = None       # 직전 입력 헤더시각(슬루 dt 산출용)
        # (1단계) 점프 게이트 상태
        self._wheel_v = 0.0           # 최근 휠 전진속도 |v| (m/s)
        self._last_accepted_xy = None  # 직전 채택 EKF 위치(lever-arm 전)
        self._last_accepted_t = None
        self._jump_reject_count = 0
        self._gate_warn_stamp = None
        # (2단계) sticky 링크 선택 상태
        self._current_link_id = None
        self._link_neighbors = {}     # cid -> set(종방향 이웃 cid)
        # (step3) hd_path 회전 모드 핸드오프: turn 중 departure freeze + route 링크 sticky
        self._turn_active = False
        self._route_link_id = None    # /route/current_link (route 기대 링크, ego-yaw sticky보다 우선)
        # (B) 정지선 리셋 ego 종방향 보정: target=누적 목표(Δ 합, cap), offset=현재 적용분(slew).
        self._lon_target = 0.0
        self._lon_offset = 0.0
        self._force_acquire = True    # 초기 1회 전체 재획득
        self._stale_since = None      # 연속 stale 시작시각(초) — gap 디바운스용
        self._last_acquire_t = None   # 마지막 전체 ACQUIRE 시각(초) — 스캔 빈도 제한용
        # heading 일관성/회랑 이탈 상태
        self._heading_dev_since = None   # heading_error>zero_deg 연속 시작시각(초)
        self._corridor_departed = False  # 지속 이탈 latch

        if self.lane_correct_enable:
            self._load_centerlines()
            if self.route_constrain_enable:
                self._load_topology()

        self.pub = self.create_publisher(PoseStamped, out_topic, 10)
        self.departure_pub = self.create_publisher(
            Bool, "/localization/corridor_departure", 10)
        self.create_subscription(Odometry, self.in_topic, self._on_odom, 10)
        self.create_subscription(
            Odometry, self.get_parameter("wheel_odom_topic").value, self._on_wheel_odom, 10)
        if self.lane_correct_enable:
            topic = self.get_parameter("lane_center_deviation_topic").value
            self.create_subscription(Float32, topic, self._on_lane_dev, 10)
        # (step3) hd_path 회전 모드 핸드오프 구독(신규 토픽, 소비는 route_constrain/freeze에서).
        self.create_subscription(Bool, "/route/turn_active", self._on_turn_active, 10)
        self.create_subscription(Int32, "/route/current_link", self._on_route_link, 10)
        if self.ego_lon_reset_enable:
            self.create_subscription(
                Float32, "/localization/ego_lon_correction", self._on_lon_correction, 10)
        self.get_logger().info(
            "odom_to_ego up: %s -> %s | lever(fwd=%.3f,left=%.3f) | lane_correct=%s (%d links)"
            " | jump_gate=%s route_constrain=%s (%d topo links) | lane_correct_max=%.1f slew=%.1f"
            % (self.in_topic, out_topic, self.lever_fwd, self.lever_left,
               self.lane_correct_enable, len(self._centerlines),
               self.jump_gate_enable, self.route_constrain_enable, len(self._link_neighbors),
               self.lane_correct_max_m, self.lane_correct_slew_rate_mps))
        # 라이브 튜닝(재빌드/재기동 없이): ros2 param set /odom_to_ego_node <name> <v>.
        self.add_on_set_parameters_callback(self._on_param)

    def _on_param(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == "lane_correct_max_m":
                self.lane_correct_max_m = float(p.value)
            elif p.name == "lane_correct_slew_rate_mps":
                self.lane_correct_slew_rate_mps = float(p.value)
            elif p.name == "lane_dev_sign":
                self.lane_dev_sign = float(p.value)
            elif p.name == "lane_correct_heading_max_error_deg":
                self.lane_heading_max_error_rad = math.radians(float(p.value))
            elif p.name == "route_constrain_enable":
                self.route_constrain_enable = bool(p.value)
            elif p.name == "jump_gate_enable":
                self.jump_gate_enable = bool(p.value)
            elif p.name == "heading_consistency_enable":
                self.heading_consistency_enable = bool(p.value)
            elif p.name == "heading_snap_full_deg":
                self.heading_snap_full_deg = float(p.value)
            elif p.name == "heading_snap_zero_deg":
                self.heading_snap_zero_deg = float(p.value)
            elif p.name == "corridor_departure_persist_s":
                self.corridor_departure_persist_s = float(p.value)
            else:
                continue
            self.get_logger().info("%s -> %s (live)" % (p.name, p.value))
        return SetParametersResult(successful=True)

    def _load_centerlines(self):
        map_path = os.path.expanduser(str(self.get_parameter("map_path").value))
        if not map_path:
            self.get_logger().warn("lane_correct enabled but map_path is empty")
            return
        off = list(self.get_parameter("map_offset_xy").value)
        dx, dy = (float(off[0]), float(off[1])) if len(off) >= 2 else (0.0, 0.0)
        layers = set(str(v) for v in self.get_parameter("routable_layers").value)
        try:
            hd = load_hd_map(map_path)
        except (OSError, ValueError) as exc:
            self.get_logger().warn("lane_correct map load failed (%s): %s" % (map_path, exc))
            return
        hd_layers = hd.get("layers", {})
        self._centerlines = {
            cid: geom.apply_offset(pts, dx, dy)
            for cid, pts in hd["centerlines"].items()
            if not layers or hd_layers.get(cid) in layers
        }
        # 근접 prefilter용 bbox 사전계산(617개 전체 투영 회피 -> ego 주변만). 동작 불변, 속도만.
        self._cl_bbox = {
            cid: (min(p[0] for p in pts), min(p[1] for p in pts),
                  max(p[0] for p in pts), max(p[1] for p in pts))
            for cid, pts in self._centerlines.items() if pts
        }

    def _load_topology(self):
        """route_topology_2023.json의 topology(id->[from,to])로 종방향 이웃맵을 구축.

        link_neighbors[L] = L과 from/to 노드를 공유하는 다른 링크 집합(= 종방향 선후행).
        측방 lane_links는 의도적으로 로드하지 않는다(같은방향 평행 차로 trap을 후보에서 배제).
        """
        path = os.path.expanduser(str(self.get_parameter("topology_path").value))
        if not path:
            self.get_logger().warn(
                "route_constrain 켜졌으나 topology_path 비어있음 -> sticky만 동작(이웃 제약 없음)")
            return
        try:
            import json
            with open(path) as f:
                topo = json.load(f).get("topology", {})
        except (OSError, ValueError) as exc:
            self.get_logger().warn("topology 로드 실패(%s): %s" % (path, exc))
            return
        node_to_links = {}
        for lid, ft in topo.items():
            if not ft or len(ft) < 2:
                continue
            for n in (ft[0], ft[1]):
                node_to_links.setdefault(n, set()).add(lid)
        for lid, ft in topo.items():
            if not ft or len(ft) < 2:
                continue
            nb = (node_to_links.get(ft[0], set()) | node_to_links.get(ft[1], set())) - {lid}
            self._link_neighbors[lid] = nb

    def _on_wheel_odom(self, msg):
        self._wheel_v = abs(float(msg.twist.twist.linear.x))

    def _on_lane_dev(self, msg):
        self._lane_dev = float(msg.data)
        self._lane_dev_stamp = self.get_clock().now()

    def _on_turn_active(self, msg):
        """hd_path 비교기: 회전 중이면 lane기반 corridor_departure latch를 freeze(차선 stale로
        인한 오발동 방지 — 회전 안전망은 route기반 /localization/route_departure가 담당)."""
        self._turn_active = bool(msg.data)

    def _on_route_link(self, msg):
        """hd_path가 준 현재 station의 route 기대 링크 id. route_constrain 시 ego-yaw sticky보다
        우선해 후보를 제약(±90° 헤딩게이트가 교차/대향 링크 락온하던 버그 방지). -1=미지원."""
        self._route_link_id = msg.data if msg.data >= 0 else None

    def _on_lon_correction(self, msg):
        """(B) hd_path 정지선 리셋 종방향 보정 Δ(+전진) 누적(절대 cap). _on_odom이 헤딩 방향으로 slew."""
        self._lon_target = max(-self.ego_lon_cap_m,
                               min(self.ego_lon_cap_m, self._lon_target + float(msg.data)))

    def _lane_dev_state(self):
        """차선 횡측위 상태: 'fresh'(신선) | 'hold'(끊김 단기 DR 유지) | 'stale'(포기).

        fresh: 최근 lane_dev(age <= lane_dev_timeout_s) -> 실측으로 보정.
        hold : timeout~lane_gap_hold_s 사이 -> 마지막 lane_dev 유지(횡 DR). GPS 복귀 안 함.
        stale: hold 초과(또는 수신 이력 없음) -> 보정 포기, ego는 EKF 그대로.
        """
        if self._lane_dev is None or self._lane_dev_stamp is None:
            return "stale"
        age_s = (self.get_clock().now() - self._lane_dev_stamp).nanoseconds * 1e-9
        if age_s <= self.lane_dev_timeout_s:
            return "fresh"
        if age_s <= self.lane_gap_hold_s:
            return "hold"
        return "stale"

    def _on_odom(self, msg):
        ps = PoseStamped()
        ps.header = msg.header
        if self.frame_override:
            ps.header.frame_id = self.frame_override
        ps.pose = msg.pose.pose
        yaw = _yaw_from_quat(msg.pose.pose.orientation)
        # --- (1단계) 입력 GPS 점프 게이트: EKF 위치(lever-arm 전)에 적용 ---
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        acc_x, acc_y = self._jump_gate(ps.pose.position.x, ps.pose.position.y, t)
        ps.pose.position.x = acc_x
        ps.pose.position.y = acc_y
        # lever-arm: GPS 안테나 위치 -> 후륜축 중심(base_link, Pure Pursuit 기준점).
        ps.pose.position.x -= (math.cos(yaw) * self.lever_fwd - math.sin(yaw) * self.lever_left)
        ps.pose.position.y -= (math.sin(yaw) * self.lever_fwd + math.cos(yaw) * self.lever_left)
        base_x = ps.pose.position.x   # EKF(+lever-arm) 기준 위치 — 실제 차량 운동, 슬루 미적용
        base_y = ps.pose.position.y
        tx, ty = base_x, base_y       # 보정 미적용 시 목표 = base
        state = self._lane_dev_state() if self.lane_correct_enable else "stale"
        # (2단계) 충분히 긴 lane gap 후 복귀 시에만 전체 재획득 트리거(짧은 flicker는 무시).
        self._update_gap_acquire(state, self.get_clock().now().nanoseconds * 1e-9)
        if self._centerlines and state in ("fresh", "hold"):
            # fresh: 실측 lane_dev로 ego를 차로중심선에 올림. hold: 차선 끊김 동안 마지막
            # lane_dev를 유지(횡 DR) — 차량이 진행하면 centerline 투영점이 따라가 마지막 차로
            # 내 횡위치를 지킨다. 둘 다 GPS 횡은 버린다(차로중심선 기준 보정).
            tx, ty, info = self._lane_correct(base_x, base_y, yaw)
            if state == "hold":
                self._warn_lane_gap(holding=True)
            # heading 일관성: 채택 중심선과 ego yaw 불일치로 snap 가중 스케일 + 지속 이탈 검출.
            tx, ty = self._apply_heading_consistency(base_x, base_y, tx, ty, info, t)
        elif (self.lane_correct_enable and state == "stale" and self._lane_dev is not None
              and self._centerlines and self.lane_gap_map_match_enable):
            # hold 윈도우 초과: EKF/GPS 복귀 대신 HD 차로중심선 map-matching으로 횡위치 유지.
            # 마지막 lane_dev를 유지(hold DR 연장). 가드 내 헤딩게이팅 중심선이 있을 때만 적용;
            # 없으면(차로 이탈/개활지) 기존대로 EKF 복귀 + 경고.
            x, y, info = self._lane_correct(base_x, base_y, yaw)
            if info is not None and info["dist"] <= self.lane_gap_map_match_max_m:
                tx, ty = x, y
                self._warn_lane_gap(holding=False, mapmatch=True)
            else:
                self._warn_lane_gap(holding=False)
        elif self.lane_correct_enable and state == "stale" and self._lane_dev is not None:
            # map-match 비활성/중심선 미로드: hold 윈도우 초과 -> 횡측위 포기, EKF 복귀.
            self._warn_lane_gap(holding=False)
        # 보정 오프셋(target-base)만 변화율 제한; base 운동은 그대로. stale 복귀 시에도 오프셋이
        # 0으로 슬루되며 부드럽게 EKF로 수렴(즉시 점프 대신).
        if state not in ("fresh", "hold"):
            # 차로추종 중이 아니면(교차로/개활지 map-match·EKF복귀) heading 일관성 검출 미적용·리셋.
            self._reset_departure()
        off_x, off_y = self._slew_correction(tx - base_x, ty - base_y, msg.header.stamp)
        ps.pose.position.x = base_x + off_x
        ps.pose.position.y = base_y + off_y
        # (B) 정지선 리셋 종방향 보정: 적용분을 목표로 slew(per-tick 상한)하고 현재 헤딩 방향
        # (=접선)으로 ego에 가산. lane_correct(법선)와 직교라 횡위치를 안 건드린다.
        if self.ego_lon_reset_enable and (abs(self._lon_target - self._lon_offset) > 1e-4
                                          or abs(self._lon_offset) > 1e-4):
            d = self._lon_target - self._lon_offset
            step = max(-self.ego_lon_slew_max_m, min(self.ego_lon_slew_max_m, d))
            self._lon_offset += step
            ps.pose.position.x += self._lon_offset * math.cos(yaw)
            ps.pose.position.y += self._lon_offset * math.sin(yaw)
        self.pub.publish(ps)
        self.departure_pub.publish(Bool(data=self._corridor_departed))

    def _jump_gate(self, raw_x, raw_y, t):
        """(1단계) 직전 채택 위치 대비 변위가 물리한계 초과면 한계로 clamp.

        한계 = max(jump_gate_v_max_mps, 최근 wheel_v) * dt + margin. 한계 초과 시 raw로 한 틱에
        한계만큼만 이동(clamp)하므로 per-step 점프가 한계 이하로 잘린다. clamp는 매 틱 target으로
        수렴하므로 영구 정지가 없고(=거부/freeze 방식의 강제채택 텔레포트 불필요), 정지 중 GPS
        멀티패스 4m 텔레포트는 잘리고 wheel 비회전 실이동(수동 재배치 등)은 v_max로 매끄럽게
        따라잡는다. 연속 clamp가 max_reject_count를 넘으면 지속 불일치로 보고 WARN만 낸다.
        """
        if not self.jump_gate_enable or self._last_accepted_xy is None \
                or self._last_accepted_t is None:
            self._last_accepted_xy = (raw_x, raw_y)
            self._last_accepted_t = t
            return raw_x, raw_y
        dt = t - self._last_accepted_t
        if dt <= 0.0:   # 중복/역행 스탬프: 그대로 채택
            self._last_accepted_xy = (raw_x, raw_y)
            self._last_accepted_t = t
            return raw_x, raw_y
        lx, ly = self._last_accepted_xy
        d = math.hypot(raw_x - lx, raw_y - ly)
        # wheel_v를 물리상한으로 clamp: 엔코더 글리치 스파이크(31~33 m/s)가 한계를 부풀려 GPS 점프를
        # 통과시키는 것을 방지(bag발견). 정상속도(~2.2)는 그대로 통과.
        wv = min(self._wheel_v, self.jump_gate_wheel_v_max_mps)
        limit = max(self.jump_gate_v_max_mps, wv) * dt + self.jump_gate_margin_m
        if d <= limit:
            self._last_accepted_xy = (raw_x, raw_y)
            self._last_accepted_t = t
            self._jump_reject_count = 0
            return raw_x, raw_y
        s = limit / d                       # raw 방향으로 한계만큼만 전진
        cx = lx + (raw_x - lx) * s
        cy = ly + (raw_y - ly) * s
        self._last_accepted_xy = (cx, cy)
        self._last_accepted_t = t
        self._jump_reject_count += 1
        if self._jump_reject_count > self.jump_gate_max_reject_count:
            self._warn_gate("연속 clamp %d틱 — 지속 GPS 불일치(d=%.2fm, 한계=%.2fm, wheel_v=%.2f)"
                            % (self._jump_reject_count, d, limit, self._wheel_v))
        else:
            self._warn_gate("GPS 점프 %.2fm > 한계 %.2fm clamp(wheel_v=%.2f)"
                            % (d, limit, self._wheel_v))
        return cx, cy

    def _update_gap_acquire(self, state, now_s):
        """연속 stale이 reacquire_debounce_s 이상 지속된 뒤 복귀할 때만 전체 재획득 트리거.

        짧은 차선 flicker(<debounce)는 sticky 링크를 유지(불필요한 전체 재획득·옆차로 전환 방지).
        """
        if state == "stale":
            if self._stale_since is None:
                self._stale_since = now_s
        else:
            if (self._stale_since is not None
                    and (now_s - self._stale_since) >= self.reacquire_debounce_s):
                self._force_acquire = True
            self._stale_since = None

    def _constrained(self, cur):
        ids = {cur} | self._link_neighbors.get(cur, set())
        return {cid: self._centerlines[cid] for cid in ids if cid in self._centerlines}

    def _near(self, x, y):
        """ego 주변 _cand_radius_m 안(bbox 기준) 중심선만. 617개 전체 투영을 피해 odom_to_ego를
        실시간(EKF rate)으로 유지. 동작 불변(최근접 중심선은 항상 이 반경 안)."""
        if not self._cl_bbox:
            return self._centerlines   # bbox 미계산(테스트 직접주입 등) -> prefilter 생략
        r = self._cand_radius_m
        out = {}
        for cid, (xmin, ymin, xmax, ymax) in self._cl_bbox.items():
            dx = 0.0 if xmin <= x <= xmax else min(abs(x - xmin), abs(x - xmax))
            dy = 0.0 if ymin <= y <= ymax else min(abs(y - ymin), abs(y - ymax))
            if dx * dx + dy * dy <= r * r:
                out[cid] = self._centerlines[cid]
        return out

    def _select_candidates(self, bx, by):
        """(2단계) sticky 후보 집합. 평시엔 현재 링크+종방향 이웃 서브셋; 전체 재획득은 조건 게이팅.
        전체 후보는 ego 근접(_near)으로 prefilter해 617개 전체 투영을 피한다(속도).

        전체 스캔(ACQUIRE) 허용 조건: (A) GPS 신뢰(점프 게이트 clamp 중 아님),
        (B) 이동 중(현재 링크 있으면 정지 시 고수), (C) reacquire_debounce_s 간격당 1회.
        보류 시 직전 링크로 제약(있으면)하거나 빈 후보(없으면 EKF 폴백).
        """
        if not self.route_constrain_enable:
            return self._near(bx, by)
        # (step3) route 기대 링크가 있으면 ego-yaw sticky보다 우선해 제약한다. ego yaw 기준
        # ±90° 게이트가 회전/교차에서 교차·대향 링크를 후보로 허용해 sticky가 그걸 락온하던
        # 버그(route_constrain을 끄게 만든 원인)를 route topology가 직접 끊는다.
        if (self._route_link_id is not None
                and self._route_link_id in self._centerlines):
            return self._constrained(self._route_link_id)
        have_cur = (self._current_link_id is not None
                    and self._current_link_id in self._centerlines)
        # 평시: 현재 링크 있고 강제 재획득 아님 -> 서브셋(저비용).
        if have_cur and not self._force_acquire:
            return self._constrained(self._current_link_id) or self._near(bx, by)
        # (B) 정지 중 + 현재 링크 있음 -> 재선택 금지, 현재 링크 고수(지터 방지).
        if have_cur and self._wheel_v < self.reacquire_min_speed_mps:
            return self._constrained(self._current_link_id)
        # 여기부터 전체 재획득 후보(force_acquire 또는 lost). 조건 게이팅.
        # (A) GPS 신뢰: 게이트가 clamp 중(reject_count>0)이면 위치 불신 -> 보류.
        trusted = (not self.reacquire_require_trusted_gps) or (self._jump_reject_count == 0)
        if not trusted:
            return self._constrained(self._current_link_id) if have_cur else {}
        # (C) 디바운스 backstop: 전체 스캔 빈도 제한.
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if (self._last_acquire_t is not None
                and (now_s - self._last_acquire_t) < self.reacquire_debounce_s):
            return self._constrained(self._current_link_id) if have_cur else {}
        self._last_acquire_t = now_s
        return self._near(bx, by)  # 전체 ACQUIRE(근접 prefilter)

    def _lane_correct(self, base_x, base_y, yaw):
        """후보 제약 + heading gate + nearest로 횡보정 위치 계산하고 sticky 링크 갱신."""
        cand = self._select_candidates(base_x, base_y)
        x, y, info = _lane_corrected_xy(
            cand, base_x, base_y, yaw,
            self._lane_dev - self.lane_dev_offset, self.lane_dev_sign,
            self.lane_heading_max_error_rad, self.lane_correct_max_m,
        )
        if info is None:
            self._current_link_id = None        # 게이트 통과 후보 0 -> 다음 틱 ACQUIRE
        elif info["dist"] > self.reacquire_dist_m:
            self._current_link_id = None         # 'lost'(투영 거리 과다) -> 다음 틱 ACQUIRE
        else:
            self._current_link_id = info["link_id"]
            self._force_acquire = False
        return x, y, info

    def _apply_heading_consistency(self, base_x, base_y, tx, ty, info, t):
        """채택 중심선 tangent와 ego yaw 불일치(heading_error)로 snap 가중을 스케일하고 지속 이탈 검출.

        정상주행은 |err|<=full_deg라 가중 1.0(무영향). botched-turn/회랑 이탈이면 가중이 0으로 줄어
        ego가 중심선에 박히지 않고 base(EKF)를 그대로 보여(은폐 해제) pure_pursuit가 복귀를 시도할 수
        있게 하고, err>zero_deg가 persist_s 지속되면 이탈 플래그를 latch(→ failsafe STOP 요청).
        """
        if not self.heading_consistency_enable or info is None:
            self._reset_departure()
            return tx, ty
        # 측위 건강 인터록: GPS/EKF base가 지속 clamp(불신)면 heading-vs-경로 비교도 못 믿음 →
        # full snap 유지·검출 보류(un-snap은 base가 맞다는 가정이라 base 불신 시 위험).
        if self._jump_reject_count > self.jump_gate_max_reject_count:
            self._reset_departure()
            return tx, ty
        err_deg = abs(math.degrees(info["heading_error"]))
        w = heading_snap_weight(err_deg, self.heading_snap_full_deg, self.heading_snap_zero_deg)
        sx = base_x + w * (tx - base_x)
        sy = base_y + w * (ty - base_y)
        # 지속 이탈 검출(이동중 + err>=zero_deg가 persist_s 연속). 정지/저속은 진행방향 무의미 → 제외.
        # (step3) 회전 중(turn_active)이면 차선이 stale/부재라 lane기반 heading_error가 무의미 →
        # latch freeze. 회전 안전망은 route기반 route_departure(hd_path)가 담당. snap 가중(sx,sy)은
        # 위에서 이미 적용됨(회전 시 자동 un-snap 유지).
        moving = self._wheel_v > self.heading_consistency_min_speed_mps
        if self._turn_active:
            self._heading_dev_since = None
        elif moving and err_deg >= self.heading_snap_zero_deg:
            if self._heading_dev_since is None:
                self._heading_dev_since = t
            elif (t - self._heading_dev_since) >= self.corridor_departure_persist_s \
                    and not self._corridor_departed:
                self._corridor_departed = True
                self.get_logger().error(
                    "회랑 이탈 검출: heading_error=%.0f° > %.0f° %.1fs 지속 — un-snap + STOP 요청"
                    % (err_deg, self.heading_snap_zero_deg, self.corridor_departure_persist_s))
        else:
            self._heading_dev_since = None   # set 임계 미만이면 지속타이머 재시작
        # 히스테리시스: latch는 full_deg 미만(충분 복귀)에서만 해제(set 35°/release 20°).
        if self._corridor_departed and err_deg < self.heading_snap_full_deg:
            self._reset_departure()
        return sx, sy

    def _reset_departure(self):
        self._heading_dev_since = None
        if self._corridor_departed:
            self._corridor_departed = False
            self.get_logger().info("회랑 이탈 해제(heading 경로 복귀)")

    def _warn_gate(self, text):
        now = self.get_clock().now()
        if (self._gate_warn_stamp is not None
                and (now - self._gate_warn_stamp).nanoseconds * 1e-9 < 2.0):
            return
        self._gate_warn_stamp = now
        self.get_logger().warn("jump_gate: " + text)

    def _slew_correction(self, target_x, target_y, stamp):
        """차로보정 오프셋을 lane_correct_slew_rate_mps(m/s)로 변화율 제한해 반환."""
        rate = self.lane_correct_slew_rate_mps
        t = stamp.sec + stamp.nanosec * 1e-9
        dt = None if self._prev_stamp is None else t - self._prev_stamp
        self._prev_stamp = t
        if rate <= 0.0 or dt is None or dt <= 0.0 or dt > 0.5:
            # 비활성/첫프레임/시간역행/큰 공백: 슬루 없이 목표로 스냅(누적오프셋 갱신).
            self._corr_x, self._corr_y = target_x, target_y
        else:
            self._corr_x, self._corr_y = slew_offset(
                (self._corr_x, self._corr_y), (target_x, target_y), rate * dt)
        return self._corr_x, self._corr_y

    def _warn_lane_gap(self, holding, mapmatch=False):
        """차선 끊김 경고(throttle 2s)."""
        now = self.get_clock().now()
        if (self._gap_warn_stamp is not None
                and (now - self._gap_warn_stamp).nanoseconds * 1e-9 < 2.0):
            return
        self._gap_warn_stamp = now
        if mapmatch:
            self.get_logger().warn(
                "lane gap > %.1fs: HD 차로중심선 map-matching으로 횡 유지(GPS 복귀 안 함)"
                % self.lane_gap_hold_s)
        elif holding:
            self.get_logger().warn(
                "lane gap: 마지막 lane_dev로 횡 DR 유지 중(<= %.1fs)" % self.lane_gap_hold_s)
        else:
            self.get_logger().warn(
                "lane gap > %.1fs: 차선 횡측위 포기, ego EKF 복귀(횡 점프 가능)"
                % self.lane_gap_hold_s)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToEgoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
