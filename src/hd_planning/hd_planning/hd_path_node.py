# WIP / stub - SIL only, not hardware-verified, pending review
"""hd_path_node: publish a lane-centerline reference path from the HD map.

Reads HD centerlines (ENU metres) from maps/testarea_all_enu.json, builds a
route polyline (explicit route_link_ids, or a best-effort fallback chain when
none are given), then on each tick takes the longitudinal station along that
route and publishes the slice from there to the goal as a nav_msgs/Path on
/reference_path. Progress along the route is published as a Float32 on
/route_progress.

Longitudinal station is dead-reckoned from the wheel encoder (/wheel/odom),
seeded once from the ego projection and corrected by HD stop-line landmark-pass
events (item 3) — so GPS jumps do not move the stop/branch point. The EKF ego is
used only to seed the station and for lateral context, never to snap position.

This is a Tier-3 SIL stub (docs/04_navigation-pivot.md): hardware-free, acts
only when an ego pose actually arrives. The geometry lives in path_geometry.py
and is unit-tested without ROS.
"""

import json
import math
import os

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, Int32, String

from hd_planning import path_geometry as geom
from hd_planning import route_graph as rg
from hd_planning import turn_comparator as tc
from hd_planning.hd_map_io import load_hd_map

# Default HD map location. The file lives outside the workspace (~/maps), so this
# is only a convenience default; set the `map_path` param to override.
DEFAULT_MAP_PATH = os.path.expanduser("~/maps/testarea_all_enu.json")


def yaw_to_quat_zw(yaw):
    """Planar yaw (rad) -> (z, w) of a unit quaternion (x=y=0)."""
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _wrap_pi(a):
    """Wrap angle (rad) to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def route_link_spans(centerlines, ids):
    """정렬된 링크 id열 -> [(누적시작 arclen, link_id)]. 각 링크 길이로 경계 계산.
    station -> 어느 route 링크인지 매핑(odom_to_ego sticky 핸드오프용). 순수=단위테스트."""
    spans = []
    acc = 0.0
    for lid in ids:
        pts = centerlines.get(lid)
        if not pts or len(pts) < 2:
            continue
        spans.append((acc, lid))
        acc += geom.polyline_length(pts)
    return spans


def station_ego_diverged(s_station, ego_arclen, ego_dist, max_div_m, reseed_max_dist_m):
    """DR station이 ego route투영과 발산해 재seed가 필요한가(순수). max_div_m<=0=비활성.
    ego가 route 가까이(perp dist<=reseed_max_dist) 있을 때만 신뢰(off-route면 투영 부정확)."""
    return bool(max_div_m > 0.0 and ego_dist <= reseed_max_dist_m
                and abs(s_station - ego_arclen) > max_div_m)


def current_link_at(spans, station):
    """station을 포함하는 링크 id(시작<=station 중 마지막). 없으면 -1."""
    cur = -1
    for start, lid in spans:
        if start <= station:
            cur = lid
        else:
            break
    try:
        cur = int(cur)
    except (TypeError, ValueError):
        return -1
    return cur if -(2 ** 31) <= cur < 2 ** 31 else -1


def nearest_landmark_station(landmark_stations, center, window):
    """(station, id) of the landmark nearest ``center`` within ``window`` metres,
    else None. ``landmark_stations`` is a list of ``(station_m, id)``. Pure so the
    station-reset matching is unit-tested without ROS."""
    best = None  # (distance, station, id)
    for s, lid in landmark_stations:
        d = abs(s - center)
        if d <= window and (best is None or d < best[0]):
            best = (d, s, lid)
    return None if best is None else (best[1], best[2])


class HdPathNode(Node):
    def __init__(self):
        super().__init__("hd_path_node")

        # --- parameters (defaults below; values not grounded in docs are noted) ---
        self.declare_parameter("map_path", DEFAULT_MAP_PATH)
        # Constant offset that moves the MAP into the POSE frame, in ENU metres.
        # ★단일 출처 = ~/ros2_ws/config/common.yaml map_offset_xy. 런치가 주입한다.
        #   노드 기본값엔 실제 오프셋을 하드코딩하지 않는다(값이 두 곳에 생겨 stale 위험).
        #   기본 [0.0,0.0] = 오프셋 없음(센티넬). 주입 안 되면 맵이 원점에 찍혀 즉시 티남
        #   → 설정 누락을 조용히 넘기지 않음. (hd_map_viz도 동일 패턴)
        self.declare_parameter("map_offset_xy", [0.0, 0.0])
        # Ordered centerline ids to concatenate into the route. Empty -> fallback
        # chaining (best-effort, no topology in the HD file). Default empty.
        # WIP / stub - SIL only, not hardware-verified.
        # Bug: an empty-list default makes Humble infer PARAMETER_BYTE_ARRAY, so
        # passing route_link_ids:=[<ints>] crashes on a type mismatch at declare.
        # An explicit ParameterDescriptor(type=INTEGER_ARRAY) does NOT fix it here:
        # rclpy re-infers the type from the empty-list value and overrides the
        # descriptor type back to BYTE_ARRAY (verified on this box, Humble). The
        # working fix that keeps the empty default while accepting an INTEGER_ARRAY
        # override is dynamic_typing.
        self.declare_parameter(
            "route_link_ids", [],
            ParameterDescriptor(dynamic_typing=True),
        )
        # Endpoint-proximity threshold (m) for fallback chaining. No doc value;
        # 1.0 m is a loose default for "these two centerlines meet" given the HD
        # link vertices are coarse. Param so it can be tuned per area.
        self.declare_parameter("chain_gap_threshold", 1.0)
        # Reference-path resampling step (m). No doc value; 0.2 m is finer than
        # the low-speed Pure Pursuit look-ahead of 0.4-0.7 m
        # (docs/modules/ros2-nav-slam.md), so the follower always has dense
        # samples to interpolate. Param so it can be tuned.
        self.declare_parameter("resample_spacing", 0.2)
        self.declare_parameter("ego_pose_topic", "/ego_pose")
        # Output frame. REP-105 "map" (docs/01_conventions.md); /goal_pose from
        # ui_command_node is already published in this frame.
        self.declare_parameter("frame_id", "map")
        # Publish rate (Hz). 10 Hz matches the 100 ms 0x10D Ego_Pose / 0x104
        # Route_Status cadence (docs/02_can-interface.md).
        self.declare_parameter("publish_rate_hz", 10.0)
        # 임의 목적지 라우팅(opt-in). True면 route_link_ids 정적 경로 대신, 목적지가
        # 올 때 ego->goal을 링크 그래프 탐색으로 경로 생성(route_graph). 데모 기본은
        # False(기존 정적 회랑 유지). route_link_ids가 지정되면 그쪽이 우선.
        self.declare_parameter("dynamic_routing", False)
        # 라우팅 그래프로 쓸 링크 레이어(연결성 있는 망 하나로 통일). HD 파일의
        # 2018 a3_link는 조각나 라우팅 불가 — 2023 a2_link가 연결망(분석 2026-06-16).
        self.declare_parameter("routable_layers", ["SEC01_2023_a2_link"])
        # 링크 끝점을 한 교차점으로 묶는 격자 임계(m). 토폴로지 사이드카가 없을 때만
        # 쓰는 지오메트리 폴백용(무방향).
        self.declare_parameter("route_eps_m", 1.0)
        # 방향성 라우팅용 토폴로지 사이드카(NGII a2_link DBF에서 오프라인 추출,
        # id -> [fromnodeid, tonodeid]). 있으면 유향(역주행 차단), 없으면 무방향 폴백.
        # 빈 문자열이면 map_path와 같은 폴더의 route_topology_2023.json을 찾는다.
        self.declare_parameter("route_topology_path", "")
        # 차로변경 간선 추가 비용(m). 불필요한 차선 변경 억제용. 회전(노드 연속)은
        # through 간선이라 패널티 없음. 데모 구간(짧은 회랑+소수 회전)에 맞춘 값.
        self.declare_parameter("lane_change_penalty_m", 8.0)
        # 시작 링크 선택 시 차량 헤딩과 진행방향이 맞는 링크만 후보로 둔다(대향 차로 매칭
        # 방지). [2026-06-19] 90도: 직각을 넘으면 대향 차로로 본다. 방향성 라우트가 1차
        # 방어, 이 게이트는 보조. 정본=common.yaml start_heading_max_error_deg(동기 유지).
        self.declare_parameter("start_heading_max_error_deg", 90.0)
        # ego 최근접 링크가 directed 그래프의 막다른 stub(turn pocket/한방향 종점 차로)이면
        # Dijkstra가 아무 데도 못 가 라우팅이 통째로 실패한다(rosbag: 'A223CE004291 unreachable'
        # 733회 — start가 reach=1 막다른 링크였음, 2.46m 옆 through 차로는 reach=569). 그래서
        # ego 근처 N개 후보를 가까운 순으로 시도해 goal에 닿는 첫 링크를 start로 쓴다.
        self.declare_parameter("route_start_candidates", 5)
        self.declare_parameter("route_start_candidate_max_m", 15.0)
        # 종방향 station(ego 투영)을 직전 station 근처 국소 윈도우에서만 잡는다(전역 최근접
        # 금지). GPS 노이즈로 ego가 평행/대향 차로나 멀티링크 경로의 다른 사본으로 투영이
        # 튀는 것을 막는다. 윈도우 = [last_s - back, last_s + fwd]. 첫 매칭은 전역 폴백.
        # (item 6의 'dead-reckoning 입력 ego'는 종방향 station DR과 함께 Phase 2.)
        self.declare_parameter("station_window_back_m", 5.0)
        self.declare_parameter("station_window_fwd_m", 10.0)
        # station-ego 발산 새너티: DR station이 ego 실제 route투영과 이 거리 이상 벌어지면(정지선
        # 오매칭 핀·DR드리프트로 station이 차와 어긋남 → path가 차에서 떨어진 데서 시작·조기감속)
        # ego 투영으로 재seed. 정상 DR오차~1m엔 미발동(GPS노이즈<2m도 안 건드림). 0=비활성.
        # bag 094915: 정지선90054가 station을 220에 핀→path가 차서 5m 떨어짐→조기감속 9%.
        self.declare_parameter("station_ego_max_div_m", 3.0)
        # ego가 route에서 이 perp거리 안일 때만 재seed 신뢰(off-route면 ego투영 부정확 → 보류).
        self.declare_parameter("station_ego_reseed_max_dist_m", 2.0)
        # 종방향 station dead-reckoning(item 3): 엔코더(/wheel/odom forward 속도)로 경로상
        # 진행거리(station)를 누적한다. 초기값만 ego 투영으로 seed하고, 이후 종방향 진행은
        # station이 끈다(EKF/GPS는 횡·모니터링용). Pi 랜드마크(정지선) 통과 이벤트가 오면
        # 해당 정지선의 HD route station으로 부드럽게(slew) 리셋해 드리프트를 잡는다.
        self.declare_parameter("use_station_dr", True)
        self.declare_parameter("wheel_odom_topic", "/wheel/odom")
        self.declare_parameter("landmark_pass_topic", "/landmark/pass")
        # 정면카메라(item 4)가 추정한 다가오는 정지선의 대략 station(m). 있으면 리셋 매칭
        # 윈도우를 이 값 근처로 좁힌다. 없으면 현재 station 기준으로 매칭.
        self.declare_parameter("landmark_prior_topic", "/landmark/station_prior")
        # 랜드마크 통과 이벤트를 HD 정지선에 매칭할 때 (prior 또는 현재 station) 기준
        # 이 거리 안의 정지선만 후보. 잘못된 먼 정지선으로 리셋하는 것 방지.
        self.declare_parameter("landmark_match_window_m", 8.0)
        # 정지선이 경로에서 이 perp거리 안에 있어야 "이 경로의 랜드마크"로 본다. 정지선 중점은
        # 차로폭 절반(~3.0~3.5m)만큼 차로중심선에서 떨어지므로 3.0은 경계서 클립됨(2026-06-21 측정).
        # 4.0으로 안전 포함(다른 도로 정지선은 >30m라 무영향). 거리분포 4~30m 공백 확인.
        self.declare_parameter("landmark_on_route_max_m", 4.0)
        # station 리셋에 쓸 통과 이벤트 종류. HD맵엔 정지선(stop_line)만 있고 횡단보도 지오메트리는
        # 없어, Pi의 crosswalk/unknown은 매칭 대상이 없는데도 가장 가까운 정지선으로 리셋되어
        # station을 망가뜨린다(rosbag: 이벤트 92건 중 unknown 41~69%, 같은 정지선에 53회 반복 리셋).
        # 기본 stopline만 허용. 빈 리스트면 모든 종류 허용(레거시).
        self.declare_parameter("landmark_reset_event_types", ["stopline"])
        # 한 정지선으로 리셋한 뒤 station이 이만큼 멀어지기 전엔 같은 정지선으로 재리셋하지 않는다.
        # 과검출 버스트가 같은 정지선에 station을 반복적으로 끌어당기던 톱니 피드백 루프를 끊는다.
        self.declare_parameter("landmark_reset_cooldown_m", 5.0)
        # 후진 오매칭 차단: 정지선 통과 이벤트가 현재 station보다 이만큼 이상 뒤의 정지선에
        # 매칭되면(이미 지난 정지선 재앵커) 거부. 소폭 후진 보정은 허용. bag 2026-06-22 근거.
        self.declare_parameter("landmark_reset_backward_max_m", 3.0)
        # 전진 오매칭 차단: 정지선이 현재 station보다 이만큼 이상 '앞'에 매칭되면(매치 윈도우 안의
        # 다른/먼 정지선을 조기에 잡아 station·ego를 앞으로 튕김) 거부. 소폭 전진 보정은 허용.
        # bag 2026-06-22 근거: 90053이 매번 station 233→240.62(+7.5m) 점프 → ego 앞섬 → 우회전
        # 조기 → 보행길 충돌. 정상 리셋(90054 ±2m)은 통과. (DR이 맞고 target이 틀린 케이스 방어.)
        self.declare_parameter("landmark_reset_forward_max_m", 3.0)
        # 데모 단발 종방향 리셋: 범용 매칭(윈도우/forward·backward/쿨다운)을 끄고, 차가 실제로 도달하는
        # 첫 on-route 정지선에 ego along-track을 HD 위치로 1회 직접 맞춘 뒤 latch(이후 정지선 이벤트
        # 전부 거부). station→B DR 미들맨을 거치지 않고 ego 투영 기준으로 직접 보정한다(범용 매칭의
        # 8m 윈도우 조기매칭이 90053을 +7.5m 앞으로 튕기던 근원 회피). True면 단발, False면 레거시 범용.
        self.declare_parameter("landmark_single_shot_enable", False)
        # 단발 arm 창: 현재 station이 on-route 정지선 station의 이 거리 안일 때만 발화. 엉뚱한/조기
        # 발화 정지선(예: 도착 7.5m 전 발화)이 한 번뿐인 리셋을 소비하지 못하게 막는다(도달 식별).
        # ★이 값이 곧 ego 보정 잔차 허용치(발화 시 |HD-station| ≤ arm). bag 스윕: 5.0이면 90053
        # 조기발화(잔차 +4.4m) 통과, 3.0이면 192932가 90054에 -0.4m로 정상 앵커하고 90053 거부.
        self.declare_parameter("landmark_single_shot_arm_window_m", 3.0)
        # (B) 정지선 리셋을 ego pose 종방향에도 반영: accept 시 route tangent 방향으로 보정량을
        # /localization/ego_lon_correction(Point, pose프레임)로 발행 → odom_to_ego가 slew 적용.
        # station-only(모니터에 ego 안 움직임)를 ego 종방향 정합으로 승격. 후진가드 후라 소폭 전진 위주.
        self.declare_parameter("ego_lon_reset_enable", True)
        # 랜드마크 리셋 점프를 이 프레임 수에 걸쳐 부드럽게 흡수(급점프 방지).
        self.declare_parameter("station_reset_slew_frames", 10)
        # 한 wheel-odom 프레임의 변위가 이보다 크면 엔코더 점프/리셋으로 보고 누적 건너뜀
        # (can_bridge가 카운트 점프 시 pose를 0으로 리셋해 발행함).
        self.declare_parameter("odom_jump_reject_m", 1.0)

        # --- idea B 회전 모드 비교기 (turn_comparator) -----------------------------
        # route 기대(어디서 돌아야) vs 실측 yaw-rate(실제로 도는가)를 4셀로 분류해 회전감지
        # +이탈검출을 하나의 비교기로 통합한다. station 단독 트리거 금지(드리프트 mistiming
        # 상속). 결과: /route/turn_active(GPS 게이팅용)·/localization/route_departure(STOP).
        self.declare_parameter("turn_mode_enable", True)
        self.declare_parameter("imu_topic", "/imu/data")          # BNO055 각속도(yaw-rate)
        self.declare_parameter("behavior_state_topic", "/behavior_state")
        # R 판정: 불확실성 윈도우 내 route 순 헤딩변화가 이 각도 넘으면 "회전 기대". 데모 회전
        # 90°·매핑 확인 기준 35°면 회전 진입 전 충분히 arm(직각의 1/3 이상은 명백한 회전).
        self.declare_parameter("turn_arm_deg", 35.0)
        # A 판정: 실측(EMA평활) yaw-rate 이 임계(deg/s) 넘으면 "실제 회전". ★bag 16:24 측정:
        # 느린 RC카 실제회전 지속 yaw-rate median 5°/s(p25 3.1), 직진 p90 2.1°/s → 4.0이 분리
        # (7은 raw스파이크만 잡고 지속 회전을 놓침). raw는 스파이크라 EMA 평활 후 판정한다.
        self.declare_parameter("turn_yaw_rate_on_dps", 4.0)
        # yaw-rate EMA 평활 계수. raw gyro(~47Hz)는 스파이크라 10Hz 비교기가 순간샘플을 보면
        # 노이즈에 흔들림. alpha 0.1 ≈ 시정수 0.2s — 지속 회전레벨을 안정적으로 드러낸다.
        self.declare_parameter("turn_yaw_rate_ema_alpha", 0.1)
        self.declare_parameter("turn_speed_ema_alpha", 0.1)   # 휠 twist 이중모드 평활(게이트용)
        # station 불확실성 윈도우: 반폭 = clamp(base + drift_rate*직전anchor후거리, min, max).
        # anchor 직후 좁고(정밀) 멀어질수록 넓어짐(드리프트 흡수). 정지선 sparse 전제.
        self.declare_parameter("turn_window_base_m", 4.0)
        self.declare_parameter("turn_window_drift_rate", 0.15)    # sigma_m per m since anchor
        self.declare_parameter("turn_window_min_m", 4.0)
        self.declare_parameter("turn_window_max_m", 20.0)
        # 정지 시 yaw-rate 노이즈로 오판 방지용 2차 게이트(1차는 yaw_rate_on 임계). 이 속도 미만
        # 이면 평가 보류·HOLD. ★실차 RC카는 느려서(회전중 평균 0.1m/s, bag 16:24 측정) 0.3은
        # 회전시간 85%를 정지처리해 TURN_DR이 안 걸린다 → 0.05로 낮춤(yaw_rate_on이 주 게이트).
        self.declare_parameter("turn_min_speed_mps", 0.05)
        # 지속(틱)으로 디바운스. 틱수 = persist_s * publish_rate_hz (SIL 수동루프 결정적).
        self.declare_parameter("turn_enter_persist_s", 0.3)       # TURN_DR 진입 디바운스
        self.declare_parameter("turn_exit_persist_s", 0.5)        # STRAIGHT 복귀(turn 해제)
        self.declare_parameter("turn_active_max_s", 20.0)         # 스턱 방지 하드 최대
        self.declare_parameter("route_departure_persist_s", 2.0)  # swerve/botched -> 이탈 래치
        self.declare_parameter("route_departure_recover_s", 2.0)  # 이탈 해제(STRAIGHT 지속)
        # ¬R∧A swerve를 의도된 회피로 보고 failsafe 면제할 behavior 상태(회피 은폐 방지).
        self.declare_parameter("turn_maneuver_states", ["NUDGE", "OVERTAKE", "RESUME"])

        self.map_path = self.get_parameter("map_path").value
        off = list(self.get_parameter("map_offset_xy").value)
        self.map_offset_xy = (float(off[0]), float(off[1])) if len(off) >= 2 else (0.0, 0.0)
        self.route_link_ids = [int(i) for i in self.get_parameter("route_link_ids").value]
        self.chain_gap_threshold = float(self.get_parameter("chain_gap_threshold").value)
        self.resample_spacing = float(self.get_parameter("resample_spacing").value)
        self.ego_pose_topic = self.get_parameter("ego_pose_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.dynamic_routing = bool(self.get_parameter("dynamic_routing").value)
        self.routable_layers = set(self.get_parameter("routable_layers").value)
        self.route_eps_m = float(self.get_parameter("route_eps_m").value)
        self.route_topology_path = self.get_parameter("route_topology_path").value
        self.lane_change_penalty_m = float(self.get_parameter("lane_change_penalty_m").value)
        self.route_start_candidates = int(self.get_parameter("route_start_candidates").value)
        self.route_start_candidate_max_m = float(
            self.get_parameter("route_start_candidate_max_m").value)
        self.start_heading_max_error_rad = math.radians(
            float(self.get_parameter("start_heading_max_error_deg").value)
        )
        self.station_window_back_m = float(self.get_parameter("station_window_back_m").value)
        self.station_window_fwd_m = float(self.get_parameter("station_window_fwd_m").value)
        self.station_ego_max_div_m = float(self.get_parameter("station_ego_max_div_m").value)
        self.station_ego_reseed_max_dist_m = float(
            self.get_parameter("station_ego_reseed_max_dist_m").value)
        self.use_station_dr = bool(self.get_parameter("use_station_dr").value)
        self.landmark_match_window_m = float(self.get_parameter("landmark_match_window_m").value)
        self.landmark_on_route_max_m = float(self.get_parameter("landmark_on_route_max_m").value)
        self.landmark_reset_event_types = set(
            str(v) for v in self.get_parameter("landmark_reset_event_types").value)
        self.landmark_reset_cooldown_m = float(self.get_parameter("landmark_reset_cooldown_m").value)
        self.landmark_reset_backward_max_m = float(
            self.get_parameter("landmark_reset_backward_max_m").value)
        self.landmark_reset_forward_max_m = float(
            self.get_parameter("landmark_reset_forward_max_m").value)
        self.landmark_single_shot_enable = bool(
            self.get_parameter("landmark_single_shot_enable").value)
        self.landmark_single_shot_arm_window_m = float(
            self.get_parameter("landmark_single_shot_arm_window_m").value)
        self.ego_lon_reset_enable = bool(self.get_parameter("ego_lon_reset_enable").value)
        self.station_reset_slew_frames = max(1, int(self.get_parameter("station_reset_slew_frames").value))
        self.odom_jump_reject_m = float(self.get_parameter("odom_jump_reject_m").value)

        # idea B 회전 모드 파라미터 읽기 + 지속(틱) 환산
        self.turn_mode_enable = bool(self.get_parameter("turn_mode_enable").value)
        self.turn_arm_deg = float(self.get_parameter("turn_arm_deg").value)
        self.turn_yaw_rate_on_dps = float(self.get_parameter("turn_yaw_rate_on_dps").value)
        self.turn_yaw_rate_ema_alpha = float(self.get_parameter("turn_yaw_rate_ema_alpha").value)
        self.turn_speed_ema_alpha = float(self.get_parameter("turn_speed_ema_alpha").value)
        self.turn_window_base_m = float(self.get_parameter("turn_window_base_m").value)
        self.turn_window_drift_rate = float(self.get_parameter("turn_window_drift_rate").value)
        self.turn_window_min_m = float(self.get_parameter("turn_window_min_m").value)
        self.turn_window_max_m = float(self.get_parameter("turn_window_max_m").value)
        self.turn_min_speed_mps = float(self.get_parameter("turn_min_speed_mps").value)
        self.turn_maneuver_states = tuple(
            str(v) for v in self.get_parameter("turn_maneuver_states").value)
        rate = self.publish_rate_hz if self.publish_rate_hz > 0 else 10.0
        self._turn_enter_ticks = max(1, round(
            float(self.get_parameter("turn_enter_persist_s").value) * rate))
        self._turn_exit_ticks = max(1, round(
            float(self.get_parameter("turn_exit_persist_s").value) * rate))
        self._turn_max_ticks = max(1, round(
            float(self.get_parameter("turn_active_max_s").value) * rate))
        self._dep_ticks = max(1, round(
            float(self.get_parameter("route_departure_persist_s").value) * rate))
        self._dep_recover_ticks = max(1, round(
            float(self.get_parameter("route_departure_recover_s").value) * rate))

        # --- load HD map and apply the map->pose offset once ---
        # routable_layers로 centerline을 걸러 로드한다: 이 맵은 같은 도로가 2018(a3_link)·
        # 2023(a2_link) 두 판으로 중복 수록돼(끝점 동일쌍 212+) 차로당 후보가 둘이라 투영/
        # fallback route가 엉뚱한 판에 락온할 수 있다. 최신 2023 a2_link만 남겨 중복 제거.
        hd = load_hd_map(self.map_path, centerline_layers=self.routable_layers)
        dx, dy = self.map_offset_xy
        self.centerlines = {
            cid: geom.apply_offset(pts, dx, dy) for cid, pts in hd["centerlines"].items()
        }
        # 정지선(랜드마크) 라인도 동일 오프셋으로 pose 프레임에 둔다(station DR 리셋용).
        self.stop_lines = {
            sid: geom.apply_offset(pts, dx, dy) for sid, pts in hd.get("stop_lines", {}).items()
        }
        # Links eligible for graph routing: one consistent, connected layer set.
        layers = hd.get("layers", {})
        self.routable_links = {
            cid: pts for cid, pts in self.centerlines.items()
            if layers.get(cid) in self.routable_layers
        }
        # Directed topology (id -> (fromnode, tonode)) + lane-change adjacency for
        # one-way-correct routing. None -> route_graph falls back to the
        # geometry-only undirected graph. Populated by _load_route_topology().
        self.route_topology = None
        self.route_lane_adjacency = None
        if self.dynamic_routing:
            self._load_route_topology()
        # Log the file's stored frame/origin for verification (datum cross-check).
        self.get_logger().info(
            "HD map loaded: %d centerlines, frame=%r, enu_origin_wgs84=%r"
            % (len(self.centerlines), hd["frame"], hd["enu_origin_wgs84"])
        )
        self.get_logger().info(
            "map_offset_xy=%r applied (map -> pose frame). 0,0 means shared origin."
            % (self.map_offset_xy,)
        )
        if self.dynamic_routing:
            mode = "DIRECTED" if self.route_topology else "UNDIRECTED (geometry fallback)"
            self.get_logger().info(
                "dynamic_routing ON: %d routable links from layers=%r, graph=%s"
                % (len(self.routable_links), sorted(self.routable_layers), mode)
            )

        # --- runtime state ---
        self.ego_xy = None
        self.ego_yaw = None
        self.goal_xy = None
        self.route = None  # cached resampled route polyline (pose frame)
        self._route_link_spans = []  # [(누적시작 arclen, link_id)] station->링크 (step3)
        self._last_s = None  # last ego station for local-window projection (item 6)
        # 종방향 station DR 상태 (item 3)
        self._station = None        # dead-reckoned route station (m); None=미seed
        self._last_odom_xy = None   # 직전 wheel odom 적분 위치(엔코더 변위 누적용)
        self._reset_total = 0.0     # 진행 중 랜드마크 리셋 총 보정량(m)
        self._reset_remaining = 0.0 # 아직 흡수 안 한 보정량(m)
        self._landmark_stations = None  # [(station_m, id)] 현재 route 기준; None=미계산
        self._landmark_prior = None     # 정면카메라가 준 다가오는 정지선 대략 station(m)
        self._reset_consumed_lid = None       # 직전 리셋에 쓴 정지선 id(쿨다운용)
        self._reset_consumed_station = None   # 그 정지선의 station(m)
        # landmark/pass 거부사유 카운터(진단용, 비행동). 5증상 수치화:
        #   event=총수신, no_seed=station미seed/HD정지선없음, type=타입게이트(stopline아님),
        #   no_match=윈도우 내 HD정지선 없음, cooldown=쿨다운, accept=실제 리셋.
        self._lm_counts = {"event": 0, "no_seed": 0, "type": 0,
                           "no_match": 0, "cooldown": 0, "backward": 0,
                           "forward": 0, "accept": 0,
                           "not_armed": 0, "latched": 0}
        self._single_shot_done = False  # 단발 리셋 latch: True면 이후 정지선 이벤트 전부 거부
        self._lm_log_stamp = None

        # idea B 회전 모드 런타임 상태
        self._speed = 0.0               # /wheel/odom forward 속도 EMA(m/s, 게이트용)
        self._yaw_rate = 0.0            # /imu/data yaw-rate EMA(rad/s, BNO055)
        self._behavior_state = ""       # /behavior_state(swerve 면제 판정용)
        self._anchor_station = None     # 직전 정지선 anchor의 station(불확실성 윈도우 기준점)
        self._turn_active = False       # TURN_DR 모드 on/off(GPS 게이팅 신호)
        self._route_departure = False   # 이탈 래치(STOP failsafe 신호)
        self._turn_state = tc.STRAIGHT  # 현재 비교기 분류(관측/디버그)
        self._turn_dr_count = 0         # TURN_DR 연속 틱
        self._straight_count = 0        # STRAIGHT 연속 틱(turn 해제용)
        self._turn_active_ticks = 0     # TURN_DR 지속 틱(스턱 방지)
        self._dep_count = 0             # SWERVE_DEPARTURE 연속 틱
        self._dep_recover_count = 0     # 이탈 후 STRAIGHT 연속 틱(해제용)
        self._turn_log_stamp = None

        if self.route_link_ids:
            self._build_route_from_ids()  # static; independent of ego/goal

        # --- pub/sub ---
        self.path_pub = self.create_publisher(Path, "/reference_path", 10)
        self.progress_pub = self.create_publisher(Float32, "/route_progress", 10)
        # (step3) 현재 station의 route 기대 링크 id — odom_to_ego sticky 핸드오프(±90° 교차링크
        # 버그 방지). route 없거나 fallback이면 -1.
        self.current_link_pub = self.create_publisher(Int32, "/route/current_link", 10)
        # (B) 정지선 리셋 시 ego 종방향 보정량 Δ(부호, +전진, m) — odom_to_ego가 현재 헤딩
        # 방향(tangent)으로 slew 적용. 스칼라라 회전 후에도 along-track으로 올바르게 적용됨.
        if self.ego_lon_reset_enable:
            self.ego_lon_pub = self.create_publisher(
                Float32, "/localization/ego_lon_correction", 10)
        self.create_subscription(PoseStamped, self.ego_pose_topic, self._on_ego, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal, 10)
        if self.use_station_dr:
            self.create_subscription(
                Odometry, self.get_parameter("wheel_odom_topic").value, self._on_wheel_odom, 10)
            self.create_subscription(
                String, self.get_parameter("landmark_pass_topic").value, self._on_landmark_pass, 10)
            self.create_subscription(
                Float32, self.get_parameter("landmark_prior_topic").value,
                self._on_landmark_prior, 10)

        # idea B 회전 모드 비교기 pub/sub
        if self.turn_mode_enable:
            self.turn_active_pub = self.create_publisher(Bool, "/route/turn_active", 10)
            self.turn_state_pub = self.create_publisher(String, "/route/turn_state", 10)
            self.route_departure_pub = self.create_publisher(
                Bool, "/localization/route_departure", 10)
            self.create_subscription(
                Imu, self.get_parameter("imu_topic").value, self._on_imu, 10)
            self.create_subscription(
                String, self.get_parameter("behavior_state_topic").value,
                self._on_behavior_state, 10)

        period = 1.0 / self.publish_rate_hz if self.publish_rate_hz > 0 else 0.1
        self.create_timer(period, self._tick)

    # ----- route construction -----
    def _build_route_from_ids(self):
        try:
            raw = geom.chain_by_ids(self.centerlines, self.route_link_ids)
        except KeyError as exc:
            self.get_logger().error("route_link_ids invalid: %s" % exc)
            self.route = None
            return
        self.route = geom.resample_polyline(raw, self.resample_spacing)
        self._route_link_spans = route_link_spans(self.centerlines, self.route_link_ids)
        self._last_s = None  # new route -> reset local-window station + DR baseline
        self._station = None
        self._landmark_stations = None
        self.get_logger().info(
            "route from %d route_link_ids: %d vertices, length %.1f m"
            % (len(self.route_link_ids), len(self.route), geom.polyline_length(self.route))
        )

    def _load_route_topology(self):
        """Populate self.route_topology / self.route_lane_adjacency from the sidecar.

        Leaves them None (and logs) when the file is missing or unreadable, so
        routing degrades to the geometry-only undirected graph rather than failing.
        """
        path = self.route_topology_path
        if not path:
            path = os.path.join(os.path.dirname(self.map_path), "route_topology_2023.json")
        path = os.path.expanduser(path)
        if not os.path.exists(path):
            self.get_logger().warn(
                "route topology not found (%s) -> undirected geometry fallback" % path
            )
            return
        try:
            with open(path) as f:
                data = json.load(f)
            topo = {lid: tuple(ft) for lid, ft in data.get("topology", {}).items()}
            lanes = {lid: list(ns) for lid, ns in data.get("lane_links", {}).items()}
        except (OSError, ValueError) as exc:
            self.get_logger().warn("route topology unreadable (%s): %s" % (path, exc))
            return
        if not topo:
            return
        self.route_topology = topo
        self.route_lane_adjacency = lanes or None
        self.get_logger().info(
            "route topology loaded: %d directed links, %d with lane-change edges"
            % (len(topo), len(lanes))
        )

    def _build_route_dynamic(self):
        """임의 목적지: ego->goal을 링크 그래프 탐색으로 경로 생성(route_graph)."""
        if self.ego_xy is None or self.goal_xy is None:
            return
        if not self.routable_links:
            self.get_logger().warn(
                "dynamic_routing on but no routable links (routable_layers=%r)"
                % (sorted(self.routable_layers),)
            )
            self.route = None
            return
        try:
            ids = rg.route_link_ids(
                self.routable_links, self.ego_xy, self.goal_xy,
                self.route_eps_m, topology=self.route_topology,
                lane_adjacency=self.route_lane_adjacency,
                lane_penalty=self.lane_change_penalty_m,
                start_heading_rad=self.ego_yaw,
                start_max_heading_error_rad=self.start_heading_max_error_rad,
                start_candidates=self.route_start_candidates,
                start_candidate_max_m=self.route_start_candidate_max_m,
            )
            raw = geom.chain_by_ids(self.routable_links, ids)
        except (ValueError, KeyError) as exc:
            self.get_logger().warn("dynamic route failed: %s" % exc)
            self.route = None
            return
        self.route = geom.resample_polyline(raw, self.resample_spacing)
        self._route_link_spans = route_link_spans(self.routable_links, ids)
        self._last_s = None  # new route -> reset local-window station + DR baseline
        self._station = None
        self._landmark_stations = None
        self.get_logger().info(
            "dynamic route: %d links, %d vertices, length %.1f m"
            % (len(ids), len(self.route), geom.polyline_length(self.route))
        )

    def _build_route_fallback(self):
        if self.ego_xy is None or self.goal_xy is None:
            return
        raw = geom.chain_fallback(
            self.centerlines, self.ego_xy, self.goal_xy, self.chain_gap_threshold
        )
        if len(raw) < 2:
            self.get_logger().warn("fallback chaining produced no usable route")
            self.route = None
            return
        self.route = geom.resample_polyline(raw, self.resample_spacing)
        self._route_link_spans = []   # fallback 체이닝은 링크 id 순서 없음 -> current_link 미지원(-1)
        self._last_s = None  # new route -> reset local-window station + DR baseline
        self._station = None
        self._landmark_stations = None
        self.get_logger().warn(
            "fallback route (best-effort, no HD topology): %d vertices, length %.1f m"
            % (len(self.route), geom.polyline_length(self.route))
        )

    # ----- callbacks -----
    def _on_ego(self, msg):
        self.ego_xy = (msg.pose.position.x, msg.pose.position.y)
        self.ego_yaw = yaw_from_quat(msg.pose.orientation)

    def _on_goal(self, msg):
        self.goal_xy = (msg.pose.position.x, msg.pose.position.y)
        if not self.route_link_ids:
            self.route = None  # rebuild (dynamic routing / fallback) against the new goal

    # ----- 종방향 station dead-reckoning (item 3) -----
    def _on_wheel_odom(self, msg):
        """엔코더 적분 위치(/wheel/odom pose)의 프레임 간 변위로 route station을 누적하고,
        진행 중인 랜드마크 리셋 보정을 몇 프레임에 걸쳐 부드럽게 흡수한다. 시간이 아니라
        '이동 거리' 기반이라 비실시간(SIL 수동루프)에서도 sim 변위와 정확히 일치한다.
        station 미seed면 위치만 추적."""
        # 속도 게이트용 EMA(휠 twist는 저속서 이중모드 0/스파이크 → 평활). station DR은 아래
        # raw 변위(ds)를 따로 쓰므로 영향 없음.
        a = self.turn_speed_ema_alpha
        self._speed = (1.0 - a) * self._speed + a * msg.twist.twist.linear.x
        p = msg.pose.pose.position
        cur = (p.x, p.y)
        if self._station is None or self.route is None:
            self._last_odom_xy = cur
            return
        if self._last_odom_xy is not None:
            ds = math.hypot(cur[0] - self._last_odom_xy[0], cur[1] - self._last_odom_xy[1])
            if ds <= self.odom_jump_reject_m:   # 엔코더 점프/리셋(pose=0) 프레임은 건너뜀
                if msg.twist.twist.linear.x < 0.0:   # 후진이면 station 감소
                    ds = -ds
                self._station += ds
                if self._reset_remaining != 0.0:   # 랜드마크 리셋 흡수(프레임 분할)
                    step = self._reset_total / self.station_reset_slew_frames
                    if abs(step) >= abs(self._reset_remaining):
                        step = self._reset_remaining
                    self._station += step
                    self._reset_remaining -= step
                total = geom.polyline_length(self.route)
                self._station = max(0.0, min(self._station, total))
        self._last_odom_xy = cur

    def _on_landmark_prior(self, msg):
        """정면카메라(item 4)가 추정한 다가오는 정지선의 대략 route station(m)."""
        self._landmark_prior = float(msg.data)

    def _on_imu(self, msg):
        """BNO055 yaw-rate(angular_velocity.z) — A판정용. raw는 스파이크라 EMA 평활(시정수 ~0.2s)
        해야 10Hz 비교기가 지속 회전레벨을 안정적으로 본다(bag 16:24: raw 7°/s를 0.4s 못 유지)."""
        a = self.turn_yaw_rate_ema_alpha
        self._yaw_rate = (1.0 - a) * self._yaw_rate + a * msg.angular_velocity.z

    def _on_behavior_state(self, msg):
        """behavior FSM 상태 — ¬R∧A swerve를 의도된 회피로 면제할지 판정."""
        self._behavior_state = msg.data

    def _single_shot_landmark(self, msg):
        """데모 단발 종방향 리셋: 차가 도달하는 첫 on-route 정지선에 ego along-track을 HD 위치로
        1회 직접 맞추고 latch한다(이후 정지선 이벤트 전부 거부). 범용 매칭(윈도우/forward·backward/
        쿨다운)을 거치지 않는다. arm(정지선 station 근접)으로 엉뚱한/조기발화 정지선이 한 번뿐인
        리셋을 소비하는 것을 막는다. ego 보정은 station(DR)이 아니라 ego의 route 투영 기준 Δ를 1회
        발행 → odom_to_ego가 헤딩 방향으로 적용(station→B DR 미들맨 미경유)."""
        self._lm_counts["event"] += 1
        if self._single_shot_done:                  # latch: 이미 1회 리셋했으면 전부 거부
            self._lm_counts["latched"] += 1
            self._log_lm_counts(msg.data)
            return
        if (self._station is None or not self._landmark_stations
                or self.ego_xy is None or self.route is None):
            self._lm_counts["no_seed"] += 1
            self._log_lm_counts(msg.data)
            return
        # 타입 게이트: HD에 대응 지오메트리가 있는 종류만(기본 stopline). crosswalk/unknown 무시.
        if self.landmark_reset_event_types and msg.data not in self.landmark_reset_event_types:
            self._lm_counts["type"] += 1
            self._log_lm_counts(msg.data)
            return
        # 현재 station에 가장 가까운 on-route 정지선(= 차가 지금 도달 중인 정지선). id 하드코딩 없음.
        s_target, lid = min(self._landmark_stations,
                            key=lambda sl: abs(sl[0] - self._station))
        # arm: 그 정지선 station 근접일 때만 발화. 도착 전 멀리서 조기발화(예: 90053 ~7.5m 전)는
        # arm 창 밖이라 거부 → 한 번뿐인 리셋을 엉뚱한 시점에 소비하지 않는다.
        if abs(self._station - s_target) > self.landmark_single_shot_arm_window_m:
            self._lm_counts["not_armed"] += 1
            self._log_lm_counts(msg.data)
            return
        # 발화: ego along-track을 정지선 HD 위치로 직접. Δ는 ego의 실제 route 투영 기준(=ego를 정지선
        # 위치로 옮기는 양), DR 차이가 아님. station(DR)도 1회 스냅해 path 일관성 유지. latch ON.
        egop = geom.project_point(self.route, self.ego_xy[0], self.ego_xy[1])
        delta = s_target - egop["arclen"]
        self._station = s_target
        self._reset_total = 0.0
        self._reset_remaining = 0.0
        self._anchor_station = s_target   # 회전 윈도우 불확실성 기준점 유지
        self._landmark_prior = None
        self._single_shot_done = True
        self._lm_counts["accept"] += 1
        if self.ego_lon_reset_enable:
            self.ego_lon_pub.publish(Float32(data=float(delta)))
        self.get_logger().info(
            "단발 정지선 리셋(latch): ego along-track -> stop_line %d HD station %.2f m "
            "(Δ ego투영 %+.2f m); 이후 정지선 이벤트 전부 거부" % (lid, s_target, delta))
        self._log_lm_counts(msg.data)

    def _on_landmark_pass(self, msg):
        """Pi 랜드마크(정지선) 통과 이벤트 -> 매칭된 HD 정지선 station으로 부드럽게 리셋.
        매칭 기준점은 prior(있으면) 또는 현재 station, 그 ±window 안의 가장 가까운 정지선."""
        if self.landmark_single_shot_enable:
            self._single_shot_landmark(msg)
            return
        self._lm_counts["event"] += 1
        if self._station is None or not self._landmark_stations:
            self._lm_counts["no_seed"] += 1
            self._log_lm_counts(msg.data)
            return
        # 이벤트 종류 게이팅: HD 정지선과 매칭 가능한 종류만(기본 stopline). crosswalk/unknown은
        # HD에 대응 지오메트리가 없어 엉뚱한 정지선으로 station을 리셋하므로 무시한다.
        if self.landmark_reset_event_types and msg.data not in self.landmark_reset_event_types:
            self._lm_counts["type"] += 1
            self._log_lm_counts(msg.data)
            return
        center = self._landmark_prior if self._landmark_prior is not None else self._station
        match = nearest_landmark_station(
            self._landmark_stations, center, self.landmark_match_window_m)
        if match is None:
            self._lm_counts["no_match"] += 1
            self.get_logger().warn(
                "landmark pass(%s) but no HD stop_line within %.1fm of %.1f -> 리셋 무시"
                % (msg.data, self.landmark_match_window_m, center))
            self._log_lm_counts(msg.data)
            return
        target, lid = match
        # 후진 오매칭 차단: 이미 지난 정지선이 매칭 윈도우(8m)에 다시 잡혀 station을 뒤로
        # yank하던 것(bag 2026-06-22: 리셋 12건중 8건이 5~8m 후진, 통과한 정지선 재앵커).
        # target이 현재 station보다 backward_max 이상 뒤면 거부(소폭 후진 보정은 허용).
        if self._station - target > self.landmark_reset_backward_max_m:
            self._lm_counts["backward"] += 1
            self.get_logger().warn(
                "landmark pass(%s) backward yank %.1f->%.1f (Δ%.1f<-%.1f) — 통과한 정지선 재앵커 거부"
                % (msg.data, self._station, target, target - self._station,
                   self.landmark_reset_backward_max_m))
            self._log_lm_counts(msg.data)
            return
        # 전진 점프 차단: target이 현재 station보다 forward_max 이상 앞이면 거부(조기/먼 정지선
        # 오매칭 → station·ego 앞섬 → 우회전 조기). 소폭 전진 보정은 허용.
        if target - self._station > self.landmark_reset_forward_max_m:
            self._lm_counts["forward"] += 1
            self.get_logger().warn(
                "landmark pass(%s) forward jump %.1f->%.1f (Δ+%.1f>%.1f) — 조기/먼 정지선 오매칭 거부"
                % (msg.data, self._station, target, target - self._station,
                   self.landmark_reset_forward_max_m))
            self._log_lm_counts(msg.data)
            return
        # 쿨다운: 방금 같은 정지선으로 리셋했고 아직 그만큼 멀어지지 않았으면 재리셋 안 함.
        # (과검출 버스트가 같은 정지선에 station을 반복 고정하던 톱니 루프 차단.)
        if (lid == self._reset_consumed_lid and self._reset_consumed_station is not None
                and abs(self._station - self._reset_consumed_station)
                < self.landmark_reset_cooldown_m):
            self._lm_counts["cooldown"] += 1
            self._log_lm_counts(msg.data)
            return
        self._reset_total = target - self._station
        self._reset_remaining = self._reset_total
        self._reset_consumed_lid = lid
        self._reset_consumed_station = target
        self._anchor_station = target   # 회전 윈도우 불확실성 기준점(신선한 anchor)
        self._landmark_prior = None   # 소비
        self._lm_counts["accept"] += 1
        # (B) ego 종방향 보정 발행: Δ=target-station(부호, +전진). odom_to_ego가 현재 헤딩
        # 방향으로 slew 적용 → 정지선 리셋이 모니터/제어의 ego에도 along-track으로 반영된다.
        if self.ego_lon_reset_enable:
            self.ego_lon_pub.publish(Float32(data=float(target - self._station)))
        self.get_logger().info(
            "landmark reset: station %.2f -> %.2f m (stop_line %d) over %d frames"
            % (self._station, target, lid, self.station_reset_slew_frames))
        self._log_lm_counts(msg.data)

    def _log_lm_counts(self, last_type):
        """landmark/pass 거부사유 누적을 주기(10s)로 요약 로깅(진단). 5증상 수치화용."""
        now = self.get_clock().now()
        if (self._lm_log_stamp is not None
                and (now - self._lm_log_stamp).nanoseconds * 1e-9 < 10.0):
            return
        self._lm_log_stamp = now
        c = self._lm_counts
        self.get_logger().info(
            "landmark/pass 누적: event=%d accept=%d | 거부 type=%d no_match=%d cooldown=%d "
            "backward=%d forward=%d no_seed=%d not_armed=%d latched=%d "
            "(HD on-route 정지선=%d, last=%s)"
            % (c["event"], c["accept"], c["type"], c["no_match"], c["cooldown"],
               c["backward"], c["forward"], c["no_seed"], c["not_armed"], c["latched"],
               len(self._landmark_stations or []), last_type))

    def _compute_landmark_stations(self):
        """현재 route 기준 각 정지선의 station(라인 중점을 경로에 투영). 경로에서 너무 먼
        (perp > landmark_on_route_max_m) 정지선은 다른 경로 것이라 제외. 오름차순 정렬."""
        out = []
        excluded = 0
        if self.route and len(self.route) >= 2:
            for sid, pts in self.stop_lines.items():
                cx = sum(p[0] for p in pts) / len(pts)
                cy = sum(p[1] for p in pts) / len(pts)
                proj = geom.project_point(self.route, cx, cy)
                if proj["dist"] <= self.landmark_on_route_max_m:
                    out.append((proj["arclen"], sid))
                else:
                    excluded += 1
            out.sort()
        self._landmark_stations = out
        self._reset_consumed_lid = None       # 새 route -> 쿨다운 이력 초기화
        self._reset_consumed_station = None
        if self.use_station_dr:
            # on-route=리셋 매칭 가능 정지선 수, off-route=on_route_max_m 초과로 제외된 수(진단).
            self.get_logger().info(
                "route landmarks (stop_line): %d on route, %d off-route(>%.1fm 제외)"
                % (len(out), excluded, self.landmark_on_route_max_m))

    # ----- idea B 회전 모드 비교기 -----
    def _heading_at_arclen(self, s, cum):
        """route 폴리라인에서 호장거리 s 지점 세그먼트의 tangent heading(rad)."""
        pts = self.route
        # s를 포함하는 세그먼트 i 찾기(cum[i] <= s <= cum[i+1]). 클램프.
        i = 0
        for k in range(len(pts) - 1):
            if cum[k + 1] >= s:
                i = k
                break
        else:
            i = len(pts) - 2
        return math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])

    def _route_net_turn_deg(self, s_center, half, total):
        """불확실성 윈도우 [s-half, s+half] 양끝 route heading 차이(deg, 좌회전 +).
        회전이 윈도우에 있으면 ≈회전각, 직선이면 ≈0. 좌우 반대 회전이 한 윈도우에
        같이 들면 상쇄(S커브)되나 데모 단일교차로엔 무영향(eng-note 한계 참조)."""
        cum = geom.cumulative_arclen(self.route)
        s0 = max(0.0, s_center - half)
        s1 = min(total, s_center + half)
        h0 = self._heading_at_arclen(s0, cum)
        h1 = self._heading_at_arclen(s1, cum)
        return math.degrees(_wrap_pi(h1 - h0))

    def _update_turn_mode(self, s_ego, total):
        """route 기대(헤딩변화) vs 실측 yaw-rate를 분류해 turn_active/route_departure 갱신.
        지속(틱)으로 디바운스. 정지 시(속도 게이트 미달) 회전 판정 보류."""
        v = self._speed if self._speed is not None else 0.0
        yaw_rate_dps = math.degrees(self._yaw_rate) if self._yaw_rate is not None else 0.0
        anchor = self._anchor_station if self._anchor_station is not None else 0.0
        half = tc.turn_window_half_m(
            abs(s_ego - anchor), self.turn_window_base_m, self.turn_window_drift_rate,
            self.turn_window_min_m, self.turn_window_max_m)
        route_turn_deg = self._route_net_turn_deg(s_ego, half, total)

        if abs(v) < self.turn_min_speed_mps:
            # 정지: yaw-rate 노이즈로 오판 방지. 진입/해제 카운터만 리셋하고 현 상태를 HOLD
            # (회전 중 정차해도 turn_active 안 풀림 — GPS 복원 후 재점프 방지). 그대로 재발행.
            self._turn_dr_count = 0
            self._straight_count = 0
            self._dep_count = 0
            self.turn_active_pub.publish(Bool(data=self._turn_active))
            self.turn_state_pub.publish(String(data=self._turn_state))
            self.route_departure_pub.publish(Bool(data=self._route_departure))
            return
        state = tc.classify(
            route_turn_deg, yaw_rate_dps, self.turn_arm_deg, self.turn_yaw_rate_on_dps,
            self._behavior_state, self.turn_maneuver_states)
        self._turn_state = state

        # --- TURN_DR 진입/해제(디바운스 + 스턱 방지) ---
        self._turn_dr_count = self._turn_dr_count + 1 if state == tc.TURN_DR else 0
        self._straight_count = self._straight_count + 1 if state == tc.STRAIGHT else 0
        if self._turn_active and self._turn_active_ticks >= self._turn_max_ticks:
            self.get_logger().warn(
                "turn_active %.0fs 초과 — 강제 해제(스턱 방지). station=%.1f"
                % (self._turn_active_ticks / max(1.0, self.publish_rate_hz), s_ego))
            self._turn_active = False
        elif not self._turn_active and self._turn_dr_count >= self._turn_enter_ticks:
            self._turn_active = True
            self.get_logger().info(
                "TURN_DR 진입: route %.0f° vs yaw-rate %.1f°/s, window=±%.1fm @station %.1f"
                % (route_turn_deg, yaw_rate_dps, half, s_ego))
        elif self._turn_active and self._straight_count >= self._turn_exit_ticks:
            self._turn_active = False
            self.get_logger().info("TURN_DR 해제: 곡률 복귀(STRAIGHT) @station %.1f" % s_ego)
        self._turn_active_ticks = self._turn_active_ticks + 1 if self._turn_active else 0

        # --- 이탈(SWERVE_DEPARTURE) 래치/해제 ---
        self._dep_count = self._dep_count + 1 if state == tc.SWERVE_DEPARTURE else 0
        if not self._route_departure and self._dep_count >= self._dep_ticks:
            self._route_departure = True
            self.get_logger().error(
                "route 이탈 검출: %s %d틱 지속(route %.0f° vs yaw-rate %.1f°/s) — STOP 요청"
                % (state, self._dep_count, route_turn_deg, yaw_rate_dps))
        if self._route_departure:
            self._dep_recover_count = (
                self._dep_recover_count + 1 if state == tc.STRAIGHT else 0)
            if self._dep_recover_count >= self._dep_recover_ticks:
                self._route_departure = False
                self._dep_recover_count = 0
                self.get_logger().info("route 이탈 해제: STRAIGHT 복귀")

        self.turn_active_pub.publish(Bool(data=self._turn_active))
        self.turn_state_pub.publish(String(data=state))
        self.route_departure_pub.publish(Bool(data=self._route_departure))

    # ----- main loop -----
    def _tick(self):
        if self.ego_xy is None:
            return  # no ego pose publisher yet -> stay idle
        if self.route is None and not self.route_link_ids:
            if self.dynamic_routing:
                self._build_route_dynamic()
            else:
                self._build_route_fallback()
        if self.route is None or len(self.route) < 2:
            return

        # 종방향 station. ego는 절대 옮기지 않는다(스냅 금지) — station·tangent만 읽는다.
        total = geom.polyline_length(self.route)
        if self.use_station_dr:
            # 종방향 진행은 dead-reckoning station이 끈다(item 3). 초기 1회만 ego 투영으로
            # seed하고, 이후 누적은 /wheel/odom 콜백이, 랜드마크 리셋도 거기서 처리한다.
            if self._station is None:
                seed = (geom.project_point(self.route, self.ego_xy[0], self.ego_xy[1])
                        if self._last_s is None else
                        geom.project_point_window(
                            self.route, self.ego_xy[0], self.ego_xy[1],
                            self._last_s - self.station_window_back_m,
                            self._last_s + self.station_window_fwd_m))
                self._station = seed["arclen"]
                self._last_odom_xy = None  # 다음 odom 프레임부터 변위 누적
                if self._anchor_station is None:
                    self._anchor_station = self._station  # 초기 원점(아직 정지선 anchor 전)
            if self._landmark_stations is None:
                self._compute_landmark_stations()
            s_ego = max(0.0, min(self._station, total))
            # station-ego 발산 새너티: station(DR)이 ego 실제 route투영과 너무 벌어지면 station이
            # 차와 어긋난 것(정지선 오매칭 핀/DR드리프트) → path가 차에서 떨어진 데서 시작해 조기
            # 감속·엉뚱추종. ego가 route에 실제로 가까울 때만 ego투영으로 재seed해 path가 차를 덮게.
            if self.station_ego_max_div_m > 0.0:
                egop = geom.project_point(self.route, self.ego_xy[0], self.ego_xy[1])
                if station_ego_diverged(s_ego, egop["arclen"], egop["dist"],
                                        self.station_ego_max_div_m,
                                        self.station_ego_reseed_max_dist_m):
                    self.get_logger().warn(
                        "station %.1f vs ego route투영 %.1f 발산 %.1fm>%.1f (정지선 핀/DR드리프트) "
                        "— ego로 재seed" % (s_ego, egop["arclen"],
                                            abs(s_ego - egop["arclen"]), self.station_ego_max_div_m))
                    self._station = egop["arclen"]
                    s_ego = egop["arclen"]
                    self._reset_total = 0.0   # 진행중 슬루 보정 폐기(재seed가 우선)
                    self._reset_remaining = 0.0
            self._last_s = s_ego
        else:
            # legacy 읽기전용 국소윈도우 투영(item 6, DR 비활성 시).
            if self._last_s is None:
                ego_proj = geom.project_point(self.route, self.ego_xy[0], self.ego_xy[1])
            else:
                ego_proj = geom.project_point_window(
                    self.route, self.ego_xy[0], self.ego_xy[1],
                    self._last_s - self.station_window_back_m,
                    self._last_s + self.station_window_fwd_m)
            s_ego = ego_proj["arclen"]
            self._last_s = s_ego

        prog = Float32()
        prog.data = float(s_ego)
        self.progress_pub.publish(prog)
        # (step3) 현재 station의 route 기대 링크 id 발행(odom_to_ego sticky 핸드오프).
        self.current_link_pub.publish(Int32(data=current_link_at(self._route_link_spans, s_ego)))

        # idea B 회전 모드 비교기(목적지 무관 항상 모니터링 — turn_active/route_departure).
        if self.turn_mode_enable and self.use_station_dr:
            self._update_turn_mode(s_ego, total)

        # 목적지 미설정이면 주행 경로를 발행하지 않는다(정지 대기).
        #   목적지(/goal_pose)가 출발 트리거다 — 런치만으로 자동 주행하지 않게 게이팅.
        #   route_progress는 모니터링용이라 위에서 계속 발행한다.
        if self.goal_xy is None:
            return

        # 목표 station은 ego 앞쪽(s_ego 기준)에서만 투영한다. 전역 최근접으로 잡으면
        # 멀티링크/루프/평행차선 경로에서 목표가 ego '뒤' 사본에 락온해 경로가
        # 뒤집히거나 0길이가 될 수 있다(라우트가 멀티링크로 진화 → 실위험). 직선/단일
        # 링크에선 결과가 전역 투영과 동일하다.
        s_goal = self._project_goal_forward(self.goal_xy[0], self.goal_xy[1],
                                            s_min=s_ego - 2.0)

        sliced = geom.slice_polyline(self.route, s_ego, s_goal)
        self.path_pub.publish(self._to_path(sliced))

    def _project_goal_forward(self, px, py, s_min):
        """목표점을 route station >= s_min 구간에서만 최근접 투영한 arclen 반환.
        전역 최근접(geom.project_point)이 ego 뒤쪽 사본에 락온하는 것을 막는다.
        앞쪽 후보가 없으면 전역 투영으로 폴백한다(목표가 ego 뒤일 때)."""
        pts = self.route
        s = geom.cumulative_arclen(pts)
        best_d = None
        best_s = None
        for i in range(len(pts) - 1):
            if s[i + 1] < s_min:        # 세그먼트 전체가 s_min 뒤 -> 건너뜀
                continue
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            t = 0.0 if seg2 == 0.0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg2))
            cx, cy = ax + t * dx, ay + t * dy
            d = ((px - cx) ** 2 + (py - cy) ** 2) ** 0.5
            if best_d is None or d < best_d:
                best_d = d
                best_s = s[i] + t * (seg2 ** 0.5)
        if best_s is None:
            return geom.project_point(pts, px, py)["arclen"]
        return best_s

    def _to_path(self, points):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.frame_id
        for i, (x, y) in enumerate(points):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            z, w = yaw_to_quat_zw(geom.heading_at(points, i))
            ps.pose.orientation.z = z
            ps.pose.orientation.w = w
            path.poses.append(ps)
        return path


def main(args=None):
    rclpy.init(args=args)
    node = HdPathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
