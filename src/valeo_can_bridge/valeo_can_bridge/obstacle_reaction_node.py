"""obstacle_reaction_node — 명령 안전 게이트 (/path_tracker/cmd_raw -> /path_tracker/cmd).

pure_pursuit의 원시 명령을 받아 장애물/운영모드 조건에 따라 정지로 치환한다.
인터페이스 규약: ~/team-guide/docs/decisions/2026-06-10_fsm-control-interface.md

입력 소스 두 갈래(둘 다 선택적 — 없으면 해당 게이트만 비활성):
  /detections      YOLO 단안거리 [cls, dist_m, angle, conf] (Float32MultiArray)
  /lidar_obstacles DBSCAN 클러스터 점군 (PointCloud2, laser 프레임) — 전방 회랑
                   (x>0, |y|<=corridor_half_width_m) 최근접 거리. [확인필요] laser
                   장착 방위가 차체 전방(x+)과 일치한다고 가정 — 실차에서 확인.

운영모드 게이팅 (/current_mode, behavior_fsm 발행 — 미수신이면 NORMAL 취급):
  STOP        -> 무조건 정지(MRM 집행 지점).
  LIDAR_ONLY  -> 카메라 사망 모드: /detections와 탐지두절 정지를 무시하고
                 LiDAR 거리만으로 게이트. LiDAR 두절 시 정지.
  NORMAL/LIGHT-> 두 소스 중 신선한 것들의 최소 거리로 게이트 + 탐지두절 정지.

상태 발행:
  /obstacle_stop_active (Bool)  — 게이트 정지 여부(히스테리시스 반영). behavior_fsm의
                                  행동 FSM 장애물 입력(OBSTACLE_STOP 전이 근거).
  /obstacle_distance (Float32)  — 유효 최소 장애물 거리(없으면 -1). 20Hz(cmd 주기).

회피 기동 연동 (NUDGE/OVERTAKE — 판정은 게이트 단독 소유, 실행은 pure_pursuit):
  /maneuver/nudge_possible (Bool)  — 회피측으로 nudge 오프셋만큼 비킨 회랑이 빈 경우.
  /maneuver/opposite_clear (Bool)  — overtake 오프셋(반대 차로) 회랑이 더 긴 범위로
                                     빈 경우. ★정적 점유 검사만 — 접근(마주오는) 물체의
                                     속도는 평가하지 않는다(실차 한계, 보수적 범위로 보완).
  /maneuver/candidate_active (Bool) — 정지거리보다 앞에서 회피 검토를 시작할 전방
                                     장애물 후보. FSM 전이 트리거와 stop gate를 분리한다.
  YOLO 거리/각도는 정면 장애물 후보와 측방 점유 보조 판단에 사용하고, LiDAR는 실제
  측방 회랑 clear 판정의 기준으로 쓴다. 회피 가능하면 정지 게이트보다 회피 전이를
  먼저 허용한다.
  /behavior_state 구독: NUDGE/OVERTAKE/RESUME 중에는 경로가 의도적으로 장애물 옆을
  지나므로 회랑/단안 게이트를 끄고, 전방 비상 버블(x≤bubble_long, |y|≤bubble_half)에
  점이 들어오면 즉시 정지한다(이 정지가 FSM의 기동 중단 신호).
"""

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Float32, Bool, String
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from valeo_can_bridge import wall_detect

DRIVING_STATE_AUTONOMOUS = 2
DRIVING_STATE_STOP = 4
CONTROL_FLAG_NORMAL = 0


class ObstacleReactionNode(Node):
    def __init__(self):
        super().__init__('obstacle_reaction_node')

        self.declare_parameter('stop_distance_m', 2.0)
        # 해제 거리(히스테리시스): stop_distance_m 보다 커야 경계에서 정지/주행이 떨리지 않는다.
        self.declare_parameter('release_distance_m', 3.0)
        # 진입 디바운스(2026-06-21): ~1.9m 부근 순간 라이다 점 1개에 stop이 0.2s 깜빡이던 stop-go
        # 저크 제거(bag: 정상주행 91회 발동 중 96%가 <1s). d<=stop_distance가 이 시간 지속해야 정지.
        # 단 emergency_dist 이내(임박)는 즉시 정지(디바운스 우회, 안전). 0이면 즉시(기존 동작).
        self.declare_parameter('obstacle_stop_enter_hold_s', 0.25)
        self.declare_parameter('obstacle_emergency_dist_m', 1.0)
        self.declare_parameter('confidence_threshold', 0.4)
        # 탐지 두절 fail-safe: yolo26_detector는 10Hz 하트비트(물체 없어도 cls=-1 발행).
        # 마지막 /detections 수신 후 이 시간을 넘기면 cmd_raw를 무시하고 정지.
        # 기본 0.4s = 하트비트 4주기. [확인필요] 실 카메라 프레임레이트 보고 튜닝.
        self.declare_parameter('detection_timeout_s', 0.4)
        # LiDAR 전방 회랑 반폭(m). 후륜 윤거 0.50m 기준 차폭 절반 + 여유. [확인필요] 실차 튜닝.
        self.declare_parameter('corridor_half_width_m', 0.45)
        # YOLO 정지 게이트 전용 회랑 반폭(m). 단안 각도(박스중심 픽셀→atan)가 거칠어 LiDAR용
        # corridor_half(정밀)를 그대로 쓰면 정중앙이 아닌 전방 보행자/차량이 회랑 밖으로 빠져
        # '봤는데 안 멈춤'이 난다. YOLO 게이트만 차로폭 수준으로 넓혀 경로상 물체를 잡는다.
        # LiDAR 회랑·회피 판정엔 영향 없음(거기는 corridor_half 유지). [확인필요] 실차 튜닝.
        self.declare_parameter('yolo_corridor_half_width_m', 0.9)
        # LIDAR_ONLY 모드에서 /lidar_obstacles 두절 정지 시간. 클러스터러는 /scan마다
        # (장애물 없어도 빈 점군) 발행하므로 하트비트로 쓸 수 있다.
        self.declare_parameter('lidar_timeout_s', 1.0)
        # --- 회피 기동(NUDGE/OVERTAKE) 판정·게이팅 [확인필요: 전부 SIL 튜닝값] ---
        # 오프셋은 pure_pursuit의 경로 오프셋과 동일 키(common.yaml)로 동기 주입.
        self.declare_parameter('maneuver_side', 'left')
        self.declare_parameter('maneuver_nudge_offset_m', 0.6)
        self.declare_parameter('maneuver_overtake_offset_m', 1.0)
        # 측방 회랑 검사 범위(전방 x). overtake는 마주오는 차로라 더 길게 본다.
        self.declare_parameter('maneuver_nudge_range_m', 5.0)
        self.declare_parameter('maneuver_overtake_range_m', 8.0)
        # 회피 후보 감지 거리. stop_distance보다 앞에서 FSM이 NUDGE/OVERTAKE를 준비한다.
        # 기본 4m는 3km/h에서 약 4.8초 여유, 기동 ramp 2.5m보다 길다.
        self.declare_parameter('maneuver_trigger_distance_m', 4.0)
        # 기동 중 비상 버블(전방 박스). half는 차폭 절반(0.275m)+여유 — 옆을 스치는
        # 장애물(의도된 통과)에는 안 걸리고 정면 충돌 코스에만 걸리게 좁다.
        self.declare_parameter('maneuver_bubble_long_m', 0.6)
        self.declare_parameter('maneuver_bubble_half_m', 0.30)
        # 장애물이 이보다 가까우면 기동 불가 판정(조향한계상 비킬 거리 부족).
        self.declare_parameter('maneuver_min_trigger_dist_m', 1.5)
        # 보행자 안전: 전방 경로(YOLO 회랑)에 사람(person)이 이 거리 안에 잡히면 회피(NUDGE/
        #   OVERTAKE)를 금지하고 OBSTACLE_STOP을 유지한다 — 차는 사람을 비켜가지 않고 멈춘다.
        #   차량(car)은 영향 없음(주차차 회피 유지). bag 검증(112136): 사람이 정중앙 0.5~2.0m인데
        #   회피기동으로 통과하던 프레임 205개 → 정지로 교정. 0이면 비활성(클래스 무관 기존 동작).
        self.declare_parameter('person_no_avoid_range_m', 5.0)
        # 회피 가능 시 stop 명령으로 먼저 덮지 않고 FSM이 NUDGE/OVERTAKE로 전이할 수
        # 있게 한다. /obstacle_stop_active는 트리거로 계속 True를 발행한다.
        self.declare_parameter('maneuver_preempt_stop', True)
        # 회피 가능 판정은 cmd_raw 유무와 독립적으로 유지한다. 경로/제어가 잠시 멈춰도
        # FSM 입력이 timeout으로 사라지지 않게 cmd 주기와 같은 20Hz 기본값을 둔다.
        self.declare_parameter('maneuver_flag_period_s', 0.05)
        # --- 연속 주차차 '벽' 검출 (관측 단계 — /maneuver/wall_span 발행만, 기동 미연동) ---
        # 전방 우측 밴드의 점을 종방향 갭<gap_merge로 병합해 3~4대를 한 벽 span으로 본다.
        # 좌표=base_link(x전방,y좌+). 주차차는 우측이라 y<0쪽. eng-note 2026-06-22_wall-detect.
        self.declare_parameter('wall_x_max_m', 12.0)        # 전방 탐색 한계
        self.declare_parameter('wall_y_lo_m', -1.5)         # 밴드 우측 끝
        self.declare_parameter('wall_y_hi_m', 0.3)          # 밴드 좌측 끝(차로 약간 안쪽까지)
        self.declare_parameter('wall_gap_merge_m', 3.0)     # 차 사이 갭 이하면 한 벽으로 병합
        self.declare_parameter('wall_min_points', 4)        # 벽 최소 점수(노이즈 배제)
        # 바닥/넓은면 반사 거부: 전방 최근접점의 같은거리(±tol)대에 y가 이 폭 이상 퍼지면 바닥/벽
        # 으로 보고 장애물에서 제외(실물체는 횡으로 국소). bag142126: 중앙 헛멈춤 214/214가 바닥.
        self.declare_parameter('ground_y_span_m', 2.0)
        self.declare_parameter('ground_range_tol_m', 0.25)
        self.declare_parameter('ground_reject_x_max_m', 4.0)  # 전방 거리 탐색 한계
        # 벽 straddle 클리어런스(corridor-overlap 버그 수정): 벽이 길이>=wall_min_len이면 회피
        # 가능 판정을 per-scan 측면회랑이 아니라 **straddle 목표경로**(중앙선~대향) 회랑이 벽
        # 구간에서 빈지로 한다. straddle_off/clear는 pure_pursuit와 동기(같은 오프셋).
        self.declare_parameter('maneuver_straddle_offset_m', 0.9)
        self.declare_parameter('maneuver_straddle_clear_m', 0.5)
        self.declare_parameter('wall_straddle_half_m', 0.45)   # straddle 경로 회랑 반폭
        self.declare_parameter('wall_min_len_m', 1.0)          # 이 길이↑ 벽만 straddle(단일박스 제외)
        self.declare_parameter('wall_straddle_margin_m', 1.0)  # d_last 너머 추가 검사 x

        self._stop_dist = self.get_parameter('stop_distance_m').value
        self._release_dist = self.get_parameter('release_distance_m').value
        self._enter_hold_s = float(self.get_parameter('obstacle_stop_enter_hold_s').value)
        self._emergency_dist = float(self.get_parameter('obstacle_emergency_dist_m').value)
        self._conf_thresh = self.get_parameter('confidence_threshold').value
        self._det_timeout = self.get_parameter('detection_timeout_s').value
        self._corridor_half = self.get_parameter('corridor_half_width_m').value
        self._yolo_corridor_half = self.get_parameter('yolo_corridor_half_width_m').value
        self._lidar_timeout = self.get_parameter('lidar_timeout_s').value
        self._mnv_side = 1.0 if self.get_parameter('maneuver_side').value != 'right' else -1.0
        self._mnv_nudge_off = self.get_parameter('maneuver_nudge_offset_m').value
        self._mnv_ot_off = self.get_parameter('maneuver_overtake_offset_m').value
        self._mnv_nudge_range = self.get_parameter('maneuver_nudge_range_m').value
        self._mnv_ot_range = self.get_parameter('maneuver_overtake_range_m').value
        self._mnv_trigger_dist = self.get_parameter('maneuver_trigger_distance_m').value
        self._mnv_bubble_long = self.get_parameter('maneuver_bubble_long_m').value
        self._mnv_bubble_half = self.get_parameter('maneuver_bubble_half_m').value
        self._mnv_min_trigger = self.get_parameter('maneuver_min_trigger_dist_m').value
        self._person_no_avoid_range = float(self.get_parameter('person_no_avoid_range_m').value)
        self._mnv_preempt_stop = bool(self.get_parameter('maneuver_preempt_stop').value)
        self._mnv_flag_period = float(self.get_parameter('maneuver_flag_period_s').value)
        self._wall_x_max = float(self.get_parameter('wall_x_max_m').value)
        self._wall_y_lo = float(self.get_parameter('wall_y_lo_m').value)
        self._wall_y_hi = float(self.get_parameter('wall_y_hi_m').value)
        self._wall_gap_merge = float(self.get_parameter('wall_gap_merge_m').value)
        self._wall_min_points = int(self.get_parameter('wall_min_points').value)
        self._ground_y_span = float(self.get_parameter('ground_y_span_m').value)
        self._ground_range_tol = float(self.get_parameter('ground_range_tol_m').value)
        self._ground_reject_x_max = float(self.get_parameter('ground_reject_x_max_m').value)
        self._straddle_off = float(self.get_parameter('maneuver_straddle_offset_m').value)
        self._straddle_extra = float(self.get_parameter('maneuver_straddle_clear_m').value)
        self._straddle_half = float(self.get_parameter('wall_straddle_half_m').value)
        self._wall_min_len = float(self.get_parameter('wall_min_len_m').value)
        self._straddle_margin = float(self.get_parameter('wall_straddle_margin_m').value)
        # 급정거 완화: 정지 시 감속 기울기 제한(m/s²). 0=비활성(즉시 정지).
        #   E-stop/비상버블은 예외(즉시). [확인필요] 실차 정지 품질 보고 튜닝.
        self.declare_parameter('decel_limit_mps2', 1.0)
        self._decel_limit = float(self.get_parameter('decel_limit_mps2').value)
        # 저속 버즈존 스냅(mm/s): 정지 감속 램프가 이 속도 아래로 내려가면 즉시 0.
        #   저속에서 모터가 잉잉대며 찔끔거리는(데드밴드) 크롤 방지. 고속 감속은 부드럽게.
        self.declare_parameter('stop_snap_speed_mmps', 150.0)
        self._stop_snap = float(self.get_parameter('stop_snap_speed_mmps').value)
        # [2026-06-24] 게이트 거리 중앙값 필터 창(s): candidate/near/release 게이트가 쓰는 거리를
        #   이 창의 중앙값으로 안정화한다. 06-23 바닥거부 롤백 후 _lidar_dist가 회랑 내 생 최근접점
        #   이라 단일틱 바닥반사(0.x m)·순간 두절(-1)·원거리 헛점(>release) 스파이크가 섞여,
        #   OBSTACLE cleared↔임박 STOP이 0.1s마다 뒤집히며 NUDGE↔STOP↔RESUME 플래핑(bag152555
        #   t60~66)이 났다. 중앙값이 단일틱 outlier를 흡수해 게이트를 안정화. 비상(임박) 정지만은
        #   raw 순간거리를 그대로 써 지연 없이 즉시 정지(안전). 0이면 비활성(생거리 그대로).
        self.declare_parameter('obstacle_gate_median_win_s', 0.3)
        self._gate_med_win = float(self.get_parameter('obstacle_gate_median_win_s').value)
        self._eff_dist_win = []   # (t, effective_distance) 게이트 중앙값용 최근 양수 표본
        if self._release_dist < self._stop_dist:
            self.get_logger().warn(
                f'release_distance_m({self._release_dist}) < stop_distance_m({self._stop_dist}) '
                '→ release를 stop 값으로 올림(히스테리시스 무효화 방지)')
            self._release_dist = self._stop_dist

        self._obstacle_stop = False
        self._near_since = None       # d<=stop_dist 진입 디바운스 시작시각(monotonic)
        self._last_out_speed = 0.0   # 마지막 송출 속도(감속 기울기 제한 추적용)
        self._last_out_time = None
        # 탐지 두절 상태. _last_det_time은 첫 /detections 수신 후부터 기록 —
        # 한 번도 수신 전에는 두절 정지를 걸지 않는다(인지 없는 SIL 런치가 굳는 것 방지).
        self._last_det_time = None
        self._timeout_stop = False
        self._yolo_dist = None      # 유효 탐지 거리(m), 없으면 None
        self._yolo_angle_deg = 0.0  # YOLO 수평각(deg), 중앙=0, 좌/우 부호는 detector 기준
        self._yolo_is_person = False  # 마지막 유효 검출이 사람인가(보행자 회피금지 가드용)
        # LiDAR 회랑 거리도 동일 원칙: 첫 수신 전에는 두절 정지를 걸지 않는다.
        self._last_lidar_time = None
        self._lidar_dist = None     # 회랑 내 최근접(m), 회랑이 비면 None
        self._mode = None           # /current_mode 미수신이면 None(NORMAL 취급)
        self._behavior = None       # /behavior_state 미수신이면 None(LANE_FOLLOW 취급)
        self._nudge_clear = False   # 회피측 nudge 회랑이 빈 상태 (lidar 기준)
        self._opp_clear = False     # 회피측 overtake(반대차로) 회랑이 빈 상태
        self._bubble_hit = False    # 전방 비상 버블에 점 존재
        self._wall = None           # (d_first,d_last,y_max,n) 연속 주차차 벽 또는 None
        self._straddle_clear = True  # straddle 목표경로 회랑이 대향장애물로부터 빔(벽 회피용)
        self._maneuver_candidate = False
        # 회전 중에는 회피 기동을 금지한다(/route/turn_active=True). 우회전 등에서 경로가
        # 의도적으로 꺾이는 동안 측방 점유를 회피 후보로 오판해 기동을 시작하면 회전과 충돌
        # 한다. 회전이 끝나면(False) 다시 평상 회피 판정으로 복귀. 비상 버블 정지는 별도 경로
        # (NUDGE/OVERTAKE 중 _on_cmd)라 영향 없음. 미수신이면 False(회전 아님)로 본다.
        self._turn_active = False

        self.create_subscription(
            Float32MultiArray, '/path_tracker/cmd_raw', self._on_cmd, 10)
        self.create_subscription(
            Float32MultiArray, '/detections', self._on_detection, 10)
        self.create_subscription(
            PointCloud2, '/lidar_obstacles', self._on_lidar, 10)
        self.create_subscription(String, '/current_mode', self._on_mode, 10)
        self.create_subscription(String, '/behavior_state', self._on_behavior, 10)
        self.create_subscription(Bool, '/route/turn_active', self._on_turn_active, 10)

        self._cmd_pub = self.create_publisher(
            Float32MultiArray, '/path_tracker/cmd', 10)
        self._dist_pub = self.create_publisher(
            Float32, '/obstacle_distance', 10)
        self._stop_active_pub = self.create_publisher(
            Bool, '/obstacle_stop_active', 10)
        self._nudge_pub = self.create_publisher(
            Bool, '/maneuver/nudge_possible', 10)
        self._opp_pub = self.create_publisher(
            Bool, '/maneuver/opposite_clear', 10)
        self._candidate_pub = self.create_publisher(
            Bool, '/maneuver/candidate_active', 10)
        # (벽 검출, 관측) [valid, d_first, d_last, y_max, n] — 다음 단계 straddle 기동이 소비.
        self._wall_pub = self.create_publisher(
            Float32MultiArray, '/maneuver/wall_span', 10)
        if self._mnv_flag_period > 0.0:
            self.create_timer(self._mnv_flag_period, self._tick_maneuver_flags)

    # --- 입력 콜백 ----------------------------------------------------------

    def _on_detection(self, msg: Float32MultiArray):
        if len(msg.data) < 4:
            return
        self._last_det_time = time.monotonic()
        cls_id = msg.data[0]
        dist_m = msg.data[1]
        angle_deg = msg.data[2] if len(msg.data) > 2 else 0.0
        conf   = msg.data[3]
        detected = cls_id >= 0 and 0.0 < dist_m and conf >= self._conf_thresh
        self._yolo_dist = float(dist_m) if detected else None
        self._yolo_angle_deg = float(angle_deg) if detected else 0.0
        # 보행자 안전 가드용 클래스(detector 규약: 0=person, 2=car).
        self._yolo_is_person = bool(detected and round(cls_id) == 0)

    def _on_lidar(self, msg: PointCloud2):
        """단일 패스: 중앙 회랑 최근접 + 회피측 회랑(점유 여부) + 비상 버블."""
        self._last_lidar_time = time.monotonic()
        nudge_clear = True
        opp_clear = True
        bubble_hit = False
        nudge_c = self._mnv_side * self._mnv_nudge_off
        ot_c = self._mnv_side * self._mnv_ot_off
        fwd_pts = []   # 벽 검출 + 전방 거리(바닥거부) 공용 전방 점 누적
        for p in point_cloud2.read_points(msg, field_names=('x', 'y'), skip_nans=True):
            x, y = float(p[0]), float(p[1])
            if x <= 0.0:
                continue
            fwd_pts.append((x, y))
            if x <= self._mnv_nudge_range and abs(y - nudge_c) <= self._corridor_half:
                nudge_clear = False
            if x <= self._mnv_ot_range and abs(y - ot_c) <= self._corridor_half:
                opp_clear = False
            if x <= self._mnv_bubble_long and abs(y) <= self._mnv_bubble_half:
                bubble_hit = True
        # [2026-06-23 롤백] 06-22 바닥거부(forward_obstacle_dist)가 진짜 차(폭~1.8m)를 ground_y_span
        # 2.0m로 오거부해 첫·둘째 차를 못 멈춤("그 전보다 못피해") → 수정 전 로직(회랑 내 최근접점)
        # 으로 복귀. 바닥 헛멈춤(bag142126)은 재발 가능 — 별도 y퍼짐 필터로 재설계 예정.
        self._lidar_dist = min(
            (math.hypot(x, y) for x, y in fwd_pts if abs(y) <= self._corridor_half),
            default=None)
        self._nudge_clear = nudge_clear
        self._opp_clear = opp_clear
        self._bubble_hit = bubble_hit
        # 연속 주차차 벽 검출(관측 단계) + 발행. 기동엔 아직 미연동.
        self._wall = wall_detect.detect_right_wall(
            fwd_pts, self._wall_x_max, self._wall_y_lo, self._wall_y_hi,
            self._wall_gap_merge, self._wall_min_points)
        # 벽이 차 길이 이상이면 straddle 목표경로 회랑(중앙선~대향)이 벽 구간에서 빈지 판정.
        # 벽(우측, y<straddle 회랑)은 회랑 밖이라 제외 → corridor-overlap 버그를 끊는다.
        self._straddle_clear = True
        if self._wall is not None and (self._wall[1] - self._wall[0]) >= self._wall_min_len:
            d_first, d_last, y_max, _n = self._wall
            straddle_y = self._mnv_side * max(self._straddle_off, y_max + self._straddle_extra)
            self._straddle_clear = wall_detect.corridor_clear(
                fwd_pts, d_last + self._straddle_margin,
                straddle_y - self._straddle_half, straddle_y + self._straddle_half)
        if self._wall is None:
            self._wall_pub.publish(Float32MultiArray(data=[0.0, 0.0, 0.0, 0.0, 0.0]))
        else:
            d_first, d_last, y_max, n = self._wall
            self._wall_pub.publish(Float32MultiArray(
                data=[1.0, float(d_first), float(d_last), float(y_max), float(n)]))

    def _on_mode(self, msg: String):
        if msg.data == 'STOP' and self._mode != 'STOP':
            self.get_logger().warn('FSM mode STOP → 게이트 강제 정지(MRM)')
        self._mode = msg.data

    def _on_behavior(self, msg: String):
        self._behavior = msg.data

    def _on_turn_active(self, msg: Bool):
        self._turn_active = bool(msg.data)

    # --- 게이트 -------------------------------------------------------------

    def _effective_distance(self, now):
        """모드에 따라 유효한 소스들의 최소 장애물 거리. 없으면 None."""
        dists = []
        lidar_fresh = (self._last_lidar_time is not None
                       and now - self._last_lidar_time <= self._lidar_timeout)
        if lidar_fresh and self._lidar_dist is not None:
            dists.append(self._lidar_dist)
        if self._mode != 'LIDAR_ONLY':
            yolo_fresh = (self._last_det_time is not None
                          and now - self._last_det_time <= self._det_timeout)
            if (yolo_fresh and self._yolo_dist is not None
                    and self._yolo_in_corridor(self._yolo_corridor_half)):
                dists.append(self._yolo_dist)
        return min(dists) if dists else None

    def _gate_distance(self, now):
        """게이트(candidate/near/release)용 안정화 거리 = 창 내 effective_distance 양수 표본의
        중앙값. 매 호출 시 현재 effective_distance를 창에 넣고 창을 갱신한다. 단일틱 바닥반사
        (0.x m)·순간 두절(-1, 미적재)·원거리 헛점 스파이크를 흡수해 게이트 플래핑을 막는다.
        win=0이면 비활성으로 생 순간거리를 그대로 반환한다. 비상(임박) 정지는 호출부에서 raw."""
        d = self._effective_distance(now)
        if self._gate_med_win <= 0.0:
            return d
        if d is not None:
            self._eff_dist_win.append((now, d))
        self._eff_dist_win = [(t, v) for (t, v) in self._eff_dist_win
                              if now - t <= self._gate_med_win]
        vals = sorted(v for _, v in self._eff_dist_win)
        if not vals:
            return None
        n = len(vals)
        return vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])

    def _yolo_xy(self):
        if self._yolo_dist is None:
            return None
        a = math.radians(self._yolo_angle_deg)
        return self._yolo_dist * math.cos(a), self._yolo_dist * math.sin(a)

    def _yolo_in_corridor(self, half_width, center_y=0.0, max_x=None):
        xy = self._yolo_xy()
        if xy is None:
            return False
        x, y = xy
        if x <= 0.0:
            return False
        if max_x is not None and x > max_x:
            return False
        return abs(y - center_y) <= half_width

    def _perception_timed_out(self, now):
        """모드별 인지 두절 판단. 첫 수신 전에는 적용하지 않는다(SIL 보호)."""
        if self._mode == 'LIDAR_ONLY':
            return (self._last_lidar_time is not None
                    and now - self._last_lidar_time > self._lidar_timeout)
        return (self._last_det_time is not None
                and now - self._last_det_time > self._det_timeout)

    def _slew_speed(self, target, now, immediate):
        """감속 기울기 제한: 속도 감소를 decel_limit(m/s²) 이내로. 가속은 즉시 통과."""
        if immediate or self._decel_limit <= 0.0:
            self._last_out_speed = target
            self._last_out_time = now
            return target
        dt = (0.05 if self._last_out_time is None
              else min(0.2, max(1e-3, now - self._last_out_time)))
        self._last_out_time = now
        if target < self._last_out_speed:          # 감속할 때만 기울기 제한
            # cmd 속도 단위는 mm/s(규약), decel_limit은 m/s² → ×1000으로 환산.
            target = max(target, self._last_out_speed - self._decel_limit * 1000.0 * dt)
        self._last_out_speed = target
        return target

    def _emit_cmd(self, speed, steering, state, flag, stop_active, immediate=False):
        """모든 출력의 단일 경로 — 속도에 감속 기울기 제한 적용 후 송출.

        감속 중(속도>0)인데 STOP을 요청하면 state=AUTONOMOUS로 굴려 멈춘다.
        STOP 상태는 sim/STM32가 속도 필드를 무시하고 즉시 0으로 만들어(=급정거)
        기울기 제한이 무력화되기 때문. 속도가 ~0에 닿으면 STOP으로 전환.
        """
        spd = self._slew_speed(float(speed), time.monotonic(), immediate)
        state = int(round(state))
        # 정지 목표(target<snap; pure_pursuit 순항 최저=200mm/s라 사실상 STOP만 해당)인데
        # 슬루 속도가 버즈존 아래면 즉시 0 — 저속 크롤(잉잉/찔끔) 제거.
        if float(speed) < self._stop_snap and spd < self._stop_snap:
            spd = 0.0
        if spd > 10.0 and state == DRIVING_STATE_STOP:   # 10 mm/s↑ = 아직 굴러 멈추는 중
            state = DRIVING_STATE_AUTONOMOUS
        if spd <= 10.0:                                  # ~0 → 완전 정지
            spd = 0.0
        out = Float32MultiArray()
        out.data = [spd, float(steering), float(state), float(flag)]
        self._cmd_pub.publish(out)
        self._stop_active_pub.publish(Bool(data=bool(stop_active)))

    def _publish_stop(self, steering, immediate=True):
        self._emit_cmd(0.0, steering, DRIVING_STATE_STOP, CONTROL_FLAG_NORMAL,
                       stop_active=True, immediate=immediate)

    def _lidar_fresh(self, now):
        return (self._last_lidar_time is not None
                and now - self._last_lidar_time <= self._lidar_timeout)

    def _publish_maneuver_flags(self, now):
        """회피 가능 판정 발행 — lidar가 신선하고 장애물이 기동 가능 거리일 때만 True.
        (lidar 없이는 측방 여유를 확인할 수 없으므로 False = 정지-대기 유지.)"""
        front_d = self._gate_distance(now)
        nudge_c = self._mnv_side * self._mnv_nudge_off
        ot_c = self._mnv_side * self._mnv_ot_off
        yolo_blocks_nudge = self._yolo_in_corridor(
            self._corridor_half, nudge_c, self._mnv_nudge_range)
        yolo_blocks_opp = self._yolo_in_corridor(
            self._corridor_half, ot_c, self._mnv_ot_range)
        candidate = bool(
            self._mode != 'STOP'
            and self._lidar_fresh(now)
            and front_d is not None
            and self._mnv_min_trigger <= front_d <= self._mnv_trigger_dist
        )
        ok_base = candidate
        # 차 길이 이상 벽이면 straddle 경로(중앙선~대향) 클리어런스로 판정한다(per-scan 측면
        # 회랑 폐기 — 전방 벽과 겹쳐 영구 False이던 버그 우회). 벽은 OVERTAKE(straddle)로 처리.
        # [2026-06-23 롤백] 벽 straddle 비활성 → 항상 단순 nudge/overtake 판정으로 복귀.
        # 벽 인식 모드는 nudge를 끄고 까다로운 straddle_clear만 허용해 회피가 안 됐음("못피해").
        wall_straddle = False
        if wall_straddle:
            nudge = False
            opp = bool(ok_base and self._straddle_clear)
        else:
            # [2026-06-23 데모: 대향차로 무시] 전방 장애물이 회피 가능 거리에 있으면 좌측/대향
            # 클리어 여부와 무관하게 항상 좌측 회피(nudge) 발화 → 차로로 튀어나온 주차차도 비킴.
            # 충분히 비키도록 maneuver_nudge_offset_m를 크게(common.yaml) 둔다. 대향차 평가 안 함.
            nudge = bool(ok_base)
            opp = bool(ok_base and self._opp_clear and not yolo_blocks_opp)
        # 보행자 안전 가드: 전방 경로(YOLO 회랑)에 사람이 신선하게 잡히면 회피를 금지한다.
        # nudge/opp를 끄면 FSM이 OBSTACLE_STOP→NUDGE/OVERTAKE로 못 가고 정지를 유지(차는 사람을
        # 비켜가지 않고 멈춘다). 차량(car)은 영향 없음 — 주차차 회피 유지. range=0이면 가드 비활성.
        yolo_fresh = (self._last_det_time is not None
                      and now - self._last_det_time <= self._det_timeout)
        person_guard = (self._person_no_avoid_range > 0.0 and self._yolo_is_person
                        and yolo_fresh
                        and self._yolo_in_corridor(self._yolo_corridor_half,
                                                   max_x=self._person_no_avoid_range))
        if person_guard:
            nudge = False
            opp = False
        # 회전 중(/route/turn_active)에는 회피 기동을 금지 — 후보/측방판정을 모두 끈다.
        # FSM이 OBSTACLE_STOP→NUDGE/OVERTAKE로 못 가고, 회전 동안엔 평상 거리 게이트(정지)만
        # 남는다. 비상 버블 정지(_on_cmd)는 그대로 유지된다.
        if self._turn_active:
            candidate = False
            nudge = False
            opp = False
        # 진단(실차 디버깅): 전방에 장애물이 잡히는데 nudge가 안 뜨면 어느 게이트가 막는지
        # 2초 throttle로 남긴다. 로그 없이 "왜 안 비키나"를 추적하려고 추가 — 거동 영향 없음.
        if front_d is not None and not nudge:
            reasons = []
            if self._mode == 'STOP':
                reasons.append('mode=STOP')
            if not self._lidar_fresh(now):
                reasons.append('/lidar_obstacles 두절(lidar_fresh=False)')
            if front_d < self._mnv_min_trigger:
                reasons.append(f'너무 가까움 {front_d:.2f}m<min_trigger '
                               f'{self._mnv_min_trigger:.1f}m(정지-대기 데드존)')
            elif front_d > self._mnv_trigger_dist:
                reasons.append(f'아직 멈 {front_d:.2f}m>trigger {self._mnv_trigger_dist:.1f}m')
            if person_guard:
                reasons.append('person 가드(사람 회피금지)')
            if self._turn_active:
                reasons.append('turn_active=True(회전 중 회피금지)')
            if reasons:
                self.get_logger().warn('NUDGE 억제: ' + ', '.join(reasons),
                                       throttle_duration_sec=2.0)
        self._maneuver_candidate = candidate
        self._candidate_pub.publish(Bool(data=candidate))
        self._nudge_pub.publish(Bool(data=nudge))
        self._opp_pub.publish(Bool(data=opp))
        return candidate, nudge, opp

    def _tick_maneuver_flags(self):
        self._publish_maneuver_flags(time.monotonic())

    def _on_cmd(self, msg: Float32MultiArray):
        if len(msg.data) < 4:
            return
        now = time.monotonic()
        maneuver_candidate, nudge_possible, opp_possible = self._publish_maneuver_flags(now)

        # FSM 운영모드 STOP = MRM 집행 — 다른 어떤 판단보다 우선.
        if self._mode == 'STOP':
            self._publish_stop(msg.data[1])
            return

        # 회피 기동 중(NUDGE/OVERTAKE/RESUME): 경로가 의도적으로 장애물 옆을 지나므로
        # 회랑/단안 게이트 대신 전방 비상 버블만 본다. lidar 두절 시 보수적 정지.
        if self._behavior in ('NUDGE', 'OVERTAKE', 'RESUME'):
            if not self._lidar_fresh(now) or self._bubble_hit:
                if self._bubble_hit:
                    self.get_logger().warn('MANEUVER BUBBLE: 전방 박스 점유 → 정지(기동 중단)')
                # 비상 버블/측방 미확인 = 임박 위험 → 즉시 정지(기울기 제한 예외).
                self._publish_stop(msg.data[1], immediate=True)
            else:
                self._obstacle_stop = False
                self._emit_cmd(msg.data[0], msg.data[1], msg.data[2],
                               msg.data[3], stop_active=False)
            return

        # 인지 두절 fail-safe — 거리 게이트보다 우선. 인지 복귀 시 거리 로직이 다시 인계.
        if self._perception_timed_out(now):
            if not self._timeout_stop:
                self._timeout_stop = True
                src = 'lidar' if self._mode == 'LIDAR_ONLY' else '/detections'
                self.get_logger().warn(f'PERCEPTION TIMEOUT: {src} 두절 → STOP')
            self._publish_stop(msg.data[1])
            return
        if self._timeout_stop:
            self._timeout_stop = False
            self.get_logger().info('perception resumed → 거리 게이트로 복귀')

        # 거리 게이트 (진입 stop / 해제 release 히스테리시스, 소스 통합 최소거리).
        # near/release는 중앙값 안정화 거리(d)로 플래핑을 막고, 비상(임박)만 raw 순간거리(d_raw)
        # 를 써 단일틱이라도 임박 점이 잡히면 지연 없이 즉시 정지한다(안전).
        d_raw = self._effective_distance(now)
        d = self._gate_distance(now)
        self._dist_pub.publish(Float32(data=float(d) if d is not None else -1.0))
        near = d is not None and d <= self._stop_dist
        if not near:
            self._near_since = None
        if not self._obstacle_stop:
            if d_raw is not None and d_raw <= self._emergency_dist:
                self._obstacle_stop = True            # 임박: 즉시 정지(디바운스 우회, raw)
                self.get_logger().warn(f'OBSTACLE(임박): dist={d_raw:.2f}m → STOP')
            elif near:
                if self._near_since is None:
                    self._near_since = now
                if now - self._near_since >= self._enter_hold_s:
                    self._obstacle_stop = True         # 진입 디바운스 충족 → 정지
                    self.get_logger().warn(
                        f'OBSTACLE: dist={d:.2f}m {self._enter_hold_s:.2f}s 지속 → STOP')
        else:
            lidar_clear = d is None and self._lidar_fresh(now)
            if (d is not None and d > self._release_dist) or lidar_clear:
                self._obstacle_stop = False
                self._near_since = None
                self.get_logger().info(
                    f'OBSTACLE cleared (dist={d if d is not None else -1.0:.2f}m) → RESUME')

        if self._obstacle_stop:
            if self._mnv_preempt_stop and (nudge_possible or opp_possible):
                self._emit_cmd(msg.data[0], msg.data[1], msg.data[2],
                               msg.data[3], stop_active=True)
            else:
                self._publish_stop(msg.data[1])
        else:
            self._emit_cmd(msg.data[0], msg.data[1], msg.data[2],
                           msg.data[3], stop_active=False)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleReactionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
