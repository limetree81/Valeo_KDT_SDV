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

DRIVING_STATE_AUTONOMOUS = 2
DRIVING_STATE_STOP = 4
CONTROL_FLAG_NORMAL = 0


class ObstacleReactionNode(Node):
    def __init__(self):
        super().__init__('obstacle_reaction_node')

        self.declare_parameter('stop_distance_m', 2.0)
        # 해제 거리(히스테리시스): stop_distance_m 보다 커야 경계에서 정지/주행이 떨리지 않는다.
        self.declare_parameter('release_distance_m', 3.0)
        self.declare_parameter('confidence_threshold', 0.4)
        # 탐지 두절 fail-safe: yolo26_detector는 10Hz 하트비트(물체 없어도 cls=-1 발행).
        # 마지막 /detections 수신 후 이 시간을 넘기면 cmd_raw를 무시하고 정지.
        # 기본 0.4s = 하트비트 4주기. [확인필요] 실 카메라 프레임레이트 보고 튜닝.
        self.declare_parameter('detection_timeout_s', 0.4)
        # LiDAR 전방 회랑 반폭(m). 후륜 윤거 0.50m 기준 차폭 절반 + 여유. [확인필요] 실차 튜닝.
        self.declare_parameter('corridor_half_width_m', 0.45)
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
        # 회피 가능 시 stop 명령으로 먼저 덮지 않고 FSM이 NUDGE/OVERTAKE로 전이할 수
        # 있게 한다. /obstacle_stop_active는 트리거로 계속 True를 발행한다.
        self.declare_parameter('maneuver_preempt_stop', True)
        # 회피 가능 판정은 cmd_raw 유무와 독립적으로 유지한다. 경로/제어가 잠시 멈춰도
        # FSM 입력이 timeout으로 사라지지 않게 cmd 주기와 같은 20Hz 기본값을 둔다.
        self.declare_parameter('maneuver_flag_period_s', 0.05)

        self._stop_dist = self.get_parameter('stop_distance_m').value
        self._release_dist = self.get_parameter('release_distance_m').value
        self._conf_thresh = self.get_parameter('confidence_threshold').value
        self._det_timeout = self.get_parameter('detection_timeout_s').value
        self._corridor_half = self.get_parameter('corridor_half_width_m').value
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
        self._mnv_preempt_stop = bool(self.get_parameter('maneuver_preempt_stop').value)
        self._mnv_flag_period = float(self.get_parameter('maneuver_flag_period_s').value)
        # 급정거 완화: 정지 시 감속 기울기 제한(m/s²). 0=비활성(즉시 정지).
        #   E-stop/비상버블은 예외(즉시). [확인필요] 실차 정지 품질 보고 튜닝.
        self.declare_parameter('decel_limit_mps2', 1.0)
        self._decel_limit = float(self.get_parameter('decel_limit_mps2').value)
        # 저속 버즈존 스냅(mm/s): 정지 감속 램프가 이 속도 아래로 내려가면 즉시 0.
        #   저속에서 모터가 잉잉대며 찔끔거리는(데드밴드) 크롤 방지. 고속 감속은 부드럽게.
        self.declare_parameter('stop_snap_speed_mmps', 150.0)
        self._stop_snap = float(self.get_parameter('stop_snap_speed_mmps').value)
        if self._release_dist < self._stop_dist:
            self.get_logger().warn(
                f'release_distance_m({self._release_dist}) < stop_distance_m({self._stop_dist}) '
                '→ release를 stop 값으로 올림(히스테리시스 무효화 방지)')
            self._release_dist = self._stop_dist

        self._obstacle_stop = False
        self._last_out_speed = 0.0   # 마지막 송출 속도(감속 기울기 제한 추적용)
        self._last_out_time = None
        # 탐지 두절 상태. _last_det_time은 첫 /detections 수신 후부터 기록 —
        # 한 번도 수신 전에는 두절 정지를 걸지 않는다(인지 없는 SIL 런치가 굳는 것 방지).
        self._last_det_time = None
        self._timeout_stop = False
        self._yolo_dist = None      # 유효 탐지 거리(m), 없으면 None
        self._yolo_angle_deg = 0.0  # YOLO 수평각(deg), 중앙=0, 좌/우 부호는 detector 기준
        # LiDAR 회랑 거리도 동일 원칙: 첫 수신 전에는 두절 정지를 걸지 않는다.
        self._last_lidar_time = None
        self._lidar_dist = None     # 회랑 내 최근접(m), 회랑이 비면 None
        self._mode = None           # /current_mode 미수신이면 None(NORMAL 취급)
        self._behavior = None       # /behavior_state 미수신이면 None(LANE_FOLLOW 취급)
        self._nudge_clear = False   # 회피측 nudge 회랑이 빈 상태 (lidar 기준)
        self._opp_clear = False     # 회피측 overtake(반대차로) 회랑이 빈 상태
        self._bubble_hit = False    # 전방 비상 버블에 점 존재
        self._maneuver_candidate = False

        self.create_subscription(
            Float32MultiArray, '/path_tracker/cmd_raw', self._on_cmd, 10)
        self.create_subscription(
            Float32MultiArray, '/detections', self._on_detection, 10)
        self.create_subscription(
            PointCloud2, '/lidar_obstacles', self._on_lidar, 10)
        self.create_subscription(String, '/current_mode', self._on_mode, 10)
        self.create_subscription(String, '/behavior_state', self._on_behavior, 10)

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

    def _on_lidar(self, msg: PointCloud2):
        """단일 패스: 중앙 회랑 최근접 + 회피측 회랑(점유 여부) + 비상 버블."""
        self._last_lidar_time = time.monotonic()
        best = None
        nudge_clear = True
        opp_clear = True
        bubble_hit = False
        nudge_c = self._mnv_side * self._mnv_nudge_off
        ot_c = self._mnv_side * self._mnv_ot_off
        for p in point_cloud2.read_points(msg, field_names=('x', 'y'), skip_nans=True):
            x, y = float(p[0]), float(p[1])
            if x <= 0.0:
                continue
            if abs(y) <= self._corridor_half:
                d = math.hypot(x, y)
                if best is None or d < best:
                    best = d
            if x <= self._mnv_nudge_range and abs(y - nudge_c) <= self._corridor_half:
                nudge_clear = False
            if x <= self._mnv_ot_range and abs(y - ot_c) <= self._corridor_half:
                opp_clear = False
            if x <= self._mnv_bubble_long and abs(y) <= self._mnv_bubble_half:
                bubble_hit = True
        self._lidar_dist = best
        self._nudge_clear = nudge_clear
        self._opp_clear = opp_clear
        self._bubble_hit = bubble_hit

    def _on_mode(self, msg: String):
        if msg.data == 'STOP' and self._mode != 'STOP':
            self.get_logger().warn('FSM mode STOP → 게이트 강제 정지(MRM)')
        self._mode = msg.data

    def _on_behavior(self, msg: String):
        self._behavior = msg.data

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
                    and self._yolo_in_corridor(self._corridor_half)):
                dists.append(self._yolo_dist)
        return min(dists) if dists else None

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
        front_d = self._effective_distance(now)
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
        nudge = bool(ok_base and self._nudge_clear and not yolo_blocks_nudge)
        opp = bool(ok_base and self._opp_clear and not yolo_blocks_opp)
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

        # 거리 게이트 (진입 stop / 해제 release 히스테리시스, 소스 통합 최소거리)
        d = self._effective_distance(now)
        self._dist_pub.publish(Float32(data=float(d) if d is not None else -1.0))
        if not self._obstacle_stop:
            if d is not None and d <= self._stop_dist:
                self._obstacle_stop = True
                self.get_logger().warn(f'OBSTACLE: dist={d:.2f}m → STOP')
        else:
            lidar_clear = d is None and self._lidar_fresh(now)
            if (d is not None and d > self._release_dist) or lidar_clear:
                self._obstacle_stop = False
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
