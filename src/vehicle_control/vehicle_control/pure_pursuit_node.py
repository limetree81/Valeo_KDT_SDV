# WIP / stub - SIL only, not hardware-verified, pending review
"""pure_pursuit_node: Pure Pursuit path tracker -> STM32 control command.

Subscribes /reference_path (nav_msgs/Path from hd_path_node) and an ego pose
(PoseStamped; /ego_pose is the rear-axle base_link after GPS lever-arm correction),
runs Pure Pursuit, and publishes the control command on
/path_tracker/cmd_raw as std_msgs/Float32MultiArray. obstacle_reaction_node
(valeo_can_bridge) gates it to /path_tracker/cmd, which can_bridge_node /
sil_vehicle_sim consume. The command layout/units were
read from valeo_can_bridge/can_bridge_node.py (the 0x010 transmitter), NOT
invented:

  data = [speed_mmps, steering_deg, driving_state, control_flag]
    [0] target speed   in mm/s     (can_bridge rounds to int16 Target_Speed_mmps)
    [1] steering command in DEGREES (vehicle/CAN convention: negative = left,
        positive = right; can_bridge multiplies by 100 -> 0.01 deg)
    [2] Driving_State_Cmd  (DBC VAL_: 0 Idle, 2 Autonomous, 4 Stop, ...)
    [3] Control_Flag       (DBC VAL_: 0 Normal, 1 Encoder_Reset, 255 E_Stop)

Also publishes cross-track error on /path_error (Float32, metres; the source
for 0x102 Path_Error in mm). Acts only when an ego pose actually arrives
(SIL: sil_vehicle_sim, 실차: odom_to_ego_node). Longitudinal = goal-approach
linear decel ramp. Lateral = Pure Pursuit, plus an optional Stanley-style heading
term (heading_gain) and an optional camera lane-follow that shifts the look-ahead
target onto the lane centre via lane_dev (replaces the removed ego-snap and the
steering P-trim). Geometry is in pure_pursuit.py and is unit-tested without ROS.
"""

import bisect
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue

from vehicle_control import pure_pursuit as pp

# Driving_State_Cmd values from valeo_project_can.dbc (VAL_ 16 Driving_State_Cmd).
DRIVING_STATE_AUTONOMOUS = 2
DRIVING_STATE_STOP = 4
# Control_Flag value from the DBC (VAL_ 16 Control_Flag): Normal.
CONTROL_FLAG_NORMAL = 0


def yaw_from_quat(q):
    """Planar yaw (rad) from a geometry_msgs quaternion."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def command_steer_deg(delta_rad):
    """Convert internal bicycle steering (+left) to vehicle command (-left)."""
    return -math.degrees(delta_rad)


def wrap_pi(a):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def heading_error(path_tangent_rad, ego_yaw_rad):
    """Stanley-style heading error = (path tangent - ego heading), wrapped.

    Positive when the path heads to the LEFT of the current heading (CCW), which
    is the same direction as positive internal steering (+left). So adding
    ``gain * heading_error`` to the internal delta turns the vehicle toward the
    path heading. Sign is unit-tested (test_pure_pursuit).
    """
    return wrap_pi(path_tangent_rad - ego_yaw_rad)


def lateral_lane_offset(lane_dev, lane_dev_sign, prev_offset, alpha, max_m):
    """Low-passed lateral shift (m, path LEFT-normal +) for the look-ahead target.

    ``lane_pos_left = lane_dev_sign * lane_dev`` is the vehicle's lateral position
    relative to the camera lane centre in the left-positive convention (field-
    confirmed on this hardware: a RIGHT drift reads lane_dev<0, and lane_dev_sign
    +1 -> lane_pos_left<0 = vehicle is right of centre). We shift the target by the
    OPPOSITE amount (``-lane_pos_left``) so a right-drifting vehicle aims left and
    Pure Pursuit steers left back to centre (negative feedback). Clamped to
    ``max_m`` and first-order low-passed with ``alpha`` toward that target. Pure
    function so the sign is unit-tested without a camera (none in SIL).
    """
    lane_pos_left = lane_dev_sign * lane_dev
    target = max(-max_m, min(max_m, -lane_pos_left))
    return prev_offset + alpha * (target - prev_offset)


def project_ego_cached(path, arclen, ex, ey):
    """Nearest projection using a precomputed cumulative arclen list."""
    if not path:
        raise ValueError("empty path")
    if len(path) == 1:
        return {"point": tuple(path[0]), "seg": 0, "t": 0.0, "arclen": 0.0,
                "dist": math.hypot(path[0][0] - ex, path[0][1] - ey),
                "cross_track": 0.0}
    best = None
    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        if seg2 == 0.0:
            t = 0.0
        else:
            t = ((ex - ax) * dx + (ey - ay) * dy) / seg2
            t = max(0.0, min(1.0, t))
        cx, cy = ax + t * dx, ay + t * dy
        d = math.hypot(ex - cx, ey - cy)
        if best is None or d < best["dist"]:
            seglen = math.sqrt(seg2)
            if seglen > 0.0:
                tx, ty = dx / seglen, dy / seglen
            else:
                tx, ty = 1.0, 0.0
            cross = tx * (ey - cy) - ty * (ex - cx)
            best = {"point": (cx, cy), "seg": i, "t": t,
                    "arclen": arclen[i] + t * seglen,
                    "dist": d, "cross_track": cross}
    return best


def point_at_arclen_cached(path, arclen, station):
    """Polyline point at station using precomputed cumulative arclen."""
    if len(path) == 1:
        return tuple(path[0])
    if station <= 0.0:
        return tuple(path[0])
    if station >= arclen[-1]:
        return tuple(path[-1])
    i = max(0, bisect.bisect_right(arclen, station) - 1)
    i = min(i, len(path) - 2)
    seg = arclen[i + 1] - arclen[i]
    t = 0.0 if seg == 0.0 else (station - arclen[i]) / seg
    ax, ay = path[i]
    bx, by = path[i + 1]
    return (ax + t * (bx - ax), ay + t * (by - ay))


def target_in_body(ex, ey, eyaw, target):
    dx = target[0] - ex
    dy = target[1] - ey
    local_x = math.cos(eyaw) * dx + math.sin(eyaw) * dy
    local_y = -math.sin(eyaw) * dx + math.cos(eyaw) * dy
    return local_x, local_y, math.hypot(dx, dy)


def _first_bend_station(path, arclen, s0, s1, turn_rad):
    """s0~s1 구간에서 경로 접선이 s0 접선 대비 turn_rad 넘게 꺾이는 첫 arclen. 없으면 None.
    [2026-06-23] 코너컷 방지용: 급커브 전엔 lookahead가 코너 너머를 미리 조준하지 않게 한다."""
    n = len(path)
    if n < 3:
        return None

    def seg_head(i):
        return math.atan2(path[i + 1][1] - path[i][1], path[i + 1][0] - path[i][0])

    i0 = 0
    for i in range(n - 1):
        if arclen[i + 1] > s0:
            i0 = i
            break
    h0 = seg_head(i0)
    for i in range(i0, n - 1):
        if arclen[i] > s1:
            break
        dh = abs(((seg_head(i) - h0 + math.pi) % (2.0 * math.pi)) - math.pi)
        if dh > turn_rad:
            return max(s0, arclen[i])
    return None


def select_forward_target(path, arclen, start_station, ld, ex, ey, eyaw,
                          corner_turn_deg=None, corner_min_ahead_m=0.5):
    """Pick a lookahead point that is in front of the vehicle when possible.

    corner_turn_deg(설정 시): proj~proj+ld 안에 그보다 급한 커브가 있으면 타깃 station을 그
    코너로 당겨(단 proj+corner_min_ahead_m 하한) 코너 너머 조준을 막는다 → 코너에 도달해서야
    회전 조향 시작(코너컷·조기회전 완화). 기본 None이면 기존 동작 그대로(직선 Ld=0.8 유지)."""
    total = arclen[-1]
    station = min(total, start_station + ld)
    if corner_turn_deg is not None:
        sb = _first_bend_station(path, arclen, start_station, station,
                                 math.radians(corner_turn_deg))
        if sb is not None:
            station = min(total, max(sb, start_station + corner_min_ahead_m))
    target = point_at_arclen_cached(path, arclen, station)
    local_x, local_y, dist = target_in_body(ex, ey, eyaw, target)
    if local_x > 0.05 or station >= total:
        return target, station, local_x, local_y, dist, False

    step = max(0.1, min(0.25, ld * 0.25))
    scan = station + step
    best = (target, station, local_x, local_y, dist)
    while scan <= total + 1e-9:
        candidate_station = min(scan, total)
        candidate = point_at_arclen_cached(path, arclen, candidate_station)
        cx, cy, cd = target_in_body(ex, ey, eyaw, candidate)
        if cx > 0.05:
            return candidate, candidate_station, cx, cy, cd, True
        if cx > best[2]:
            best = (candidate, candidate_station, cx, cy, cd)
        if candidate_station >= total:
            break
        scan += step
    return best[0], best[1], best[2], best[3], best[4], False


class PurePursuitNode(Node):
    def __init__(self):
        super().__init__("pure_pursuit_node")

        # --- look-ahead (speed-proportional) ---
        # Affine fit Ld = 0.54*v - 0.05 from docs/modules/ros2-nav-slam.md anchors
        # (3 km/h -> 0.4 m, 5 km/h -> 0.7 m).
        self.declare_parameter("lookahead_gain", 0.54)     # s (m per m/s), from doc fit
        self.declare_parameter("lookahead_offset", -0.05)  # m, from doc fit
        # Floor/cap: the doc anchor 0.4 m predates the measured steering limit
        # (max_steer 11 deg -> min turn radius L/tan(11°) = 3.1 m). At Ld=0.4 the
        # clamped controller limit-cycles (SIL 2026-06-10: cruise CTE 0.187 m);
        # Ld floor 0.8 damps it (0.021 m). 3~5 km/h에선 사실상 Ld=0.8 상수.
        # 정본: common.yaml pp_lookahead_min_m/pp_lookahead_max_m (동기 유지).
        self.declare_parameter("lookahead_min", 0.8)       # m, SIL-tuned for 11 deg
        self.declare_parameter("lookahead_max", 1.2)       # m
        # [2026-06-23] 코너컷 방지: lookahead 안에 이보다 급한 커브가 있으면 타깃을 코너로 당겨
        # 코너 너머 조준을 막는다(0=비활성). 직선 Ld(0.8)은 그대로 — 코너에서만 더 늦게 꺾음.
        self.declare_parameter("pp_corner_clamp_turn_deg", 0.0)
        self.declare_parameter("pp_corner_clamp_min_ahead_m", 0.5)

        # --- speed: operating range is 3~5 km/h (docs/00_project-overview.md).
        # Default to the conservative low end, 3 km/h = 0.833 m/s.
        self.declare_parameter("target_speed_mps", 0.833)

        # --- bicycle model geometry ---
        # [실측] 정본은 ~/ros2_ws/config/common.yaml (wheelbase_m 0.61) — 기본값을
        # 그와 동기 유지한다(CLAUDE.md: 노드 기본값·런치는 common.yaml과 동기).
        self.declare_parameter("wheelbase_m", 0.61)
        # [실측] 등가 조향각 한계 11 deg (common.yaml max_steer_deg와 동기).
        self.declare_parameter("max_steer_deg", 11.0)
        # Optional asymmetric limits. Internal bicycle steering convention is
        # left positive / right negative; CAN command sign is converted later.
        self.declare_parameter("max_steer_left_deg", 11.0)
        self.declare_parameter("max_steer_right_deg", 11.0)

        # --- goal stop / approach ---
        # No doc value for the stop radius -> param. 0.3 m is a low-speed stop
        # tolerance (the path end is already the goal projection from hd_path_node).
        self.declare_parameter("goal_radius", 0.3)
        # Goal-approach linear decel ramp (docs 수치 없음 -> param, [확인필요] 실차 튜닝).
        # slow_radius 안에서 잔여거리에 비례해 감속, min_speed 밑으로는 내리지 않는다
        # (저속 액추에이터 데드밴드 미측정 — 정지는 at_goal 컷이 담당).
        self.declare_parameter("slow_radius_m", 2.0)
        self.declare_parameter("min_speed_mps", 0.2)

        # --- PID residual correction on cross-track error (report: "PID는 잔차
        # 보정에만") --- 부호: cte는 왼쪽 +, 조향은 좌회전 + -> 잔차 트림은 -cte 방향.
        # 무잡음 SIL에선 정상상태 잔차가 없어 이득 효과를 검증할 수 없다 -> 기본 0
        # (= 순수 Pure Pursuit, 기존 검증 동작 유지). 실차 튜닝 항목 [확인필요].
        self.declare_parameter("cte_kp", 0.0)   # rad per m
        self.declare_parameter("cte_ki", 0.0)   # rad per (m*s)
        self.declare_parameter("cte_kd", 0.0)   # rad per (m/s)
        self.declare_parameter("cte_i_limit", 0.05)  # |ki*integral| clamp (rad)

        # --- avoidance maneuver executor (NUDGE/OVERTAKE, behavior FSM 연동) ---
        # /behavior_state가 NUDGE/OVERTAKE가 되면 기준 경로에 측방 오프셋 프로파일을
        # 입혀 활성 경로로 교체하고(/maneuver/status: IDLE/PASS/RETURN/DONE 발행),
        # 통과 후 복귀한다. 판정(nudge_possible 등)은 게이트 소유 — 여기는 실행만.
        # 인터페이스: ~/team-guide/docs/decisions/2026-06-10_fsm-control-interface.md
        # [확인필요] 오프셋·램프는 SIL 튜닝값 — 실차(조향한계 11°, 정지거리 2m) 검증 전.
        self.declare_parameter("maneuver_side", "left")        # 회피 방향(코스 협의)
        self.declare_parameter("maneuver_nudge_offset_m", 0.6)
        self.declare_parameter("maneuver_overtake_offset_m", 1.0)
        self.declare_parameter("maneuver_ramp_m", 2.5)         # 코사인 램프 길이
        self.declare_parameter("maneuver_clear_after_m", 1.0)  # 장애물 지나 유지 거리
        # 연속 주차차 벽(/maneuver/wall_span)이 있으면 벽 끝까지 straddle 유지(weaving 방지).
        self.declare_parameter("maneuver_straddle_offset_m", 0.9)  # 중앙선 straddle 오프셋
        self.declare_parameter("maneuver_straddle_clear_m", 0.5)   # 벽 침범(y_max) 위 추가 여유
        self.declare_parameter("maneuver_wall_min_len_m", 1.0)     # 이 길이↑ 벽만 straddle(단일박스 제외)
        # 기동 시작용 장애물 거리 latch 유효시간(s). 장애물이 좁은 회랑에서 잠깐
        # 빠져 obstacle_distance가 -1이 돼도, 이 시간 안의 최근 양수 거리로 기동을
        # 시작한다 — 짧게 깜빡이는 NUDGE에도 실행기가 커밋해 복귀 램프를 돌린다.
        self.declare_parameter("maneuver_obstacle_latch_s", 1.0)
        # 기동 중에만 적용하는 lookahead 하한(m). 짧은 Ld는 측위 잔차(작은 CTE)를 큰
        # 곡률로 증폭해 조향이 좌한계로 포화(bag150935: NUDGE 중 -30° 포화). 기동 경로는
        # 코사인 램프로 완만해 긴 Ld의 '코너 조기조준' 부작용이 없으므로 기동 한정으로 키운다.
        # 평상 주행 Ld는 불변. 단 전방 잔여경로가 충분할 때만 적용(아래 _tick 가드) —
        # 짧은 경로서 긴 Ld가 타깃을 경로끝/뒤로 보내 후방가드 풀락(시작 우회전)을 막는다.
        self.declare_parameter("maneuver_lookahead_min_m", 2.0)

        # --- rate: report output is /cmd_vel at 20 Hz (docs/project-report.md). ---
        self.declare_parameter("control_rate_hz", 20.0)

        # --- topics ---
        # ego pose publisher does not exist yet -> node idles until it arrives.
        self.declare_parameter("ego_pose_topic", "/ego_pose")

        # --- heading-error term (Stanley류, item 7) ---
        # 내부조향에 heading_gain·(경로접선 − 현재헤딩)을 더해 차를 경로 방향에 정렬시킨다.
        # 차선이 끊겨도(횡보정 쉬는 동안) 경로 정렬을 유지한다. 기본 0.0 = 기존 검증된 순수
        # PP 동작 불변. 부호는 단위테스트(test_pure_pursuit)로 잠금, 실차 전 SIL 확인.
        self.declare_parameter("heading_gain", 0.0)   # rad per rad (dimensionless)

        # --- lateral lane-follow (item 2; ego-snap·조향 P트림을 대체) ---
        # lane_fusion_node가 /lane/center_deviation(metres, signed)을 발행한다(실차 수신 확인
        # 2026-06-17). lane_dev로 lookahead 타깃을 경로 좌법선 방향으로 횡시프트해 차로중심을
        # 추종한다(측위를 옮기지 않음). 부호 lane_dev_sign은 실차확정값(common.yaml). 차선
        # stale이면 보정 0으로 감쇠하고 heading항+PP로 정렬 유지(item 8).
        self.declare_parameter("lane_follow_enable", False)   # ★기본 OFF(설정이 켠다)
        self.declare_parameter("lane_center_deviation_topic", "/lane/center_deviation")
        self.declare_parameter("lane_dev_sign", 1.0)          # raw lane_dev → 좌+ 위치(실차확정)
        self.declare_parameter("lane_offset_max_m", 1.0)      # 횡시프트 클램프(m)
        self.declare_parameter("lane_offset_alpha", 0.2)      # 횡시프트 저역통과(0~1)
        self.declare_parameter("lane_gap_warn_s", 1.5)        # 차선 끊김 경고 임계(s)
        self.declare_parameter("lane_dev_timeout_s", 0.5)

        self.lookahead_gain = float(self.get_parameter("lookahead_gain").value)
        self.lookahead_offset = float(self.get_parameter("lookahead_offset").value)
        self.lookahead_min = float(self.get_parameter("lookahead_min").value)
        self.lookahead_max = float(self.get_parameter("lookahead_max").value)
        _cc = float(self.get_parameter("pp_corner_clamp_turn_deg").value)
        self.corner_clamp_turn_deg = _cc if _cc > 0.0 else None
        self.corner_clamp_min_ahead_m = float(
            self.get_parameter("pp_corner_clamp_min_ahead_m").value)
        self.target_speed_mps = float(self.get_parameter("target_speed_mps").value)
        self.wheelbase_m = float(self.get_parameter("wheelbase_m").value)
        self.max_steer_rad = math.radians(float(self.get_parameter("max_steer_deg").value))
        self.max_steer_left_rad = math.radians(
            float(self.get_parameter("max_steer_left_deg").value)
        )
        self.max_steer_right_rad = math.radians(
            float(self.get_parameter("max_steer_right_deg").value)
        )
        self.goal_radius = float(self.get_parameter("goal_radius").value)
        self.slow_radius_m = float(self.get_parameter("slow_radius_m").value)
        self.min_speed_mps = float(self.get_parameter("min_speed_mps").value)
        self.cte_kp = float(self.get_parameter("cte_kp").value)
        self.cte_ki = float(self.get_parameter("cte_ki").value)
        self.cte_kd = float(self.get_parameter("cte_kd").value)
        self.cte_i_limit = float(self.get_parameter("cte_i_limit").value)
        self.control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.ego_pose_topic = self.get_parameter("ego_pose_topic").value
        self.heading_gain = float(self.get_parameter("heading_gain").value)
        self.lane_follow_enable = bool(self.get_parameter("lane_follow_enable").value)
        self.lane_dev_sign = float(self.get_parameter("lane_dev_sign").value)
        self.lane_offset_max_m = float(self.get_parameter("lane_offset_max_m").value)
        self.lane_offset_alpha = float(self.get_parameter("lane_offset_alpha").value)
        self.lane_gap_warn_s = float(self.get_parameter("lane_gap_warn_s").value)
        self.lane_dev_timeout_s = float(self.get_parameter("lane_dev_timeout_s").value)
        self.maneuver_side = str(self.get_parameter("maneuver_side").value)
        self.maneuver_nudge_offset_m = float(self.get_parameter("maneuver_nudge_offset_m").value)
        self.maneuver_overtake_offset_m = float(self.get_parameter("maneuver_overtake_offset_m").value)
        self.maneuver_ramp_m = float(self.get_parameter("maneuver_ramp_m").value)
        self.maneuver_clear_after_m = float(self.get_parameter("maneuver_clear_after_m").value)
        self.maneuver_straddle_offset_m = float(
            self.get_parameter("maneuver_straddle_offset_m").value)
        self.maneuver_straddle_clear_m = float(
            self.get_parameter("maneuver_straddle_clear_m").value)
        self.maneuver_wall_min_len_m = float(
            self.get_parameter("maneuver_wall_min_len_m").value)
        self.maneuver_obstacle_latch_s = float(
            self.get_parameter("maneuver_obstacle_latch_s").value)
        self.maneuver_lookahead_min_m = float(
            self.get_parameter("maneuver_lookahead_min_m").value)

        # --- runtime state ---
        self.path = None     # ACTIVE path (기동 중엔 오프셋 경로), list of (x, y)
        self._path_s = None  # ACTIVE path cumulative arclen cache
        self._base_path = None  # /reference_path 원본 (기동 복귀 기준)
        self._base_path_s = None
        self._pending_base_path = None  # 기동 중 들어온 moving-window /reference_path
        self._pending_base_path_s = None
        self.ego = None      # (x, y, yaw)
        self.goal = None     # (x, y), explicit /goal_pose if provided
        self._goal_cancelled = False  # /goal_cancel latch: command STOP until a new goal
        self.lane_dev = None  # metres, signed (only if lane-follow enabled)
        self._last_lane_time = None
        self._lane_offset = 0.0   # low-passed lateral target shift (m, path left-normal +)
        self._last_gap_warn = None  # throttle for the prolonged lane-gap warning
        self._cte_integral = 0.0  # m*s (PID residual)
        self._cte_prev = None     # m, for the derivative term
        self._behavior = None       # /behavior_state 최신값
        self._obstacle_dist = None  # /obstacle_distance 최신값(m, -1=없음)
        self._obstacle_dist_win = []  # 최근 양수 거리 (t_s, dist) 창 — 기동 시작거리 중앙값용
        self._wall = None           # (d_first,d_last,y_max) 연속 주차차 벽 또는 None
        self._mnv = None            # 활성 기동 {kind, hold_end, end} or None
        self._mnv_phase = "IDLE"    # IDLE | PASS | RETURN | DONE

        # --- pub/sub ---
        self.cmd_pub = self.create_publisher(Float32MultiArray, "/path_tracker/cmd_raw", 10)
        self.error_pub = self.create_publisher(Float32, "/path_error", 10)
        self.status_pub = self.create_publisher(String, "/maneuver/status", 10)
        self.debug_pub = self.create_publisher(DiagnosticStatus, "/pure_pursuit/debug", 10)
        self.create_subscription(Path, "/reference_path", self._on_path, 10)
        self.create_subscription(PoseStamped, self.ego_pose_topic, self._on_ego, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal, 10)
        self.create_subscription(Bool, "/goal_cancel", self._on_goal_cancel, 10)
        self.create_subscription(String, "/behavior_state", self._on_behavior, 10)
        self.create_subscription(Float32, "/obstacle_distance", self._on_obstacle_distance, 10)
        self.create_subscription(
            Float32MultiArray, "/maneuver/wall_span", self._on_wall_span, 10)
        if self.lane_follow_enable:
            topic = self.get_parameter("lane_center_deviation_topic").value
            self.create_subscription(Float32, topic, self._on_lane, 10)
            self.get_logger().info("lane-follow ON (target shift), subscribing %s" % topic)

        period = 1.0 / self.control_rate_hz if self.control_rate_hz > 0 else 0.05
        self.create_timer(period, self._tick)
        self.get_logger().info(
            "pure_pursuit_node up: wheelbase=%.3f m, max_steer(L/R)=%.1f/%.1f deg, "
            "target_speed=%.3f m/s, slow_radius=%.1f m, ego_topic=%s"
            % (self.wheelbase_m, math.degrees(self.max_steer_left_rad),
               math.degrees(self.max_steer_right_rad), self.target_speed_mps,
               self.slow_radius_m, self.ego_pose_topic)
        )

    # ----- callbacks -----
    def _on_path(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if pts == self._base_path:
            return  # hd_path 주기 재발행(동일 경로) — 활성(기동 포함) 경로 유지
        if self._maneuver_path_locked():
            self._pending_base_path = pts
            self._pending_base_path_s = pp.cumulative_arclen(pts)
            return
        self._accept_base_path(pts, reset_maneuver=True)

    def _accept_base_path(self, pts, reset_maneuver):
        self._base_path = pts
        self._base_path_s = pp.cumulative_arclen(pts)
        if reset_maneuver:
            self._maneuver_reset()
        self._set_active_path(pts)
        self._cte_integral = 0.0  # 새 경로 = 새 잔차 기준 (적분 이월 방지)
        self._cte_prev = None

    def _maneuver_path_locked(self):
        return (
            self._mnv is not None
            or self._mnv_phase in ("PASS", "RETURN")
            or self._behavior in ("NUDGE", "OVERTAKE", "RESUME")
        )

    def _consume_pending_path(self):
        if self._pending_base_path is None:
            return
        pts = self._pending_base_path
        self._pending_base_path = None
        self._pending_base_path_s = None
        self._accept_base_path(pts, reset_maneuver=False)

    def _on_ego(self, msg):
        yaw = yaw_from_quat(msg.pose.orientation)
        self.ego = (msg.pose.position.x, msg.pose.position.y, yaw)

    def _on_goal(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self._goal_cancelled = False  # new valid goal re-arms tracking

    def _on_goal_cancel(self, msg):
        # UI "Clear Goal" (ui_command_node, 0x201 Goal_Valid_Flag=0). Latch a STOP
        # and drop the active goal/path so a stale /reference_path can't keep us
        # rolling; cleared when a new /goal_pose arrives. Extends the existing
        # goal_reached -> STOP longitudinal behaviour (not a safety-gate stop).
        if not bool(msg.data):
            return
        self._goal_cancelled = True
        self.goal = None
        self._maneuver_reset()
        self._set_active_path(None)
        self._base_path = None  # so a re-published path re-arms after a new goal
        self._base_path_s = None
        self._pending_base_path = None
        self._pending_base_path_s = None
        self.get_logger().info("goal cancelled -> STOP until a new /goal_pose")

    def _on_lane(self, msg):
        self.lane_dev = float(msg.data)
        self._last_lane_time = self.get_clock().now()

    def _on_behavior(self, msg):
        self._behavior = msg.data

    def _on_obstacle_distance(self, msg):
        self._obstacle_dist = float(msg.data)
        if self._obstacle_dist > 0.0:
            now_s = self.get_clock().now().nanoseconds * 1e-9
            self._obstacle_dist_win.append((now_s, self._obstacle_dist))
            self._obstacle_dist_win = [
                (t, d) for (t, d) in self._obstacle_dist_win
                if now_s - t <= self.maneuver_obstacle_latch_s]

    def _on_wall_span(self, msg):
        """연속 주차차 벽 [valid,d_first,d_last,y_max,n]. valid=0이면 None."""
        # [2026-06-23] 벽(우측 차 run)은 hold 연장 용도로만 사용(오프셋은 단순 nudge 유지). 다중 차
        # weaving 방지: _update_maneuver가 wall d_last까지 hold_end를 밀어 차 사이 복귀를 막는다.
        d = msg.data
        if len(d) >= 5 and d[0] >= 0.5:
            self._wall = (float(d[1]), float(d[2]), float(d[3]))
        else:
            self._wall = None

    # ----- avoidance maneuver executor -----
    def _maneuver_reset(self):
        self._mnv = None
        self._mnv_phase = "IDLE"

    def _set_active_path(self, path):
        self.path = path
        self._path_s = pp.cumulative_arclen(path) if path is not None else None

    def _maneuver_start_distance(self):
        """기동 시작에 쓸 전방 장애물 거리 = latch_s 창 내 양수 거리들의 중앙값.

        순간값을 그대로 쓰면 바닥/저점 반사 한두 틱(거리 0.x m)에 span(hold_end·ramp_out)이
        쪼그라들어 실제 차 전에 복귀→충돌하므로, 중앙값으로 단일틱 튐을 흡수한다. 좁은
        회랑서 잠깐 빠져 -1이 떠도 창의 최근 양수로 커밋한다(pp.robust_obstacle_distance)."""
        now_s = self.get_clock().now().nanoseconds * 1e-9
        return pp.robust_obstacle_distance(
            self._obstacle_dist_win, now_s, self.maneuver_obstacle_latch_s)

    def _maneuver_start(self, kind, obstacle_dist):
        """기준 경로에 측방 오프셋 프로파일을 입혀 활성 경로로 교체."""
        ex, ey, _ = self.ego
        proj = project_ego_cached(self._base_path, self._base_path_s, ex, ey)
        s0 = proj["arclen"]
        # 오프셋·램프·hold_end 계산(순수). 벽 있으면 마지막 차(d_last)까지 straddle 유지 →
        # 차 사이 복귀(weaving) 방지. 진입 램프는 가용 도움닫기에 맞춰 줄여 짧은 램프는
        # 추종기를 조기 포화시켜 풀랙 선회로 동작한다. 복귀 램프는 파라미터 길이 그대로.
        side_sign = -1.0 if self.maneuver_side == "right" else 1.0
        d, ramp_out, hold_end = pp.maneuver_span(
            s0, self._wall, obstacle_dist, kind,
            self.maneuver_nudge_offset_m, self.maneuver_overtake_offset_m,
            self.maneuver_straddle_offset_m, self.maneuver_straddle_clear_m,
            self.maneuver_ramp_m, self.maneuver_clear_after_m, side_sign,
            self.maneuver_wall_min_len_m)
        ramp_in = self.maneuver_ramp_m
        self._set_active_path(pp.offset_path(
            self._base_path,
            lambda s: pp.maneuver_offset_profile(s, s0, ramp_out, hold_end,
                                                 ramp_in, d)))
        self._mnv = {"kind": kind, "hold_end": hold_end, "end": hold_end + ramp_in}
        self._mnv_phase = "PASS"
        self._cte_integral = 0.0
        self._cte_prev = None
        src = ("WALL[%.1f~%.1f]" % (self._wall[0], self._wall[1])
               if self._wall is not None else "obs@+%.2f" % (obstacle_dist or 0.0))
        self.get_logger().warn(
            f"MANEUVER {kind} start: offset={d:+.2f}m s0={s0:.2f} "
            f"{src} hold_end={hold_end:.2f}")

    def _update_maneuver(self):
        """행동 FSM 상태에 따라 기동 시작/진행/복귀. self._mnv_phase 갱신."""
        beh = self._behavior
        if self._mnv is None:
            start_dist = self._maneuver_start_distance()
            if (beh in ("NUDGE", "OVERTAKE") and self._base_path
                    and start_dist is not None and start_dist > 0.0):
                self._maneuver_start(beh, start_dist)
            return
        # 활성 기동: 원본 경로 기준 진행도로 위상 판단
        ex, ey, _ = self.ego
        s = project_ego_cached(self._base_path, self._base_path_s, ex, ey)["arclen"]
        # [2026-06-23] 긴 벽(연속 주차차) 한 번에 straddle: 기동 중 전방에 차 run(wall)이 계속
        # 보이면 hold_end를 그 끝(현재 arclen + d_last + clear)까지 계속 밀어 벽 중간 복귀를 막는다.
        # 벽이 끝나면(전방 wall 사라짐) 연장이 멈추고 1회 복귀. 벽 중간 재회피로 차로 이탈/위치상실 방지.
        wall_present = (self._wall is not None
                        and (self._wall[1] - self._wall[0]) >= self.maneuver_wall_min_len_m)
        if wall_present:
            ext = s + self._wall[1] + self.maneuver_clear_after_m
            if ext > self._mnv["hold_end"]:
                self._mnv["hold_end"] = ext
                self._mnv["end"] = ext + self.maneuver_ramp_m
        if s >= self._mnv["end"]:
            self._mnv_phase = "DONE"
        elif s >= self._mnv["hold_end"]:
            self._mnv_phase = "RETURN"
        else:
            self._mnv_phase = "PASS"
        # FSM이 기동을 중단시킴(버블 정지 등) 또는 완료 후 LANE_FOLLOW 복귀. 단 벽이 아직 앞에
        # 있으면 behavior가 잠깐 빠져도(장애물이 회랑서 빠져 LANE_FOLLOW) 기동을 유지 — 벽 끝까지
        # straddle하고, 벽이 없고 behavior도 빠질 때만 복귀(벽 중간 재회피 방지).
        if beh not in ("NUDGE", "OVERTAKE", "RESUME") and not wall_present:
            done = self._mnv_phase == "DONE"
            self._set_active_path(self._base_path)
            self._maneuver_reset()
            self._cte_integral = 0.0
            self._cte_prev = None
            self._consume_pending_path()
            if not done:
                self.get_logger().warn(f"MANEUVER aborted (behavior={beh}) → 원경로 복귀")

    # ----- main loop -----
    def _tick(self):
        if self._goal_cancelled:
            # UI cleared the goal: hold a stop until a new /goal_pose arrives.
            self._publish_cmd(0.0, 0.0, DRIVING_STATE_STOP)
            return
        if self.ego is None:
            return  # no ego pose yet -> do nothing
        if self.path is None or self._path_s is None or len(self.path) < 2:
            return  # no usable reference path

        self._update_maneuver()
        self.status_pub.publish(String(data=self._mnv_phase))

        ex, ey, eyaw = self.ego

        proj = project_ego_cached(self.path, self._path_s, ex, ey)

        # cross-track error for monitoring (later 0x102 Path_Error source)
        cte = proj["cross_track"]
        err = Float32()
        err.data = float(cte)
        self.error_pub.publish(err)

        # goal / path-end -> stop
        remaining = max(0.0, self._path_s[-1] - proj["arclen"])
        goal_reached = False
        if self.goal is not None:
            gx, gy = self.goal
            goal_reached = math.hypot(ex - gx, ey - gy) <= self.goal_radius
        else:
            goal_reached = remaining <= self.goal_radius
        if goal_reached:
            self._cte_integral = 0.0
            self._cte_prev = None
            self._publish_cmd(0.0, 0.0, DRIVING_STATE_STOP)
            self._publish_debug({
                "reason": "goal_reached",
                "cte_m": cte,
                "remaining_m": 0.0,
                "goal_radius_m": self.goal_radius,
                "goal_x_m": None if self.goal is None else self.goal[0],
                "goal_y_m": None if self.goal is None else self.goal[1],
                "maneuver_phase": self._mnv_phase,
            })
            return

        # longitudinal: linear decel ramp on goal approach (slow_radius/min_speed)
        v_cmd = pp.approach_speed(remaining, self.target_speed_mps,
                                  self.slow_radius_m, self.min_speed_mps)

        ld = pp.lookahead_distance(v_cmd, self.lookahead_gain,
                                   self.lookahead_offset, self.lookahead_min,
                                   self.lookahead_max)
        # [2026-06-24] 회피 기동 중 과조향(-30° 좌한계 포화, bag150935) 완화: 짧은 Ld가
        #   측위 잔차를 큰 곡률로 증폭하므로 기동 중에만 Ld 하한을 올린다(평상 Ld 불변).
        #   가드: 전방 잔여경로가 하한+여유(lookahead_min) 이상일 때만 — 짧은/소멸 경로
        #   (교차로·라우트소실, 0624 롤백 원인)서 긴 Ld가 타깃을 경로끝/뒤로 보내 후방가드
        #   풀락(시작 우회전)을 거는 걸 막는다. 잔여가 모자라면 평상 Ld로 폴백.
        #   [2026-06-24 b] PASS(진입)에만 적용 — 포화는 진입의 짧은 램프에서만 난다. 복귀(RETURN)
        #   램프는 6m로 완만해 긴 Ld가 필요 없고, 오히려 2m 앞(이미 중심 복귀쪽)을 조준해 복귀
        #   경로를 가로질러 우측 오버슈트(KPI 154121: RESUME 중 path_err +2.15m→투영 lock 상실,
        #   "복귀 너무 빨라 방향 잃음")를 냈다. RETURN은 평상 Ld로 램프를 충실히 추종한다.
        if (self._mnv is not None and self._mnv_phase == "PASS"
                and remaining >= self.maneuver_lookahead_min_m + self.lookahead_min):
            ld = max(ld, self.maneuver_lookahead_min_m)
        target, target_station, target_lx, target_ly, target_dist, target_reselected = (
            select_forward_target(self.path, self._path_s, proj["arclen"], ld,
                                  ex, ey, eyaw,
                                  corner_turn_deg=self.corner_clamp_turn_deg,
                                  corner_min_ahead_m=self.corner_clamp_min_ahead_m)
        )
        # --- lateral lane-follow (item 2): shift the look-ahead target onto the
        #     camera lane centre. Replaces the removed ego-snap (odom_to_ego) and the
        #     steering P-trim. Stale/disabled -> decay the shift to 0 (item 8) so a
        #     stale bias is never held; heading term + PP keep the path alignment.
        lane_fresh = (
            self._last_lane_time is not None
            and (self.get_clock().now() - self._last_lane_time).nanoseconds * 1e-9
            <= self.lane_dev_timeout_s
        )
        # [2026-06-23] 회피 기동(NUDGE/OVERTAKE) 중엔 lane_follow를 끈다: 차가 의도적으로 차선을
        #   벗어나는데 차선추종이 차선중심으로 도로 당겨 기동과 싸워(steer +30°↔-7° 출렁) 복귀가
        #   지저분해진다(bag185852). 기동 중엔 offset을 0으로 감쇠, 기동 끝나면 자동 재개.
        maneuver_active = self._mnv is not None
        if (self.lane_follow_enable and not maneuver_active
                and self.lane_dev is not None and lane_fresh):
            self._lane_offset = lateral_lane_offset(
                self.lane_dev, self.lane_dev_sign, self._lane_offset,
                self.lane_offset_alpha, self.lane_offset_max_m)
            self._last_gap_warn = None
        else:
            self._lane_offset += self.lane_offset_alpha * (0.0 - self._lane_offset)
            if self.lane_follow_enable and not maneuver_active:
                self._warn_lane_gap()
        if abs(self._lane_offset) > 1e-6:
            nx, ny = self._target_left_normal(target_station)
            target = (target[0] + nx * self._lane_offset, target[1] + ny * self._lane_offset)

        kappa, alpha = pp.pursuit_curvature(ex, ey, eyaw, target[0], target[1], ld)
        heading_term = 0.0
        # Target-behind guard: when |alpha| > 90 deg the look-ahead point has fallen
        # behind the vehicle (large heading error) and the pursuit law
        # kappa = 2*sin(alpha)/Ld degenerates -> 0 at 180 deg, so the vehicle drives
        # straight away instead of turning back. Command full lock toward the target
        # side until it comes back in front. SIL-verified 2026-06-17 (180 deg recovers
        # vs drives off; 90/135 deg and lateral offset cases unchanged). Reproduces the
        # field "180 deg heading flip -> went straight" failure.
        if abs(alpha) > math.pi / 2.0:
            limit = self.max_steer_left_rad if alpha > 0.0 else self.max_steer_right_rad
            delta = math.copysign(limit, alpha)
        else:
            delta = pp.steering_angle(kappa, self.wheelbase_m)
            # heading-error term (item 7, Stanley류): align to the path tangent so the
            # vehicle stays on the route heading even across lane gaps. gain 0 = pure PP.
            if self.heading_gain != 0.0:
                heading_term = self.heading_gain * heading_error(
                    self._path_tangent_at(proj["seg"]), eyaw)
                delta += heading_term
        pp_delta = delta
        pid_trim = 0.0

        # PID residual trim (report: PID는 잔차 보정에만). cte left+, steer left+
        # -> trim opposes cte. Gains default 0 = pure PP (검증 동작 유지).
        if self.cte_kp or self.cte_ki or self.cte_kd:
            dt = 1.0 / self.control_rate_hz if self.control_rate_hz > 0 else 0.05
            self._cte_integral += cte * dt
            if self.cte_ki > 0.0:  # anti-windup: |ki*I| <= i_limit
                cap = self.cte_i_limit / self.cte_ki
                self._cte_integral = max(-cap, min(cap, self._cte_integral))
            d_cte = 0.0 if self._cte_prev is None else (cte - self._cte_prev) / dt
            self._cte_prev = cte
            pid_trim = (self.cte_kp * cte + self.cte_ki * self._cte_integral
                        + self.cte_kd * d_cte)
            delta -= pid_trim

        delta = max(-self.max_steer_right_rad, min(self.max_steer_left_rad, delta))
        steer_cmd_deg = command_steer_deg(delta)
        self._publish_cmd(v_cmd, steer_cmd_deg, DRIVING_STATE_AUTONOMOUS)
        self._publish_debug({
            "reason": "path_tracking",
            "cte_m": cte,
            "remaining_m": remaining,
            "proj_s_m": proj["arclen"],
            "lookahead_m": ld,
            "target_x_m": target[0],
            "target_y_m": target[1],
            "target_s_m": target_station,
            "target_local_x_m": target_lx,
            "target_local_y_m": target_ly,
            "target_dist_m": target_dist,
            "target_reselected": target_reselected,
            "pp_steer_deg": command_steer_deg(pp_delta),
            "pp_steer_internal_deg": math.degrees(pp_delta),
            "pid_trim_deg": math.degrees(pid_trim),
            "heading_term_deg": math.degrees(heading_term),
            "lane_offset_m": self._lane_offset,
            "lane_fresh": lane_fresh,
            "final_steer_deg": steer_cmd_deg,
            "final_steer_internal_deg": math.degrees(delta),
            "maneuver_phase": self._mnv_phase,
        })

    def _path_tangent_at(self, seg):
        """Yaw (rad) of the active path tangent at segment index ``seg``."""
        p = self.path
        i = max(0, min(int(seg), len(p) - 2))
        ax, ay = p[i]
        bx, by = p[i + 1]
        return math.atan2(by - ay, bx - ax)

    def _target_left_normal(self, station):
        """Unit LEFT normal (nx, ny) of the active path at arc-length ``station``."""
        p, s = self.path, self._path_s
        i = max(0, min(bisect.bisect_right(s, station) - 1, len(p) - 2))
        ax, ay = p[i]
        bx, by = p[i + 1]
        dx, dy = bx - ax, by - ay
        n = math.hypot(dx, dy)
        if n == 0.0:
            return 0.0, 0.0
        return -dy / n, dx / n   # left normal of the unit tangent

    def _warn_lane_gap(self):
        """Throttled warning when the lane feed has been stale beyond the threshold."""
        if self._last_lane_time is None:
            return  # never received a lane yet (just after launch) -> stay quiet
        now = self.get_clock().now()
        gap = (now - self._last_lane_time).nanoseconds * 1e-9
        if gap < self.lane_gap_warn_s:
            return
        if (self._last_gap_warn is not None
                and (now - self._last_gap_warn).nanoseconds * 1e-9 < 2.0):
            return  # 2 s throttle
        self._last_gap_warn = now
        self.get_logger().warn(
            "lane gap %.1fs > %.1fs: 횡보정 보류, heading항+PP로 경로정렬 유지" %
            (gap, self.lane_gap_warn_s))

    def _publish_cmd(self, speed_mps, steering_deg, driving_state):
        msg = Float32MultiArray()
        # data[0] mm/s, data[1] deg, data[2] state, data[3] flag (see module docstring)
        msg.data = [float(speed_mps * 1000.0), float(steering_deg),
                    float(driving_state), float(CONTROL_FLAG_NORMAL)]
        self.cmd_pub.publish(msg)

    def _publish_debug(self, values):
        msg = DiagnosticStatus()
        msg.name = "pure_pursuit"
        msg.hardware_id = "vehicle_control"
        msg.level = DiagnosticStatus.OK
        msg.message = str(values.get("reason", "tracking"))
        for key, value in values.items():
            if isinstance(value, float):
                text = f"{value:.4f}"
            else:
                text = str(value)
            msg.values.append(KeyValue(key=str(key), value=text))
        self.debug_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
