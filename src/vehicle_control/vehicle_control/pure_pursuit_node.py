# WIP / stub - SIL only, not hardware-verified, pending review
"""pure_pursuit_node: Pure Pursuit path tracker -> STM32 control command.

Subscribes /reference_path (nav_msgs/Path from hd_path_node) and an ego pose
(PoseStamped), runs Pure Pursuit, and publishes the control command on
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
linear decel ramp; lateral residual = optional PID trim on cte (default 0 =
pure PP). Geometry is in pure_pursuit.py and is unit-tested without ROS.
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


def select_forward_target(path, arclen, start_station, ld, ex, ey, eyaw):
    """Pick a lookahead point that is in front of the vehicle when possible."""
    total = arclen[-1]
    station = min(total, start_station + ld)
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

        # --- speed: operating range is 3~5 km/h (docs/00_project-overview.md).
        # Default to the conservative low end, 3 km/h = 0.833 m/s.
        self.declare_parameter("target_speed_mps", 0.833)

        # --- bicycle model geometry ---
        # [실측] 정본은 ~/ros2_ws/config/common.yaml (wheelbase_m 0.61) — 기본값을
        # 그와 동기 유지한다(CLAUDE.md: 노드 기본값·런치는 common.yaml과 동기).
        self.declare_parameter("wheelbase_m", 0.61)
        # [실측] 등가 조향각 한계 11 deg (common.yaml max_steer_deg와 동기).
        self.declare_parameter("max_steer_deg", 11.0)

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

        # --- rate: report output is /cmd_vel at 20 Hz (docs/project-report.md). ---
        self.declare_parameter("control_rate_hz", 20.0)

        # --- topics ---
        # ego pose publisher does not exist yet -> node idles until it arrives.
        self.declare_parameter("ego_pose_topic", "/ego_pose")

        # --- lateral vision correction hook (OFF by default) ---
        # lane_fusion is not implemented; /lane/center_deviation is its planned
        # output (docs/project-report.md). Keep off until it exists. When on, a
        # lateral bias is added to steering. Units/sign of the deviation are
        # UNVERIFIED (lane_fusion 미구현) -> treat as metres, confirm later.
        self.declare_parameter("use_lane_correction", False)
        self.declare_parameter("lane_center_deviation_topic", "/lane/center_deviation")
        self.declare_parameter("lane_correction_gain", 0.0)  # rad per m; 0 = inert until tuned
        self.declare_parameter("lane_dev_timeout_s", 0.5)

        self.lookahead_gain = float(self.get_parameter("lookahead_gain").value)
        self.lookahead_offset = float(self.get_parameter("lookahead_offset").value)
        self.lookahead_min = float(self.get_parameter("lookahead_min").value)
        self.lookahead_max = float(self.get_parameter("lookahead_max").value)
        self.target_speed_mps = float(self.get_parameter("target_speed_mps").value)
        self.wheelbase_m = float(self.get_parameter("wheelbase_m").value)
        self.max_steer_rad = math.radians(float(self.get_parameter("max_steer_deg").value))
        self.goal_radius = float(self.get_parameter("goal_radius").value)
        self.slow_radius_m = float(self.get_parameter("slow_radius_m").value)
        self.min_speed_mps = float(self.get_parameter("min_speed_mps").value)
        self.cte_kp = float(self.get_parameter("cte_kp").value)
        self.cte_ki = float(self.get_parameter("cte_ki").value)
        self.cte_kd = float(self.get_parameter("cte_kd").value)
        self.cte_i_limit = float(self.get_parameter("cte_i_limit").value)
        self.control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.ego_pose_topic = self.get_parameter("ego_pose_topic").value
        self.use_lane_correction = bool(self.get_parameter("use_lane_correction").value)
        self.lane_correction_gain = float(self.get_parameter("lane_correction_gain").value)
        self.lane_dev_timeout_s = float(self.get_parameter("lane_dev_timeout_s").value)
        self.maneuver_side = str(self.get_parameter("maneuver_side").value)
        self.maneuver_nudge_offset_m = float(self.get_parameter("maneuver_nudge_offset_m").value)
        self.maneuver_overtake_offset_m = float(self.get_parameter("maneuver_overtake_offset_m").value)
        self.maneuver_ramp_m = float(self.get_parameter("maneuver_ramp_m").value)
        self.maneuver_clear_after_m = float(self.get_parameter("maneuver_clear_after_m").value)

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
        self.lane_dev = None  # metres, signed (only if correction enabled)
        self._last_lane_time = None
        self._cte_integral = 0.0  # m*s (PID residual)
        self._cte_prev = None     # m, for the derivative term
        self._behavior = None       # /behavior_state 최신값
        self._obstacle_dist = None  # /obstacle_distance 최신값(m, -1=없음)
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
        if self.use_lane_correction:
            topic = self.get_parameter("lane_center_deviation_topic").value
            self.create_subscription(Float32, topic, self._on_lane, 10)
            self.get_logger().info("lane correction ON, subscribing %s" % topic)

        period = 1.0 / self.control_rate_hz if self.control_rate_hz > 0 else 0.05
        self.create_timer(period, self._tick)
        self.get_logger().info(
            "pure_pursuit_node up: wheelbase=%.3f m, max_steer=%.1f deg, "
            "target_speed=%.3f m/s, slow_radius=%.1f m, ego_topic=%s"
            % (self.wheelbase_m, math.degrees(self.max_steer_rad),
               self.target_speed_mps, self.slow_radius_m, self.ego_pose_topic)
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

    # ----- avoidance maneuver executor -----
    def _maneuver_reset(self):
        self._mnv = None
        self._mnv_phase = "IDLE"

    def _set_active_path(self, path):
        self.path = path
        self._path_s = pp.cumulative_arclen(path) if path is not None else None

    def _maneuver_start(self, kind):
        """기준 경로에 측방 오프셋 프로파일을 입혀 활성 경로로 교체."""
        ex, ey, _ = self.ego
        proj = project_ego_cached(self._base_path, self._base_path_s, ex, ey)
        s0 = proj["arclen"]
        d = (self.maneuver_nudge_offset_m if kind == "NUDGE"
             else self.maneuver_overtake_offset_m)
        if self.maneuver_side == "right":
            d = -d
        # 진입 램프는 가용 도움닫기(장애물까지 거리)에 맞춰 줄인다 — 짧은 램프는
        # 추종기를 조기 포화시켜 풀랙 선회(물리적 최대 횡이동)로 동작한다.
        # 복귀 램프는 여유가 있으므로 파라미터 길이 그대로.
        ramp_out = min(self.maneuver_ramp_m, max(1.0, self._obstacle_dist))
        ramp_in = self.maneuver_ramp_m
        hold_end = max(s0 + self._obstacle_dist + self.maneuver_clear_after_m,
                       s0 + ramp_out)
        self._set_active_path(pp.offset_path(
            self._base_path,
            lambda s: pp.maneuver_offset_profile(s, s0, ramp_out, hold_end,
                                                 ramp_in, d)))
        self._mnv = {"kind": kind, "hold_end": hold_end, "end": hold_end + ramp_in}
        self._mnv_phase = "PASS"
        self._cte_integral = 0.0
        self._cte_prev = None
        self.get_logger().warn(
            f"MANEUVER {kind} start: offset={d:+.2f}m s0={s0:.2f} "
            f"obstacle@+{self._obstacle_dist:.2f}m hold_end={hold_end:.2f}")

    def _update_maneuver(self):
        """행동 FSM 상태에 따라 기동 시작/진행/복귀. self._mnv_phase 갱신."""
        beh = self._behavior
        if self._mnv is None:
            if (beh in ("NUDGE", "OVERTAKE") and self._base_path
                    and self._obstacle_dist is not None and self._obstacle_dist > 0.0):
                self._maneuver_start(beh)
            return
        # 활성 기동: 원본 경로 기준 진행도로 위상 판단
        ex, ey, _ = self.ego
        s = project_ego_cached(self._base_path, self._base_path_s, ex, ey)["arclen"]
        if s >= self._mnv["end"]:
            self._mnv_phase = "DONE"
        elif s >= self._mnv["hold_end"]:
            self._mnv_phase = "RETURN"
        else:
            self._mnv_phase = "PASS"
        # FSM이 기동을 중단시킴(버블 정지 등) 또는 완료 후 LANE_FOLLOW 복귀
        if beh not in ("NUDGE", "OVERTAKE", "RESUME"):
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
        target, target_station, target_lx, target_ly, target_dist, target_reselected = (
            select_forward_target(self.path, self._path_s, proj["arclen"], ld,
                                  ex, ey, eyaw)
        )
        kappa, alpha = pp.pursuit_curvature(ex, ey, eyaw, target[0], target[1], ld)
        # Target-behind guard: when |alpha| > 90 deg the look-ahead point has fallen
        # behind the vehicle (large heading error) and the pursuit law
        # kappa = 2*sin(alpha)/Ld degenerates -> 0 at 180 deg, so the vehicle drives
        # straight away instead of turning back. Command full lock toward the target
        # side until it comes back in front. SIL-verified 2026-06-17 (180 deg recovers
        # vs drives off; 90/135 deg and lateral offset cases unchanged). Reproduces the
        # field "180 deg heading flip -> went straight" failure.
        if abs(alpha) > math.pi / 2.0:
            delta = math.copysign(self.max_steer_rad, alpha)
        else:
            delta = pp.steering_angle(kappa, self.wheelbase_m)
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

        lane_trim = 0.0
        lane_fresh = (
            self._last_lane_time is not None
            and (self.get_clock().now() - self._last_lane_time).nanoseconds * 1e-9
            <= self.lane_dev_timeout_s
        )
        if self.use_lane_correction and self.lane_dev is not None and lane_fresh:
            lane_trim = self.lane_correction_gain * self.lane_dev
            delta += lane_trim

        delta = pp.clamp_steer(delta, self.max_steer_rad)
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
            "lane_trim_deg": math.degrees(lane_trim),
            "final_steer_deg": steer_cmd_deg,
            "final_steer_internal_deg": math.degrees(delta),
            "maneuver_phase": self._mnv_phase,
        })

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
