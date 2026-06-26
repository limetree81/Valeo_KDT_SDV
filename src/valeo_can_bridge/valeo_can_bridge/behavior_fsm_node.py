# WIP — SIL/단위테스트 수준, 실차 미검증
"""behavior_fsm_node — operating-mode + behavior state machine.

Implements the report §3.5.2 "운영모드 상태기계 + MRM":
  - Operating mode: NORMAL(Heavy) -> LIGHT(overload) -> LIDAR_ONLY -> STOP,
    driven by GPU/inference load (with hysteresis + cooldown) and sensor health.
  - Behavior:      LANE_FOLLOW -> OBSTACLE_STOP -> NUDGE/OVERTAKE -> RESUME.
    Obstacle input = /maneuver/candidate_active (Bool, 정지거리보다 앞에서 회피
    검토를 시작할 전방 장애물 후보) + /obstacle_stop_active (Bool, 실제 정지/버블
    게이트 상태 미러링). NUDGE/OVERTAKE 전이 입력 = /maneuver/nudge_possible,
    /maneuver/opposite_clear (게이트의 측방 회랑 판정, 2026-06-11 연결),
    기동 진행/완료 = /maneuver/status (pure_pursuit 실행기). 입력이 두절이면
    None -> 정지-대기(pivot 결정: "불확실하면 정지-대기")가 기본 동작이다.
  - Publishes /current_mode, /behavior_state, /fail_safe_event; every
    fail-safe event is appended to a persistent CSV (disengagement log,
    report §3.5.2 "원인 코드와 함께 적재").
  - /current_mode는 obstacle_reaction_node가 구독해 STOP 모드에서 명령을
    정지로 치환한다(MRM 집행 경로). 0x1FF CAN 송출은 can_uplink_node가
    /fail_safe_event를 구독해 수행한다.

인터페이스 규약: ~/team-guide/docs/decisions/2026-06-10_fsm-control-interface.md

All numeric thresholds come from report §3.5.2 (verified in docs/project-report.md)
and are exposed as parameters. Values NOT specified in the report are parameters
defaulted conservatively and flagged "확인 필요". Inputs that have no live topic
are treated as unknown (None) — the FSM holds rather than inventing a value.

The DBC (can/valeo_project_can.dbc) is the source of truth for Event/Reason/Level
codes; this node resolves names<->ints via CanCodec, never hand-copied tables.
"""

import csv
import datetime
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from sensor_msgs.msg import LaserScan, Image
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue

from valeo_can_bridge.can_codec import CanCodec


# Mode <-> DBC Fail_Safe_Level_Event name (codes resolved from DBC at runtime).
MODE_LEVEL_NAME = {
    "NORMAL": "Heavy_Normal",
    "LIGHT": "Light_Overload",
    "LIDAR_ONLY": "LiDAR_Only",
    "STOP": "Emergency_Stop",
}
_MODE_RANK = {"NORMAL": 1, "LIGHT": 2, "LIDAR_ONLY": 3, "STOP": 4}


class OperatingModeFSM:
    """Pure FSM (no ROS). Time is passed in as float seconds for testability."""

    def __init__(self, to_light_gpu=85.0, to_light_lat_ms=150.0,
                 to_lidar_gpu=95.0, to_lidar_lat_ms=300.0,
                 recover_gpu=60.0, recover_cpu=55.0, recover_temp_c=70.0,
                 recover_lat_ms=90.0, cooldown_s=3.0):
        self.to_light_gpu = to_light_gpu
        self.to_light_lat_ms = to_light_lat_ms
        self.to_lidar_gpu = to_lidar_gpu
        self.to_lidar_lat_ms = to_lidar_lat_ms
        self.recover_gpu = recover_gpu
        self.recover_cpu = recover_cpu
        self.recover_temp_c = recover_temp_c
        self.recover_lat_ms = recover_lat_ms
        self.cooldown_s = cooldown_s

        self.mode = "NORMAL"        # final mode (load + sensor floor)
        self.load_mode = "NORMAL"   # load-driven mode only
        self._last_load_tx = None

    def _recover_ok(self, gpu, cpu, temp, lat):
        # temp(gpu_temp_c)는 /jetson/system에 발행되지 않는다(tegrastats 온도 미가용 →
        # 항상 None). 그래서 4지표 모두 요구하면 강등 후 복구가 영구 차단되는 데드락이
        # 된다. temp는 '있으면 가드, 없으면 무시'로 처리한다. gpu/cpu/lat은 발행되므로
        # 그대로 필수(보수적 복구 유지 — cpu unknown이면 복구 안 함, 단위테스트 의도 보존).
        if None in (gpu, cpu, lat):
            return False  # cannot confirm recovery without escalation-grade metrics
        if not (gpu < self.recover_gpu and cpu < self.recover_cpu
                and lat < self.recover_lat_ms):
            return False
        if temp is not None and temp >= self.recover_temp_c:
            return False
        return True

    def _cooldown_ok(self, now):
        return self._last_load_tx is None or (now - self._last_load_tx) >= self.cooldown_s

    def _set_load(self, mode, now):
        if mode != self.load_mode:
            self.load_mode = mode
            self._last_load_tx = now

    def update(self, now, gpu=None, cpu=None, temp=None, lat=None,
               scan_ok=None, camera_ok=None):
        # --- load-driven mode (metrics): escalation immediate, recovery gated ---
        if gpu is not None and lat is not None:
            if self.load_mode == "NORMAL" and gpu > self.to_light_gpu and lat > self.to_light_lat_ms:
                self._set_load("LIGHT", now)
            elif self.load_mode == "LIGHT" and gpu > self.to_lidar_gpu and lat > self.to_lidar_lat_ms:
                self._set_load("LIDAR_ONLY", now)
            elif self.load_mode in ("LIGHT", "LIDAR_ONLY") \
                    and self._recover_ok(gpu, cpu, temp, lat) and self._cooldown_ok(now):
                self._set_load("LIGHT" if self.load_mode == "LIDAR_ONLY" else "NORMAL", now)

        # --- sensor floor (safety, immediate) ---
        floor = "NORMAL"
        if scan_ok is False:
            floor = "STOP"
        elif camera_ok is False:
            floor = "LIDAR_ONLY"

        # final mode = more restrictive of load and sensor floor
        final = max(self.load_mode, floor, key=lambda m: _MODE_RANK[m])

        event = None
        if final != self.mode:
            event = self._make_event(self.mode, final, gpu, lat, scan_ok, camera_ok)
            self.mode = final
        return self.mode, event

    def _make_event(self, prev, new, gpu, lat, scan_ok, camera_ok):
        level_name = MODE_LEVEL_NAME[new]
        if new == "STOP":
            return {"event": "Sensor_Fail", "reason": "LiDAR_Fail",
                    "level": level_name, "from": prev, "to": new, "disengaged": True}
        if camera_ok is False and new == "LIDAR_ONLY" and _MODE_RANK[self.load_mode] < 3:
            return {"event": "Sensor_Fail", "reason": "Camera_Fail",
                    "level": level_name, "from": prev, "to": new, "disengaged": False}
        if _MODE_RANK[new] > _MODE_RANK[prev]:
            return {"event": "Fail_Safe_Changed", "reason": "GPU_Overload",
                    "level": level_name, "from": prev, "to": new, "disengaged": False}
        return {"event": "Fail_Safe_Changed", "reason": "None",
                "level": level_name, "from": prev, "to": new, "disengaged": False}


class BehaviorFSM:
    """LANE_FOLLOW -> OBSTACLE_STOP -> NUDGE/OVERTAKE -> RESUME (report §3.5.2).

    maneuver_status는 실행기(pure_pursuit)의 /maneuver/status
    (IDLE/PASS/RETURN/DONE). 기동 중(NUDGE/OVERTAKE)에는 진행도가 전이 근거다 —
    게이트가 버블 모드로 바뀌면 obstacle 미러가 즉시 False가 되므로 그것으로
    "통과 완료"를 판단하면 안 된다.

    NUDGE/OVERTAKE 커밋: 일단 기동에 진입하면 복귀를 실행기의 PASS→RETURN→DONE에
    위임한다. 장애물이 좁은 회랑에서 잠깐 빠졌다고(obstacle_present=False) 즉시
    RESUME하던 레거시 폴백은 기동을 ~0.2초만에 깨, 실행기가 복귀 램프를 돌릴
    틈조차 없게 만들었다(0623 실측: NUDGE dwell 중앙값 0.2s, status non-IDLE 1%).
    그래서 폴백은 실행기 '부재'(status None=토픽 미수신)일 때만 즉시 적용하고,
    실행기가 살아있으나(status IDLE) 아직 PASS 전이면 grace 동안 기동 시작을
    기다린다 — grace를 넘겨도 시작 못 하고 장애물도 사라졌으면 교착 방지로 복귀.
    """

    def __init__(self, commit_grace_ticks=5):
        self.state = "LANE_FOLLOW"
        # PASS 중 버블 정지 디바운스: 전이 직후 게이트가 아직 회랑 모드인 1주기의
        # 잔상 stop_active=True로 기동을 오중단하지 않도록 2회 연속을 요구한다.
        self._abort_streak = 0
        # NUDGE/OVERTAKE 커밋 상태: _mnv_engaged(실행기가 PASS/RETURN에 도달했나),
        # _commit_ticks(기동 진입 후 경과 tick). grace는 실행기가 PASS로 진입하길
        # 기다리는 tick 수(평가주기 10Hz 기준 기본 5tick≈0.5s).
        self._commit_grace_ticks = commit_grace_ticks
        self._mnv_engaged = False
        self._commit_ticks = 0

    def _reset_commit(self):
        self._mnv_engaged = False
        self._commit_ticks = 0

    def update(self, obstacle_present=None, obstacle_candidate=None,
               opposite_lane_clear=None, nudge_possible=None,
               maneuver_status=None):
        obstacle_or_candidate = obstacle_present or obstacle_candidate
        if self.state == "RESUME":
            if maneuver_status not in ("PASS", "RETURN"):  # 복귀 램프 끝/실행기 없음
                self.state = "LANE_FOLLOW"
            return self.state
        if self.state == "LANE_FOLLOW":
            if obstacle_or_candidate:  # None(unknown) -> hold (no fabrication)
                self.state = "OBSTACLE_STOP"
        elif self.state == "OBSTACLE_STOP":
            if obstacle_present is None and obstacle_candidate is None:
                return self.state  # unknown -> hold
            if not obstacle_or_candidate:
                self.state = "RESUME"
            elif nudge_possible:
                self.state = "NUDGE"
                self._reset_commit()
            elif opposite_lane_clear:
                self.state = "OVERTAKE"
                self._reset_commit()
            # else: stop-and-wait (hold)
        elif self.state in ("NUDGE", "OVERTAKE"):
            self._commit_ticks += 1
            if maneuver_status in ("PASS", "RETURN"):
                self._mnv_engaged = True   # 실행기 기동 확정 → 복귀까지 커밋
            if maneuver_status in ("RETURN", "DONE"):
                self.state = "RESUME"
                self._abort_streak = 0
                self._reset_commit()
            elif maneuver_status == "PASS":
                if obstacle_present:  # 기동 중 게이트 정지 = 버블 → 기동 중단
                    self._abort_streak += 1
                    if self._abort_streak >= 2:
                        self.state = "OBSTACLE_STOP"
                        self._abort_streak = 0
                        self._reset_commit()
                else:
                    self._abort_streak = 0
            elif maneuver_status is None:
                # 실행기 부재(/maneuver/status 미수신): 미러 기반 레거시 폴백
                if obstacle_present is False:
                    self.state = "RESUME"
                    self._reset_commit()
            else:
                # maneuver_status == "IDLE": 실행기는 살아있으나 아직 기동 미시작.
                # 커밋 — 좁은 회랑에서 장애물이 잠깐 빠졌다고 즉시 포기하지 않고
                # grace 동안 실행기가 PASS로 진입(복귀 램프 확보)하길 기다린다.
                # grace를 넘겨도 시작 못 하고 장애물도 사라졌으면 교착 방지로 복귀.
                if (not self._mnv_engaged and obstacle_present is False
                        and self._commit_ticks >= self._commit_grace_ticks):
                    self.state = "RESUME"
                    self._reset_commit()
        return self.state


class BehaviorFsmNode(Node):
    def __init__(self):
        super().__init__("behavior_fsm_node")

        # Thresholds from report §3.5.2 (verified). Sensor timeouts also §3.5.2.
        self.declare_parameter("to_light_gpu", 85.0)
        self.declare_parameter("to_light_lat_ms", 150.0)
        self.declare_parameter("to_lidar_gpu", 95.0)
        self.declare_parameter("to_lidar_lat_ms", 300.0)
        self.declare_parameter("recover_gpu", 60.0)
        self.declare_parameter("recover_cpu", 55.0)
        self.declare_parameter("recover_temp_c", 70.0)
        self.declare_parameter("recover_lat_ms", 90.0)
        self.declare_parameter("cooldown_s", 3.0)
        self.declare_parameter("scan_timeout_ms", 500.0)    # §3.5.2: /scan 500ms -> stop
        self.declare_parameter("camera_timeout_ms", 200.0)  # §3.5.2: camera 200ms -> LiDAR only
        # 센서 복귀 디바운스: 센서 ok가 이 시간만큼 안정돼야 floor를 해제한다.
        # 실패 진입은 즉시(안전), 복귀만 지연 — 프레임이 timeout 경계에서 깜빡일 때
        # 모드가 STOP/LIDAR_ONLY↔NORMAL로 채터링(실측 1252회/1130s)하던 것을 막는다.
        self.declare_parameter("sensor_recover_hold_s", 0.5)
        # 카메라 실패 디바운스: camera_ok가 이 시간만큼 '연속' 끊겨야 LIDAR_ONLY floor를 건다.
        # [2026-06-19] rosbag 분석: GPU는 idle(p50 1%)·FSM lat<150ms라 load 경로(NORMAL→LIGHT)는
        # 죽어 있었고, NORMAL↔LIDAR_ONLY 플래핑(129회)은 전부 camera_ok floor였다. 근본은 CPU
        # 포화(p50 83%, >85% 35%)로 camera_node(/image_raw v4l2)가 굶어 프레임이 간헐 200ms 두절.
        # camera_timeout(200ms) 단독으론 경계 깜빡임에 즉시 floor가 걸린다 → 실패측도 디바운스.
        # scan→STOP은 안전상 즉시 유지(fail_hold 미적용). 근본 CPU 포화는 별도 과제.
        self.declare_parameter("sensor_fail_hold_s", 0.5)
        self.declare_parameter("eval_period_s", 0.1)
        self.declare_parameter("camera_topic", "/image_raw")  # 확인 필요: 실제 카메라 토픽명
        self.declare_parameter("dbc_path", "")
        # 장애물 입력(/obstacle_stop_active) 신선도. 게이트는 cmd 주기(20Hz)로 발행하므로
        # 1s 두절이면 알 수 없음(None) -> 행동 FSM은 현 상태 유지(지어내지 않음).
        self.declare_parameter("obstacle_input_timeout_s", 1.0)
        # NUDGE/OVERTAKE 진입 후 실행기(pure_pursuit)가 PASS로 진입하길 기다리는
        # grace tick 수(평가주기 10Hz 기준 5tick≈0.5s). 이 안에 장애물이 회랑서
        # 빠져도 기동을 유지해 실행기가 복귀 램프를 돌리게 한다.
        self.declare_parameter("nudge_commit_grace_ticks", 5)
        # 디스인게이지/fail-safe 이벤트 영속 CSV (report §3.5.2). 빈 문자열 = 비활성.
        self.declare_parameter("event_log_path", "~/valeo_kpi_logs/disengagements.csv")

        g = lambda n: self.get_parameter(n).value
        self.mode_fsm = OperatingModeFSM(
            to_light_gpu=g("to_light_gpu"), to_light_lat_ms=g("to_light_lat_ms"),
            to_lidar_gpu=g("to_lidar_gpu"), to_lidar_lat_ms=g("to_lidar_lat_ms"),
            recover_gpu=g("recover_gpu"), recover_cpu=g("recover_cpu"),
            recover_temp_c=g("recover_temp_c"), recover_lat_ms=g("recover_lat_ms"),
            cooldown_s=g("cooldown_s"),
        )
        self.behavior_fsm = BehaviorFSM(
            commit_grace_ticks=int(g("nudge_commit_grace_ticks")))
        self.scan_timeout_s = g("scan_timeout_ms") / 1000.0
        self.camera_timeout_s = g("camera_timeout_ms") / 1000.0
        self.sensor_recover_hold_s = float(g("sensor_recover_hold_s"))
        self.sensor_fail_hold_s = float(g("sensor_fail_hold_s"))
        self.obstacle_input_timeout_s = float(g("obstacle_input_timeout_s"))
        self.event_log_path = os.path.expanduser(g("event_log_path") or "")
        self._event_log_failed = False

        self.codec = CanCodec(g("dbc_path") or None)
        self._name_to_code = self._build_code_maps()

        # Cached inputs (None = no data yet).
        self._gpu = None
        self._cpu = None
        self._temp = None
        self._lat = None
        self._last_scan_t = None
        self._last_camera_t = None
        # 센서 복귀 디바운스 상태: key -> {"ok": bool, "ok_since": float|None}
        self._sensor_state = {}
        self._obstacle_stop_active = None
        self._last_obstacle_t = None
        self._maneuver_candidate = None
        self._last_candidate_t = None
        # 회피 기동 입력 (게이트 판정 + 실행기 진행 상태) — 2026-06-11 연결.
        self._nudge_possible = None
        self._last_nudge_t = None
        self._opposite_clear = None
        self._last_opp_t = None
        self._maneuver_status = None
        self._last_mnv_t = None

        self.mode_pub = self.create_publisher(String, "/current_mode", 10)
        self.behavior_pub = self.create_publisher(String, "/behavior_state", 10)
        self.event_pub = self.create_publisher(DiagnosticStatus, "/fail_safe_event", 10)

        self.create_subscription(DiagnosticStatus, "/jetson/system", self._on_system, 10)
        self.create_subscription(Float32, "/system_metrics", self._on_metrics, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(Image, g("camera_topic"), self._on_camera, 10)
        self.create_subscription(Bool, "/obstacle_stop_active", self._on_obstacle, 10)
        self.create_subscription(Bool, "/maneuver/candidate_active", self._on_candidate, 10)
        self.create_subscription(Bool, "/maneuver/nudge_possible", self._on_nudge, 10)
        self.create_subscription(Bool, "/maneuver/opposite_clear", self._on_opp, 10)
        self.create_subscription(String, "/maneuver/status", self._on_mnv_status, 10)

        self.get_logger().info(
            "behavior_fsm_node up: obstacle input=/obstacle_stop_active(gate), "
            "mode inputs=/jetson/system+/system_metrics+/scan+camera, "
            f"event log={self.event_log_path or '(off)'}"
        )
        self.create_timer(g("eval_period_s"), self._evaluate)

    def _build_code_maps(self):
        msg = self.codec.message("Fail_Safe_Event")
        out = {}
        for sig in msg.signals:
            if sig.choices:
                out[sig.name] = {str(v): int(k) for k, v in sig.choices.items()}
        return out

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- input callbacks ---------------------------------------------------

    def _on_system(self, msg: DiagnosticStatus):
        for kv in msg.values:
            try:
                val = float(kv.value)
            except (ValueError, TypeError):
                continue
            if kv.key == "gpu_percent":
                self._gpu = val
            elif kv.key == "cpu_percent":
                self._cpu = val
            elif kv.key == "gpu_temp_c":
                self._temp = val

    def _on_metrics(self, msg: Float32):
        self._lat = msg.data

    def _on_scan(self, _msg: LaserScan):
        self._last_scan_t = self._now_s()

    def _on_camera(self, _msg: Image):
        self._last_camera_t = self._now_s()

    def _on_obstacle(self, msg: Bool):
        self._obstacle_stop_active = bool(msg.data)
        self._last_obstacle_t = self._now_s()

    def _on_candidate(self, msg: Bool):
        self._maneuver_candidate = bool(msg.data)
        self._last_candidate_t = self._now_s()

    def _on_nudge(self, msg: Bool):
        self._nudge_possible = bool(msg.data)
        self._last_nudge_t = self._now_s()

    def _on_opp(self, msg: Bool):
        self._opposite_clear = bool(msg.data)
        self._last_opp_t = self._now_s()

    def _on_mnv_status(self, msg: String):
        self._maneuver_status = msg.data
        self._last_mnv_t = self._now_s()

    # --- evaluation --------------------------------------------------------

    def _sensor_ok(self, last_t, timeout_s):
        if last_t is None:
            return None  # never received -> unknown (not a failure)
        return (self._now_s() - last_t) <= timeout_s

    def _debounce_recover(self, key, raw_ok, now, fail_hold_s=0.0):
        """센서 ok 디바운스. 복귀(True)는 sensor_recover_hold_s 동안 안정돼야 반영.
        실패(False)는 fail_hold_s 동안 '연속' 끊겨야 반영(fail_hold_s=0이면 즉시 — scan→STOP
        은 안전상 즉시 유지). 경계에서 프레임이 깜빡일 때의 모드 채터링을 양방향으로 막는다.
        None(미수신)은 그대로 통과(미수신은 실패가 아니라 unknown). ``since``는 진행 중인
        전이(복귀 또는 실패)의 시작 시각 — 상태(st['ok'])가 반대 전이를 배타적으로 가른다."""
        if raw_ok is None:
            return None
        st = self._sensor_state.setdefault(key, {"ok": True, "since": None})
        if raw_ok:
            if st["ok"]:
                st["since"] = None
                return True
            if st["since"] is None:        # 복귀 안정화 시작
                st["since"] = now
            if now - st["since"] >= self.sensor_recover_hold_s:
                st["ok"] = True
                st["since"] = None
                return True
            return False  # 복귀 안정화 중 — 아직 실패로 유지(채터링 방지)
        # raw_ok is False
        if not st["ok"]:
            st["since"] = None
            return False
        if fail_hold_s <= 0.0:             # 즉시 실패(scan 등 안전 floor)
            st["ok"] = False
            st["since"] = None
            return False
        if st["since"] is None:            # 실패 디바운스 시작
            st["since"] = now
        if now - st["since"] >= fail_hold_s:
            st["ok"] = False
            st["since"] = None
            return False
        return True  # 실패 확정 전 — 아직 ok 유지(경계 깜빡임 무시)

    def _evaluate(self):
        now = self._now_s()
        # scan→STOP은 안전상 즉시(fail_hold=0). camera→LIDAR_ONLY는 완만한 floor라 실패측도
        # 디바운스(CPU 포화로 /image_raw가 간헐 두절될 때의 모드 플래핑 방지).
        scan_ok = self._debounce_recover(
            "scan", self._sensor_ok(self._last_scan_t, self.scan_timeout_s), now)
        camera_ok = self._debounce_recover(
            "camera", self._sensor_ok(self._last_camera_t, self.camera_timeout_s), now,
            fail_hold_s=self.sensor_fail_hold_s)

        mode, event = self.mode_fsm.update(
            now, gpu=self._gpu, cpu=self._cpu, temp=self._temp, lat=self._lat,
            scan_ok=scan_ok, camera_ok=camera_ok,
        )
        self.mode_pub.publish(String(data=mode))

        if event is not None:
            self._publish_event(event)
            self._log_event(event)
            if event["disengaged"]:
                self.get_logger().warn(
                    f"DISENGAGEMENT AUTO->{event['to']}: event={event['event']} "
                    f"reason={event['reason']}"
                )

        # 모든 행동 입력은 두절 시 None(unknown) — 지어내지 않고 보수적으로 동작
        # (판정 None=정지-대기, status None=레거시 폴백). 게이트/실행기 발행 주기 20Hz.
        def fresh(val, t):
            if t is None or now - t > self.obstacle_input_timeout_s:
                return None
            return val

        behavior = self.behavior_fsm.update(
            obstacle_present=fresh(self._obstacle_stop_active, self._last_obstacle_t),
            obstacle_candidate=fresh(self._maneuver_candidate, self._last_candidate_t),
            nudge_possible=fresh(self._nudge_possible, self._last_nudge_t),
            opposite_lane_clear=fresh(self._opposite_clear, self._last_opp_t),
            maneuver_status=fresh(self._maneuver_status, self._last_mnv_t),
        )
        self.behavior_pub.publish(String(data=behavior))

    def _publish_event(self, event):
        msg = DiagnosticStatus(name="fail_safe_event")
        ev_code = self._name_to_code.get("Event_Code", {}).get(event["event"])
        rs_code = self._name_to_code.get("Reason_Code", {}).get(event["reason"])
        lv_code = self._name_to_code.get("Fail_Safe_Level_Event", {}).get(event["level"])
        pairs = {
            "event_name": event["event"], "event_code": ev_code,
            "reason_name": event["reason"], "reason_code": rs_code,
            "level_name": event["level"], "level_code": lv_code,
            "from_mode": event["from"], "to_mode": event["to"],
            "disengaged": int(event["disengaged"]),
        }
        msg.values = [KeyValue(key=k, value=str(v)) for k, v in pairs.items()]
        self.event_pub.publish(msg)

    def _log_event(self, event):
        """Append the fail-safe event to the persistent CSV (report §3.5.2)."""
        if not self.event_log_path or self._event_log_failed:
            return
        try:
            os.makedirs(os.path.dirname(self.event_log_path), exist_ok=True)
            new_file = not os.path.exists(self.event_log_path)
            with open(self.event_log_path, "a", newline="") as f:
                w = csv.writer(f)
                if new_file:
                    w.writerow(["timestamp", "from_mode", "to_mode", "event",
                                "reason", "level", "disengaged"])
                w.writerow([datetime.datetime.now().isoformat(timespec="seconds"),
                            event["from"], event["to"], event["event"],
                            event["reason"], event["level"], int(event["disengaged"])])
        except OSError as exc:
            self._event_log_failed = True  # 한 번만 경고하고 비활성(스팸 방지)
            self.get_logger().error(f"event log write failed ({self.event_log_path}): {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorFsmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
