"""Human-readable control monitor.

This node does not make driving decisions. It joins the controller's raw command,
the safety-gated final command, and the small pure-pursuit debug payload into one
operator-facing status stream.
"""

import math

import rclpy
from rclpy.node import Node

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from std_msgs.msg import Bool, Float32, Float32MultiArray, String


DRIVING_STATES = {
    0: "Idle",
    2: "Autonomous",
    4: "Stop",
}

CONTROL_FLAGS = {
    0: "Normal",
    1: "Encoder_Reset",
    255: "E_Stop",
}


def _kv(msg: DiagnosticStatus) -> dict:
    return {item.key: item.value for item in msg.values}


def _as_float(data, idx, default=math.nan):
    try:
        return float(data[idx])
    except (IndexError, TypeError, ValueError):
        return default


def _num(text, default=math.nan):
    try:
        return float(text)
    except (TypeError, ValueError):
        return default


def _fmt_float(value, unit="", digits=2, missing="-"):
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return missing
    return f"{value:.{digits}f}{unit}"


class ControlDebugNode(Node):
    def __init__(self):
        super().__init__("control_debug_node")

        self.declare_parameter("publish_rate_hz", 5.0)
        self._raw = None
        self._final = None
        self._pp = {}
        self._path_error_m = math.nan
        self._route_progress_m = math.nan
        self._obstacle_distance_m = math.nan
        self._obstacle_stop = False
        self._current_mode = "UNKNOWN"
        self._behavior_state = "UNKNOWN"
        self._maneuver_status = "UNKNOWN"

        # 제어 상태 디버그 텍스트는 debug_udp_bridge 의 범용 /debug 버스로 발행 ->
        # UDP(45103) -> UI(레벨 접두사 없으면 INFO). (/control_debug_text 는 쓰는 곳이
        # 없어 제거 — 같은 내용 중복 토픽이었음.)
        self.debug_pub = self.create_publisher(String, "/debug", 10)
        self.diag_pub = self.create_publisher(DiagnosticStatus, "/control_debug", 10)

        self.create_subscription(
            Float32MultiArray, "/path_tracker/cmd_raw", self._on_raw, 10)
        self.create_subscription(
            Float32MultiArray, "/path_tracker/cmd", self._on_final, 10)
        self.create_subscription(
            DiagnosticStatus, "/pure_pursuit/debug", self._on_pp_debug, 10)
        self.create_subscription(Float32, "/path_error", self._on_path_error, 10)
        self.create_subscription(Float32, "/route_progress", self._on_route_progress, 10)
        self.create_subscription(Float32, "/obstacle_distance", self._on_obstacle_distance, 10)
        self.create_subscription(Bool, "/obstacle_stop_active", self._on_obstacle_stop, 10)
        self.create_subscription(String, "/current_mode", self._on_current_mode, 10)
        self.create_subscription(String, "/behavior_state", self._on_behavior_state, 10)
        self.create_subscription(String, "/maneuver/status", self._on_maneuver_status, 10)

        rate = float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(1.0 / rate if rate > 0.0 else 0.2, self._tick)

    def _on_raw(self, msg):
        self._raw = list(msg.data)

    def _on_final(self, msg):
        self._final = list(msg.data)

    def _on_pp_debug(self, msg):
        self._pp = _kv(msg)

    def _on_path_error(self, msg):
        self._path_error_m = float(msg.data)

    def _on_route_progress(self, msg):
        self._route_progress_m = float(msg.data)

    def _on_obstacle_distance(self, msg):
        self._obstacle_distance_m = float(msg.data)

    def _on_obstacle_stop(self, msg):
        self._obstacle_stop = bool(msg.data)

    def _on_current_mode(self, msg):
        self._current_mode = msg.data

    def _on_behavior_state(self, msg):
        self._behavior_state = msg.data

    def _on_maneuver_status(self, msg):
        self._maneuver_status = msg.data

    def _cmd(self, data):
        if data is None:
            return {
                "speed_mps": math.nan,
                "steer_deg": math.nan,
                "state": "NO_CMD",
                "flag": "NO_CMD",
            }
        state = int(round(_as_float(data, 2, 0.0)))
        flag = int(round(_as_float(data, 3, 0.0)))
        return {
            "speed_mps": _as_float(data, 0) / 1000.0,
            "steer_deg": _as_float(data, 1),
            "state": DRIVING_STATES.get(state, str(state)),
            "flag": CONTROL_FLAGS.get(flag, str(flag)),
        }

    def _reason(self, raw, final):
        pp_reason = self._pp.get("reason", "waiting_for_controller")
        raw_speed = raw["speed_mps"]
        final_speed = final["speed_mps"]
        if self._current_mode == "STOP":
            return "fsm_stop"
        if final["flag"] == "E_Stop":
            return "estop"
        if self._obstacle_stop:
            return "obstacle_gate_stop"
        if (
            not math.isnan(raw_speed)
            and not math.isnan(final_speed)
            and raw_speed > 0.01
            and final_speed <= 0.01
        ):
            return "safety_gate_override"
        return pp_reason

    def _debug_level(self, reason):
        """UI 색 구분용 레벨 접두사 결정(debug_udp_bridge가 파싱). None=INFO(기본).

        ERROR: 운영모드 STOP(MRM/디스인게이지먼트). WARN: 장애물 정지·안전게이트가
        제어를 정지로 덮음·회피 기동(NUDGE/OVERTAKE) 중.
        """
        if self._current_mode == "STOP":
            return "ERROR"
        if (self._obstacle_stop
                or reason == "safety_gate_override"
                or self._behavior_state in ("OBSTACLE_STOP", "NUDGE", "OVERTAKE")):
            return "WARN"
        return None

    def _tick(self):
        raw = self._cmd(self._raw)
        final = self._cmd(self._final)
        reason = self._reason(raw, final)

        remaining = _num(self._pp.get("remaining_m"))
        lookahead = _num(self._pp.get("lookahead_m"))
        pp_steer = _num(self._pp.get("pp_steer_deg"))
        final_steer_calc = _num(self._pp.get("final_steer_deg"))

        lines = [
            (
                f"cmd_raw {raw['speed_mps']:.2f}m/s {raw['steer_deg']:+.1f}deg "
                f"{raw['state']} flag={raw['flag']}"
                if not math.isnan(raw["speed_mps"]) else "cmd_raw waiting"
            ),
            (
                f"cmd_final {final['speed_mps']:.2f}m/s {final['steer_deg']:+.1f}deg "
                f"{final['state']} flag={final['flag']}"
                if not math.isnan(final["speed_mps"]) else "cmd_final waiting"
            ),
            (
                f"reason={reason} mode={self._current_mode} "
                f"behavior={self._behavior_state} maneuver={self._maneuver_status}"
            ),
            (
                f"cte={_fmt_float(self._path_error_m, 'm')} "
                f"remaining={_fmt_float(remaining, 'm')} "
                f"lookahead={_fmt_float(lookahead, 'm')} "
                f"route_s={_fmt_float(self._route_progress_m, 'm')}"
            ),
            (
                f"steer_basis pp={_fmt_float(pp_steer, 'deg', 1)} "
                f"controller_final={_fmt_float(final_steer_calc, 'deg', 1)}"
            ),
            (
                f"obstacle_stop={self._obstacle_stop} "
                f"obstacle_dist={_fmt_float(self._obstacle_distance_m, 'm')}"
            ),
        ]
        text = " | ".join(lines)
        level = self._debug_level(reason)
        if level:
            text = f"{level}: {text}"     # debug_udp_bridge가 레벨 파싱 -> UI 색 구분
        self.debug_pub.publish(String(data=text))

        diag = DiagnosticStatus()
        diag.name = "control_debug"
        diag.hardware_id = "valeo_system"
        diag.level = DiagnosticStatus.OK
        diag.message = reason
        fields = {
            "reason": reason,
            "raw_speed_mps": raw["speed_mps"],
            "raw_steer_deg": raw["steer_deg"],
            "raw_state": raw["state"],
            "raw_flag": raw["flag"],
            "final_speed_mps": final["speed_mps"],
            "final_steer_deg": final["steer_deg"],
            "final_state": final["state"],
            "final_flag": final["flag"],
            "current_mode": self._current_mode,
            "behavior_state": self._behavior_state,
            "maneuver_status": self._maneuver_status,
            "path_error_m": self._path_error_m,
            "route_progress_m": self._route_progress_m,
            "remaining_m": remaining,
            "lookahead_m": lookahead,
            "obstacle_stop_active": self._obstacle_stop,
            "obstacle_distance_m": self._obstacle_distance_m,
        }
        for key, value in fields.items():
            if isinstance(value, float):
                value = f"{value:.4f}" if not math.isnan(value) else ""
            else:
                value = str(value)
            diag.values.append(KeyValue(key=key, value=value))
        self.diag_pub.publish(diag)


def main(args=None):
    rclpy.init(args=args)
    node = ControlDebugNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
