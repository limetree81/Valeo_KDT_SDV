"""idea B 회전 모드 비교기 (순수 로직, ROS 무관 — 단위테스트용).

설계: route는 "어디서 돌아야 하는가"(기대)를 정의하고, yaw-rate(BNO055)는 "지금
실제로 도는가"(실측, station 독립)를 ground한다. 둘의 일치/불일치를 4셀로 분류해
회전감지와 이탈검출을 하나의 비교기로 통합한다(eng-note 2026-06-21_turn-dr-mode.md):

  R=route 회전기대  A=실제 회전        응답
  ●               ●  (방향일치)        TURN_DR     : GPS=0 + DR 진입, lane-snap suspend
  ●               ●  (방향반대)        SWERVE_*    : botched 회전(반대로 꺾임)
  ○               ●                    SWERVE_*    : route 직진인데 돎 = swerve
  ●               ○                    DRIFT_WAIT  : station 일찍 트리거 — GPS 죽이지 말고 대기
  ○               ○                    STRAIGHT

route 단독으로 트리거하지 않는 이유: station이 곧 우리가 드리프트로 고생하는 양이라,
route 단독 트리거는 드리프트만큼 회전 mistiming을 그대로 상속한다(실공간 비결정적).
정지선 anchor가 2~3개뿐이라 매 회전 직전 신선한 anchor를 보장 못 하므로, 윈도우를
station 불확실성(직전 anchor 후 주행거리)에 비례해 넓혀 흡수한다.
"""

MANEUVER_STATES = ("NUDGE", "OVERTAKE", "RESUME")

STRAIGHT = "STRAIGHT"
TURN_DR = "TURN_DR"
DRIFT_WAIT = "DRIFT_WAIT"
SWERVE_INTENDED = "SWERVE_INTENDED"
SWERVE_DEPARTURE = "SWERVE_DEPARTURE"


def turn_window_half_m(dist_since_anchor_m, base_m, drift_rate, win_min_m, win_max_m):
    """station 불확실성으로 넓힌 회전감지 윈도우 반폭(m).

    anchor 리셋 직후엔 좁고(정밀), 정지선 anchor에서 멀어질수록 넓어진다(드리프트 흡수).
    sigma = base + drift_rate*거리 를 [win_min, win_max]로 클램프."""
    sigma = base_m + drift_rate * max(0.0, dist_since_anchor_m)
    return max(win_min_m, min(sigma, win_max_m))


def classify(route_turn_deg, yaw_rate_dps, arm_deg, yaw_rate_on_dps,
             behavior_state, maneuver_states=MANEUVER_STATES):
    """4셀 truth table.

    route_turn_deg : 불확실성 윈도우 구간의 route 순(net) 헤딩변화(deg, 좌회전 +)
    yaw_rate_dps   : 실측 yaw-rate(deg/s, BNO055, 좌회전 +)
    arm_deg        : R 판정 임계(route 헤딩변화)
    yaw_rate_on_dps: A 판정 임계(실측 각속도)
    behavior_state : 현재 behavior FSM 상태 — NUDGE/OVERTAKE/RESUME면 swerve를 의도된
                     회피로 보고 failsafe 면제(주차차 회피가 정당한 ¬R∧A swerve이므로).
    반환: STRAIGHT / TURN_DR / DRIFT_WAIT / SWERVE_INTENDED / SWERVE_DEPARTURE
    """
    R = abs(route_turn_deg) > arm_deg
    A = abs(yaw_rate_dps) > yaw_rate_on_dps
    if A:
        intended = behavior_state in maneuver_states
        swerve = SWERVE_INTENDED if intended else SWERVE_DEPARTURE
        if R:
            # route도 회전 기대 + 실제 회전 — 방향이 같아야 정상 회전(TURN_DR).
            # 방향이 반대면 route와 어긋난 botched 회전이라 swerve로 본다.
            agree = (route_turn_deg >= 0.0) == (yaw_rate_dps >= 0.0)
            return TURN_DR if agree else swerve
        return swerve
    # A 없음(실제로 안 돎)
    if R:
        # route는 돌라는데 실제로 안 돎 = station이 일찍 트리거(드리프트). GPS 죽이지 말고 대기.
        return DRIFT_WAIT
    return STRAIGHT
