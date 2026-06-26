# WIP / stub - SIL only, not hardware-verified, pending review
"""Node-level tests for pure_pursuit_node (no hardware, no DDS round-trip).

The node is constructed in-process; we capture cmd_pub.publish to inspect what
the control loop emits. Verifies: no ego pose -> no command, and a normal tick
emits a well-formed Float32MultiArray on a straight path.
"""

import math

import pytest
import rclpy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool

from vehicle_control import pure_pursuit as pp
from vehicle_control.pure_pursuit_node import (
    PurePursuitNode, select_forward_target, heading_error, lateral_lane_offset,
)


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node():
    n = PurePursuitNode()
    n._sent = []
    n.cmd_pub.publish = lambda m: n._sent.append(list(m.data))  # capture, no DDS
    n.error_pub.publish = lambda m: None
    yield n
    n.destroy_node()


def _straight_path():
    path = Path()
    for x in range(0, 11):
        ps = PoseStamped()
        ps.pose.position.x = float(x)
        ps.pose.position.y = 0.0
        path.poses.append(ps)
    return path


def _straight_path_from(start, end=10):
    path = Path()
    for x in range(start, end + 1):
        ps = PoseStamped()
        ps.pose.position.x = float(x)
        ps.pose.position.y = 0.0
        path.poses.append(ps)
    return path


def _ego(x, y, yaw=0.0):
    ps = PoseStamped()
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.orientation.z = math.sin(yaw * 0.5)
    ps.pose.orientation.w = math.cos(yaw * 0.5)
    return ps


def test_no_ego_pose_no_command(node):
    node._on_path(_straight_path())  # path but no ego
    node._tick()
    assert node._sent == []  # nothing published without an ego pose


def test_no_path_no_command(node):
    node._on_ego(_ego(0.0, 0.0))  # ego but no path
    node._tick()
    assert node._sent == []


def test_normal_tick_emits_command(node):
    node._on_path(_straight_path())
    node._on_ego(_ego(0.0, 0.0))
    node._tick()
    assert len(node._sent) == 1
    speed_mmps, steer_deg, state, flag = node._sent[0]
    # 0.833 m/s -> ~833 mm/s, straight path -> ~0 steering, Autonomous(2), Normal(0)
    assert speed_mmps == pytest.approx(833.0, abs=1.0)
    assert abs(steer_deg) < 1.0
    assert state == 2.0
    assert flag == 0.0


def test_stop_at_goal(node):
    node._on_path(_straight_path())
    node._on_ego(_ego(10.0, 0.0))  # at the path end
    node._tick()
    assert len(node._sent) == 1
    speed_mmps, steer_deg, state, flag = node._sent[0]
    assert speed_mmps == 0.0
    assert state == 4.0  # Stop


def test_goal_cancel_commands_stop(node):
    # mid-path, would normally drive -> a UI clear-goal must command STOP
    node._on_path(_straight_path())
    node._on_ego(_ego(0.0, 0.0))
    node._on_goal_cancel(Bool(data=True))
    node._tick()
    assert len(node._sent) == 1
    speed_mmps, _steer, state, _flag = node._sent[0]
    assert speed_mmps == 0.0
    assert state == 4.0  # Stop
    assert node.path is None  # active path dropped (no stale tracking)


def test_goal_cancel_false_is_noop(node):
    node._on_path(_straight_path())
    node._on_ego(_ego(0.0, 0.0))
    node._on_goal_cancel(Bool(data=False))  # not a cancel
    node._tick()
    speed_mmps, _steer, state, _flag = node._sent[0]
    assert speed_mmps == pytest.approx(833.0, abs=1.0)  # still driving
    assert state == 2.0


def test_new_goal_clears_cancel_latch(node):
    node._on_goal_cancel(Bool(data=True))
    node._on_goal(_ego(5.0, 0.0))   # a new valid goal re-arms tracking
    node._on_path(_straight_path())
    node._on_ego(_ego(0.0, 0.0))
    node._tick()
    speed_mmps, _steer, state, _flag = node._sent[0]
    assert speed_mmps == pytest.approx(833.0, abs=1.0)  # driving again
    assert state == 2.0


def test_steering_clamped_in_command(node):
    # ego far to the side with a hard heading -> steering would saturate;
    # command must respect max_steer_deg ([실측] 11, common.yaml 동기).
    node._on_path(_straight_path())
    node._on_ego(_ego(0.0, 5.0, yaw=-math.pi / 2))  # way off, pointing -y
    node._tick()
    _, steer_deg, _, _ = node._sent[0]
    assert abs(steer_deg) <= math.degrees(node.max_steer_rad) + 1e-6


def test_command_sign_negative_is_left(node):
    # Internal pure-pursuit geometry uses +left, but the vehicle/CAN command
    # convention is negative=left.
    node._on_path(_straight_path())
    node._on_ego(_ego(2.0, -0.2))  # path target is to ego's left
    node._tick()
    _, steer_deg, _, _ = node._sent[0]
    assert steer_deg < 0.0


def test_reselects_target_when_initial_lookahead_is_behind():
    path = [(0.0, 1.0), (-1.0, 1.0), (2.0, 1.0)]
    arclen = pp.cumulative_arclen(path)

    target, station, local_x, local_y, dist, reselected = select_forward_target(
        path, arclen, 0.0, 0.8, 0.0, 0.0, 0.0)

    assert reselected is True
    assert station > 0.8
    assert local_x > 0.05
    assert target[0] > 0.0
    assert dist > 0.0


def test_goal_approach_decelerates(node):
    # remaining 1 m < slow_radius 2 m -> v = v_target * 1/2 (>= min_speed 0.2)
    node._on_path(_straight_path())
    node._on_ego(_ego(9.0, 0.0))
    node._tick()
    speed_mmps, _, state, _ = node._sent[0]
    assert state == 2.0  # still Autonomous (not yet at goal)
    assert speed_mmps == pytest.approx(0.833 * 0.5 * 1000.0, rel=0.05)
    assert speed_mmps >= 200.0  # min_speed floor


def test_cte_pid_trim_opposes_left_offset(node):
    # cte left(+, small so the 11 deg clamp stays inactive on both ticks);
    # kp on -> internal steering moves right, so command becomes more positive
    # under the vehicle convention (negative=left, positive=right).
    node._on_path(_straight_path())
    node._on_ego(_ego(2.0, 0.02))
    node._tick()
    base_steer = node._sent[-1][1]
    node.cte_kp = 0.2
    node._tick()
    trimmed_steer = node._sent[-1][1]
    assert trimmed_steer > base_steer


# --- avoidance maneuver executor ---------------------------------------------

def _status_capture(node):
    node._statuses = []
    node.status_pub.publish = lambda m: node._statuses.append(m.data)


def test_maneuver_starts_on_nudge_and_offsets_path(node):
    from std_msgs.msg import Float32, String
    _status_capture(node)
    node._on_path(_straight_path())
    base = node._base_path
    node._on_ego(_ego(2.0, 0.0))
    node._on_obstacle_distance(Float32(data=2.0))   # 장애물 +2.0m (s_obs=4.0)
    node._on_behavior(String(data="NUDGE"))
    node._tick()
    assert node._mnv is not None
    assert node._statuses[-1] == "PASS"
    assert node.path is not base
    # hold 구간(장애물 위치 s=4.0)에서 좌측 nudge 오프셋이 입혀졌는가
    import vehicle_control.pure_pursuit as pp
    hold_y = max(p[1] for p in node.path)
    assert hold_y == pytest.approx(node.maneuver_nudge_offset_m, abs=1e-6)


def test_maneuver_starts_from_latched_obstacle_when_corridor_clears(node):
    """장애물이 좁은 회랑서 잠깐 빠져 obstacle_distance가 -1이 돼도, 최근 양수
    거리 latch로 기동을 시작한다(짧게 깜빡이는 NUDGE에도 실행기 커밋)."""
    from std_msgs.msg import Float32, String
    _status_capture(node)
    node._on_path(_straight_path())
    node._on_ego(_ego(2.0, 0.0))
    node._on_obstacle_distance(Float32(data=2.0))   # 양수 거리 수신 → latch
    node._on_obstacle_distance(Float32(data=-1.0))  # 다음 프레임 회랑서 빠짐(-1)
    node._on_behavior(String(data="NUDGE"))
    node._tick()
    assert node._mnv is not None                    # latch로 기동 시작
    assert node._statuses[-1] == "PASS"


def test_maneuver_completes_and_reverts(node):
    from std_msgs.msg import Float32, String
    _status_capture(node)
    node._on_path(_straight_path())
    base = node._base_path
    node._on_ego(_ego(2.0, 0.0))
    node._on_obstacle_distance(Float32(data=2.0))
    node._on_behavior(String(data="NUDGE"))
    node._tick()                                    # 기동 시작 (PASS)
    end_s = node._mnv["end"]
    node._on_ego(_ego(end_s + 0.5, 0.0))            # 복귀 램프 끝 너머로 점프
    node._tick()
    assert node._statuses[-1] == "DONE"
    node._on_behavior(String(data="LANE_FOLLOW"))   # FSM 완료 전이
    node._tick()
    assert node._mnv is None and node.path is base
    assert node._statuses[-1] == "IDLE"


def test_maneuver_aborts_on_obstacle_stop(node):
    from std_msgs.msg import Float32, String
    _status_capture(node)
    node._on_path(_straight_path())
    base = node._base_path
    node._on_ego(_ego(2.0, 0.0))
    node._on_obstacle_distance(Float32(data=2.0))
    node._on_behavior(String(data="OVERTAKE"))
    node._tick()
    assert node._mnv is not None
    node._on_behavior(String(data="OBSTACLE_STOP"))  # 버블 정지 -> FSM 중단
    node._tick()
    assert node._mnv is None and node.path is base


def test_same_path_republish_keeps_maneuver(node):
    from std_msgs.msg import Float32, String
    _status_capture(node)
    node._on_path(_straight_path())
    node._on_ego(_ego(2.0, 0.0))
    node._on_obstacle_distance(Float32(data=2.0))
    node._on_behavior(String(data="NUDGE"))
    node._tick()
    active = node.path
    node._on_path(_straight_path())                 # hd_path 동일 경로 재발행
    assert node.path is active and node._mnv is not None


def test_moving_window_path_republish_is_deferred_during_maneuver(node):
    from std_msgs.msg import Float32, String
    _status_capture(node)
    node._on_path(_straight_path())
    node._on_ego(_ego(2.0, 0.0))
    node._on_obstacle_distance(Float32(data=2.0))
    node._on_behavior(String(data="NUDGE"))
    node._tick()
    active = node.path

    node._on_path(_straight_path_from(1))            # hd_path ego-sliced 갱신
    assert node.path is active and node._mnv is not None
    assert node._pending_base_path is not None

    node._on_ego(_ego(node._mnv["end"] + 0.5, 0.0))
    node._tick()
    node._on_behavior(String(data="LANE_FOLLOW"))
    node._tick()
    assert node._mnv is None
    assert node._pending_base_path is None
    assert node._base_path[0] == (1.0, 0.0)


def _debug_capture(node):
    node._debug = []
    node.debug_pub.publish = lambda m: node._debug.append(
        {kv.key: kv.value for kv in m.values})


def test_maneuver_lookahead_floor_applies_with_path_ahead(node):
    """기동 중 + 전방 잔여경로 충분 → Ld가 하한(maneuver_lookahead_min_m)으로 올라간다.
    짧은 Ld의 측위잔차→과조향 증폭을 막는 수정(bag150935 -30° 포화)."""
    from std_msgs.msg import Float32, String
    _status_capture(node)
    _debug_capture(node)
    node._on_path(_straight_path())                 # 0..10 (긴 경로)
    node._on_ego(_ego(2.0, 0.0))
    node._on_obstacle_distance(Float32(data=2.0))
    node._on_behavior(String(data="NUDGE"))
    node._tick()
    assert node._mnv is not None
    # remaining = 10-2 = 8 >= 2.0+0.8 → 하한 적용
    ld = float(node._debug[-1]["lookahead_m"])
    assert ld >= node.maneuver_lookahead_min_m - 1e-6


def test_maneuver_lookahead_floor_off_on_short_path(node):
    """기동 중이라도 전방 잔여경로가 부족하면 하한 미적용(평상 Ld 유지). 짧은/소멸 경로서
    긴 Ld가 타깃을 경로끝/뒤로 보내 후방가드 풀락(시작 우회전)을 거는 0624 롤백 회귀 방지."""
    from std_msgs.msg import Float32, String
    _status_capture(node)
    _debug_capture(node)
    node._on_path(_straight_path_from(0, end=4))     # 0..4 (짧은 경로)
    node._on_ego(_ego(2.0, 0.0))                     # remaining = 2.0 < 2.0+0.8
    node._on_obstacle_distance(Float32(data=2.0))
    node._on_behavior(String(data="NUDGE"))
    node._tick()
    assert node._mnv is not None                     # 기동은 시작
    ld = float(node._debug[-1]["lookahead_m"])
    assert ld < node.maneuver_lookahead_min_m        # 하한으로 안 올라감(평상 Ld)


# --- new lateral terms: sign locks (item 2 lane-follow, item 7 heading) -------
def test_heading_error_sign_left_is_positive():
    # 경로가 현재 헤딩보다 좌측(+30°)으로 향함 -> heading_error>0 (좌 = 내부조향 + 방향).
    assert heading_error(math.radians(30), 0.0) > 0
    assert heading_error(math.radians(-30), 0.0) < 0
    assert abs(heading_error(0.0, 0.0)) < 1e-9
    # wrap: +170° 헤딩에서 -170° 경로접선 -> 실제 차이는 +20°(좌), 부호 유지.
    assert heading_error(math.radians(-170), math.radians(170)) > 0


def test_lateral_lane_offset_right_drift_shifts_target_left():
    # 실차확정 부호: 우드리프트 -> lane_dev<0, lane_dev_sign=+1 -> 타깃을 좌법선 +(좌)로.
    off = lateral_lane_offset(-0.4, 1.0, 0.0, 1.0, 1.0)
    assert off > 0    # 좌로 시프트 -> PP 좌조향 -> 우드리프트 교정(음의 피드백)
    assert lateral_lane_offset(0.4, 1.0, 0.0, 1.0, 1.0) < 0   # 좌드리프트면 반대


def test_lateral_lane_offset_clamp_and_lowpass():
    assert lateral_lane_offset(-10.0, 1.0, 0.0, 1.0, 0.5) == pytest.approx(0.5)  # 클램프
    assert lateral_lane_offset(-1.0, 1.0, 0.0, 0.2, 1.0) == pytest.approx(0.2)   # 1스텝=20%


def test_lane_follow_right_drift_commands_left_steer(node):
    # 통합 부호: 우드리프트(lane_dev<0) -> 명령 조향 음수(좌). command_steer_deg = -delta.
    node.lane_follow_enable = True
    node.lane_dev_sign = 1.0
    node.lane_offset_alpha = 1.0
    node.lane_offset_max_m = 1.0
    node.lane_dev = -0.4
    node._last_lane_time = node.get_clock().now()
    node._on_path(_straight_path())
    node._on_ego(_ego(2.0, 0.0, 0.0))
    node._tick()
    assert node._sent, "command expected"
    steer_deg = node._sent[-1][1]
    assert steer_deg < 0, "우드리프트 -> 좌조향(명령 음수) 기대, got %.3f" % steer_deg


def test_lane_follow_offset_decays_when_stale(node):
    # 차선 끊김: 보정량이 0으로 감쇠해야 한다(낡은 횡바이어스 유지 금지, item 8).
    node.lane_follow_enable = True
    node._lane_offset = 0.5
    node.lane_offset_alpha = 0.5
    node.lane_dev = None              # 신선한 차선 없음
    node._on_path(_straight_path())
    node._on_ego(_ego(2.0, 0.0, 0.0))
    node._tick()
    assert abs(node._lane_offset) < 0.5   # 감쇠
