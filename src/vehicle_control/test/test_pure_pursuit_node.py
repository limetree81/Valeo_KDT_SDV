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

from vehicle_control.pure_pursuit_node import PurePursuitNode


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


def test_steering_clamped_in_command(node):
    # ego far to the side with a hard heading -> steering would saturate;
    # command must respect max_steer_deg ([실측] 11, common.yaml 동기).
    node._on_path(_straight_path())
    node._on_ego(_ego(0.0, 5.0, yaw=-math.pi / 2))  # way off, pointing -y
    node._tick()
    _, steer_deg, _, _ = node._sent[0]
    assert abs(steer_deg) <= math.degrees(node.max_steer_rad) + 1e-6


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
    # kp on -> steering more negative (right) than kp off.
    node._on_path(_straight_path())
    node._on_ego(_ego(2.0, 0.02))
    node._tick()
    base_steer = node._sent[-1][1]
    node.cte_kp = 0.2
    node._tick()
    trimmed_steer = node._sent[-1][1]
    assert trimmed_steer < base_steer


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
