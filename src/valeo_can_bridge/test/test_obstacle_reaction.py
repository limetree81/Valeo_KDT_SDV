# WIP — SIL/단위테스트 수준, 실차 미검증
"""obstacle_reaction_node gate tests (in-process, no DDS round-trip).

Callbacks are invoked directly and publishers are captured; time.monotonic is
monkeypatched so timeout logic is deterministic. Covers: yolo distance gate
with hysteresis, detection-timeout stop, FSM STOP mode forcing stop (MRM path),
LIDAR_ONLY mode ignoring /detections and gating on the lidar corridor, and
/obstacle_stop_active mirroring for the behavior FSM.
"""

import math
import struct

import pytest
import rclpy
from std_msgs.msg import Float32MultiArray, String
from sensor_msgs.msg import PointCloud2, PointField

from valeo_can_bridge import obstacle_reaction_node as orn


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(monkeypatch):
    fake = {"t": 100.0}
    monkeypatch.setattr(orn.time, "monotonic", lambda: fake["t"])
    n = orn.ObstacleReactionNode()
    n._fake_t = fake
    n._cmds = []
    n._stops = []
    n._candidates = []
    n._nudges = []
    n._opps = []
    n._cmd_pub.publish = lambda m: n._cmds.append(list(m.data))
    n._dist_pub.publish = lambda m: None
    n._stop_active_pub.publish = lambda m: n._stops.append(bool(m.data))
    n._candidate_pub.publish = lambda m: n._candidates.append(bool(m.data))
    n._nudge_pub.publish = lambda m: n._nudges.append(bool(m.data))
    n._opp_pub.publish = lambda m: n._opps.append(bool(m.data))
    yield n
    n.destroy_node()


def _cmd(speed_mmps=833.0, steer=2.0):
    m = Float32MultiArray()
    m.data = [speed_mmps, steer, 2.0, 0.0]
    return m


def _det(dist_m, cls_id=0.0, conf=0.9):
    m = Float32MultiArray()
    m.data = [cls_id, dist_m, 0.0, conf]
    return m


def _cloud(points_xy):
    """Minimal xy PointCloud2 (float32 x,y fields) in the laser frame."""
    msg = PointCloud2()
    msg.height = 1
    msg.width = len(points_xy)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 8
    msg.row_step = 8 * len(points_xy)
    msg.data = b"".join(struct.pack("<ff", x, y) for x, y in points_xy)
    msg.is_dense = True
    return msg


def test_pass_through_without_obstacle(node):
    node._on_detection(_det(10.0))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 833.0
    assert node._stops[-1] is False


def test_yolo_stop_and_hysteresis_release(node):
    node._on_detection(_det(1.5))           # inside stop (2.0)
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0 and node._cmds[-1][2] == 4.0
    assert node._stops[-1] is True
    node._on_detection(_det(2.5))           # between stop and release -> hold
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0
    node._on_detection(_det(3.5))           # beyond release (3.0) -> resume
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 833.0


def test_detection_timeout_stops(node):
    node._on_detection(_det(10.0))
    node._fake_t["t"] += 1.0                 # > detection_timeout_s (0.4)
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0
    assert node._stops[-1] is True
    node._on_detection(_det(10.0))           # perception resumes
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 833.0


def test_fsm_stop_mode_forces_stop(node):
    node._on_detection(_det(10.0))           # no obstacle at all
    node._on_mode(String(data="STOP"))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0 and node._cmds[-1][2] == 4.0
    assert node._stops[-1] is True


def test_lidar_corridor_gates(node):
    node._on_detection(_det(10.0))           # yolo sees nothing close
    node._on_lidar(_cloud([(1.0, 0.1), (5.0, 0.0), (1.0, 2.0)]))  # 1.0m in corridor
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0          # min(lidar 1.0, yolo 10.0) <= 2.0


def test_lidar_only_mode_ignores_detections(node):
    node._on_mode(String(data="LIDAR_ONLY"))
    node._on_detection(_det(0.5))            # yolo says obstacle, but camera-dead mode
    node._on_lidar(_cloud([(8.0, 0.0)]))     # lidar corridor clear
    node._fake_t["t"] += 0.5                 # /detections would have timed out
    node._on_lidar(_cloud([(8.0, 0.0)]))     # lidar heartbeat fresh
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 833.0        # drives: no det-timeout, no yolo gate


def test_lidar_only_mode_lidar_timeout_stops(node):
    node._on_mode(String(data="LIDAR_ONLY"))
    node._on_lidar(_cloud([(8.0, 0.0)]))
    node._fake_t["t"] += 2.0                 # > lidar_timeout_s (1.0)
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0


# --- 회피 기동(NUDGE/OVERTAKE) 판정·버블 게이팅 ------------------------------

def test_maneuver_flags_true_when_side_corridors_clear(node):
    # 중앙 회랑 3.5m 장애물(우측 치우침), stop 거리 밖이지만 회피 후보로는 충분히 가까움.
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(3.5, -0.2)]))
    node._on_cmd(_cmd())
    assert node._stops[-1] is False
    assert node._candidates[-1] is True
    assert node._nudges[-1] is True and node._opps[-1] is True


def test_maneuver_flags_publish_without_raw_cmd(node):
    # cmd_raw가 잠깐 멈춰도 FSM의 회피 가능 입력은 timer 경로로 유지돼야 한다.
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(3.5, -0.2)]))
    node._tick_maneuver_flags()
    assert node._candidates[-1] is True
    assert node._nudges[-1] is True and node._opps[-1] is True


def test_maneuver_flags_false_beyond_trigger_distance(node):
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(6.0, -0.2)]))
    node._on_cmd(_cmd())
    assert node._candidates[-1] is False
    assert node._nudges[-1] is False and node._opps[-1] is False


def test_maneuver_preempts_stop_when_side_corridor_clear(node):
    # stop 거리 안이지만 회피 가능하면 final cmd는 먼저 0으로 덮지 않고 FSM 트리거만 올린다.
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(1.8, -0.2)]))
    node._on_cmd(_cmd())
    assert node._stops[-1] is True
    assert node._cmds[-1][0] == 833.0 and node._cmds[-1][2] == 2.0


def test_maneuver_flags_false_when_side_occupied(node):
    # 벽이 좌측으로 y=+1.0까지 이어짐 -> nudge 회랑(0.15~1.05)과 overtake
    # 회랑(0.55~1.45) 둘 다 점유
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(2.0, -0.2), (2.0, 0.4), (2.0, 1.0)]))
    node._on_cmd(_cmd())
    assert node._nudges[-1] is False and node._opps[-1] is False


def test_maneuver_flags_false_without_lidar(node):
    # yolo만 장애물을 봄 -> 측방 여유를 확인할 수 없으니 기동 불가(정지-대기)
    node._on_detection(_det(1.5))
    node._on_cmd(_cmd())
    assert node._nudges[-1] is False and node._opps[-1] is False


def test_yolo_angle_blocks_occupied_side_corridor(node):
    # YOLO가 좌측 회피 회랑(y~=0.6m)에 객체를 본 경우 LiDAR clear만으로 회피하지 않는다.
    det = _det(2.0)
    det.data[2] = 17.5
    node._on_detection(det)
    node._on_lidar(_cloud([(2.0, -0.2)]))
    node._on_cmd(_cmd())
    assert node._nudges[-1] is False and node._opps[-1] is False


def test_maneuver_flags_false_when_too_close(node):
    # 1.0m < min_trigger(1.5m): 조향한계상 비킬 거리 부족 -> 기동 불가
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(1.0, 0.0)]))
    node._on_cmd(_cmd())
    assert node._nudges[-1] is False and node._opps[-1] is False


def test_obstacle_stop_releases_on_fresh_empty_lidar(node):
    node._on_lidar(_cloud([(1.0, 0.0)]))
    node._on_cmd(_cmd())
    assert node._stops[-1] is True
    node._on_lidar(_cloud([]))
    node._on_cmd(_cmd())
    assert node._stops[-1] is False
    assert node._cmds[-1][0] == 833.0


def test_obstacle_stop_holds_when_perception_stale(node):
    node._on_lidar(_cloud([(1.0, 0.0)]))
    node._on_cmd(_cmd())
    assert node._stops[-1] is True
    node._fake_t["t"] += 2.0
    node._on_cmd(_cmd())
    assert node._stops[-1] is True
    assert node._cmds[-1][0] == 0.0


def test_maneuver_mode_uses_bubble_not_corridor(node):
    # NUDGE 중: 중앙 회랑 1.0m 점(평시면 정지)이라도 버블(0.6m) 밖이면 통과
    node._on_detection(_det(10.0))
    node._on_behavior(String(data="NUDGE"))
    node._on_lidar(_cloud([(1.0, 0.0)]))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 833.0
    assert node._stops[-1] is False


def test_maneuver_bubble_hit_stops(node):
    # NUDGE 중 전방 버블(x<=0.6, |y|<=0.30) 점유 -> 즉시 정지(기동 중단 신호)
    node._on_detection(_det(10.0))
    node._on_behavior(String(data="NUDGE"))
    node._on_lidar(_cloud([(0.4, 0.1)]))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0 and node._cmds[-1][2] == 4.0
    assert node._stops[-1] is True
    # 옆을 스치는 점(횡 0.5m)은 버블 밖 -> 통과 유지
    node._on_lidar(_cloud([(0.4, -0.5)]))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 833.0
