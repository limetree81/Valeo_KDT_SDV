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
    node._on_detection(_det(1.5))           # stop band (1.0..2.0) -> debounced, not yet
    node._on_cmd(_cmd())
    assert node._stops[-1] is False         # enter 디바운스 미충족
    node._fake_t["t"] += 0.3                 # > enter_hold_s(0.25), < det_timeout(0.4)
    node._on_detection(_det(1.5))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0 and node._cmds[-1][2] == 4.0
    assert node._stops[-1] is True          # 지속 → STOP
    node._on_detection(_det(2.5))           # between stop and release -> hold
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0
    # 게이트 거리 중앙값 창(0.3s) 경과 후 release — 단일틱 원거리 스파이크 헛해제 방지용 평활.
    node._fake_t["t"] += 0.4
    node._on_detection(_det(3.5))           # beyond release (3.0) -> resume
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 833.0


def _det_angle(dist_m, angle_deg, cls_id=0.0, conf=0.9):
    m = Float32MultiArray()
    m.data = [cls_id, dist_m, angle_deg, conf]
    return m


def test_offcenter_yolo_stops_with_wide_corridor(node):
    # 1.5m, 15° → y≈0.39m: LiDAR용 corridor_half(0.30)면 회랑 밖이라 무시됐으나
    # YOLO 전용 넓은 회랑(0.9)으로는 경로상 물체로 잡혀 정지해야 한다('봤는데 안 멈춤' 회귀).
    node._on_detection(_det_angle(1.5, 15.0))
    node._on_cmd(_cmd())
    assert node._stops[-1] is False              # enter 디바운스 미충족
    node._fake_t["t"] += 0.3                       # > enter_hold_s(0.25), < det_timeout(0.4)
    node._on_detection(_det_angle(1.5, 15.0))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0 and node._stops[-1] is True

    # 좁은 LiDAR 회랑(0.30)으로 되돌리면 같은 오프셋 검출은 회랑 밖이라 무시 = 정지 안 함(버그 재현).
    node._yolo_corridor_half = 0.30
    node._obstacle_stop = False
    node._near_since = None
    node._fake_t["t"] += 0.3
    node._on_detection(_det_angle(1.5, 15.0))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 833.0 and node._stops[-1] is False


def test_emergency_distance_stops_immediately(node):
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(0.8, 0.0)]))    # <= emergency_dist(1.0) -> 디바운스 우회 즉시정지
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0 and node._stops[-1] is True


def test_single_scan_blip_no_stop(node):
    # ~1.9m 단일 라이다 스파이크: 진입 디바운스 미달 → stop 안 함(stop-go 깜빡임 제거)
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(1.9, 0.0)]))    # 스파이크 1스캔
    node._on_cmd(_cmd())
    assert node._stops[-1] is False
    node._fake_t["t"] += 0.12                # 1스캔 뒤
    node._on_lidar(_cloud([(8.0, 0.0)]))    # 다음 스캔 깨끗
    node._on_cmd(_cmd())
    assert node._stops[-1] is False          # 끝까지 stop 없음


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
    node._on_lidar(_cloud([(1.0, 0.1), (5.0, 0.0), (1.0, 2.0)]))  # ~1.0m in corridor
    node._on_cmd(_cmd())                      # 진입 디바운스 미충족(거리 ~1.005m > emergency 1.0)
    node._fake_t["t"] += 0.3
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(1.0, 0.1), (5.0, 0.0), (1.0, 2.0)]))
    node._on_cmd(_cmd())
    assert node._cmds[-1][0] == 0.0          # min(lidar ~1.0, yolo 10.0) 지속 → stop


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


def test_person_in_path_suppresses_avoidance(node):
    # 보행자 안전: 전방 경로에 사람(person)이면 회피(nudge/opp) 금지 → OBSTACLE_STOP 유지(정지).
    # 차량(car)이면 기존대로 회피 허용. bag112126 회귀(사람 정중앙인데 회피로 통과하던 버그).
    node._on_detection(_det_angle(3.0, 0.0, cls_id=0.0))   # person, 정중앙 3.0m
    node._on_lidar(_cloud([(3.5, -0.2)]))                   # 측방 clear → 원래라면 회피 가능
    node._on_cmd(_cmd())
    assert node._candidates[-1] is True                     # 장애물 후보로는 인식(정지 유지)
    assert node._nudges[-1] is False and node._opps[-1] is False  # ★사람이라 회피 금지

    node._on_detection(_det_angle(3.0, 0.0, cls_id=2.0))   # 같은 기하, 차량(car)
    node._on_lidar(_cloud([(3.5, -0.2)]))
    node._on_cmd(_cmd())
    assert node._nudges[-1] is True                         # 차량은 회피 허용(영향 없음)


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
    node._on_cmd(_cmd())                      # ~1.81m: 진입 디바운스 미충족
    node._fake_t["t"] += 0.3
    node._on_detection(_det(10.0))
    node._on_lidar(_cloud([(1.8, -0.2)]))
    node._on_cmd(_cmd())
    assert node._stops[-1] is True
    assert node._cmds[-1][0] == 833.0 and node._cmds[-1][2] == 2.0


@pytest.mark.skip(reason="2026-06-23 데모: 대향 무시·항상 좌측 회피로 변경(nudge=candidate). 옆 점유로 nudge 막던 동작 제거 — 대향 인식 복구 시 unskip")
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


@pytest.mark.skip(reason="2026-06-23 데모: 대향 무시·항상 좌측 회피로 변경. YOLO 옆 점유 차단 제거 — 대향 인식 복구 시 unskip")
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
    # 게이트 중앙값 창(0.3s) 경과 후 빈 라이다 해제 — 옛 근거리 표본이 창에서 빠진 뒤 release.
    node._fake_t["t"] += 0.4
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
