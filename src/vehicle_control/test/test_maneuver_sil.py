# WIP — SIL/단위테스트 수준, 실차 미검증
"""NUDGE/OVERTAKE 회피 기동 SIL 폐루프 테스트.

네 개의 실제 노드 클래스를 결정적으로 합성한다 (DDS/executor 없음):

  pure_pursuit(실행기) -> obstacle_reaction(게이트) -> sil_vehicle_sim
        ^                        |  stop_active / nudge_possible / opposite_clear
        |  /behavior_state       v
        +------------------ behavior_fsm

월드 좌표의 정적 장애물 점들을 매 스텝 ego 프레임으로 변환해 /lidar_obstacles로
주입한다(가짜 클러스터러). 검증:
  - 장애물 앞 정지(OBSTACLE_STOP) -> 게이트 판정으로 NUDGE/OVERTAKE 전이
  - 기동 경로로 장애물을 통과(최소 이격 실측 단언 — 차폭 절반 0.275m 이상)
  - RESUME -> LANE_FOLLOW 복귀 후 목적지 정지
  - 버블 비상정지 미발동(정상 시나리오에서 기동이 중단되지 않음)

장애물 폭은 데모 현실 수준(0.2~0.6m 상자)이다. 차로 전폭(0.9m)을 막는 벽은
조향한계 11°(최소회전반경 3.1m)와 정지거리 2.0m 조합으로는 도움닫기가 부족해
기동 자체가 기하적으로 빠듯하다 — 실차 한계로 eng-note에 기록.
"""

import math
import struct

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32MultiArray

from vehicle_control import pure_pursuit as pp
from vehicle_control.pure_pursuit_node import PurePursuitNode
from vehicle_control.sil_vehicle_sim import SilVehicleSim
from valeo_can_bridge.obstacle_reaction_node import ObstacleReactionNode
from valeo_can_bridge.behavior_fsm_node import BehaviorFsmNode


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _path_msg(length=16.0, step=0.2):
    msg = Path()
    pts = []
    for i in range(int(length / step) + 1):
        ps = PoseStamped()
        ps.pose.position.x = i * step
        ps.pose.position.y = 0.0
        msg.poses.append(ps)
        pts.append((i * step, 0.0))
    return pts, msg


def _cloud(points_xy):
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


def _ego_frame(world_pts, x, y, th):
    c, s = math.cos(th), math.sin(th)
    out = []
    for wx, wy in world_pts:
        dx, dy = wx - x, wy - y
        out.append((c * dx + s * dy, -s * dx + c * dy))
    return out


def _arr(data):
    m = Float32MultiArray()
    m.data = [float(v) for v in data]
    return m


def _run_scenario(obstacle_pts, steps=1600):
    """폐루프 실행. (behaviors, min_clearance, stop_seen, bubble_stops, sim) 반환."""
    path_pts, path_msg = _path_msg()

    ctl = PurePursuitNode()
    gate = ObstacleReactionNode()
    fsm = BehaviorFsmNode()
    fsm.event_log_path = ""          # 테스트에선 영속 CSV 끔
    sim = SilVehicleSim()

    bus = {"cmd": None, "ego": None}
    behaviors = []
    bubble_stops = {"n": 0}

    # 손배선 (결정적, DDS 없음)
    ctl.error_pub.publish = lambda m: None
    ctl.status_pub.publish = lambda m: fsm._on_mnv_status(m)
    ctl.cmd_pub.publish = lambda m: gate._on_cmd(m)
    gate._cmd_pub.publish = lambda m: bus.__setitem__("cmd", list(m.data))
    gate._dist_pub.publish = lambda m: ctl._on_obstacle_distance(m)
    gate._stop_active_pub.publish = lambda m: fsm._on_obstacle(m)
    gate._candidate_pub.publish = lambda m: fsm._on_candidate(m)
    gate._nudge_pub.publish = lambda m: fsm._on_nudge(m)
    gate._opp_pub.publish = lambda m: fsm._on_opp(m)
    gate._wall_pub.publish = lambda m: ctl._on_wall_span(m)   # 벽 span -> straddle 기동
    fsm.mode_pub.publish = lambda m: gate._on_mode(m)

    def _fan_behavior(m):
        gate._on_behavior(m)
        ctl._on_behavior(m)
        if not behaviors or behaviors[-1] != m.data:
            behaviors.append(m.data)
    fsm.behavior_pub.publish = _fan_behavior
    fsm.event_pub.publish = lambda m: None

    _orig_gate_stop = gate._publish_stop

    def _count_bubble(steer, *args, **kwargs):
        if gate._behavior in ("NUDGE", "OVERTAKE", "RESUME") and gate._bubble_hit:
            bubble_stops["n"] += 1
        _orig_gate_stop(steer, *args, **kwargs)
    gate._publish_stop = _count_bubble

    sim.ego_pub.publish = lambda m: bus.__setitem__("ego", m)
    sim.marker_pub.publish = lambda m: None
    sim.tf_broadcaster.sendTransform = lambda *a, **k: None

    ctl._on_path(path_msg)
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0

    min_clear = float("inf")
    stop_seen = 0
    try:
        for _ in range(steps):
            sim._step()
            assert math.isfinite(sim.x) and math.isfinite(sim.y)
            ctl._on_ego(bus["ego"])
            gate._on_lidar(_cloud(_ego_frame(obstacle_pts, sim.x, sim.y, sim.theta)))
            fsm._evaluate()
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
                if int(round(bus["cmd"][2])) == 4:
                    stop_seen += 1
            clear = min(math.hypot(ox - sim.x, oy - sim.y) for ox, oy in obstacle_pts)
            min_clear = min(min_clear, clear)
    finally:
        for n in (ctl, gate, fsm, sim):
            n.destroy_node()
    return behaviors, min_clear, stop_seen, bubble_stops["n"], sim


def test_nudge_passes_partial_obstacle():
    # 우측 치우침 0.2m 폭 장애물(상자) — 중앙 회랑은 막고 nudge 회랑(좌 0.6m)은 빔
    obstacle = [(6.0, -0.3), (6.0, -0.2), (6.0, -0.1), (6.1, -0.2)]
    behaviors, min_clear, stop_seen, bubbles, sim = _run_scenario(obstacle)

    assert "OBSTACLE_STOP" in behaviors, behaviors
    assert "NUDGE" in behaviors, behaviors
    assert "OVERTAKE" not in behaviors, behaviors      # nudge가 가능하면 nudge 우선
    assert "RESUME" in behaviors, behaviors
    assert behaviors[-1] == "LANE_FOLLOW", behaviors   # 기동 후 차선 추종 복귀
    assert bubbles == 0, "비상 버블이 발동함(기동 기하 실패): %d회" % bubbles
    # 충돌 없음: 차체 반폭 0.275m + 여유. 실측값은 eng-note에 기록.
    assert min_clear > 0.35, "최소 이격 %.3fm — 충돌 위험" % min_clear
    assert sim.x > 14.5, "장애물을 통과해 완주하지 못함: x=%.2f" % sim.x
    assert stop_seen > 0, "목적지 정지 명령 없음"
    print("\n[SIL 실측] NUDGE 최소 이격: %.3f m" % min_clear)


@pytest.mark.skip(reason="2026-06-23 데모: 대향 무시·항상 NUDGE(nudge=candidate)로 OVERTAKE 결정 경로 미사용 — 대향 인식 복구 시 unskip")
def test_overtake_passes_blocking_obstacle():
    # 0.4m 폭 장애물 — 중앙·nudge 회랑을 막고 overtake 회랑(좌 1.0m)만 빔.
    # (0.6m 폭부터는 정지거리 2.0m + 조향한계 11°로 도움닫기가 부족 — 아래
    #  test_overtake_infeasible_geometry_aborts_safely 가 그 한계 동작을 고정.)
    obstacle = [(6.0, y / 10.0) for y in range(-2, 3)]   # y=-0.2..+0.2
    behaviors, min_clear, stop_seen, bubbles, sim = _run_scenario(obstacle)

    assert "OBSTACLE_STOP" in behaviors, behaviors
    assert "OVERTAKE" in behaviors, behaviors
    assert "NUDGE" not in behaviors, behaviors          # nudge 회랑은 막혀 있음
    assert "RESUME" in behaviors, behaviors
    assert behaviors[-1] == "LANE_FOLLOW", behaviors
    assert bubbles == 0, "비상 버블이 발동함(기동 기하 실패): %d회" % bubbles
    assert min_clear > 0.35, "최소 이격 %.3fm — 충돌 위험" % min_clear
    assert sim.x > 14.5, "장애물을 통과해 완주하지 못함: x=%.2f" % sim.x
    assert stop_seen > 0, "목적지 정지 명령 없음"
    print("\n[SIL 실측] OVERTAKE 최소 이격: %.3f m" % min_clear)


@pytest.mark.skip(reason="2026-06-23 데모: 대향 무시·항상 NUDGE로 OVERTAKE 결정 경로 미사용 — 대향 인식 복구 시 unskip")
def test_overtake_wider_obstacle_passes_with_early_trigger():
    # 0.6m 폭: 예전 stop-distance 기반 트리거(2m)에서는 도움닫기가 부족해 버블 중단됐지만,
    # 4m 후보 트리거에서는 일찍 OVERTAKE를 시작해 통과해야 한다.
    obstacle = [(6.0, y / 10.0) for y in range(-3, 4)]   # y=-0.3..+0.3
    behaviors, min_clear, stop_seen, bubbles, sim = _run_scenario(obstacle)

    assert "OVERTAKE" in behaviors, behaviors            # 시도는 한다
    assert "RESUME" in behaviors, behaviors
    assert behaviors[-1] == "LANE_FOLLOW", behaviors
    assert bubbles == 0, "비상 버블이 발동함(기동 기하 실패): %d회" % bubbles
    assert min_clear > 0.35, "최소 이격 %.3fm — 충돌 위험" % min_clear
    assert sim.x > 14.5, "장애물을 통과해 완주하지 못함: x=%.2f" % sim.x
    assert stop_seen > 0, "목적지 정지 명령 없음"
    print("\n[SIL 실측] 조기 OVERTAKE(0.6m 장애물) 최소 이격: %.3f m" % min_clear)


def _parked_run():
    """우측 차로로 삐져나온(y -0.6~-0.2) 주차차 3대 연속: x 4~6, 7~9, 10~12 (갭 1m)."""
    pts = []
    for x0 in (4.0, 7.0, 10.0):
        for dx in (0.0, 0.5, 1.0, 1.5, 2.0):
            for y in (-0.6, -0.4, -0.2):
                pts.append((x0 + dx, y))
    return pts


@pytest.mark.skip(reason="2026-06-23 벽 straddle 비활성(단순 nudge로 롤백) — 재설계 후 복구 예정")
def test_wall_straddle_passes_parked_run():
    # 연속 3대(벽 [4,12]) — straddle 목표경로(중앙선) 비었으므로 한 번에 OVERTAKE로 통과.
    # 3대 벽 straddle은 ~13m 기동이라 단일장애물보다 긴 sim 필요.
    behaviors, min_clear, stop_seen, bubbles, sim = _run_scenario(_parked_run(), steps=1200)
    assert "OBSTACLE_STOP" in behaviors, behaviors
    assert "OVERTAKE" in behaviors, behaviors          # 벽 = straddle(OVERTAKE 경로)로 발화
    assert behaviors[-1] == "LANE_FOLLOW", behaviors   # 마지막 차 너머에서 복귀
    assert bubbles == 0, "비상 버블 발동(기동 기하 실패): %d회" % bubbles
    assert min_clear > 0.35, "최소 이격 %.3fm — 충돌 위험" % min_clear
    assert sim.x > 14.5, "벽을 통과해 완주 못함: x=%.2f" % sim.x
    print("\n[SIL 실측] 벽 straddle(3대) 최소 이격: %.3f m" % min_clear)


@pytest.mark.skip(reason="2026-06-23 벽 straddle 비활성(단순 nudge로 롤백) — 재설계 후 복구 예정")
def test_wall_blocked_by_oncoming_stays_stopped():
    # 같은 벽 + straddle 경로(y≈+0.9)에 대향 장애물 -> straddle 불가 -> 정지-대기.
    obstacle = _parked_run() + [(8.0, 0.9), (8.5, 0.9), (7.5, 0.9)]
    behaviors, min_clear, stop_seen, bubbles, sim = _run_scenario(obstacle, steps=600)
    assert "OBSTACLE_STOP" in behaviors, behaviors
    assert "OVERTAKE" not in behaviors, behaviors       # 대향 막힘 -> straddle 안 함
    assert behaviors[-1] == "OBSTACLE_STOP", behaviors
    assert sim.x < 4.5, "정지-대기 안 지키고 전진: x=%.2f" % sim.x


@pytest.mark.skip(reason="2026-06-23 벽 straddle 비활성(단순 nudge로 롤백) — 재설계 후 복구 예정")
def test_blocked_both_sides_stays_stopped():
    # 양측까지 막힌 벽(전폭) — 기동 불가 -> 정지-대기 유지(pivot 결정)
    obstacle = [(6.0, y / 10.0) for y in range(-5, 16)]  # y=-0.5..+1.5
    behaviors, min_clear, stop_seen, bubbles, sim = _run_scenario(obstacle, steps=600)

    assert "OBSTACLE_STOP" in behaviors, behaviors
    assert "NUDGE" not in behaviors and "OVERTAKE" not in behaviors, behaviors
    assert behaviors[-1] == "OBSTACLE_STOP", behaviors
    assert sim.x < 4.5, "정지-대기를 지키지 않고 전진함: x=%.2f" % sim.x
