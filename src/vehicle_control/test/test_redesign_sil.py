# WIP — SIL 검증, 실차 미검증
"""재설계 검증 SIL: GPS 튐 내성 / 헤딩방향 차로중심선만 매칭 / 차선없는 좌·우회전.

lane_correct(ego-스냅) OFF + pure_pursuit lane_follow(타깃 시프트) 단일 횡루프 구조에서
사용자 3대 질문을 결정적으로(손배선, DDS/맵/카메라 없음) 검증한다:

  Q1. GPS가 튀어도 차로중심 추종이 되는지 — 컨트롤러가 보는 ego에 횡방향 GPS bias를
      주입하되 카메라 lane_dev는 TRUE 횡편차를 보고. lane_follow ON/OFF의 TRUE 횡오차 비교.
  Q2. 헤딩 방향의 차로중심선만 매칭되는지 — 대향(180°) 링크가 기하적으로 더 가까워도
      헤딩 게이팅이 배제하는지(route_graph.nearest_link, odom_to_ego._lane_corrected_xy).
  Q3. 차선이 없는 좌/우회전이 잘 되는지 — lane_dev 미수신(차선 없음) 상태에서 곡선
      reference_path를 pure pursuit가 완주하는지.

부호 모델(실차확정, common.yaml:304): 차가 우드리프트(heading +x 기준 y<0)면 lane_dev<0.
즉 lane_dev = TRUE 좌+ 횡위치(y_true). lane_dev_sign=1.0.
"""

import math

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float32, Float32MultiArray

from vehicle_control import pure_pursuit as pp
from vehicle_control.pure_pursuit_node import PurePursuitNode
from vehicle_control.sil_vehicle_sim import SilVehicleSim


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _quat_zw(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _ego_msg(x, y, yaw):
    ps = PoseStamped()
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    z, w = _quat_zw(yaw)
    ps.pose.orientation.z = z
    ps.pose.orientation.w = w
    return ps


def _arr(data):
    m = Float32MultiArray()
    m.data = [float(v) for v in data]
    return m


def _path_msg(points):
    msg = Path()
    for (x, y) in points:
        ps = PoseStamped()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        msg.poses.append(ps)
    return msg


def _silence(node):
    for name in ("cmd_pub", "error_pub", "status_pub", "debug_pub"):
        pub = getattr(node, name, None)
        if pub is not None:
            pub.publish = lambda m: None


# ----------------------------------------------------------------------------
# Q1. GPS 튐 내성: lane_follow가 카메라(차로중심)를 추종, 튀는 ego를 추종하지 않음
# ----------------------------------------------------------------------------
def _run_gps_bias(bias_fn, lane_follow, steps=1600):
    """직선 차로중심(y=0). 컨트롤러가 보는 ego.y에 bias_fn(i)를 더해 GPS 튐을 모사.
    lane_dev = TRUE y (카메라는 실제 횡편차를 봄). TRUE 횡오차 이력을 반환."""
    path_pts = [(x * 0.2, 0.0) for x in range(int(30.0 / 0.2) + 1)]
    ctl = PurePursuitNode()
    sim = SilVehicleSim()
    ctl.lane_follow_enable = bool(lane_follow)
    ctl.lane_dev_sign = 1.0
    bus = {"cmd": None}
    _silence(ctl)
    ctl.cmd_pub.publish = lambda m: bus.__setitem__("cmd", list(m.data))
    sim.ego_pub.publish = lambda m: None
    sim.odom_pub.publish = lambda m: None
    sim.marker_pub.publish = lambda m: None
    sim.tf_broadcaster.sendTransform = lambda *a, **k: None

    ctl._on_path(_path_msg(path_pts))
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    true_cte = []
    try:
        for i in range(steps):
            sim._step()
            # 컨트롤러가 보는 ego: TRUE + 횡 GPS bias
            ctl._on_ego(_ego_msg(sim.x, sim.y + bias_fn(i), sim.theta))
            if lane_follow:
                ctl._on_lane(Float32(data=float(sim.y)))  # 카메라 = TRUE 횡편차
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            true_cte.append(sim.y)  # TRUE 차로중심(y=0) 대비 횡오차
            assert math.isfinite(sim.x) and math.isfinite(sim.y)
    finally:
        ctl.destroy_node()
        sim.destroy_node()
    return true_cte


def test_q1_gps_sustained_bias_lane_follow_halves_true_error():
    """지속 GPS bias +0.5m. lane_follow OFF면 TRUE가 bias만큼 끌려가고, ON이면 절반 이하."""
    bias = lambda i: 0.5 if i > 300 else 0.0
    off = _run_gps_bias(bias, lane_follow=False)
    on = _run_gps_bias(bias, lane_follow=True)
    ss_off = sum(off[-200:]) / 200.0   # 정상상태 TRUE y
    ss_on = sum(on[-200:]) / 200.0
    print("\n[Q1 지속bias +0.5] TRUE 정상상태 횡오차: lane_follow OFF=%.3f m, ON=%.3f m"
          % (ss_off, ss_on))
    # OFF: 컨트롤러가 튀는 ego를 믿고 반대로 조향 -> 차가 실제로 bias만큼 차로중심을 벗어남
    assert abs(ss_off) > 0.4, "OFF인데 GPS bias가 TRUE에 안 실림: %.3f" % ss_off
    # ON: lane_follow가 지속 bias를 "약 절반"으로 줄인다(해석적으로 TRUE -> -bias/2).
    #   완전 제거가 아님 — pursuit가 여전히 bias 섞인 ego로 기하를 푼다(한계, eng-note 기록).
    assert 0.35 * abs(ss_off) <= abs(ss_on) <= 0.6 * abs(ss_off), \
        "지속 bias 억제가 예상(약 절반) 밖: ON=%.3f OFF=%.3f" % (ss_on, ss_off)


def test_q1_gps_transient_spike_lane_follow_smaller_excursion():
    """일시적 GPS 스파이크(+0.6m, 2초). lane_follow가 TRUE 최대이탈을 줄인다."""
    bias = lambda i: 0.6 if 400 <= i < 500 else 0.0   # 2s 스파이크
    off = _run_gps_bias(bias, lane_follow=False)
    on = _run_gps_bias(bias, lane_follow=True)
    peak_off = max(abs(c) for c in off)
    peak_on = max(abs(c) for c in on)
    print("\n[Q1 스파이크 +0.6/2s] TRUE 최대이탈: OFF=%.3f m, ON=%.3f m" % (peak_off, peak_on))
    assert peak_on < peak_off, "스파이크 때 lane_follow가 이탈을 못 줄임"


# ----------------------------------------------------------------------------
# Q2. 헤딩방향 차로중심선만 매칭(대향 차로 배제)
# ----------------------------------------------------------------------------
def test_q2_heading_gate_rejects_opposite_link_even_if_closer():
    from hd_planning.route_graph import nearest_link
    links = {
        "fwd": [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)],      # heading 0 (+x), 0.10m 거리
        "opp": [(20.0, 0.05), (10.0, 0.05), (0.0, 0.05)],   # heading pi (-x), 0.05m 더 가까움
    }
    ego = (10.0, 0.1)
    no_gate = nearest_link(links, ego)
    gated = nearest_link(links, ego, heading_rad=0.0, max_heading_error_rad=math.pi / 2.0)
    print("\n[Q2 nearest_link] 게이트 없음=%s(더 가까운 대향), 헤딩게이트=%s" % (no_gate, gated))
    assert no_gate == "opp", "게이트 없으면 더 가까운 대향이 뽑혀야(대조군)"
    assert gated == "fwd", "헤딩게이트가 대향 차로를 배제하지 못함"


def test_q2_lane_corrected_xy_heading_gate_picks_same_direction():
    """odom_to_ego._lane_corrected_xy(현재 배포 OFF지만 로직 검증): 대향 중심선 배제."""
    from valeo_system.odom_to_ego_node import _lane_corrected_xy
    centerlines = {
        "fwd": [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)],
        "opp": [(20.0, 0.05), (10.0, 0.05), (0.0, 0.05)],
    }
    # 헤딩 게이트 90°: 대향(pi) 배제 -> fwd 기준 보정(y -> ~0)
    x, y, info = _lane_corrected_xy(centerlines, 10.0, 0.1, 0.0, 0.0, 1.0,
                                    math.pi / 2.0, 4.0)
    # 게이트 무력화(180° 허용): 더 가까운 대향이 선택됨(대조군, y -> ~0.05)
    x2, y2, info2 = _lane_corrected_xy(centerlines, 10.0, 0.1, 0.0, 0.0, 1.0,
                                       math.pi, 4.0)
    print("\n[Q2 _lane_corrected_xy] 헤딩게이트 y=%.3f(fwd), 게이트무력 y=%.3f(opp)" % (y, y2))
    assert abs(y - 0.0) < 1e-3, "헤딩게이트인데 fwd(y=0)로 보정 안 됨: %.3f" % y
    assert abs(y2 - 0.05) < 1e-3, "대조군: 게이트 풀면 대향(y=0.05)이 잡혀야: %.3f" % y2


# ----------------------------------------------------------------------------
# Q3. 차선이 없는 좌/우회전 (lane_dev 미수신 -> pure pursuit가 곡선경로 완주)
# ----------------------------------------------------------------------------
def _turn_path(direction):
    """직선 5m 후 반경 5m 90° 회전(차선없음 가정). direction: 'right'|'left'."""
    pts = [(x * 0.2, 0.0) for x in range(26)]  # (0,0)..(5,0)
    cx, cy = 5.0, (-5.0 if direction == "right" else 5.0)
    n = 40
    for k in range(1, n + 1):
        if direction == "right":   # +x -> -y (시계방향)
            a = math.radians(90.0 - 90.0 * k / n)
        else:                       # +x -> +y (반시계)
            a = math.radians(-90.0 + 90.0 * k / n)
        pts.append((cx + 5.0 * math.cos(a), cy + 5.0 * math.sin(a)))
    return pts


def _run_turn(direction, steps=1400):
    path_pts = _turn_path(direction)
    ctl = PurePursuitNode()
    sim = SilVehicleSim()
    ctl.lane_follow_enable = True   # 켜져 있어도 lane_dev 미수신이면 offset 0으로 감쇠
    bus = {"cmd": None}
    _silence(ctl)
    ctl.cmd_pub.publish = lambda m: bus.__setitem__("cmd", list(m.data))
    sim.ego_pub.publish = lambda m: None
    sim.odom_pub.publish = lambda m: None
    sim.marker_pub.publish = lambda m: None
    sim.tf_broadcaster.sendTransform = lambda *a, **k: None

    ctl._on_path(_path_msg(path_pts))
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    max_cte = 0.0
    try:
        for i in range(steps):
            sim._step()
            ctl._on_ego(_ego_msg(sim.x, sim.y, sim.theta))
            # lane_dev 의도적으로 미수신(차선 없음) -> lane_follow는 0으로 감쇠
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            if i > 50:  # 초기 트랜지언트 제외
                max_cte = max(max_cte, abs(pp.cross_track_error(path_pts, sim.x, sim.y)))
            assert math.isfinite(sim.x) and math.isfinite(sim.y)
    finally:
        ctl.destroy_node()
        sim.destroy_node()
    goal = path_pts[-1]
    dist_to_goal = math.hypot(sim.x - goal[0], sim.y - goal[1])
    return max_cte, dist_to_goal, (sim.x, sim.y)


def test_q3_right_turn_no_lane_completes():
    max_cte, dist_goal, end = _run_turn("right")
    print("\n[Q3 우회전·차선없음] 최대 CTE=%.3f m, 목표까지=%.3f m, 종점=(%.2f,%.2f)"
          % (max_cte, dist_goal, end[0], end[1]))
    assert max_cte < 0.5, "우회전 경로 이탈 과대: %.3f m" % max_cte
    assert dist_goal < 0.6, "우회전 완주 실패(목표 미도달): %.3f m" % dist_goal


def test_q3_left_turn_no_lane_completes():
    max_cte, dist_goal, end = _run_turn("left")
    print("\n[Q3 좌회전·차선없음] 최대 CTE=%.3f m, 목표까지=%.3f m, 종점=(%.2f,%.2f)"
          % (max_cte, dist_goal, end[0], end[1]))
    assert max_cte < 0.5, "좌회전 경로 이탈 과대: %.3f m" % max_cte
    assert dist_goal < 0.6, "좌회전 완주 실패(목표 미도달): %.3f m" % dist_goal
