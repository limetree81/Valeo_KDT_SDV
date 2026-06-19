# WIP — SIL 검증, 실차 미검증
"""heading 항(Stanley류, task 7) SIL 부호검증 + 효과 정량화.

pure_pursuit 내부조향에 ``heading_gain*(경로접선 − 현재헤딩)``을 더한다. 단위테스트
(test_pure_pursuit)가 heading_error() 부호를 잠갔고, 여기서는 폐루프에서:
  A. 부호·안정성: 헤딩오차를 준 채 출발 -> gain>0이 정렬을 (발산 없이) 강화하는지.
  B. GPS bias 효과: 직선 지속 bias의 정상상태 잔여가 heading_gain으로 줄지(예상: 거의 무변,
     정상상태엔 heading error≈0이라 항이 0). 정직하게 수치로 확인.
  C. 회전 무손상: heading_gain을 켜도 좌/우회전 CTE가 나빠지지 않는지.

부호모델: lane_dev=TRUE 좌+횡위치(실차확정 우=음수). command_steer_deg = -deg(내부delta).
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


def _new_loop(path_pts, heading_gain, lane_follow=False):
    ctl = PurePursuitNode()
    sim = SilVehicleSim()
    ctl.heading_gain = float(heading_gain)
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
    return ctl, sim, bus


# ----------------------------------------------------------------------------
# A. 부호·안정성: 헤딩오차를 주고 출발 -> gain>0이 정렬 강화(발산 없음)
# ----------------------------------------------------------------------------
def _run_align(heading_gain, yaw0=0.10, steps=900):
    """직선 y=0 경로, 차로중심 위(y=0)에서 yaw0(좌로 +0.10rad) 향한 채 출발.
    yaw0를 작게 둬 PP 단독으론 조향이 포화되지 않게 한다(포화되면 heading 항이 클램프로
    먹혀 부호가 안 드러남). 부호가 맞으면 heading 항이 정렬을 강화해 횡 이탈(max|y|)을 줄인다."""
    path_pts = [(x * 0.2, 0.0) for x in range(int(20.0 / 0.2) + 1)]
    ctl, sim, bus = _new_loop(path_pts, heading_gain)
    sim.x, sim.y, sim.theta = 0.0, 0.0, float(yaw0)
    max_y = 0.0
    try:
        for _ in range(steps):
            sim._step()
            ctl._on_ego(_ego_msg(sim.x, sim.y, sim.theta))
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            max_y = max(max_y, abs(sim.y))
            assert math.isfinite(sim.x) and math.isfinite(sim.y)
    finally:
        ctl.destroy_node(); sim.destroy_node()
    return max_y, sim.y, sim.theta


def test_heading_term_sign_closed_loop_aligns_and_is_stable():
    res = {g: _run_align(g) for g in (0.0, 0.3, 0.5, 0.8)}
    for g, (max_y, fy, fth) in res.items():
        print("\n[A gain=%.1f] 최대 횡이탈=%.3f m, 종료 y=%.3f, 종료 yaw=%.3f rad"
              % (g, max_y, fy, fth))
    # 안정성: 모든 gain에서 수렴(종료 yaw·y 작음)
    for g, (max_y, fy, fth) in res.items():
        assert abs(fy) < 0.1 and abs(fth) < 0.1, "gain=%.1f 미수렴" % g
    # 부호: gain>0이 헤딩오차로 인한 횡이탈을 줄인다(증가하면 부호가 틀린 것)
    assert res[0.5][0] < res[0.0][0], \
        "heading_gain>0이 이탈을 못 줄임(부호 의심): g0=%.3f g0.5=%.3f" % (res[0.0][0], res[0.5][0])


# ----------------------------------------------------------------------------
# B. GPS bias 효과: 직선 지속/스파이크 bias에 heading_gain이 주는 영향
# ----------------------------------------------------------------------------
def _run_gps_bias(bias_fn, heading_gain, lane_follow=True, steps=1600):
    path_pts = [(x * 0.2, 0.0) for x in range(int(30.0 / 0.2) + 1)]
    ctl, sim, bus = _new_loop(path_pts, heading_gain, lane_follow=lane_follow)
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    true_y = []
    try:
        for i in range(steps):
            sim._step()
            ctl._on_ego(_ego_msg(sim.x, sim.y + bias_fn(i), sim.theta))
            if lane_follow:
                ctl._on_lane(Float32(data=float(sim.y)))
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            true_y.append(sim.y)
    finally:
        ctl.destroy_node(); sim.destroy_node()
    return true_y


def test_heading_term_effect_on_gps_bias_is_small_on_straight():
    """정직 검증: 직선 정상상태엔 heading error≈0이라 heading 항이 지속 bias를 거의 못 줄인다."""
    sustained = lambda i: 0.5 if i > 300 else 0.0
    spike = lambda i: 0.6 if 400 <= i < 500 else 0.0
    ss = {g: sum(_run_gps_bias(sustained, g)[-200:]) / 200.0 for g in (0.0, 0.5)}
    pk = {g: max(abs(c) for c in _run_gps_bias(spike, g)) for g in (0.0, 0.5)}
    print("\n[B 지속bias+0.5, lane_follow ON] 정상상태 TRUE: gain0=%.3f, gain0.5=%.3f"
          % (ss[0.0], ss[0.5]))
    print("[B 스파이크+0.6/2s, lane_follow ON] 최대이탈: gain0=%.3f, gain0.5=%.3f"
          % (pk[0.0], pk[0.5]))
    # 직선 지속 bias 잔여는 heading_gain으로 사실상 무변(±3cm 이내) — heading항은 이 레버가 아님
    assert abs(abs(ss[0.5]) - abs(ss[0.0])) < 0.03, \
        "예상과 달리 heading_gain이 직선 지속bias를 크게 바꿈: %.3f vs %.3f" % (ss[0.0], ss[0.5])


# ----------------------------------------------------------------------------
# C. 회전 무손상: heading_gain을 켜도 좌/우회전 CTE가 나빠지지 않음
# ----------------------------------------------------------------------------
def _turn_path(direction):
    pts = [(x * 0.2, 0.0) for x in range(26)]
    cx, cy = 5.0, (-5.0 if direction == "right" else 5.0)
    n = 40
    for k in range(1, n + 1):
        if direction == "right":
            a = math.radians(90.0 - 90.0 * k / n)
        else:
            a = math.radians(-90.0 + 90.0 * k / n)
        pts.append((cx + 5.0 * math.cos(a), cy + 5.0 * math.sin(a)))
    return pts


def _run_turn(direction, heading_gain, steps=1400):
    path_pts = _turn_path(direction)
    ctl, sim, bus = _new_loop(path_pts, heading_gain, lane_follow=True)  # lane 미수신->감쇠
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    max_cte = 0.0
    try:
        for i in range(steps):
            sim._step()
            ctl._on_ego(_ego_msg(sim.x, sim.y, sim.theta))
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            if i > 50:
                max_cte = max(max_cte, abs(pp.cross_track_error(path_pts, sim.x, sim.y)))
    finally:
        ctl.destroy_node(); sim.destroy_node()
    goal = path_pts[-1]
    return max_cte, math.hypot(sim.x - goal[0], sim.y - goal[1])


def test_heading_term_turns_not_degraded():
    for direction in ("right", "left"):
        cte0, d0 = _run_turn(direction, 0.0)
        cte5, d5 = _run_turn(direction, 0.5)
        print("\n[C %s] CTE gain0=%.3f / gain0.5=%.3f, 목표까지 gain0=%.3f / gain0.5=%.3f"
              % (direction, cte0, cte5, d0, d5))
        assert cte5 < 0.5 and d5 < 0.6, "%s: heading_gain 켜니 회전 악화" % direction
