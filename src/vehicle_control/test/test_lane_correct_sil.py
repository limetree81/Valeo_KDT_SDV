# WIP — SIL 검증, 실차 미검증
"""lane_correct(맵매칭: ego를 헤딩 맞는 차로중심선에 올림) SIL 폐루프 검증.

K님 설계: 차선이 횡의 진실. 차선 검출되면 odom_to_ego가 ego의 횡위치를 헤딩 게이팅으로
고른 내 차로중심선 + lane_dev 위에 올리고 GPS 횡은 버린다. 어느 중심선이냐는 헤딩
게이팅으로(대향 180° 배제) 고른다.

폐루프: sim(TRUE pose) -> GPS편향 주입한 Odometry -> odom_to_ego._lane_corrected_xy
-> /ego_pose(보정) -> pure_pursuit -> cmd -> sim.

검증:
  1. 지속 GPS 횡편향이 있어도 TRUE 횡오차가 ~0 (lane_correct가 GPS 횡을 완전 제거).
     대조: lane_follow(타깃시프트)는 같은 조건에서 -bias/2 (절반)였다(test_redesign_sil).
  2. GPS가 옆으로 크게 밀려 더 가까운 대향 차로가 생겨도, 헤딩 게이팅이 대향을 배제해
     ego가 내 차로(정방향)에 머문다(대향에 안 붙음).

부호모델: lane_dev = TRUE 좌+ 횡위치(실차확정 우=음수), lane_dev_sign=1.0.
"""

import math

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32, Float32MultiArray

from vehicle_control import pure_pursuit as pp
from vehicle_control.pure_pursuit_node import PurePursuitNode
from vehicle_control.sil_vehicle_sim import SilVehicleSim
from valeo_system.odom_to_ego_node import OdomToEgoNode


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _quat_zw(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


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


def _odom(x, y, yaw):
    od = Odometry()
    od.pose.pose.position.x = float(x)
    od.pose.pose.position.y = float(y)
    z, w = _quat_zw(yaw)
    od.pose.pose.orientation.z = z
    od.pose.pose.orientation.w = w
    return od


def _silence_ctl(ctl):
    for name in ("cmd_pub", "error_pub", "status_pub", "debug_pub"):
        getattr(ctl, name).publish = lambda m: None


def _build(centerlines, path_pts):
    """odom_to_ego(lane_correct) + pure_pursuit + sim 폐루프 구성, bus 반환."""
    o2e = OdomToEgoNode()
    o2e._centerlines = centerlines
    o2e.lane_correct_enable = True
    o2e.lane_dev_sign = 1.0
    o2e.lane_heading_max_error_rad = math.pi / 2.0   # 헤딩 게이팅 90°
    o2e.lane_correct_max_m = 4.0
    o2e.lever_fwd = 0.0
    o2e.lever_left = 0.0

    ctl = PurePursuitNode()
    ctl.lane_follow_enable = False    # 횡은 lane_correct가 ego로 담당(이중보정 금지)
    ctl.heading_gain = 0.3
    sim = SilVehicleSim()

    bus = {"ego": None, "cmd": None}
    o2e.pub.publish = lambda m: bus.__setitem__("ego", m)
    _silence_ctl(ctl)
    ctl.cmd_pub.publish = lambda m: bus.__setitem__("cmd", list(m.data))
    sim.ego_pub.publish = lambda m: None
    sim.odom_pub.publish = lambda m: None
    sim.marker_pub.publish = lambda m: None
    sim.tf_broadcaster.sendTransform = lambda *a, **k: None

    ctl._on_path(_path_msg(path_pts))
    return o2e, ctl, sim, bus


def _line(y, n=31, step=1.0, reverse=False):
    pts = [(i * step, y) for i in range(n)]
    return list(reversed(pts)) if reverse else pts


def test_lane_correct_fully_rejects_sustained_gps_bias():
    """지속 GPS 횡편향 +0.5m. lane_correct가 ego를 차로중심선에 올려 TRUE 횡오차 ~0."""
    centerlines = {"fwd": _line(0.0)}             # 정방향(+x) 차로중심선 y=0
    path_pts = [(x * 0.2, 0.0) for x in range(int(30.0 / 0.2) + 1)]
    o2e, ctl, sim, bus = _build(centerlines, path_pts)
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    bias = lambda i: 0.5 if i > 300 else 0.0
    true_y = []
    try:
        for i in range(1600):
            sim._step()
            o2e._on_lane_dev(Float32(data=float(sim.y)))      # 카메라 = TRUE 횡편차
            o2e._on_odom(_odom(sim.x, sim.y + bias(i), sim.theta))  # GPS 횡편향 주입
            ctl._on_ego(bus["ego"])
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            true_y.append(sim.y)
            assert math.isfinite(sim.x) and math.isfinite(sim.y)
    finally:
        for n in (o2e, ctl, sim):
            n.destroy_node()
    ss = sum(true_y[-200:]) / 200.0
    print("\n[lane_correct 지속bias+0.5] TRUE 정상상태 횡오차=%.3f m "
          "(대조 lane_follow=-0.250m)" % ss)
    assert abs(ss) < 0.05, "lane_correct가 GPS bias를 완전 제거 못함: %.3f" % ss


def test_lane_correct_stays_in_my_lane_when_gps_pushes_toward_opposite():
    """GPS가 +2m 밀려 대향 차로(y=3.0, 헤딩 180°)가 더 가까워져도 헤딩게이팅이 대향을
    배제 -> ego가 내 차로(y=0)에 머문다(대향에 안 붙음)."""
    centerlines = {
        "fwd": _line(0.0),                         # 정방향 +x, y=0
        "opp": _line(3.0, reverse=True),           # 대향 -x, y=3.0 (헤딩 pi)
    }
    path_pts = [(x * 0.2, 0.0) for x in range(int(30.0 / 0.2) + 1)]
    o2e, ctl, sim, bus = _build(centerlines, path_pts)
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    bias = 2.0  # 지속 +2m: raw ego y≈2 -> 대향(3.0) 거리1.0 < 정방향(0) 거리2.0 (대향이 더 가까움)
    max_true_y = 0.0
    corrected_ys = []
    try:
        for i in range(1200):
            sim._step()
            o2e._on_lane_dev(Float32(data=float(sim.y)))
            o2e._on_odom(_odom(sim.x, sim.y + bias, sim.theta))
            ego = bus["ego"]
            corrected_ys.append(ego.pose.position.y)
            ctl._on_ego(ego)
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            if i > 50:
                max_true_y = max(max_true_y, abs(sim.y))
            assert math.isfinite(sim.x) and math.isfinite(sim.y)
    finally:
        for n in (o2e, ctl, sim):
            n.destroy_node()
    max_corr = max(corrected_ys)
    print("\n[lane_correct 대향배제] +2m GPS편향, 더 가까운 대향(y=3.0)에도 "
          "최대 TRUE|y|=%.3f m, 보정 ego y 최대=%.3f m" % (max_true_y, max_corr))
    assert max_true_y < 0.5, "대향으로 끌려가거나 차로 이탈: TRUE|y|max=%.3f" % max_true_y
    assert max_corr < 1.0, "보정 ego가 대향(y=3.0)쪽으로 붙음: %.3f" % max_corr
    assert sim.x > 10.0, "전진 실패: x=%.2f" % sim.x
