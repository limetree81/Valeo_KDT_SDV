# WIP — SIL 검증, 실차 미검증
"""차선 끊김 시 단기 횡 DR 유지(lane_gap_hold_s) SIL 폐루프 검증.

lane_correct는 차선 신선할 때 ego를 차로중심선+lane_dev에 올린다. 차선이 끊기면(stale)
예전엔 즉시 GPS(raw EKF)로 복귀해 횡이 튀었다. 이제 lane_gap_hold_s 동안은 마지막 lane_dev를
유지(횡 DR)해 ego를 차로에 묶어두고, 초과해야 EKF로 복귀한다.

폐루프: sim(TRUE) -> GPS편향 Odometry -> odom_to_ego(lane_correct+gap-hold) -> /ego_pose
-> pure_pursuit -> cmd -> sim. SIL은 비실시간이라 lane 신선도(벽시계)를 결정적으로 모사하기
위해 gap 동안 _lane_dev_stamp를 과거로 설정해 age를 단계적으로 키운다.
"""

import math

import pytest
import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32, Float32MultiArray

from vehicle_control.pure_pursuit_node import PurePursuitNode
from vehicle_control.sil_vehicle_sim import SilVehicleSim
from valeo_system.odom_to_ego_node import OdomToEgoNode

SIM_DT = 0.02      # 50 Hz
GAP_START = 400    # 이 스텝부터 차선 끊김
BIAS = 0.5         # 지속 GPS 횡편향(+0.5 m)


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _quat_zw(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _arr(d):
    m = Float32MultiArray()
    m.data = [float(v) for v in d]
    return m


def _odom(x, y, yaw):
    od = Odometry()
    od.pose.pose.position.x = float(x)
    od.pose.pose.position.y = float(y)
    z, w = _quat_zw(yaw)
    od.pose.pose.orientation.z = z
    od.pose.pose.orientation.w = w
    return od


def _ego_msg(x, y, yaw):
    ps = PoseStamped()
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    z, w = _quat_zw(yaw)
    ps.pose.orientation.z = z
    ps.pose.orientation.w = w
    return ps


def _run_gap(lane_gap_hold_s, steps=1000, map_match=True, guard=3.5, bias=BIAS):
    """직선 차로중심 y=0. GAP_START부터 차선 끊김. true_y 이력 반환.

    map_match: hold 초과(stale) 시 HD 중심선 map-matching으로 횡 유지(True) vs EKF 복귀(False).
    guard:     map-match 거리 가드(m). bias가 이보다 크면 매칭 거절 -> EKF 복귀.
    bias:      지속 GPS 횡편향(m).
    """
    centerline = [(i * 1.0, 0.0) for i in range(31)]
    path_pts = [(x * 0.2, 0.0) for x in range(int(30.0 / 0.2) + 1)]

    o2e = OdomToEgoNode()
    o2e._centerlines = {"fwd": centerline}
    o2e.lane_correct_enable = True
    o2e.lane_dev_sign = 1.0
    o2e.lane_heading_max_error_rad = math.pi / 2.0
    o2e.lane_correct_max_m = 4.0
    o2e.lever_fwd = 0.0
    o2e.lever_left = 0.0
    o2e.lane_dev_timeout_s = 0.5
    o2e.lane_gap_hold_s = float(lane_gap_hold_s)
    o2e.lane_gap_map_match_enable = bool(map_match)
    o2e.lane_gap_map_match_max_m = float(guard)

    ctl = PurePursuitNode()
    ctl.lane_follow_enable = False
    ctl.heading_gain = 0.3
    sim = SilVehicleSim()

    bus = {"ego": None, "cmd": None}
    o2e.pub.publish = lambda m: bus.__setitem__("ego", m)
    for name in ("cmd_pub", "error_pub", "status_pub", "debug_pub"):
        getattr(ctl, name).publish = (lambda m: None) if name != "cmd_pub" \
            else (lambda m: bus.__setitem__("cmd", list(m.data)))
    sim.ego_pub.publish = lambda m: None
    sim.odom_pub.publish = lambda m: None
    sim.marker_pub.publish = lambda m: None
    sim.tf_broadcaster.sendTransform = lambda *a, **k: None

    ctl._on_path(Path(poses=[_ego_msg(x, y, 0.0) for x, y in path_pts]))
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    true_y = []
    try:
        for i in range(steps):
            sim._step()
            if i < GAP_START:
                o2e._on_lane_dev(Float32(data=float(sim.y)))   # 차선 신선(카메라=TRUE 횡편차)
            else:
                # 차선 끊김: 새 lane 미수신, 마지막 lane_dev 유지. age를 결정적으로 키운다.
                age = (i - GAP_START) * SIM_DT
                o2e._lane_dev_stamp = o2e.get_clock().now() - Duration(seconds=age)
            o2e._on_odom(_odom(sim.x, sim.y + bias, sim.theta))  # GPS 횡편향 주입
            ctl._on_ego(bus["ego"])
            ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            true_y.append(sim.y)
            assert math.isfinite(sim.x) and math.isfinite(sim.y)
    finally:
        for n in (o2e, ctl, sim):
            n.destroy_node()
    return true_y


def _max_abs(seq, lo, hi):
    return max(abs(v) for v in seq[lo:hi])


def test_gap_hold_window_keeps_ego_on_lane():
    """hold 윈도우(age 0.5~2.0s) 동안 ego가 차로에 머문다(끊기자마자 복귀하는 baseline 대비)."""
    on = _run_gap(2.0)                       # 2s 횡 DR 유지
    off = _run_gap(0.0, map_match=False)     # 유지 없음 + map-match OFF -> 끊기면 즉시 EKF 복귀

    pre_on = _max_abs(on, GAP_START - 50, GAP_START)
    HOLD_LO, HOLD_HI = GAP_START + 30, GAP_START + 95   # age ~0.6~1.9s
    hold_on = _max_abs(on, HOLD_LO, HOLD_HI)
    hold_off = _max_abs(off, HOLD_LO, HOLD_HI)

    print("\n[gap-hold] 신선막판 |y|=%.3f | hold창 ON=%.3f OFF=%.3f" % (pre_on, hold_on, hold_off))

    assert pre_on < 0.05, "끊김 전 차로중심 유지 실패: %.3f" % pre_on
    assert hold_on < 0.10, "hold 중 차로 이탈: %.3f" % hold_on
    assert hold_off > hold_on + 0.10, \
        "유지 ON이 OFF보다 횡오차를 못 줄임: ON=%.3f OFF=%.3f" % (hold_on, hold_off)


def test_mapmatch_keeps_ego_on_lane_past_hold():
    """[2026-06-19 신규] hold 초과(stale) 후에도 HD 중심선 map-matching으로 ego가 차로에 머문다.
    map-match OFF(기존 동작)는 같은 구간에서 GPS로 복귀해 편향만큼 드리프트한다."""
    on = _run_gap(2.0, map_match=True)       # stale -> map-matching 유지
    off = _run_gap(2.0, map_match=False)      # stale -> EKF 복귀(기존)

    late_on = abs(on[-1])     # age ~10s, hold 한참 초과
    late_off = abs(off[-1])
    print("\n[map-match] hold초과 후반 종료|y| ON=%.3f OFF=%.3f (GPS편향=%.2f)"
          % (late_on, late_off, BIAS))

    # 1) map-match ON: hold 초과해도 차로에 머문다(GPS 드리프트 흡수)
    assert late_on < 0.10, "map-match인데 차로 이탈: %.3f" % late_on
    # 2) map-match OFF(기존): 같은 구간에서 GPS 편향만큼 드리프트
    assert late_off > 0.30, "기존 동작 baseline이 드리프트 안 함(테스트 무효): %.3f" % late_off


def test_mapmatch_guard_reverts_when_offlane():
    """거리 가드: GPS 편향이 가드(3.5m)보다 크면(=차로 이탈/개활지) map-matching을 적용하지 않고
    EKF로 복귀한다 — 엉뚱한 먼 차로에 흡착하지 않게 하는 안전장치."""
    near = _run_gap(2.0, map_match=True, guard=3.5, bias=0.5)   # 편향 0.5 < 가드 -> 유지
    far = _run_gap(2.0, map_match=True, guard=3.5, bias=4.0)    # 편향 4.0 > 가드 -> 복귀

    late_near = abs(near[-1])
    late_far = abs(far[-1])
    print("\n[guard] hold초과 후반 종료|y| 가드내(0.5m)=%.3f 가드초과(4.0m)=%.3f"
          % (late_near, late_far))

    assert late_near < 0.10, "가드 내인데 유지 실패: %.3f" % late_near
    assert late_far > 0.30, "가드 초과인데 복귀 안 함(먼 차로 흡착 위험): %.3f" % late_far
