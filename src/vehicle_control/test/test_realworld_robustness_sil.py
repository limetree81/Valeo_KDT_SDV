# WIP — SIL 적대적 검증, 실차 미검증
"""실세계에서 GPS 오차를 이기고 자율주행이 되는지 적대적 SIL 검토.

앞선 SIL은 lane_dev=완벽 true값·완벽정렬이라는 유리한 가정이었다. 여기서는 실세계 위협을
의도적으로 주입해 강점과 약점을 가른다(폐루프 odom_to_ego(lane_correct)->pure_pursuit->sim):

  O. map_offset 잔차: HD중심선이 실차선과 어긋나도(±) 차는 실차선에 수렴하는가(상쇄)?  [강점]
  N. 노이즈/바이어스 lane_dev + 시변 GPS 드리프트에서 차로유지 정밀도.                  [강점]
  M. 다차선: 같은방향 인접차선(3m) + 큰 GPS 드리프트 -> 인접차선 오선택으로 이탈?        [약점]
  S. lane_dev 부호 반대 -> 발산(부호가 안전치명임을 못박음).                            [치명]

부호모델: 카메라 lane_dev = 차의 '실차선중심 대비 좌+ 횡위치'. lane_dev_sign=1.0.
"""

import math
import random

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32, Float32MultiArray

from vehicle_control.pure_pursuit_node import PurePursuitNode
from vehicle_control.sil_vehicle_sim import SilVehicleSim
from valeo_system.odom_to_ego_node import OdomToEgoNode


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _qzw(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _arr(d):
    m = Float32MultiArray(); m.data = [float(v) for v in d]; return m


def _odom(x, y, yaw):
    od = Odometry(); od.pose.pose.position.x = float(x); od.pose.pose.position.y = float(y)
    z, w = _qzw(yaw); od.pose.pose.orientation.z = z; od.pose.pose.orientation.w = w
    return od


def _ps(x, y, yaw=0.0):
    ps = PoseStamped(); ps.pose.position.x = float(x); ps.pose.position.y = float(y)
    z, w = _qzw(yaw); ps.pose.orientation.z = z; ps.pose.orientation.w = w
    return ps


def _line(y, n=61, step=1.0):
    return [(i * step, y) for i in range(n)]


def _run(centerlines, path_y, true_lane_y, gps_bias_fn, lane_dev_fn,
         steps=1200, start_y=0.0, lane_dev_sign=1.0, route_constrain=True):
    """폐루프 실행. lane_dev_fn(i, true_y, true_lane_y)=카메라 측정값. true_y 이력 반환."""
    path_pts = [(x * 0.2, path_y) for x in range(int(60.0 / 0.2) + 1)]
    o2e = OdomToEgoNode()
    o2e._centerlines = centerlines
    o2e.route_constrain_enable = route_constrain  # sticky 후보 제약 on/off
    o2e.lane_correct_enable = True
    o2e.lane_dev_sign = lane_dev_sign
    o2e.lane_heading_max_error_rad = math.pi / 2.0
    o2e.lane_correct_max_m = 4.0
    o2e.lever_fwd = 0.0; o2e.lever_left = 0.0
    o2e.lane_dev_timeout_s = 0.5; o2e.lane_gap_hold_s = 2.0

    ctl = PurePursuitNode()
    ctl.lane_follow_enable = False
    ctl.heading_gain = 0.3
    sim = SilVehicleSim()

    bus = {"ego": None, "cmd": None}
    o2e.pub.publish = lambda m: bus.__setitem__("ego", m)
    ctl.cmd_pub.publish = lambda m: bus.__setitem__("cmd", list(m.data))
    for nm in ("error_pub", "status_pub", "debug_pub"):
        getattr(ctl, nm).publish = lambda m: None
    sim.ego_pub.publish = lambda m: None
    sim.odom_pub.publish = lambda m: None
    sim.marker_pub.publish = lambda m: None
    sim.tf_broadcaster.sendTransform = lambda *a, **k: None

    ctl._on_path(Path(poses=[_ps(x, y) for x, y in path_pts]))
    sim.x, sim.y, sim.theta = 0.0, float(start_y), 0.0
    true = []
    try:
        for i in range(steps):
            sim._step()
            o2e._on_lane_dev(Float32(data=float(lane_dev_fn(i, sim.y, true_lane_y))))
            o2e._on_odom(_odom(sim.x, sim.y + gps_bias_fn(i), sim.theta))
            ctl._on_ego(bus["ego"]); ctl._tick()
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
            true.append(sim.y)
            assert math.isfinite(sim.y)
    finally:
        for n in (o2e, ctl, sim):
            n.destroy_node()
    return true


# ---------------------------------------------------------------------------
# O. map_offset 잔차 상쇄: HD중심선=경로가 실차선에서 0.8m 어긋나도 차는 실차선에 수렴
# ---------------------------------------------------------------------------
def test_O_map_offset_residual_cancels_car_tracks_true_lane():
    HD = 0.8           # HD중심선(=경로)이 실차선보다 0.8m 좌측
    cl = {"A": _line(HD)}
    # 카메라는 실차선(0) 기준 횡위치 측정
    ld = lambda i, ty, tl: ty - tl
    true = _run(cl, path_y=HD, true_lane_y=0.0, gps_bias_fn=lambda i: 0.4,
                lane_dev_fn=ld, start_y=0.0)
    ss = sum(true[-200:]) / 200.0
    print("\n[O map_offset 0.8m] 차의 TRUE 정상상태 y=%.3f (실차선=0, HD경로=0.8)" % ss)
    # 경로가 0.8에 있어도 차는 실차선(0)에 수렴 -> map 횡오차는 lane_dev로 상쇄됨
    assert abs(ss) < 0.1, "map_offset이 차를 실차선에서 끌어냄: %.3f" % ss


# ---------------------------------------------------------------------------
# N. 노이즈/바이어스 lane_dev + 시변 GPS 드리프트에서 차로유지 정밀도
# ---------------------------------------------------------------------------
def test_N_noisy_lanedev_and_timevarying_gps_keeps_lane():
    cl = {"A": _line(0.0)}
    rng = random.Random(42)
    # 카메라: TRUE + 5cm 바이어스 + σ3cm 노이즈
    ld = lambda i, ty, tl: (ty - tl) + 0.05 + rng.gauss(0.0, 0.03)
    # GPS: ±1.5m 저주파 드리프트 + σ0.3m 노이즈 (비-RTK 현실)
    gps = lambda i: 1.5 * math.sin(i * 0.004) + rng.gauss(0.0, 0.3)
    true = _run(cl, path_y=0.0, true_lane_y=0.0, gps_bias_fn=gps, lane_dev_fn=ld)
    body = true[200:]
    rms = (sum(v * v for v in body) / len(body)) ** 0.5
    mx = max(abs(v) for v in body)
    print("\n[N 노이즈+시변GPS] 차로유지 TRUE 횡오차 RMS=%.3f m, 최대=%.3f m "
          "(GPS ±1.5m 드리프트인데도)" % (rms, mx))
    # 카메라 바이어스 5cm 정도가 정상상태 오차로 남지만 GPS 드리프트(±1.5m)는 거의 제거
    assert rms < 0.20 and mx < 0.40, "노이즈/시변GPS에서 차로유지 실패 RMS=%.3f max=%.3f" % (rms, mx)


# ---------------------------------------------------------------------------
# M. 다차선 약점: 같은방향 인접차선(3m) + 큰 GPS 드리프트 -> 인접 오선택으로 이탈
# ---------------------------------------------------------------------------
def test_M_adjacent_same_direction_lane_wrong_snap_under_gps_drift():
    A = _line(0.0); B = _line(3.0)                  # 같은방향 인접차선(3m 간격)
    ld = lambda i, ty, tl: ty - tl                  # 카메라는 차로 A 기준
    # GPS가 0->2.6m로 램프(인접 B쪽으로). 반차로폭 1.5m를 넘으면 최근접이 B로 뒤집힘.
    gps = lambda i: min(2.6, 2.6 * i / 800.0)

    # [2026-06-20] 수정 적용: route_constrain(sticky 후보 제약)으로 fix on/off 비교.
    #   OFF: 인접차선이 매 틱 후보 -> GPS 드리프트로 옆차로 오선택(버그 재현, 이탈>0.6m).
    #   ON : 직전 링크로 후보 잠금 -> 인접차선 있어도 차로 유지(이탈 작음).
    bug = _run({"A": A, "B": B}, path_y=0.0, true_lane_y=0.0,
               gps_bias_fn=gps, lane_dev_fn=ld, route_constrain=False)
    fixed = _run({"A": A, "B": B}, path_y=0.0, true_lane_y=0.0,
                 gps_bias_fn=gps, lane_dev_fn=ld, route_constrain=True)
    dev_bug = max(abs(v) for v in bug)
    dev_fixed = max(abs(v) for v in fixed)
    print("\n[M 다차선] route_constrain OFF=최대이탈 %.3f m | ON=최대이탈 %.3f m"
          % (dev_bug, dev_fixed))
    # 약점 노출: 수정 OFF면 인접차선 오선택으로 차로 이탈(>0.6m) 재현
    assert dev_bug > 0.6, "다차선 오선택이 재현 안 됨(기대=이탈): %.3f" % dev_bug
    # 수정 ON: sticky 후보 제약으로 견고(이탈 작음)
    assert dev_fixed < 0.3, "route_constrain ON인데도 이탈: %.3f" % dev_fixed


# ---------------------------------------------------------------------------
# S. lane_dev 부호 반대 -> 발산 (부호가 안전치명임을 못박음)
# ---------------------------------------------------------------------------
def test_S_wrong_lanedev_sign_diverges():
    cl = {"A": _line(0.0)}
    ld = lambda i, ty, tl: ty - tl
    # 차로중심에서 0.3m 벗어난 채 출발(섭동). 정상 부호면 복귀, 반대면 발산해야 한다.
    # 정상 부호(+1): 음의 피드백 -> 차로중심 복귀
    ok = _run(cl, 0.0, 0.0, lambda i: 0.5, ld, start_y=0.3, lane_dev_sign=1.0)
    # 반대 부호(-1): 양의 피드백 -> 차로 이탈(발산)
    bad = _run(cl, 0.0, 0.0, lambda i: 0.5, ld, start_y=0.3, lane_dev_sign=-1.0)
    print("\n[S 부호] 정상(+1) 종료|y|=%.3f | 반대(-1) 최대|y|=%.3f"
          % (abs(ok[-1]), max(abs(v) for v in bad)))
    assert abs(ok[-1]) < 0.1, "정상부호인데 차로유지 실패"
    assert max(abs(v) for v in bad) > 1.0, "반대부호인데 발산 안 함(부호검증 무의미해짐)"
