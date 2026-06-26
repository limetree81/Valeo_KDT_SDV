# WIP — SIL 적대적 검증(필드 전 선결 안전), 실차 미검증
"""jump_gate(입력 GPS 점프 clamp) 폐루프 SIL 안전 검증.

기존 SIL은 /odometry/global 헤더 stamp을 안 채워(=0) jump_gate의 dt<=0으로 게이트가 항상
비활성이었다 -> clamp 동작이 폐루프에서 한 번도 검증된 적 없음. 여기서는 타임스탬프를 채워
게이트를 실제로 돌리고, 필드 전 4가지 안전 질문에 답한다:

  A. 무점프 정상주행에서 게이트가 정상 운동을 막지 않는가(거짓 clamp 없음)?      [안전]
  B. 한 틱 큰 GPS 점프에서 ego가 튀지 않고(lurch 차단) 차가 차로를 유지하는가?     [안전]
  C. 지속 GPS 이동(재배치/지속 멀티패스)에서 멈추지 않고(stall 없음) 수렴하는가?    [안전]
  D. 정상 속도의 프레임 변위는 clamp되지 않는가(거짓 clamp 없음)?                 [안전]
"""
import math
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32MultiArray

from vehicle_control.pure_pursuit_node import PurePursuitNode
from vehicle_control.sil_vehicle_sim import SilVehicleSim
from valeo_system.odom_to_ego_node import OdomToEgoNode

V_MAX = 1.0
MARGIN = 0.15
DT = 0.05


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _qzw(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _arr(d):
    m = Float32MultiArray(); m.data = [float(v) for v in d]; return m


def _odom_stamped(x, y, yaw, t_ns):
    od = Odometry()
    od.header.stamp.sec = int(t_ns // 1_000_000_000)
    od.header.stamp.nanosec = int(t_ns % 1_000_000_000)
    od.pose.pose.position.x = float(x); od.pose.pose.position.y = float(y)
    z, w = _qzw(yaw); od.pose.pose.orientation.z = z; od.pose.pose.orientation.w = w
    return od


def _wheel(v):
    od = Odometry(); od.twist.twist.linear.x = float(v); return od


def _ps(x, y, yaw=0.0):
    ps = PoseStamped(); ps.pose.position.x = float(x); ps.pose.position.y = float(y)
    z, w = _qzw(yaw); ps.pose.orientation.z = z; ps.pose.orientation.w = w; return ps


def _run_closed_loop(jump_fn, jump_gate, steps=600):
    """직선 경로(y=0) 폐루프. jump_fn(i)->(dx,dy)를 GPS에 더해 점프 주입. 타임스탬프 채움."""
    o2e = OdomToEgoNode()
    o2e._centerlines = {}                 # lane_correct 격리(게이트만 검증)
    o2e.lane_correct_enable = False
    o2e.route_constrain_enable = False
    o2e.jump_gate_enable = jump_gate
    o2e.jump_gate_v_max_mps = V_MAX
    o2e.jump_gate_margin_m = MARGIN
    o2e.lever_fwd = 0.0; o2e.lever_left = 0.0
    ctl = PurePursuitNode(); ctl.lane_follow_enable = False; ctl.heading_gain = 0.3
    sim = SilVehicleSim()
    bus = {"ego": None, "cmd": None}
    o2e.pub.publish = lambda m: bus.__setitem__("ego", m)
    ctl.cmd_pub.publish = lambda m: bus.__setitem__("cmd", list(m.data))
    for nm in ("error_pub", "status_pub", "debug_pub"):
        getattr(ctl, nm).publish = lambda m: None
    sim.ego_pub.publish = lambda m: None; sim.odom_pub.publish = lambda m: None
    sim.marker_pub.publish = lambda m: None; sim.tf_broadcaster.sendTransform = lambda *a, **k: None
    ctl._on_path(Path(poses=[_ps(i * 1.0, 0.0) for i in range(41)]))
    sim.x, sim.y, sim.theta = 0.0, 0.0, 0.0
    t0 = 1_000_000_000
    speed = 0.0
    ego = []; veh = []; steer = []
    for i in range(steps):
        sim._step()
        o2e._on_wheel_odom(_wheel(speed))
        dx, dy = jump_fn(i)
        o2e._on_odom(_odom_stamped(sim.x + dx, sim.y + dy, sim.theta, t0 + int(i * DT * 1e9)))
        e = bus["ego"].pose.position
        ego.append((e.x, e.y))
        ctl._on_ego(bus["ego"]); ctl._tick()
        if bus["cmd"] is not None:
            sim._on_cmd(_arr(bus["cmd"]))
            speed = abs(bus["cmd"][0]) / 1000.0
            steer.append(bus["cmd"][1])
        else:
            steer.append(0.0)
        veh.append((sim.x, sim.y))
    o2e.destroy_node(); ctl.destroy_node(); sim.destroy_node()
    return np.array(ego), np.array(veh), np.array(steer)


def _max_step(a):
    return float(np.hypot(np.diff(a[:, 0]), np.diff(a[:, 1])).max()) if len(a) > 1 else 0.0


# ---------------------------------------------------------------------------
# A. 무점프 정상주행: 게이트가 정상 운동을 막지 않는다 (ON ≈ OFF)
# ---------------------------------------------------------------------------
def test_A_no_jump_gate_does_not_interfere():
    no = lambda i: (0.0, 0.0)
    ego_on, veh_on, _ = _run_closed_loop(no, jump_gate=True)
    ego_off, veh_off, _ = _run_closed_loop(no, jump_gate=False)
    print("\n[A] 무점프  최종x ON=%.2f OFF=%.2f  max|y| ON=%.3f  ego maxstep ON=%.3f"
          % (veh_on[-1, 0], veh_off[-1, 0], np.abs(veh_on[:, 1]).max(), _max_step(ego_on)))
    assert veh_on[-1, 0] > 8.0, "게이트 ON인데 전진 못함(거짓 정지)"
    assert abs(veh_on[-1, 0] - veh_off[-1, 0]) < 0.5, "게이트가 정상주행을 바꿈"
    assert np.abs(veh_on[:, 1]).max() < 0.2, "무점프인데 횡이탈"
    assert _max_step(ego_on) < 0.30, "정상 운동이 clamp됨(거짓 clamp)"


# ---------------------------------------------------------------------------
# B. 멀티패스 스파이크(+4m, 3틱 후 복귀): 게이트가 ego 텔레포트/이탈을 바운드.
#    게이트 계약 = localization 점프 차단. (조향 블립은 lookahead와 함께 가야 사라짐 — 정보성.)
# ---------------------------------------------------------------------------
def test_B_multipath_spike_bounds_ego():
    jump = lambda i: (0.0, 4.0) if 300 <= i < 303 else (0.0, 0.0)   # +4m 3틱 스파이크
    ego_on, veh_on, steer_on = _run_closed_loop(jump, jump_gate=True)
    ego_off, veh_off, steer_off = _run_closed_loop(jump, jump_gate=False)
    w = slice(299, 312)
    exc_on = float(np.abs(ego_on[w, 1]).max())    # 스파이크 중 ego 측방 이탈
    exc_off = float(np.abs(ego_off[w, 1]).max())
    limit = V_MAX * DT + MARGIN
    print("\n[B] 4m스파이크3틱  ego maxstep ON=%.3f OFF=%.3f  ego이탈 ON=%.2f OFF=%.2f  "
          "차량 max|y| ON=%.3f OFF=%.3f  조향max ON=%.1f° OFF=%.1f°(정보)"
          % (_max_step(ego_on), _max_step(ego_off), exc_on, exc_off,
             np.abs(veh_on[:, 1]).max(), np.abs(veh_off[:, 1]).max(),
             float(np.abs(steer_on[w]).max()), float(np.abs(steer_off[w]).max())))
    # 게이트 계약: localization(ego_pose) per-step 점프와 측방 이탈을 바운드(=상위 소비자 보호).
    assert _max_step(ego_on) <= limit + 0.05, "ON인데 ego가 한계 이상 lurch"
    assert _max_step(ego_off) > 3.0, "OFF인데 점프 미재현(테스트 무의미)"
    assert exc_on < 0.8, "ON인데 ego 측방 이탈이 큼(게이트 미흡)"
    assert exc_off > 3.0, "OFF인데 ego 이탈 미재현(테스트 무의미)"
    # 차량 급선회는 max_steer가 독립적으로 제한(짧은 transient는 ON/OFF 둘 다 차량 변위 mm급).
    # 게이트의 차량-레벨 이득은 '지속' 오차에서 나오고, 짧은 스파이크의 조향 블립은 lookahead와
    # 함께 가야 사라진다(횡 튜닝과 연계). 여기선 stall만 확인.
    assert veh_on[-1, 0] > 8.0, "스파이크 후 전진 못함(stall)"
    assert np.abs(veh_on[:, 1]).max() < 0.3, "차량이 차로 크게 이탈(max_steer 제한 확인)"


# ---------------------------------------------------------------------------
# C. 지속 점프: stall 없이 수렴(=영구 정지 없음), per-step 한계 이하
# ---------------------------------------------------------------------------
def test_C_sustained_offset_converges_no_stall():
    o2e = OdomToEgoNode()
    o2e.jump_gate_enable = True
    o2e.jump_gate_v_max_mps = V_MAX
    o2e.jump_gate_margin_m = MARGIN
    o2e._wheel_v = 0.0                       # 정지(최악: 한계 최소)
    o2e._jump_gate(0.0, 0.0, 1.0)            # 원점 seed
    limit = V_MAX * DT + MARGIN
    xs = []
    maxstep = 0.0
    prev = (0.0, 0.0)
    for i in range(1, 80):
        x, y = o2e._jump_gate(4.0, 0.0, 1.0 + i * DT)   # 지속 4m 텔레포트
        maxstep = max(maxstep, math.hypot(x - prev[0], y - prev[1]))
        prev = (x, y); xs.append(x)
    o2e.destroy_node()
    print("\n[C] 지속4m  최종x=%.3f (4 수렴?)  per-step max=%.3f (한계 %.3f)"
          % (xs[-1], maxstep, limit))
    assert maxstep <= limit + 1e-6, "per-step이 한계 초과(clamp 실패)"
    assert xs[-1] > 3.9, "수렴 못함(영구 정지/stall)"
    assert xs[5] < 2.0, "한 번에 점프(clamp 안 됨)"   # 초반엔 아직 못 따라잡아야 정상


# ---------------------------------------------------------------------------
# D. 정상 속도 프레임 변위는 clamp되지 않는다 (거짓 clamp 없음)
# ---------------------------------------------------------------------------
def test_D_normal_motion_not_clamped():
    o2e = OdomToEgoNode()
    o2e.jump_gate_enable = True
    o2e.jump_gate_v_max_mps = V_MAX
    o2e.jump_gate_margin_m = MARGIN
    o2e._wheel_v = 0.83                       # 정상 주행 속도
    o2e._jump_gate(0.0, 0.0, 1.0)
    step = 0.83 * DT                          # 정상 프레임 변위 ~0.04m
    maxerr = 0.0
    for i in range(1, 60):
        rawx = step * i
        x, y = o2e._jump_gate(rawx, 0.0, 1.0 + i * DT)
        maxerr = max(maxerr, abs(x - rawx))   # clamp 없으면 0
    o2e.destroy_node()
    print("\n[D] 정상운동  accepted vs raw 최대오차=%.4f (clamp 없으면 ~0)" % maxerr)
    assert maxerr < 1e-6, "정상 속도 운동이 clamp됨(거짓 clamp)"
