# WIP / stub - SIL only, not hardware-verified
r"""Full SIL loop integration test, in a local frame, with CAN capture.

Composes the FOUR real node classes deterministically (no DDS / no executor):

  hd_path_node -> pure_pursuit_node -> sil_vehicle_sim -> /ego_pose ->(loop)
                                                       \-> can_uplink_node -> CAN

can_uplink sends on an in-process python-can `virtual` bus; a second virtual bus
captures 0x10D / 0x104 / 0x102, which we decode with the shared CanCodec and
assert against the sim ground truth.

Local frame: route = centerline id 83485 (~15.4 m). map_offset_xy is set to
-(route start in HD coords) so the route begins at the local origin and the sim
starts at ~(0,0); ego (and 0x10D Ego_X/Y) then stay well inside the DBC +-327 m
range. The constants below are computed offline from ~/ros2_ws/maps/testarea_all_enu.json
via path_geometry (chain_by_ids + resample) -- reproducible, not fabricated.

This is a LOCALIZATION/loop composition check only (perfect kinematic sim).
"""

import math
import os

import can
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32, Float32MultiArray

from valeo_can_bridge.can_codec import CanCodec
from valeo_can_bridge.can_uplink_node import CanUplinkNode

# --- route 83485 local-frame setup (offline-computed from the HD map) ---
ROUTE_ID = 83485
MAP_OFFSET = [-1719.6452, -156.3222]   # = -(route start vertex, HD coords)
INIT_YAW = 0.2111                      # rad (~12.1 deg), route start heading
ROUTE_LEN_M = 15.385                   # chain_by_ids([83485]) + resample(0.2)
MAP_PATH = os.path.expanduser("~/ros2_ws/maps/testarea_all_enu.json")

EGO_ID, ROUTE_ID_CAN, KPI_ID = 0x10D, 0x104, 0x102
STEPS = 1500          # 30 s at the sim's 50 Hz -> traverses 15.4 m @0.833 m/s + stop
CHANNEL = "full_sil_test_can"


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    if not os.path.exists(MAP_PATH):
        pytest.skip("HD map not present: %s" % MAP_PATH)
    # Param overrides are injected as global ROS args because the node classes
    # construct themselves with a fixed name and read params in __init__.
    rclpy.init(args=[
        "full_sil_test", "--ros-args",
        "-p", "map_path:=%s" % MAP_PATH,
        "-p", "route_link_ids:=[%d]" % ROUTE_ID,
        # ROUTE_ID 83485는 2018 a3_link(int id)다. hd_path는 기본적으로 중복 제거를 위해
        # routable_layers(=2023 a2_link)만 로드하므로, 이 정적-int-id 픽스처가 그 링크를
        # 찾도록 2018 레이어를 명시적으로 로드시킨다. (배포는 dynamic_routing+2023 a2_link라
        # 무관 — 이 테스트는 루프+CAN 합성 검증용이고 정적 int-id는 2018 레이어를 가리킨다.)
        "-p", "routable_layers:=[SEC01_2018_a3_link]",
        "-p", "map_offset_xy:=[%f,%f]" % (MAP_OFFSET[0], MAP_OFFSET[1]),
        "-p", "initial_pose_xy_yaw:=[0.0,0.0,%f]" % INIT_YAW,
    ])
    yield
    rclpy.shutdown()


def _arr(d):
    m = Float32MultiArray()
    m.data = [float(v) for v in d]
    return m


def test_full_sil_loop_local_frame_and_can():
    # Imported here so rclpy is initialized with the param overrides first.
    from hd_planning.hd_path_node import HdPathNode
    from vehicle_control.pure_pursuit_node import PurePursuitNode
    from vehicle_control.sil_vehicle_sim import SilVehicleSim

    codec = CanCodec()
    hd = HdPathNode()
    ctl = PurePursuitNode()
    sim = SilVehicleSim()

    # can_uplink on an in-process virtual bus (no socketcan).
    original_open = CanUplinkNode.open_bus
    CanUplinkNode.open_bus = lambda self: None
    up = CanUplinkNode()
    up.bus = can.interface.Bus(interface="virtual", channel=CHANNEL,
                               receive_own_messages=False)
    rx = can.interface.Bus(interface="virtual", channel=CHANNEL)

    goal = PoseStamped()
    goal.pose.position.x = float(hd.route[-1][0])
    goal.pose.position.y = float(hd.route[-1][1])
    hd._on_goal(goal)
    ctl._on_goal(goal)

    # hand-wire publishes -> a shared dict (deterministic, no DDS)
    b = {}
    hd.path_pub.publish = lambda m: b.__setitem__("path", m)
    hd.progress_pub.publish = lambda m: b.__setitem__("prog", float(m.data))
    ctl.cmd_pub.publish = lambda m: b.__setitem__("cmd", list(m.data))
    ctl.error_pub.publish = lambda m: b.__setitem__("perr", float(m.data))
    sim.ego_pub.publish = lambda m: b.__setitem__("ego", m)
    sim.odom_pub.publish = lambda m: b.__setitem__("odom", m)   # encoder stand-in -> station DR
    sim.marker_pub.publish = lambda m: None
    sim.tf_broadcaster.sendTransform = lambda *a, **k: None

    frames = {EGO_ID: [], ROUTE_ID_CAN: [], KPI_ID: []}

    def drain():
        while True:
            msg = rx.recv(timeout=0.0)
            if msg is None:
                break
            _, dec = codec.decode(msg.arbitration_id, msg.data)
            if msg.arbitration_id in frames and dec is not None:
                frames[msg.arbitration_id].append(dec)

    stop_seen = 0
    try:
        for _ in range(STEPS):
            sim._step()
            ego = b["ego"]
            assert math.isfinite(sim.x) and math.isfinite(sim.y)  # never diverge
            hd._on_ego(ego)
            ctl._on_ego(ego)
            up._on_ego_pose(ego)
            if "odom" in b:
                hd._on_wheel_odom(b["odom"])   # 엔코더 변위 -> 종방향 station DR 누적
            hd._tick()
            if "path" in b:
                ctl._on_path(b["path"])
            if "prog" in b:
                up._on_route_progress(Float32(data=b["prog"]))
            ctl._tick()
            if "cmd" in b:
                sim._on_cmd(_arr(b["cmd"]))
                if int(round(b["cmd"][2])) == 4:
                    stop_seen += 1
            if "perr" in b:
                up._on_path_error(Float32(data=b["perr"]))
            up._try_send("Ego_Pose")
            up._try_send("Route_Status")
            up._try_send("Realtime_KPI")
            drain()
    finally:
        CanUplinkNode.open_bus = original_open
        rx.shutdown()
        up.bus.shutdown()
        for n in (hd, ctl, sim, up):
            n.destroy_node()

    ego_f = frames[EGO_ID]
    route_f = frames[ROUTE_ID_CAN]
    kpi_f = frames[KPI_ID]

    # --- 0x10D Ego_Pose: every frame sent (in range, no overflow), matches sim ---
    assert "Ego_Pose" not in up._warned, "Ego_Pose encode overflow occurred"
    assert len(ego_f) == STEPS, "0x10D not sent every step (overflow drop?)"
    ex = [float(d["Ego_X"]) for d in ego_f]
    ey = [float(d["Ego_Y"]) for d in ego_f]
    assert max(abs(v) for v in ex) < 327.0 and max(abs(v) for v in ey) < 327.0
    # last decoded ego vs sim ground truth, within Ego_X/Y scale resolution (0.01 m)
    assert abs(ex[-1] - sim.x) <= 0.02, "Ego_X mismatch: %.4f vs %.4f" % (ex[-1], sim.x)
    assert abs(ey[-1] - sim.y) <= 0.02, "Ego_Y mismatch: %.4f vs %.4f" % (ey[-1], sim.y)

    # --- 0x104 Route_Status: progress 0 -> ~route length, monotonic ---
    assert len(route_f) == STEPS
    pr = [float(d["Route_Progress"]) for d in route_f]
    assert pr[0] <= 0.05, "progress did not start at 0: %.3f" % pr[0]
    assert all(pr[i + 1] >= pr[i] - 1e-6 for i in range(len(pr) - 1)), "progress not monotonic"
    assert max(pr) <= ROUTE_LEN_M + 0.05, "progress overshot route length: %.3f" % max(pr)
    assert pr[-1] >= ROUTE_LEN_M - 0.6, "progress did not reach route end: %.3f" % pr[-1]

    # --- 0x102 Realtime_KPI: Path_Error bounded (ego starts on the route) ---
    assert len(kpi_f) == STEPS
    pe = [float(d["Path_Error"]) for d in kpi_f]   # mm
    assert max(abs(v) for v in pe) < 100.0, "Path_Error too large: %.1f mm" % max(abs(v) for v in pe)

    # --- goal reached -> Stop (state=4) ---
    assert stop_seen > 0, "no Stop command issued at the goal"
    assert int(round(b["cmd"][2])) == 4 and b["cmd"][0] == 0.0, "final command is not a zero-speed Stop"
    assert sim.x > 12.0, "ego did not traverse the route: x=%.3f" % sim.x
