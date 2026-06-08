# WIP / stub - SIL only, not hardware-verified, pending review
"""Integration test: close the controller<->sim loop headless and check it
converges and stops.

This is NOT a unit test. It composes the two real node classes
(pure_pursuit_node + sil_vehicle_sim) and drives them deterministically (no DDS,
no executor timing) over a synthetic straight reference path, then asserts:
  - the ego converges onto the path (cross-track error shrinks and stays small),
  - it does not diverge (error stays bounded, pose stays finite),
  - it stops at the goal (a Stop state=4 / speed-0 command is issued near the end).

hd_path_node is exercised separately (it just produces /reference_path); here we
feed a known synthetic path so the convergence numbers are deterministic.
"""

import math

import pytest
import rclpy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from vehicle_control import pure_pursuit as pp
from vehicle_control.pure_pursuit_node import PurePursuitNode
from vehicle_control.sil_vehicle_sim import SilVehicleSim


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _straight_path(length=8.0, step=0.2):
    path = [(x * step, 0.0) for x in range(int(length / step) + 1)]
    msg = Path()
    for (x, y) in path:
        ps = PoseStamped()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        msg.poses.append(ps)
    return path, msg


def test_sil_loop_converges_and_stops():
    path_pts, path_msg = _straight_path(length=8.0)

    controller = PurePursuitNode()
    sim = SilVehicleSim()
    try:
        # wire the two nodes together by hand (deterministic, no DDS/executor)
        bus = {"cmd": None, "ego": None}
        controller.cmd_pub.publish = lambda m: bus.__setitem__("cmd", list(m.data))
        controller.error_pub.publish = lambda m: None
        sim.ego_pub.publish = lambda m: bus.__setitem__("ego", m)
        sim.marker_pub.publish = lambda m: None
        sim.tf_broadcaster.sendTransform = lambda *a, **k: None

        controller._on_path(path_msg)

        # start 0.6 m to the LEFT of the path, heading +x
        sim.x, sim.y, sim.theta = 0.0, 0.6, 0.0

        cte_hist = []
        stop_cmds = 0
        steps = 900  # 18 s at 50 Hz -- enough to cross 8 m at 0.833 m/s and stop
        for i in range(steps):
            sim._step()                     # integrate + publish ego
            controller._on_ego(bus["ego"])  # ego -> controller
            controller._tick()              # -> command (or stop)
            if bus["cmd"] is not None:
                sim._on_cmd(_arr(bus["cmd"]))
                if int(round(bus["cmd"][2])) == 4:  # Driving_State_Cmd Stop
                    stop_cmds += 1
            cte_hist.append(pp.cross_track_error(path_pts, sim.x, sim.y))
            assert math.isfinite(sim.x) and math.isfinite(sim.y)  # never diverge

        initial_cte = abs(cte_hist[0])
        max_cte = max(abs(c) for c in cte_hist)
        # cruise window: after the initial transient, before reaching the goal
        cruise = [abs(c) for c in cte_hist[150:500]]

        # 1) converged: error in the cruise window is small
        assert max(cruise) < 0.12, "did not converge: cruise max CTE=%.3f" % max(cruise)
        # 2) bounded: never blew up beyond the initial offset (no overshoot blowup)
        assert max_cte <= initial_cte + 0.15, "diverged: max CTE=%.3f" % max_cte
        # 3) made forward progress along the path
        assert sim.x > 7.0, "ego did not progress: x=%.3f" % sim.x
        # 4) stopped at the goal: a Stop command was issued
        assert stop_cmds > 0, "never issued a Stop command at the goal"
        # final command must be a stop with zero speed
        assert int(round(bus["cmd"][2])) == 4 and bus["cmd"][0] == 0.0
    finally:
        controller.destroy_node()
        sim.destroy_node()


def _arr(data):
    from std_msgs.msg import Float32MultiArray
    m = Float32MultiArray()
    m.data = [float(v) for v in data]
    return m
