# WIP / stub - SIL only, not hardware-verified, pending review
"""Node-level tests for pure_pursuit_node (no hardware, no DDS round-trip).

The node is constructed in-process; we capture cmd_pub.publish to inspect what
the control loop emits. Verifies: no ego pose -> no command, and a normal tick
emits a well-formed Float32MultiArray on a straight path.
"""

import math

import pytest
import rclpy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from vehicle_control.pure_pursuit_node import PurePursuitNode


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node():
    n = PurePursuitNode()
    n._sent = []
    n.cmd_pub.publish = lambda m: n._sent.append(list(m.data))  # capture, no DDS
    n.error_pub.publish = lambda m: None
    yield n
    n.destroy_node()


def _straight_path():
    path = Path()
    for x in range(0, 11):
        ps = PoseStamped()
        ps.pose.position.x = float(x)
        ps.pose.position.y = 0.0
        path.poses.append(ps)
    return path


def _ego(x, y, yaw=0.0):
    ps = PoseStamped()
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.orientation.z = math.sin(yaw * 0.5)
    ps.pose.orientation.w = math.cos(yaw * 0.5)
    return ps


def test_no_ego_pose_no_command(node):
    node._on_path(_straight_path())  # path but no ego
    node._tick()
    assert node._sent == []  # nothing published without an ego pose


def test_no_path_no_command(node):
    node._on_ego(_ego(0.0, 0.0))  # ego but no path
    node._tick()
    assert node._sent == []


def test_normal_tick_emits_command(node):
    node._on_path(_straight_path())
    node._on_ego(_ego(0.0, 0.0))
    node._tick()
    assert len(node._sent) == 1
    speed_mmps, steer_deg, state, flag = node._sent[0]
    # 0.833 m/s -> ~833 mm/s, straight path -> ~0 steering, Autonomous(2), Normal(0)
    assert speed_mmps == pytest.approx(833.0, abs=1.0)
    assert abs(steer_deg) < 1.0
    assert state == 2.0
    assert flag == 0.0


def test_stop_at_goal(node):
    node._on_path(_straight_path())
    node._on_ego(_ego(10.0, 0.0))  # at the path end
    node._tick()
    assert len(node._sent) == 1
    speed_mmps, steer_deg, state, flag = node._sent[0]
    assert speed_mmps == 0.0
    assert state == 4.0  # Stop


def test_steering_clamped_in_command(node):
    # ego far to the side with a hard heading -> steering would saturate;
    # command must respect max_steer_deg (default 30).
    node._on_path(_straight_path())
    node._on_ego(_ego(0.0, 5.0, yaw=-math.pi / 2))  # way off, pointing -y
    node._tick()
    _, steer_deg, _, _ = node._sent[0]
    assert abs(steer_deg) <= 30.0 + 1e-6
