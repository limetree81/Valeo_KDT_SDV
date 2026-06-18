"""ui_command_node tests for CAN UI decode -> ROS command publication."""

import pytest
import rclpy

from valeo_can_bridge.can_codec import CanCodec
from valeo_can_bridge.ui_command_node import UiCommandNode

@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(UiCommandNode, "open_bus", lambda self: None)
    n = UiCommandNode()
    n._estops = []
    n._cancels = []
    n._goals = []
    n.estop_pub.publish = lambda m: n._estops.append(bool(m.data))
    n.goal_cancel_pub.publish = lambda m: n._cancels.append(bool(m.data))
    n.goal_pub.publish = lambda m: n._goals.append(m)
    yield n
    n.destroy_node()


def test_estop_command_publishes_estop_request(node):
    c = CanCodec()

    sig = c.zeros("UI_Command"); sig["Estop_Command"] = 1
    fid, data = c.encode("UI_Command", sig)
    node.handle_frame(fid, data)  # what the reader thread would call

    assert node._estops == [True]


def test_normal_command_does_not_estop(node):
    c = CanCodec()

    sig = c.zeros("UI_Command"); sig["Estop_Command"] = 0
    fid, data = c.encode("UI_Command", sig)
    node.handle_frame(fid, data)

    assert node._estops == []


def test_reserved_command_id_4_does_not_estop(node):
    c = CanCodec()

    sig = c.zeros("UI_Command")
    sig["Command_Id"] = 4
    sig["Estop_Command"] = 0
    fid, data = c.encode("UI_Command", sig)
    node.handle_frame(fid, data)

    assert node._estops == []


def test_goal_pose_built_from_frame(node):
    c = CanCodec()
    sig = c.zeros("UI_Goal_Pose")
    sig.update({"Goal_X_m": 1.5, "Goal_Y_m": -2.0, "Goal_Yaw_deg": 90.0, "Goal_Valid_Flag": 1})
    _, data = c.encode("UI_Goal_Pose", sig)
    _, dec = c.decode(0x201, data)

    pose = node.goal_pose_from_signals(dec)
    assert pose.header.frame_id == "map"
    assert abs(pose.pose.position.x - 1.5) < 1e-6
    assert abs(pose.pose.position.y + 2.0) < 1e-6
    # yaw 90deg -> qz=sin(45)=0.7071, qw=cos(45)=0.7071
    assert abs(pose.pose.orientation.z - 0.70710678) < 1e-6
    assert abs(pose.pose.orientation.w - 0.70710678) < 1e-6


def test_valid_goal_pose_does_not_touch_estop(node):
    # E-Stop는 래치다: 목표점은 안전 래치를 풀지 않는다(과거 fail-open 제거).
    # 해제는 UI_Command Estop_Command=2로만 한다(아래 테스트).
    c = CanCodec()
    sig = c.zeros("UI_Goal_Pose")
    sig.update({"Goal_X_m": 1.5, "Goal_Y_m": -2.0, "Goal_Yaw_deg": 90.0, "Goal_Valid_Flag": 1})
    fid, data = c.encode("UI_Goal_Pose", sig)

    node.handle_frame(fid, data)

    assert node._estops == []        # 목표점은 estop을 건드리지 않는다
    assert node._goals != []
    assert node._cancels == []       # a valid goal is not a cancel


def test_estop_clear_command_releases_latch(node):
    # 명시적 해제: Estop_Command=2 -> /ui/estop_request=False (deliberate re-arm).
    c = CanCodec()
    sig = c.zeros("UI_Command"); sig["Estop_Command"] = 2
    fid, data = c.encode("UI_Command", sig)
    node.handle_frame(fid, data)

    assert node._estops == [False]


def test_clear_goal_publishes_cancel(node):
    c = CanCodec()
    sig = c.zeros("UI_Goal_Pose")
    sig.update({"Goal_X_m": 0.0, "Goal_Y_m": 0.0, "Goal_Yaw_deg": 0.0, "Goal_Valid_Flag": 0})
    fid, data = c.encode("UI_Goal_Pose", sig)

    node.handle_frame(fid, data)

    assert node._cancels == [True]   # UI "Clear Goal" -> /goal_cancel
    assert node._goals == []         # no goal published
    assert node._estops == []        # soft stop, estop left untouched
