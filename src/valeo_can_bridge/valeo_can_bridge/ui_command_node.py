"""ui_command_node — inbound (PC_UI -> Jetson) CAN command decoder.

Decodes 0x200 UI_Command and 0x201 UI_Goal_Pose from the shared CAN bus (single
CANable, can1) using the shared CanCodec.

- UI_Goal_Pose (Goal_Valid_Flag=1) -> published as a PoseStamped on /goal_pose
  (a slot for the controller to consume; this node does not run navigation itself).
- UI_Goal_Pose (Goal_Valid_Flag=0) = UI "Clear Goal" -> /goal_cancel (Bool True),
  a soft stop request the controller honours by commanding STOP (not E-Stop).
- UI_Command Estop -> publish /ui/estop_request. The actuator 0x010 frame is
  owned by can_bridge_node so there is only one STM32_Control_Command sender.
  Temporary re-arm rule: a valid UI_Goal_Pose publishes /ui/estop_request=False.
- 0x10A/0x10B are UI placeholders (firmware not sending yet) and are NOT produced
  here.
"""

import math
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool

from valeo_can_bridge.can_codec import CanCodec, raw_int

try:
    import can
except ImportError:  # pragma: no cover - ROS target dependency
    can = None


class UiCommandNode(Node):
    def __init__(self):
        super().__init__("ui_command_node")

        self.declare_parameter("can_interface", "socketcan")
        self.declare_parameter("ui_channel", "can1")       # single CANable bus (rx)
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("dbc_path", "")  # empty -> bundled package DBC
        self.declare_parameter("goal_frame_id", "map")

        self.interface = self.get_parameter("can_interface").value
        self.ui_channel = self.get_parameter("ui_channel").value
        self.bitrate = int(self.get_parameter("can_bitrate").value)
        self.goal_frame_id = self.get_parameter("goal_frame_id").value
        dbc_path = self.get_parameter("dbc_path").value

        self.codec = CanCodec(dbc_path or None)
        self.bus = None          # off-vehicle rx
        self.running = True
        self.reader_thread = None

        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.estop_pub = self.create_publisher(Bool, "/ui/estop_request", 10)
        self.goal_cancel_pub = self.create_publisher(Bool, "/goal_cancel", 10)

        self.open_bus()

    def open_bus(self):
        if can is None:
            self.get_logger().error("python-can is not installed.")
            return
        try:
            self.bus = can.interface.Bus(
                channel=self.ui_channel, interface=self.interface, bitrate=self.bitrate
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to open UI bus {self.ui_channel}: {exc}")
            return

        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()
        self.get_logger().info(f"ui_command_node: rx {self.ui_channel}, estop -> /ui/estop_request")

    def _reader_loop(self):
        while self.running and self.bus is not None:
            try:
                msg = self.bus.recv(timeout=0.2)
            except Exception as exc:
                self.get_logger().warning(f"UI CAN recv error: {exc}")
                continue
            if msg is None or msg.is_extended_id:
                continue
            self.handle_frame(msg.arbitration_id, bytes(msg.data))

    def handle_frame(self, frame_id: int, data: bytes):
        name, signals = self.codec.decode(frame_id, data)
        if name == "UI_Command":
            self._handle_ui_command(signals)
        elif name == "UI_Goal_Pose":
            self._handle_goal_pose(signals)

    def _handle_ui_command(self, sig: dict):
        self.get_logger().info(f"UI_Command: {sig}")
        # E-Stop는 래치다: Estop_Command=1 -> 걸기(True), =2 -> 명시적 해제(False).
        # 그 외 값(0 등)은 E-Stop을 건드리지 않는다 — 루틴 메시지로 안전 래치가
        # 풀리지 않게 한다(과거 목표점이 자동 해제하던 fail-open 제거).
        # ★UI 규약: 해제하려면 반드시 Estop_Command=2를 보내야 한다(PC_UI 측 구현 필요).
        cmd = raw_int(sig.get("Estop_Command", 0))
        if cmd == 1:
            self.estop_pub.publish(Bool(data=True))
            self.get_logger().warn("E-Stop SET (Estop_Command=1) -> /ui/estop_request=True")
        elif cmd == 2:
            self.estop_pub.publish(Bool(data=False))
            self.get_logger().warn("E-Stop CLEAR (Estop_Command=2) -> /ui/estop_request=False")
        # Precision_Mode / Model_Select / Amcl_Command / Destination_Select are
        # decoded above but not routed here yet (belong to other modules).

    def _handle_goal_pose(self, sig: dict):
        if raw_int(sig.get("Goal_Valid_Flag", 0)) != 1:
            # Goal_Valid_Flag=0 = UI "Clear Goal": cancel the active goal so the
            # controller returns to a stopped/idle state. Soft stop (controller
            # commands STOP), NOT E-Stop — estop is left untouched here.
            self.goal_cancel_pub.publish(Bool(data=True))
            self.get_logger().info("UI_Goal_Pose cleared (Goal_Valid_Flag=0) -> /goal_cancel")
            return
        # 목표점은 E-Stop을 건드리지 않는다(루틴 메시지로 안전 래치 해제 금지).
        # E-Stop 해제는 UI_Command Estop_Command=2로만 한다(_handle_ui_command).
        self.goal_pub.publish(self.goal_pose_from_signals(sig))

    def goal_pose_from_signals(self, sig: dict) -> PoseStamped:
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self.goal_frame_id
        pose.pose.position.x = float(sig["Goal_X_m"])
        pose.pose.position.y = float(sig["Goal_Y_m"])
        yaw = math.radians(float(sig["Goal_Yaw_deg"]))
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        return pose

    def destroy_node(self):
        self.running = False
        if self.reader_thread is not None:
            self.reader_thread.join(timeout=1.0)
        if self.bus is not None:
            self.bus.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UiCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
