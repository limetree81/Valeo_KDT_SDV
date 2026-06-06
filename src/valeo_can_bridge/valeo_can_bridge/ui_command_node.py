"""ui_command_node — inbound (PC_UI -> Jetson) CAN command decoder.

Decodes 0x200 UI_Command and 0x201 UI_Goal_Pose from the shared CAN bus (single
CANable, can1) using the shared CanCodec.

- UI_Goal_Pose -> published as a PoseStamped on /goal_pose (a slot for Nav2 to
  consume later; this node does not run navigation itself).
- UI_Command Estop -> per docs/02_can-interface.md, the actuator stop must go out
  as STM32_Control_Command(0x010) Control_Flag=255 (E_Stop) on the in-vehicle bus.
- 0x10A/0x10B are UI placeholders (firmware not sending yet) and are NOT produced
  here.

Note: can_bridge_node also transmits 0x010 on the in-vehicle bus. The E-Stop frame
here is a deliberate safety override; routing it through can_bridge instead is an
open question (see eng-notes).
"""

import math
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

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
        self.declare_parameter("vehicle_channel", "can1")  # same bus (estop tx)
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("dbc_path", "")  # empty -> bundled package DBC
        self.declare_parameter("goal_frame_id", "map")

        self.interface = self.get_parameter("can_interface").value
        self.ui_channel = self.get_parameter("ui_channel").value
        self.vehicle_channel = self.get_parameter("vehicle_channel").value
        self.bitrate = int(self.get_parameter("can_bitrate").value)
        self.goal_frame_id = self.get_parameter("goal_frame_id").value
        dbc_path = self.get_parameter("dbc_path").value

        self.codec = CanCodec(dbc_path or None)
        self.bus = None          # off-vehicle rx
        self.estop_bus = None     # in-vehicle tx
        self.running = True
        self.reader_thread = None
        self._estop_alive = 0

        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)

        self.open_buses()

    def open_buses(self):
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
        try:
            self.estop_bus = can.interface.Bus(
                channel=self.vehicle_channel, interface=self.interface, bitrate=self.bitrate
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to open vehicle bus {self.vehicle_channel}: {exc}")

        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()
        self.get_logger().info(
            f"ui_command_node: rx {self.ui_channel}, estop tx {self.vehicle_channel}"
        )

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
        # Estop_Command: 1 = E_Stop_Request (also Command_Id 4 = E_Stop)
        estop = raw_int(sig.get("Estop_Command", 0)) == 1 or raw_int(sig.get("Command_Id", 0)) == 4
        if estop:
            self._send_estop()
        # Precision_Mode / Model_Select / Amcl_Command / Destination_Select are
        # decoded above but not routed here yet (belong to other modules).

    def _send_estop(self):
        if self.estop_bus is None:
            self.get_logger().error("E-Stop requested but vehicle bus not open")
            return
        sig = self.codec.zeros("STM32_Control_Command")
        sig["Control_Flag"] = 255   # E_Stop
        sig["Driving_State_Cmd"] = 4  # Stop
        counter = self.codec.counter_signal("STM32_Control_Command")
        if counter is not None:
            sig[counter] = self._estop_alive
        frame_id, payload = self.codec.encode("STM32_Control_Command", sig)
        try:
            self.estop_bus.send(can.Message(arbitration_id=frame_id, data=payload, is_extended_id=False))
            self._estop_alive = (self._estop_alive + 1) & 0xFF
            self.get_logger().warn("E-Stop -> 0x010 Control_Flag=255 sent on vehicle bus")
        except Exception as exc:
            self.get_logger().error(f"E-Stop send failed: {exc}")

    def _handle_goal_pose(self, sig: dict):
        if raw_int(sig.get("Goal_Valid_Flag", 0)) != 1:
            self.get_logger().info("UI_Goal_Pose ignored (Goal_Valid_Flag=0)")
            return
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
        if self.estop_bus is not None:
            self.estop_bus.shutdown()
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
