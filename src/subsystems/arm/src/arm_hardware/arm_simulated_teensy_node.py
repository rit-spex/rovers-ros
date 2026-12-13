"""Simulated arm Teensy for the wrist joints only.

This node stands in for the Teensy's wrist channels when there is no wrist
hardware on the CAN bus. The OpenCAN motors (base, shoulder, elbow) are not
touched: ``arm_hardware_node`` keeps owning them.

It publishes the ``Teensy_Heartbeat`` that lets ``master_node`` enable the arm,
follows the enable/E-stop levels, and reports the wrist joints at ``0 rad``.
``publish_feedback`` can be disabled when another node (the Gazebo arm
simulator) already owns the joint-state feedback; the heartbeat and enable
path still run.
"""

import struct

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import Bool

from helpers.arm_constants import ArmJoint, DT, ESTOP_TOPIC
from constants.CAN_constants import (
    CAN_MESSAGE_IDS,
    TEENSY_CAN_MESSAGES,
    SubsystemsIDs,
)
from constants.can_encoding import TeensyCommunication
from constants.can_frames import build_can_frame
from custom_interfaces.msg import Can

# Heartbeat and wrist feedback rates.  Position feedback follows the shared
# control period so the master and planner see the wrist at the same cadence
# as the OpenCAN joints.
POSITION_PERIOD_SEC = DT
HEARTBEAT_PERIOD_SEC = 0.1

# The wrist joints this node owns.
WRIST_JOINTS = (
    ArmJoint.WRIST_BEND,
    ArmJoint.WRIST_TWIST,
)
# Wrist feedback frames: joint -> (READ message id, signal name).
WRIST_READ_FRAMES = {
    ArmJoint.WRIST_BEND: (CAN_MESSAGE_IDS.READ_WRIST_BEND, "Position"),
    ArmJoint.WRIST_TWIST: (CAN_MESSAGE_IDS.READ_WRIST_TWIST, "Position"),
}


class ArmSimulatedTeensy(Node):
    """Publish the arm heartbeat and wrist feedback; leave OpenCAN alone."""

    def __init__(self) -> None:
        """Create the heartbeat/wrist publishers and control subscriptions."""
        super().__init__("arm_simulated_teensy")

        self.declare_parameter("publish_feedback", True)
        self.__publish_feedback = self.get_parameter(
            "publish_feedback").get_parameter_value().bool_value

        self.__enabled = False
        self.__estop = False
        self.__heartbeat_tick = 0

        # Wrist feedback stays at zero. The base/shoulder/elbow READ frames
        # belong to arm_hardware_node, so this node never publishes them.
        self.__angles = {idx: 0.0 for idx in WRIST_JOINTS}

        self.__publishers = {}
        if self.__publish_feedback:
            for message_id in (message_id for message_id, _ in
                               WRIST_READ_FRAMES.values()):
                message = TEENSY_CAN_MESSAGES[message_id]
                self.__publishers[message_id] = self.create_publisher(
                    Can, message.topic_name, 10)
        self.__publishers[CAN_MESSAGE_IDS.TEENSY_HEARTBEAT] = \
            self.create_publisher(
                Can,
                TEENSY_CAN_MESSAGES[
                    CAN_MESSAGE_IDS.TEENSY_HEARTBEAT].topic_name,
                10,
            )

        # The master owns the enable decision; follow its level.
        self.create_subscription(
            Bool, "/ARM/STATE/ENABLED", self.__on_enable_received, 10)
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop_received, 10)

        # Wrist targets are deliberately not subscribed: the simulated
        # wrists are pinned at zero, so accepting them would be a no-op.

        # Raw Teensy command frames, so the enable path is exercised too.
        self.create_subscription(
            Can,
            TEENSY_CAN_MESSAGES[CAN_MESSAGE_IDS.ENABLE_ARM].topic_name,
            self.__on_enable_arm_frame, 10)

        self.create_timer(POSITION_PERIOD_SEC, self.__publish_positions)
        self.create_timer(HEARTBEAT_PERIOD_SEC, self.__publish_heartbeat)
        if self.__publish_feedback:
            self.get_logger().info(
                "Simulated arm Teensy running; wrist joints pinned at 0 rad")
        else:
            self.get_logger().info(
                "Simulated arm Teensy running; heartbeat only")

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def __on_enable_received(self, msg: Bool) -> None:
        """Follow the master's arm enable level, never past an E-stop."""
        self.__set_enabled(bool(msg.data) and not self.__estop)

    def __on_estop_received(self, msg: Bool) -> None:
        """Disable the simulated arm while the E-stop is asserted."""
        self.__estop = bool(msg.data)
        if self.__estop:
            self.__set_enabled(False)

    def __on_enable_arm_frame(self, msg: Can) -> None:
        """Mirror the raw ENABLE_ARM frame as the Teensy would."""
        signals = self.__decode(msg)
        if signals is None or "enable" not in signals:
            return
        self.__set_enabled(bool(signals["enable"]) and not self.__estop)

    # ------------------------------------------------------------------
    # Feedback
    # ------------------------------------------------------------------

    def __set_enabled(self, enabled: bool) -> None:
        """Latch the simulated enable state and log transitions."""
        if enabled == self.__enabled:
            return
        self.__enabled = enabled
        self.get_logger().info(f"Arm {'enabled' if enabled else 'disabled'}")

    def __publish_positions(self) -> None:
        """Publish the pinned wrist position frames."""
        if not self.__publish_feedback:
            return
        for idx, (message_id, signal_name) in WRIST_READ_FRAMES.items():
            self.__publish_frame(message_id, {signal_name: self.__angles[idx]})

    def __publish_heartbeat(self) -> None:
        """Publish the heartbeat frame that keeps the arm enabled."""
        self.__heartbeat_tick = (self.__heartbeat_tick + 1) % 0xFFFFFFFF
        self.__publish_frame(
            CAN_MESSAGE_IDS.TEENSY_HEARTBEAT,
            {
                "source": SubsystemsIDs.ARM,
                "timestamp": self.__heartbeat_tick,
                "enabled": 1 if self.__enabled else 0,
            },
        )

    def __publish_frame(self, message_id: CAN_MESSAGE_IDS,
                        values: dict[str, object]) -> None:
        """Encode and publish one CAN frame, tolerating shutdown races."""
        template = TEENSY_CAN_MESSAGES[message_id]
        frame = build_can_frame(template, values)
        packet = TeensyCommunication.encode_can_message(frame)
        if packet is None:
            self.get_logger().error(f"Failed to encode {template.name}")
            return
        publisher = self.__publishers.get(message_id)
        if publisher is not None:
            try:
                publisher.publish(packet)
            except RCLError:
                # Shutdown can tear the context down between ticks.
                if rclpy.ok():
                    raise

    def __decode(self, msg: Can) -> dict[str, object] | None:
        """Return the signal values of a raw CAN frame, if it decodes."""
        try:
            signals = []
            pack_format = "="
            template = TEENSY_CAN_MESSAGES[CAN_MESSAGE_IDS(msg.id)]
            for signal in template.signals.values():
                signals.append(signal.name)
                pack_format += signal.type.pack_format
            values = struct.unpack_from(pack_format, bytes(msg.buf), 0)
            return dict(zip(signals, values))
        except Exception as exc:
            self.get_logger().warning(f"Ignoring undecodable CAN frame: {exc}")
            return None


def main() -> None:
    """Run the simulated arm Teensy node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmSimulatedTeensy()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
