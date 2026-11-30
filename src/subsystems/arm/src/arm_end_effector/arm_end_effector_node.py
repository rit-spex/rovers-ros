"""Arm end effector node: gripper position and solenoid strikes.

Owns every gripper and solenoid runtime concern: the gripper target, the
up/down arrow jog, and the fire-solenoid event.  It has no kinematic
model: the 5-DOF arm stays in ``arm_route_planner_node``, and
``arm_master_node`` validates this node's command preconditions and forwards
only the commands that belong here.  It does not subscribe to the control
source: the master muxes ownership and emits an explicit ``stop_jog`` on a
handover.

The basestation keyboard sends ``gripper_up`` / ``gripper_down`` while the
arrow is held.  Each command extends a short jog deadline, so a dead input
stream stops the gripper instead of leaving it creeping.  The planner is not
involved and the SpaceMouse axes are pure motion input.

It publishes the gripper target whenever a measured angle is available;
``arm_hardware_node`` (and the Gazebo bridge) drop targets while the arm is
disabled.

Inputs:
    /ESTOP                      std_msgs/Bool
    /ARM/END_EFFECTOR/COMMAND   std_msgs/String
    /ARM/JOINT/CURRENT_GRIPPER  std_msgs/Float32

Outputs:
    /ARM/JOINT/TARGET_GRIPPER   std_msgs/Float32
    /ARM/HARDWARE/FIRE_SOLENOID std_msgs/Bool
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from helpers.arm_constants import (
    ARM_READY_TOPIC,
    DT,
    END_EFFECTOR_COMMAND_TOPIC,
    END_EFFECTOR_STOP_COMMAND,
    ESTOP_TOPIC,
    FIRE_SOLENOID_TOPIC,
    GRIPPER_JOG_RATE,
    GRIPPER_JOG_TIMEOUT_SEC,
    GRIPPER_MAX_ANGLE,
    GRIPPER_MIN_ANGLE,
    JOINT_CURRENT_TOPICS,
    JOINT_TARGET_TOPICS,
)

# 0 rad is open and pi/2 is closed, so up opens and down closes.
GRIPPER_JOG_DIRECTIONS = {
    "gripper_up": -1.0,
    "gripper_down": 1.0,
}


class ArmEndEffectorNode(Node):
    """Drive the gripper and solenoid."""

    def __init__(self):
        """Create the gripper/solenoid publishers and subscriptions."""
        super().__init__("arm_end_effector")

        self.__estop = False
        self.__ready = False

        # Gripper state.
        self.__measured_gripper = float("nan")
        self.__gripper_target = float("nan")
        self.__jog_direction = 0.0
        self.__jog_until = 0.0

        # Publishing bookkeeping.
        self.__last_gripper_target = None
        self.__publish_counter = 0

        self.__set_publishers()
        self.__set_subscribers()
        self.create_timer(DT, self.__update)

    # ------------------------------------------------------------------
    # ROS interfaces
    # ------------------------------------------------------------------

    def __set_publishers(self):
        """Create the gripper and solenoid publishers."""
        self.__gripper_angle_publisher = self.create_publisher(
            Float32, JOINT_TARGET_TOPICS["gripper"], 10)
        self.__solenoid_publisher = self.create_publisher(
            Bool, FIRE_SOLENOID_TOPIC, 10)

    def __set_subscribers(self):
        """Create the E-stop, command, and gripper subscriptions."""
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop_received, 10)
        self.create_subscription(
            Bool, ARM_READY_TOPIC, self.__on_ready_received, 10)
        self.create_subscription(
            String,
            END_EFFECTOR_COMMAND_TOPIC,
            self.__on_command_received,
            10,
        )
        self.create_subscription(
            Float32,
            JOINT_CURRENT_TOPICS["gripper"],
            self.__on_gripper_angle_received,
            10,
        )

    # ------------------------------------------------------------------
    # Input callbacks
    # ------------------------------------------------------------------

    def __on_estop_received(self, msg: Bool):
        """Pause the gripper jog while the E-stop is asserted."""
        estop = bool(msg.data)
        if estop == self.__estop:
            return
        self.__estop = estop
        if self.__estop:
            self.__jog_direction = 0.0
            self.get_logger().info(
                "E-STOP latched: end effector paused")
        else:
            self.get_logger().info(
                "E-STOP cleared: end effector resumed")

    def __on_ready_received(self, msg: Bool):
        """Stop a held jog when the arm is not ready to move."""
        ready = bool(msg.data)
        if ready == self.__ready:
            return
        self.__ready = ready
        if not ready and self.__jog_direction != 0.0:
            self.__stop_gripper_jog()

    def __on_gripper_angle_received(self, msg: Float32):
        """Track the measured gripper angle and mirror it while idle."""
        self.__measured_gripper = float(msg.data)
        # Track the hardware unless the node is actively jogging it.
        if self.__jog_direction == 0.0 or math.isnan(self.__gripper_target):
            self.__gripper_target = self.__clamp_gripper(
                self.__measured_gripper)

    def __on_command_received(self, msg: String):
        """Dispatch one end-effector command while not E-stopped."""
        command = msg.data.strip()
        if not command or self.__estop:
            return
        if command == END_EFFECTOR_STOP_COMMAND:
            self.__stop_gripper_jog()
            return
        if not self.__ready:
            return
        if command in GRIPPER_JOG_DIRECTIONS:
            self.__start_gripper_jog(command)
        elif command == "fire_solenoid":
            self.__fire_solenoid()

    # ------------------------------------------------------------------
    # Actuators
    # ------------------------------------------------------------------

    def __start_gripper_jog(self, command: str):
        """Latch a jog direction and extend its deadline."""
        self.__jog_direction = GRIPPER_JOG_DIRECTIONS[command]
        self.__jog_until = time.monotonic() + GRIPPER_JOG_TIMEOUT_SEC

    def __stop_gripper_jog(self):
        """Release a held jog and hold the measured angle.

        The master sends this on a control handover, so the actuator does not
        need to know anything about control ownership.
        """
        if self.__jog_direction == 0.0:
            return
        self.__jog_direction = 0.0
        self.__gripper_target = self.__measured_gripper
        self.get_logger().info("Gripper jog released")

    def __fire_solenoid(self):
        """Send one fire event to the hardware.

        The Teensy drives the solenoid and retracts it on its own, so this
        is a one-shot command, not a state the rover tracks.  Only the
        `true` edge is acted on; no `false` message follows.
        """
        self.__solenoid_publisher.publish(Bool(data=True))
        self.get_logger().info("Solenoid strike")

    # ------------------------------------------------------------------
    # Control cycle
    # ------------------------------------------------------------------

    @staticmethod
    def __clamp_gripper(angle):
        """Clamp a gripper angle to its mechanical travel."""
        return max(GRIPPER_MIN_ANGLE, min(GRIPPER_MAX_ANGLE, angle))

    def __update_gripper_jog(self):
        """Advance a held gripper jog and expire a dead input stream."""
        if self.__jog_direction == 0.0:
            return
        if time.monotonic() > self.__jog_until:
            # The arrow stream stopped; hold position instead of creeping.
            self.__jog_direction = 0.0
            return
        if math.isnan(self.__measured_gripper):
            return
        if math.isnan(self.__gripper_target):
            self.__gripper_target = self.__measured_gripper
        self.__gripper_target = self.__clamp_gripper(
            self.__gripper_target
            + self.__jog_direction * GRIPPER_JOG_RATE * DT)

    def __publish_gripper_target(self, force=False):
        """Publish the current gripper target when it changed or on refresh."""
        gripper = (None if math.isnan(self.__gripper_target)
                   else float(self.__gripper_target))
        if gripper == self.__last_gripper_target and not force:
            return
        self.__last_gripper_target = gripper
        if gripper is not None:
            self.__gripper_angle_publisher.publish(Float32(data=gripper))

    def __update(self):
        """Advance the jog and publish the gripper target each cycle."""
        if self.__estop:
            return

        self.__publish_counter += 1
        self.__update_gripper_jog()
        self.__publish_gripper_target(
            force=self.__publish_counter % 20 == 0)

    def run(self):
        """Spin the node until shutdown."""
        self.get_logger().info("Arm end effector started")
        rclpy.spin(self)
        self.get_logger().info("Arm end effector stopped")


def main():
    """Run the arm end-effector node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    end_effector = None
    try:
        end_effector = ArmEndEffectorNode()
        end_effector.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if end_effector is not None:
            try:
                end_effector.destroy_node()
            except Exception:
                pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
