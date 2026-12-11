"""Arm master node: command ownership, readiness, state, and pose arbitration.

This is the acceptance point for gate and end-effector commands and the
arbiter for arm motion.  Motion producers publish ``ArmJointsPose`` messages
on one input topic and stamp the producer identity in ``source``.  The master
keeps one latched pose per source, selects at most one authorized pose,
attaches the authoritative arm state, and republishes it as an
``ArmJointsRequest`` on ``/ARM/JOINTS/POSE`` for the safety limits node.
That node validates and enforces limits, locks, and slew, but it never owns
or transitions arm state.

Action commands bypass this node and go directly to the action driver.  The
master still consumes ``/ARM/ACTION/ACTIVE`` so it can report action-driver
ownership and select the action limit mode.

The planner is still a shell, so its pose input is live but idle.  The
master still owns the contracts it will use:

    /ARM/JOINTS/REQUEST  producer pose input (source-stamped)
    /ARM/JOINTS/POSE     sole master -> safety-limits output (pose + state)

The arm master does not own rover enable or E-stop.  The global rover master
(``main/master_node.py``) publishes ``/ESTOP`` and ``/ARM/STATE/ENABLED``;
this node consumes both, consumes the hardware's torque level, and publishes
``/ARM/READY`` only when the arm is enabled, torqued, E-stop clear, and every
measured joint has fresh feedback.

Ownership and routing:

* teleop velocity is forwarded to ``/ARM/CMD_VELOCITY`` only while teleop
  control owns the arm.  That topic is planner input, not a write-path
  command: joint targets are pose-only, so velocity reaches motion only when
  the planner turns it into an ``ArmJointsPose`` that re-enters through this
  node.  A manual takeover cancels an active action through the dedicated
  ``/ARM/ACTION/CANCEL`` command rather than borrowing the velocity topic;
* limit-mode and lock commands are applied by the master and sent to the
  safety limits node inside ``ArmJointsRequest.state``;
* gripper and solenoid commands are routed to the end effector;
* action commands go directly to the action driver, while action poses are
  authorized only while that driver reports an active state, and an active
  action blocks planner fallback.

Inputs:
    /ESTOP                       std_msgs/Bool
    /ARM/COMMAND                 std_msgs/String
    /ARM/CONTROL/REQUEST         std_msgs/UInt8
    /ARM/TELEOP/CMD_VELOCITY     custom_interfaces/Velocity
    /ARM/JOINTS/REQUEST          custom_interfaces/ArmJointsPose
    /ARM/ACTION/ACTIVE           std_msgs/Int8
    /ARM/ACTION/CANCEL           std_msgs/String (published on takeover)
    /ARM/ACTION/TORQUE_REQUEST   std_msgs/Bool
    /ARM/STATE/ENABLED           std_msgs/Bool
    /ARM/STATE/TORQUE_ENABLED    std_msgs/Bool
    /ARM/JOINT/CURRENT_*         std_msgs/Float32

Outputs:
    /ARM/JOINTS/POSE             custom_interfaces/ArmJointsRequest
    /ARM/CMD_VELOCITY            custom_interfaces/Velocity
    /ARM/READY                   std_msgs/Bool
    /ARM/STATE/CONTROL_SOURCE    std_msgs/UInt8
    /ARM/STATE/LIMIT_MODE        std_msgs/UInt8
    /ARM/STATE/LOCKED_JOINTS     std_msgs/UInt8MultiArray
    /ARM/STATE/PLANAR            std_msgs/Bool
    /ARM/STATE/FLIPPED           std_msgs/Bool
    /ARM/STATE/ZENITH            std_msgs/Bool
    /ARM/STATE/ERROR             std_msgs/UInt32
    /ARM/STATE/ERROR_REASON      std_msgs/String
    /ARM/ACTION/ADMIT            std_msgs/UInt8MultiArray
    /ARM/HARDWARE/TORQUE_ENABLED std_msgs/Bool
    /ARM/HARDWARE/RESTING        std_msgs/Bool
    /ARM/END_EFFECTOR/COMMAND    std_msgs/String
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from custom_interfaces.msg import (
    ArmJointsPose,
    ArmJointsRequest,
    ArmState,
    Velocity,
)
from std_msgs.msg import (
    Bool,
    Float32,
    Int8,
    String,
    UInt8,
    UInt8MultiArray,
    UInt32,
)

from helpers.arm_constants import (
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_GUIDE,
    ACTION_ACTIVE_HOMING,
    ACTION_ACTIVE_IDLE,
    ACTION_ACTIVE_RESTING,
    ACTION_ACTIVE_TOPIC,
    ACTION_ACTIVE_ZENITH,
    ACTION_ADMIT_TOPIC,
    ARM_ACTION_CANCEL_COMMAND,
    ARM_ACTION_CANCEL_TOPIC,
    ARM_ACTION_TORQUE_REQUEST_TOPIC,
    ARM_COMMAND_TOPIC,
    ARM_CONTROL_REQUEST_TOPIC,
    ARM_CONTROL_SOURCE_TOPIC,
    ARM_DRIVE_FAULT_TOPIC,
    ARM_ENABLED_TOPIC,
    ARM_ERROR_REASON_TOPIC,
    ARM_ERROR_REJECTED,
    ARM_ERROR_TOPIC,
    ARM_ERROR_UNKNOWN_COMMAND,
    ARM_FLIPPED_TOPIC,
    ARM_HARDWARE_ARMED_TOPIC,
    ARM_JOINTS_POSE_TOPIC,
    ARM_JOINTS_REQUEST_TOPIC,
    ARM_JOINT_NAMES,
    ARM_LIMIT_MODE_TOPIC,
    ARM_LOCKED_JOINTS_TOPIC,
    ARM_PLANAR_TOPIC,
    ARM_POSE_SOURCE_ACTION_DRIVER,
    ARM_POSE_SOURCE_CALIBRATION,
    ARM_POSE_SOURCE_COBOT,
    ARM_POSE_SOURCE_ROUTE_PLANNER,
    ARM_READY_TOPIC,
    ARM_RESTING_TOPIC,
    ARM_TORQUE_ENABLED_TOPIC,
    ARM_TORQUE_STATE_TOPIC,
    ARM_ZENITH_TOPIC,
    CALIBRATION_TOGGLE_COMMAND,
    COBOT_TOGGLE_COMMAND,
    TYPING_TOGGLE_COMMAND,
    ArmControlSource,
    ArmJoint,
    ArmLimitMode,
    DT,
    END_EFFECTOR_COMMAND_TOPIC,
    END_EFFECTOR_COMMANDS,
    END_EFFECTOR_STOP_COMMAND,
    ESTOP_TOPIC,
    FEEDBACK_TIMEOUT_SEC,
    GATE_LOCK_COMMAND_PREFIX,
    JOINT_CURRENT_TOPICS,
    POSE_TIMEOUT_SEC,
    TELEOP_STOP_EPSILON,
    TELEOP_VELOCITY_TOPIC,
    VELOCITY_TOPIC,
    ZENITH_ANGLE_TOL,
    is_action_command,
    is_planner_command,
    is_gate_command,
)
from helpers.angles import wrap2pi
from helpers.kinematics.model import build_arm_fk_model
from helpers.regions import (
    REGION_HYSTERESIS_RAD,
    is_zenith_pose,
    octant_from_position,
)
from helpers.state_policy import ArmPolicy

CONTROL_SOURCE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def parse_control_source(value):
    """Return the ArmControlSource for a wire value, or None if unknown."""
    try:
        return ArmControlSource(int(value))
    except (TypeError, ValueError):
        return None


# Sources that may drive the route planner and that may take ownership
# through /ARM/CONTROL/REQUEST.  ACTION_DRIVER is deliberately absent:
# actions own motion through /ARM/ACTION/ACTIVE, not the planner.
PLANNER_CONTROL_SOURCES = frozenset({
    ArmControlSource.TELEOP,
    ArmControlSource.AUTO,
    ArmControlSource.TYPING,
})
COBOT_CONTROL_SOURCES = frozenset({ArmControlSource.COBOT})
CALIBRATION_CONTROL_SOURCES = frozenset({ArmControlSource.CALIBRATION})
REQUESTABLE_CONTROL_SOURCES = (
    PLANNER_CONTROL_SOURCES
    | COBOT_CONTROL_SOURCES
    | CALIBRATION_CONTROL_SOURCES
)


class JointReadiness:
    """Track fresh, finite feedback for every measured arm joint."""

    def __init__(self, count, timeout_sec):
        """Create a readiness tracker for ``count`` joints."""
        self.timeout_sec = float(timeout_sec)
        self.received_at = [None] * int(count)

    def update(self, index, value, now=None):
        """Record a fresh finite sample for one joint."""
        if not math.isfinite(float(value)):
            self.received_at[int(index)] = None
            return
        now = time.monotonic() if now is None else now
        self.received_at[int(index)] = now

    def clear(self, index):
        """Mark one joint as not ready."""
        self.received_at[int(index)] = None

    def ready(self, now=None):
        """Return True when every joint has fresh feedback."""
        now = time.monotonic() if now is None else now
        return all(
            received is not None
            and now - received <= self.timeout_sec
            for received in self.received_at)


class ArmMasterNode(Node):
    """Own arm control source, readiness, state, and authorized poses."""

    def __init__(self):
        """Create the publishers, subscriptions, and timers."""
        super().__init__("arm_master")

        self.__estop = False
        self.__arm_enabled = False
        self.__hardware_armed = False
        self.__torque_enabled = False
        self.__drive_faulted = False
        self.__control_source = ArmControlSource.TELEOP
        self.__ready = False
        self.__readiness = JointReadiness(
            len(ARM_JOINT_NAMES), FEEDBACK_TIMEOUT_SEC)
        self.__measured = [float("nan")] * len(ARM_JOINT_NAMES)
        self.__policy = ArmPolicy()
        self.__fk_model = build_arm_fk_model()
        self.__action_state = ACTION_ACTIVE_IDLE
        self.__action_state_at = 0.0
        self.__planner_pose = None
        self.__planner_at = 0.0
        self.__action_pose = None
        self.__action_at = 0.0
        self.__cobot_pose = None
        self.__cobot_at = 0.0
        self.__calibration_pose = None
        self.__calibration_at = 0.0
        self.__torque_request = True
        self.__last_authorized_pose = None
        self.__last_pose_publish_at = 0.0
        self.__resting_cancel_sent = False
        self.__held_resting_mode = False
        self.__zenith_region = False
        self.__error_seq = 0

        self.__set_publishers()
        self.__set_subscribers()
        self.__publish_control_source()
        self.create_timer(DT, self.__update)
        self.create_timer(1.0, self.__publish_control_source)

    # ------------------------------------------------------------------
    # ROS interfaces
    # ------------------------------------------------------------------

    def __set_publishers(self):
        """Create the pose, state, and routed command topics."""
        self.__pose_publisher = self.create_publisher(
            ArmJointsRequest, ARM_JOINTS_POSE_TOPIC, 10)
        self.__velocity_publisher = self.create_publisher(
            Velocity, VELOCITY_TOPIC, 10)
        self.__ready_publisher = self.create_publisher(
            Bool, ARM_READY_TOPIC, 10)
        self.__control_source_publisher = self.create_publisher(
            UInt8, ARM_CONTROL_SOURCE_TOPIC, CONTROL_SOURCE_QOS)
        self.__limit_mode_publisher = self.create_publisher(
            UInt8, ARM_LIMIT_MODE_TOPIC, 10)
        self.__locked_publisher = self.create_publisher(
            UInt8MultiArray, ARM_LOCKED_JOINTS_TOPIC, 10)
        self.__planar_publisher = self.create_publisher(
            Bool, ARM_PLANAR_TOPIC, 10)
        self.__flipped_publisher = self.create_publisher(
            Bool, ARM_FLIPPED_TOPIC, 10)
        self.__zenith_publisher = self.create_publisher(
            Bool, ARM_ZENITH_TOPIC, 10)
        # A refused state change must be visible on the basestation, not only
        # in the rover log.  The reason is published before the sequence
        # update so the GUI banner has the matching text when it refreshes.
        self.__error_publisher = self.create_publisher(
            UInt32, ARM_ERROR_TOPIC, 10)
        self.__error_reason_publisher = self.create_publisher(
            String, ARM_ERROR_REASON_TOPIC, 10)
        self.__admit_publisher = self.create_publisher(
            UInt8MultiArray, ACTION_ADMIT_TOPIC, 10)
        self.__torque_publisher = self.create_publisher(
            Bool, ARM_TORQUE_ENABLED_TOPIC, 10)
        self.__resting_publisher = self.create_publisher(
            Bool, ARM_RESTING_TOPIC, 10)
        self.__end_effector_publisher = self.create_publisher(
            String, END_EFFECTOR_COMMAND_TOPIC, 10)
        self.__action_cancel_publisher = self.create_publisher(
            String, ARM_ACTION_CANCEL_TOPIC, 10)

    def __set_subscribers(self):
        """Create the ownership, pose, teleop, and feedback subscriptions."""
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop_received, 10)
        self.create_subscription(
            String, ARM_COMMAND_TOPIC, self.__on_command_received, 10)
        self.create_subscription(
            UInt8, ARM_CONTROL_REQUEST_TOPIC,
            self.__on_control_request, 10)
        self.create_subscription(
            Velocity, TELEOP_VELOCITY_TOPIC,
            self.__on_teleop_velocity, 10)
        self.create_subscription(
            ArmJointsPose, ARM_JOINTS_REQUEST_TOPIC,
            self.__on_producer_pose_received, 10)
        self.create_subscription(
            Int8, ACTION_ACTIVE_TOPIC, self.__on_action_state_received, 10)
        self.create_subscription(
            Bool, ARM_ENABLED_TOPIC, self.__on_arm_enable_received, 10)
        self.create_subscription(
            Bool, ARM_TORQUE_STATE_TOPIC,
            self.__on_torque_state_received, 10)
        self.create_subscription(
            Bool, ARM_HARDWARE_ARMED_TOPIC,
            self.__on_hardware_armed_received, 10)
        self.create_subscription(
            UInt8MultiArray, ARM_DRIVE_FAULT_TOPIC,
            self.__on_drive_fault_received, 10)
        self.create_subscription(
            Bool, ARM_ACTION_TORQUE_REQUEST_TOPIC,
            self.__on_torque_request_received, 10)
        for joint in ARM_JOINT_NAMES:
            self.create_subscription(
                Float32,
                JOINT_CURRENT_TOPICS[joint],
                self.__on_joint_angle_received(joint),
                10,
            )

    # ------------------------------------------------------------------
    # Ownership and input callbacks
    # ------------------------------------------------------------------

    def __on_estop_received(self, msg: Bool):
        """Stop forwarding stale motion when E-stop asserts."""
        estop = bool(msg.data)
        if estop == self.__estop:
            return
        self.__estop = estop
        if estop:
            if self.__action_state == ACTION_ACTIVE_RESTING:
                self.__held_resting_mode = True
            self.__planner_pose = None
            self.__action_pose = None
            self.__cobot_pose = None
            self.__calibration_pose = None
            self.__action_state = ACTION_ACTIVE_IDLE
            # If an action owned the arm, it no longer does.
            self.__publish_handover_stop()
            self.__publish_hardware_levels()
            self.__publish_action_admit()
            self.get_logger().info("E-STOP latched: master motion stopped")
        else:
            self.get_logger().info("E-STOP cleared: master awaiting feedback")

    def __on_arm_enable_received(self, msg: Bool):
        """Track the global master's arm enable level for readiness."""
        enabled = bool(msg.data)
        if enabled == self.__arm_enabled:
            return
        self.__arm_enabled = enabled
        self.get_logger().info(f"Arm enable level: {enabled}")

    def __on_torque_state_received(self, msg: Bool):
        """Track the hardware's OpenCAN torque level for readiness."""
        enabled = bool(msg.data)
        if enabled == self.__torque_enabled:
            return
        self.__torque_enabled = enabled
        self.get_logger().info(f"Arm torque level: {enabled}")

    def __on_hardware_armed_received(self, msg: Bool):
        """Track whether the hardware actually completed its enable sequence."""
        armed = bool(msg.data)
        if armed == self.__hardware_armed:
            return
        self.__hardware_armed = armed
        self.get_logger().info(f"Hardware armed: {armed}")

    def __on_drive_fault_received(self, msg: UInt8MultiArray):
        """Track the hardware's drive fault state for readiness."""
        faulted = bool(msg.data)
        if faulted == self.__drive_faulted:
            return
        self.__drive_faulted = faulted
        if faulted:
            self.get_logger().error(
                f"Arm hardware drive fault on joints {list(msg.data)}")
        else:
            self.get_logger().info("Arm hardware drive fault cleared")

    def __on_torque_request_received(self, msg: Bool):
        """Track the action driver's requested torque level."""
        self.__torque_request = bool(msg.data)
        self.__publish_hardware_levels()

    def __select_control_source(self, request):
        """Decide whether one control request may take effect.

        Every requestable source needs a ready, non-E-stopped arm.  Releasing
        control is always accepted.  Action-driver ownership is reported from
        the action state and cannot be requested here.
        """
        current = self.__control_source
        if request == ArmControlSource.NONE:
            return ArmControlSource.NONE, True, "control released"
        if request not in REQUESTABLE_CONTROL_SOURCES:
            return current, False, "unknown control request"
        if self.__estop:
            return current, False, "e-stop active"
        if not self.__ready:
            return current, False, "arm not ready"
        return request, True, f"{request.name.lower()} control granted"

    def __on_control_request(self, msg: UInt8):
        """Accept or reject one control ownership request."""
        request = parse_control_source(msg.data)
        if request is None:
            self.get_logger().warning(
                f"Unknown control request {int(msg.data)}")
            return
        source, accepted, reason = self.__select_control_source(request)
        if not accepted:
            self.get_logger().warning(f"Control request rejected: {reason}")
            return
        if source == self.__control_source:
            return
        self.__control_source = source
        # Stale producer intent must not carry into the new owner's window.
        self.__planner_pose = None
        self.__planner_at = 0.0
        self.__cobot_pose = None
        self.__cobot_at = 0.0
        self.__calibration_pose = None
        self.__calibration_at = 0.0
        self.__publish_handover_stop()
        if (source != ArmControlSource.NONE
                and self.__action_state != ACTION_ACTIVE_IDLE):
            # A manual/planner takeover cancels the action explicitly; the
            # velocity input topic is no longer a control-flow signal.
            self.__action_cancel_publisher.publish(
                String(data=ARM_ACTION_CANCEL_COMMAND))
        self.get_logger().info(f"Requested control source: {source.name}")

    def __toggle_cobot(self):
        """Toggle between TELEOP and COBOT ownership."""
        if self.__control_source == ArmControlSource.COBOT:
            target = ArmControlSource.TELEOP
        elif self.__ready and not self.__estop:
            target = ArmControlSource.COBOT
        else:
            self.get_logger().warning(
                "Co-bot toggle rejected: arm not ready")
            return
        self.__on_control_request(UInt8(data=int(target)))

    def __toggle_typing(self):
        """Toggle automatic-typing ownership."""
        if self.__effective_control_source() == ArmControlSource.TYPING:
            target = ArmControlSource.TELEOP
        else:
            target = ArmControlSource.TYPING
        self.__on_control_request(UInt8(data=int(target)))

    def __on_teleop_velocity(self, msg: Velocity):
        """Forward teleop and let an active stick take ownership.

        Teleop is the operator's direct manual input, so any real
        deflection preempts the other motion owners.  That includes the
        action driver, co-bot, calibration, typing, and auto.  A zero
        sample is idle input and changes no ownership, but it must still
        reach the planner while teleop owns the arm.  Dropping it there
        makes the planner coast on its last nonzero velocity until the
        staleness timeout, which shows up as a multi-second stop.
        """
        if self.__estop or not self.__ready:
            return
        if self.__teleop_has_motion(msg):
            self.__claim_teleop_priority()
        if self.__control_source == ArmControlSource.TELEOP:
            self.__velocity_publisher.publish(msg)

    @staticmethod
    def __teleop_has_motion(msg):
        """Return True when any teleop axis exceeds the stop deadband."""
        return any(
            abs(float(value)) > TELEOP_STOP_EPSILON
            for value in (
                msg.linear_x,
                msg.linear_y,
                msg.linear_z,
                msg.angular_x,
                msg.angular_y,
                msg.angular_z,
            )
        )

    def __claim_teleop_priority(self):
        """Make teleop the owner and stop every other motion source.

        Teleop is the manual override.  It must not need a separate control
        request: the act of moving the stick is the request.  An active
        action is cancelled explicitly; co-bot and calibration stop when
        they see the control-source change.
        """
        if self.__effective_control_source() == ArmControlSource.TELEOP:
            return
        self.__control_source = ArmControlSource.TELEOP
        self.__planner_pose = None
        self.__planner_at = 0.0
        self.__cobot_pose = None
        self.__cobot_at = 0.0
        self.__calibration_pose = None
        self.__calibration_at = 0.0
        if self.__action_state != ACTION_ACTIVE_IDLE:
            self.__action_cancel_publisher.publish(
                String(data=ARM_ACTION_CANCEL_COMMAND))
        self.__publish_handover_stop()
        self.get_logger().info("Teleop preempted arm control")

    def __on_producer_pose_received(self, msg: ArmJointsPose):
        """Latch one producer pose under the source it stamped."""
        if self.__estop:
            return
        source = msg.source.strip().lower()
        if source not in (
                ARM_POSE_SOURCE_ROUTE_PLANNER,
                ARM_POSE_SOURCE_ACTION_DRIVER,
                ARM_POSE_SOURCE_COBOT,
                ARM_POSE_SOURCE_CALIBRATION):
            self.get_logger().warning(
                f"Ignoring pose with unknown source '{msg.source}'")
            return
        effective = self.__effective_control_source()
        if source == ARM_POSE_SOURCE_ROUTE_PLANNER:
            if effective not in PLANNER_CONTROL_SOURCES:
                return
        elif source == ARM_POSE_SOURCE_COBOT:
            if effective not in COBOT_CONTROL_SOURCES:
                return
        elif source == ARM_POSE_SOURCE_CALIBRATION:
            if effective not in CALIBRATION_CONTROL_SOURCES:
                return
        elif effective != ArmControlSource.ACTION_DRIVER:
            return
        pose = self.__read_pose(msg)
        if pose is None:
            self.get_logger().warning(
                f"Ignoring non-finite pose from '{source}'")
            return
        now = time.monotonic()
        if source == ARM_POSE_SOURCE_ROUTE_PLANNER:
            self.__planner_pose = pose
            self.__planner_at = now
        elif source == ARM_POSE_SOURCE_COBOT:
            self.__cobot_pose = pose
            self.__cobot_at = now
        elif source == ARM_POSE_SOURCE_CALIBRATION:
            self.__calibration_pose = pose
            self.__calibration_at = now
        else:
            self.__action_pose = pose
            self.__action_at = now

        # Forward the new pose now instead of waiting for the next control
        # tick.  The timer still refreshes an otherwise quiet stream, so
        # safety's freshness window is never the thing that adds latency.
        if self.__estop or not self.__ready:
            return
        authorized, speed, authorized_source = self.__authorized_pose(now)
        if authorized is None or authorized_source != source:
            return
        self.__publish_pose(
            authorized, speed, authorized_source, self.__current_state())

    def __publish_pose(self, pose, speed, source, state):
        """Publish one authorized pose and note when it was sent."""
        self.__last_authorized_pose = (list(pose), float(speed), source)
        self.__last_pose_publish_at = time.monotonic()
        self.__pose_publisher.publish(
            self.__make_request(pose, speed, source, state))

    def __read_pose(self, msg):
        """Return ``(five joint angles, requested speed)`` from a pose."""
        angles = [
            float(getattr(msg, joint)) for joint in ARM_JOINT_NAMES
        ]
        if any(not math.isfinite(angle) for angle in angles):
            return None
        speed = float(msg.max_joint_speed)
        if not math.isfinite(speed) or speed < 0.0:
            speed = 0.0
        return angles, speed

    def __on_action_state_received(self, msg: Int8):
        """Track the action driver's current action substate."""
        if self.__estop:
            return
        value = int(msg.data)
        if value not in (
                ACTION_ACTIVE_IDLE,
                ACTION_ACTIVE_HOMING,
                ACTION_ACTIVE_FLIPPING,
                ACTION_ACTIVE_ZENITH,
                ACTION_ACTIVE_RESTING,
                ACTION_ACTIVE_GUIDE):
            self.get_logger().warning(
                f"Ignoring unknown action state {value}")
            return
        previous = self.__effective_control_source()
        previous_action = self.__action_state
        if value != previous_action:
            # A new action must not inherit the previous action's in-flight
            # pose; that stale latch could be forwarded for one frame.
            self.__action_pose = None
            self.__action_at = 0.0
        self.__action_state = value
        self.__action_state_at = time.monotonic()
        if (value != ACTION_ACTIVE_IDLE
                and previous_action == ACTION_ACTIVE_IDLE):
            # An action takes ownership; do not let a producer pose latched
            # just before the handover become fresh again when it ends.
            self.__planner_pose = None
            self.__planner_at = 0.0
            self.__cobot_pose = None
            self.__cobot_at = 0.0
            self.__calibration_pose = None
            self.__calibration_at = 0.0
        if value == ACTION_ACTIVE_IDLE \
                and previous_action == ACTION_ACTIVE_RESTING:
            # The restore ends in the crouch pose, which is not inside the
            # operator mode.  Keep the resting envelope until a new command
            # selects a mode that actually contains the measured pose.
            self.__held_resting_mode = True
        elif value != ACTION_ACTIVE_IDLE:
            self.__held_resting_mode = False
        # The action driver owns motion for the whole action, including
        # transitions between action substates.
        if self.__effective_control_source() != previous:
            self.__publish_handover_stop()
        if (value == ACTION_ACTIVE_IDLE
                and previous_action in (
                    ACTION_ACTIVE_FLIPPING, ACTION_ACTIVE_HOMING)):
            # The achieved pose decides the side once ownership returns.
            # Without this the policy keeps the pre-flip limit set and the
            # next authorized pose clamps the arm back across the boundary.
            self.__policy.settle_side(self.__measured)
            self.__publish_policy_state(self.__current_state())

    def __on_command_received(self, msg: String):
        """Route one semantic arm command to its owning handler."""
        command = msg.data.strip()
        if not command:
            return
        if command == COBOT_TOGGLE_COMMAND:
            self.__toggle_cobot()
            return
        if command == TYPING_TOGGLE_COMMAND:
            self.__toggle_typing()
            return
        if command == CALIBRATION_TOGGLE_COMMAND:
            # The calibration tool owns this command and its own start/stop
            # state; the master only routes the shared command topic.
            return
        if is_gate_command(command):
            self.__handle_gate_command(command)
            return
        if (command in END_EFFECTOR_COMMANDS
                or command == END_EFFECTOR_STOP_COMMAND):
            if command in END_EFFECTOR_COMMANDS \
                    and (self.__estop or not self.__ready):
                self.get_logger().warning(
                    f"End-effector command '{command}' blocked: arm not ready")
                return
            self.__end_effector_publisher.publish(String(data=command))
            return
        if is_action_command(command):
            # The action driver subscribes to the same command topic.
            return
        if is_planner_command(command):
            # The route planner subscribes to the same command topic.
            return
        self.get_logger().info(f"Unrouted arm command '{command}'")

    def __on_joint_angle_received(self, joint: str):
        """Build the measured-angle callback for one joint."""
        index = ARM_JOINT_NAMES.index(joint)

        def callback(msg: Float32):
            """Record one measured joint angle."""
            value = float(msg.data)
            self.__measured[index] = wrap2pi(value) \
                if math.isfinite(value) else float("nan")
            self.__readiness.update(index, value)

        return callback

    # ------------------------------------------------------------------
    # State ownership
    # ------------------------------------------------------------------

    def __publish_error(self, reason, code=ARM_ERROR_REJECTED):
        """Publish one packed arm error and its human-readable reason."""
        self.__error_seq = (self.__error_seq + 1) & 0xFF
        payload = (self.__error_seq << 16) | ((code & 0xFF) << 8)
        # Reason first: the basestation refreshes its banner when the
        # sequence changes, so the matching text must already be there.
        self.__error_reason_publisher.publish(String(data=reason))
        self.__error_publisher.publish(UInt32(data=payload))

    def __refuse_gate_command(self, command, detail):
        """Log and publish one gate command the master will not apply."""
        reason = f"Arm command '{command}' ignored: {detail}"
        self.get_logger().warning(reason)
        self.__publish_error(reason)

    def __handle_gate_command(self, command):
        """Apply one limit-mode or joint-lock command."""
        if self.__estop:
            self.__refuse_gate_command(command, "e-stop active")
            return
        is_lock = command.startswith(GATE_LOCK_COMMAND_PREFIX)
        if (not is_lock
                and any(not math.isfinite(angle)
                        for angle in self.__measured)):
            self.__refuse_gate_command(command, "joint feedback incomplete")
            return
        if self.__action_state != ACTION_ACTIVE_IDLE and not is_lock:
            # Limit-mode changes wait for the action to finish, but a joint
            # lock is an immediate safety command.  Dropping it because an
            # action owns the arm is how a wrist lock pressed during a flip
            # silently does nothing.
            self.__refuse_gate_command(command, "an action owns the arm")
            return

        result, reason = self.__apply_gate_command(
            command, self.__ee_octant())
        if result is None:
            reason = f"Unknown arm command '{command}'"
            self.get_logger().warning(reason)
            self.__publish_error(reason, ARM_ERROR_UNKNOWN_COMMAND)
            return
        if not result:
            message = f"Arm command rejected: {reason}"
            self.get_logger().warning(message)
            self.__publish_error(reason or message)
        else:
            if not is_lock:
                self.__held_resting_mode = False
            self.__publish_policy_state(self.__current_state())

    def __apply_gate_command(self, command, octant=None):
        """Dispatch one gate command; returns ``(result, reason)``."""
        angles = list(self.__measured)
        if command.startswith(GATE_LOCK_COMMAND_PREFIX):
            argument = command[len(GATE_LOCK_COMMAND_PREFIX):]
            try:
                index = int(argument)
            except ValueError:
                return None, ""
            return self.__policy.toggle_joint_lock(
                index, self.__action_state)
        if command in ("pnp_normal", "normal"):
            return self.__policy.set_pnp_normal(angles, octant)
        if command in ("planar", "toggle_planar"):
            return self.__policy.toggle_planar(angles, octant)
        if command in ("toggle_flipped", "flipped"):
            return self.__policy.toggle_flipped(angles, octant)
        return None, ""

    def __resting_blocked_by_locks(self):
        """Return True when resting cannot move a locked shoulder/elbow."""
        active = ACTION_ACTIVE_RESTING
        locks = self.__policy.effective_locks(active)
        return bool(locks[ArmJoint.SHOULDER] or locks[ArmJoint.ELBOW])

    def __ee_octant(self):
        """Return the measured end-effector octant, or None if unknown."""
        if any(not math.isfinite(angle) for angle in self.__measured):
            return None
        position = self.__fk_model.solve_forward_kinematics(
            self.__measured).position()
        return octant_from_position(position)

    def __update_zenith_region(self):
        """Track the measured straight-up cylinder with hysteresis."""
        tol = ZENITH_ANGLE_TOL
        if self.__zenith_region:
            tol += REGION_HYSTERESIS_RAD
        self.__zenith_region = is_zenith_pose(self.__measured, tol=tol)

    def __current_state(self):
        """Build the authoritative ArmState for the current owner.

        ``limit_mode`` is the only limit selector the safety limits node
        uses.  Action identity stays in the action driver: an active action
        normally exposes the full-range travel mode, but a planar operator
        selection is kept active for the whole move.  Resting is the one
        action-owned override and exposes the resting mode.  Operator locks
        are never released by an action.  The observed zenith region locks
        the base so the arm cannot swivel out of the straight-up cylinder.
        Typing is only a control source; it has no limit set or lock policy
        of its own, so it leaves the mode and locks from ``ArmPolicy``
        untouched.
        """
        self.__update_zenith_region()
        active = self.__action_state
        if active == ACTION_ACTIVE_RESTING:
            mode = ArmLimitMode.RESTING
        elif active == ACTION_ACTIVE_IDLE and self.__held_resting_mode:
            mode = ArmLimitMode.RESTING
        elif active != ACTION_ACTIVE_IDLE and self.__policy.planar:
            # A planar operator mode is not an action-owned override.  Keep
            # the base band and planar claw envelope enforced for the whole
            # move; only resting is allowed to replace the operator mode.
            mode = ArmLimitMode.PLANAR
        elif active != ACTION_ACTIVE_IDLE:
            mode = ArmLimitMode.FULL_RANGE
        else:
            mode = self.__policy.mode()

        return ArmState(
            limit_mode=int(mode),
            locked_joints=[
                bool(flag) for flag in self.__policy.effective_locks(
                    active, self.__zenith_region)
            ],
            planar=bool(self.__policy.planar),
            flipped=bool(self.__policy.flipped),
        )

    def __publish_policy_state(self, state):
        """Publish the limit mode, locked joint list, and planar flag."""
        # The state topic is a list of locked joint indices in
        # ARM_JOINT_NAMES order.
        locked_joints = [
            index
            for index, locked in enumerate(state.locked_joints)
            if locked
        ]
        self.__limit_mode_publisher.publish(
            UInt8(data=int(state.limit_mode)))
        self.__locked_publisher.publish(
            UInt8MultiArray(data=locked_joints))
        self.__planar_publisher.publish(Bool(data=bool(state.planar)))
        self.__flipped_publisher.publish(Bool(data=bool(state.flipped)))
        self.__zenith_publisher.publish(
            Bool(data=bool(self.__zenith_region)))

    def __publish_hardware_levels(self):
        """Publish the hardware torque and resting levels.

        The action driver only requests torque; the master owns the hardware
        topics.  The hardware ignores a torque enable while E-stopped, so the
        request is passed through rather than forcing a torque drop here.
        """
        self.__torque_publisher.publish(Bool(data=bool(self.__torque_request)))
        self.__resting_publisher.publish(
            Bool(data=self.__action_state == ACTION_ACTIVE_RESTING))

    def __publish_action_admit(self):
        """Admit the active action only with the mode it was admitted under."""
        admit = ACTION_ACTIVE_IDLE
        if not self.__estop and self.__ready \
                and self.__action_state != ACTION_ACTIVE_IDLE:
            if not (self.__action_state == ACTION_ACTIVE_RESTING
                    and self.__resting_blocked_by_locks()):
                admit = self.__action_state
        mode = int(self.__current_state().limit_mode)
        self.__admit_publisher.publish(
            UInt8MultiArray(data=[int(admit), mode]))

    def __expire_action_state(self):
        """Drop a stale action substate."""
        if self.__action_state == ACTION_ACTIVE_IDLE:
            return
        if time.monotonic() - self.__action_state_at <= POSE_TIMEOUT_SEC:
            return
        if self.__action_state == ACTION_ACTIVE_RESTING:
            self.__held_resting_mode = True
        self.__action_state = ACTION_ACTIVE_IDLE
        self.__action_state_at = 0.0
        # Ownership returned to the requested source; stop the previous
        # owner's motion the same way every other handover does.
        self.__publish_handover_stop()
        self.__publish_hardware_levels()
        self.__publish_action_admit()

    # ------------------------------------------------------------------
    # Control cycle
    # ------------------------------------------------------------------

    def __update(self):
        """Publish readiness, state, and at most one authorized pose."""
        self.__expire_action_state()
        if self.__readiness.ready() and not self.__policy.inferred:
            if self.__policy.sync(self.__measured, self.__ee_octant()):
                self.get_logger().info("Arm policy initialized")

        ready = (
            not self.__estop
            and self.__arm_enabled
            and self.__hardware_armed
            and self.__torque_enabled
            and not self.__drive_faulted
            and self.__readiness.ready()
            and all(math.isfinite(angle) for angle in self.__measured))
        if ready != self.__ready:
            self.__ready = ready
            if not ready:
                self.__publish_zero_velocity()
            self.get_logger().info(f"Arm ready: {ready}")
        self.__ready_publisher.publish(Bool(data=ready))

        if self.__action_state == ACTION_ACTIVE_RESTING \
                and self.__resting_blocked_by_locks():
            if not self.__resting_cancel_sent:
                self.__resting_cancel_sent = True
                self.__action_cancel_publisher.publish(
                    String(data=ARM_ACTION_CANCEL_COMMAND))
                self.get_logger().warning(
                    "Resting cancelled: shoulder or elbow is locked")
        else:
            self.__resting_cancel_sent = False

        pose, speed, source = (None, 0.0, None)
        now = time.monotonic()
        if ready:
            pose, speed, source = self.__authorized_pose(now)
        state = self.__current_state()
        self.__publish_policy_state(state)
        self.__publish_hardware_levels()
        self.__publish_action_admit()
        if pose is None:
            return
        # A new producer pose is sent from its subscription callback.  This
        # tick only fills the gap when the producer has been quiet for more
        # than a cycle, so a one-shot producer still keeps safety's pose
        # stream fresh without doubling the stream.
        if now - self.__last_pose_publish_at >= DT * 1.5:
            self.__publish_pose(pose, speed, source, state)

    def __authorized_pose(self, now):
        """Return ``(angles, speed, source)``, or all-None when idle."""
        if (self.__action_state != ACTION_ACTIVE_IDLE
                and self.__action_pose is not None
                and now - self.__action_at <= POSE_TIMEOUT_SEC):
            angles, speed = self.__action_pose
            return angles, speed, ARM_POSE_SOURCE_ACTION_DRIVER
        effective = self.__effective_control_source()
        if (effective in COBOT_CONTROL_SOURCES
                and self.__cobot_pose is not None
                and now - self.__cobot_at <= POSE_TIMEOUT_SEC):
            angles, speed = self.__cobot_pose
            return angles, speed, ARM_POSE_SOURCE_COBOT
        if (effective in CALIBRATION_CONTROL_SOURCES
                and self.__calibration_pose is not None
                and now - self.__calibration_at <= POSE_TIMEOUT_SEC):
            angles, speed = self.__calibration_pose
            return angles, speed, ARM_POSE_SOURCE_CALIBRATION
        planner_fresh = (
            effective in PLANNER_CONTROL_SOURCES
            and self.__planner_pose is not None
            and now - self.__planner_at <= POSE_TIMEOUT_SEC)
        if planner_fresh:
            angles, speed = self.__planner_pose
            return angles, speed, ARM_POSE_SOURCE_ROUTE_PLANNER
        return None, 0.0, None

    def __make_request(self, angles, speed, source, state):
        """Build one ArmJointsRequest from angles, speed, source, and state."""
        return ArmJointsRequest(
            pose=ArmJointsPose(
                **dict(zip(
                    ARM_JOINT_NAMES, (float(v) for v in angles))),
                source=source,
                max_joint_speed=float(speed),
            ),
            state=state,
        )

    def __effective_control_source(self):
        """Return the source that actually owns motion right now."""
        if self.__action_state != ACTION_ACTIVE_IDLE:
            return ArmControlSource.ACTION_DRIVER
        return self.__control_source

    def __publish_handover_stop(self):
        """Publish the new owner and stop motion from the previous one."""
        self.__publish_control_source()
        self.__publish_zero_velocity()
        self.__publish_stop_jog()

    def __publish_control_source(self):
        """Publish the effective control owner."""
        self.__control_source_publisher.publish(
            UInt8(data=int(self.__effective_control_source())))

    def __publish_zero_velocity(self):
        """Publish a neutral velocity to stop the current owner."""
        self.__velocity_publisher.publish(Velocity())

    def __publish_stop_jog(self):
        """Stop any held end-effector jog."""
        self.__end_effector_publisher.publish(
            String(data=END_EFFECTOR_STOP_COMMAND))

    def run(self):
        """Spin the node until shutdown."""
        self.get_logger().info("Arm master started")
        rclpy.spin(self)
        self.get_logger().info("Arm master stopped")


def main():
    """Run the arm master node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmMasterNode()
        node.run()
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
