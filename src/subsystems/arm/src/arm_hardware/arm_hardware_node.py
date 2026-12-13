"""ROS node that owns the arm's CAN hardware link.

The global rover master owns ``/ESTOP`` and ``/ARM/STATE/ENABLED``; the arm
master owns the OpenCAN torque level.  This node only follows those
levels, applies the final hardware envelope, and holds the measured pose on
a stop.  It never publishes command ownership or limit policy.
"""

import math
import time
from functools import partial

from helpers.arm_constants import (
    ArmJoint,
    ARM_DRIVE_FAULT_TOPIC,
    ARM_ENABLED_TOPIC,
    ARM_FAULT_RESET_TOPIC,
    ARM_HARDWARE_ARMED_TOPIC,
    ARM_TORQUE_ENABLED_TOPIC, ARM_TORQUE_STATE_TOPIC,
    CURRENT_ANGLE_TOPICS, CURRENT_VELOCITY_TOPICS, DT,
    ENABLE_RETRY_SEC,
    ESTOP_TOPIC, FEEDBACK_TIMEOUT_SEC, FIRE_SOLENOID_TOPIC,
    JOINT_MESSAGE_IDS, MOTOR_CURRENT_TOPICS,
    MOTOR_INTERPOLATION_TIME_EXPONENT, MOTOR_INTERPOLATION_TIME_VALUE,
    MOTOR_PROFILE_MODE, PRIMARY_ARM_JOINTS,
    STANDARD_CAN_ANGLE_SIGNALS, STANDARD_CAN_READ_MOTORS,
    TARGET_ANGLE_TOPICS, TORQUE_STATE_REFRESH_SEC,
    TORQUE_TOPICS, hardware_angle_limits,
)
from constants.CAN_constants import (
    CAN_MESSAGE_IDS,
    TEENSY_CAN_MESSAGES,
    Subsystems_Names,
)
from constants.CAN_structs import Message
from constants.can_encoding import TeensyCommunication
from constants.can_frames import build_can_frame
from constants.status_codes import describe_statusword
from custom_interfaces.msg import Can

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import Bool, Float32, UInt8MultiArray

from .open_can_handler import OpenCanHandler

# While the arm is disabled or E-stopped the drive is still expected to hold
# its measured pose.  Re-assert that hold and the enable controlword at this
# period so one dropped SDO frame, or a drive that times out its controlword,
# cannot let the arm sag under gravity.
HOLD_REFRESH_SEC = 0.2

# Torque is the co-bot control signal, so poll it every control cycle.  Motor
# current is diagnostic and can run at a much lower rate to save CAN traffic.
CURRENT_POLL_CYCLES = 10

# Poll statusword/error every 10 control cycles (~0.4 s) so a tripped drive
# does not silently ignore 0x60C1 targets.
HEALTH_POLL_CYCLES = 10

# Pacing for the IP enable sequence.  Each SDO step gets a couple of control
# cycles so the drive's SDO server can process it, and the mode read-back
# gets several cycles before it is evaluated.
IP_ENABLE_STEP_CYCLES = 2
IP_MODE_CONFIRM_CYCLES = 4

# Fault reset is a CiA 402 state-machine handshake, not a single write.  Give
# the drive time to finish its fault reaction, hold bit 7 long enough to be
# seen, and confirm after the shutdown write.  The drive may need several
# attempts if the first reset edge lands during the reaction.
FAULT_RESET_SETTLE_SEC = 0.5
FAULT_RESET_PULSE_SEC = 0.5
FAULT_RESET_CONFIRM_SEC = 0.5
FAULT_RESET_ATTEMPTS = 3

# Give the one-time enable read-back a few cycles to reach the drive before
# requesting 0x6061/0x60C2 for the log.  It is diagnostic only; it does not
# gate motion or retry.
PROFILE_DIAG_DELAY_CYCLES = 3

# How often the Profile Position self-heal re-applies mode 1 when a drive is
# not reporting the mode it is configured for.  It runs even while the arm is
# disabled and faulted, so a drive that boots in the wrong mode can be fixed
# before the fault is reset.
PP_ENFORCE_PERIOD_SEC = 1.0


class ArmHardwareNode(Node):
    """Bridge the arm ROS topics to the motor backends over CAN."""

    __open_can: OpenCanHandler
    __angle_publishers: dict[ArmJoint, Publisher]
    __can_publishers: dict[CAN_MESSAGE_IDS, Publisher]

    # The arm MUST be enabled to move. This is a safety feature that
    # prevents unexpected arm motion.
    arm_enabled: bool
    __motors_target_angles: list[float]
    __motors_actual_angles: list[float]

    def __init__(self):
        """Set up arm state, topic wiring, and the position request timer."""
        super().__init__("arm_hardware")

        self.arm_enabled = False
        self.__estop = False
        self.__enable_ignored_logged = False
        # The global master republishes /ARM/STATE/ENABLED at 1 Hz, but the
        # latch lets a failed sequence retry sooner, lets a successful fault
        # reset re-arm immediately, and survives a missed edge.
        self.__enable_requested = False
        self.__enable_retry_at = 0.0
        # Torque is a hardware execution level owned by the action driver.
        # The hardware follows it and does not latch or time it out.
        self.__torque_enabled = True
        self.__current_poll_counter = 0
        # False until every drive's configured mode and the measured-pose
        # preload have been applied.  The hold refresh uses 0x0F (no
        # interpolation) until then so it cannot latch a stale 0x60C1 target
        # before the preload.
        self.__hold_ready = False
        self.__profile_diag_countdown = -1
        # Linear mode-confirmation state.  -1 = idle; 0..9 are the paced
        # steps that confirm 0x6061 before the enable controlword is written.
        self.__ip_enable_step = -1
        self.__ip_enable_wait = 0
        self.__fault_reset_step = -1
        self.__fault_reset_wait = 0
        self.__fault_reset_latched = False
        self.__fault_reset_joints = []
        self.__fault_reset_attempts = 0
        self.__ip_mode_seen = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self.__ip_status_seen = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self.__ip_interp_seen = {
            motor_idx: {1: None, 2: None}
            for motor_idx in JOINT_MESSAGE_IDS}
        self.__motors_target_angles = [float("nan")] * len(ArmJoint)
        self.__motors_actual_angles = [float("nan")] * len(ArmJoint)
        # Raw 0x6064 ticks for the OpenCAN joints.  Holds and the 0x607A
        # guard use these directly so they never round-trip through a
        # single-turn radian value.
        self.__motors_actual_ticks = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        # Timestamp of the last accepted 0x6064 sample per joint.  A cached
        # tick is only used for a hold while it is fresh.
        self.__motors_feedback_at = {
            motor_idx: 0.0 for motor_idx in JOINT_MESSAGE_IDS}
        self.__drive_faulted = {
            motor_idx: False for motor_idx in JOINT_MESSAGE_IDS}
        self.__drive_not_ready = {
            motor_idx: False for motor_idx in JOINT_MESSAGE_IDS}
        self.__motors_error_code = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self.__motors_statusword = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        # Last 0x6061 mode display per drive.  Used by the Profile Position
        # self-heal and the mode-change warning.
        self.__motors_mode = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self.__pp_enforce_at = 0.0
        self.__pp_mode_logged = set()
        # Joints whose Profile Position ramp objects have been written since
        # the last mode change.  Re-sends then only need the mode itself.
        self.__pp_profile_configured = set()
        self.__health_poll_counter = HEALTH_POLL_CYCLES // 2
        self.__motors_torque = {
            index: float("nan") for index in PRIMARY_ARM_JOINTS}
        self.__motors_current = {
            index: float("nan") for index in PRIMARY_ARM_JOINTS}

        self.__can_publishers = {}

        self.__open_can = OpenCanHandler(self)

        self.set_arm_motor_publishers()
        self.set_arm_motor_subscribers()

        # arm state and e-stop stay with the node lifecycle
        self.create_subscription(
            msg_type=Bool,
            topic=ARM_ENABLED_TOPIC,
            callback=self.__on_arm_enable_received,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Bool,
            topic=ESTOP_TOPIC,
            callback=self.__on_estop_received,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Bool,
            topic=ARM_TORQUE_ENABLED_TOPIC,
            callback=self.__on_torque_enabled_received,
            qos_profile=10,
        )

        # Request OpenCAN positions at the controller rate.  The feedback
        # path used to run slower than the control loop, which left the
        # planner working from stale angles for several cycles.
        self.create_timer(
            timer_period_sec=DT,
            callback=self.request_position,
        )
        # The master uses this level in /ARM/READY.  Republish it so a
        # master that starts after the hardware still sees the current level.
        # The same timer republishes the drive-fault state for late starters.
        self.create_timer(
            timer_period_sec=TORQUE_STATE_REFRESH_SEC,
            callback=self.__publish_hardware_state,
        )
        # Keep the disable/E-stop hold asserted while the arm is not taking
        # new targets.  This is a no-op while the arm is enabled and running.
        self.create_timer(
            timer_period_sec=HOLD_REFRESH_SEC,
            callback=self.__refresh_hold,
        )
        self.__publish_torque_state()
        self.__publish_armed_state()
        self.__publish_fault_state()

    def set_arm_motor_publishers(self):
        """Create the CAN and joint-state publishers for the arm motors."""
        # one publisher for every outgoing arm CAN message
        for message_id, message in TEENSY_CAN_MESSAGES.items():
            if (message.subsystem == Subsystems_Names.ARM
                    and not message.isforJetson):
                self.__can_publishers[message_id] = self.create_publisher(
                    msg_type=Can,
                    topic=message.topic_name,
                    qos_profile=10,
                )

        # create publishers for the arm motor angles
        self.__angle_publishers = {}
        for motor_idx, topic in CURRENT_ANGLE_TOPICS.items():
            self.__angle_publishers[motor_idx] = self.create_publisher(
                msg_type=Float32,
                topic=topic,
                qos_profile=10,
            )

        # velocity feedback for the OpenCAN joints (diagnostic poll)
        self.__velocity_publishers = {}
        for motor_idx, topic in CURRENT_VELOCITY_TOPICS.items():
            self.__velocity_publishers[motor_idx] = self.create_publisher(
                msg_type=Float32,
                topic=topic,
                qos_profile=10,
            )

        # Torque and motor-current feedback for the co-bot/calibration path.
        self.__torque_publishers = {
            motor_idx: self.create_publisher(
                msg_type=Float32,
                topic=TORQUE_TOPICS[motor_idx],
                qos_profile=10,
            )
            for motor_idx in PRIMARY_ARM_JOINTS
        }
        self.__current_publishers = {
            motor_idx: self.create_publisher(
                msg_type=Float32,
                topic=MOTOR_CURRENT_TOPICS[motor_idx],
                qos_profile=10,
            )
            for motor_idx in PRIMARY_ARM_JOINTS
        }

        self.__torque_state_publisher = self.create_publisher(
            msg_type=Bool,
            topic=ARM_TORQUE_STATE_TOPIC,
            qos_profile=10,
        )

        self.__hardware_armed_publisher = self.create_publisher(
            msg_type=Bool,
            topic=ARM_HARDWARE_ARMED_TOPIC,
            qos_profile=10,
        )

        self.__fault_publisher = self.create_publisher(
            msg_type=UInt8MultiArray,
            topic=ARM_DRIVE_FAULT_TOPIC,
            qos_profile=10,
        )

    def set_arm_motor_subscribers(self):
        """Create the CAN and joint-target subscriptions for the arm motors."""
        # subscribers for the CAN messages coming back from the arm motors
        for message_id, message in TEENSY_CAN_MESSAGES.items():
            if (message.subsystem == Subsystems_Names.ARM
                    and message.isforJetson):
                self.create_subscription(
                    msg_type=Can,
                    topic=message.topic_name,
                    callback=self.__on_new_CAN_message_received,
                    qos_profile=10,
                )

        # One target subscriber per joint.  Bind the joint with partial so
        # the callback cannot capture the loop variable late.
        for joint, topic in TARGET_ANGLE_TOPICS.items():
            self.create_subscription(
                msg_type=Float32,
                topic=topic,
                callback=partial(self.__target_callback, joint),
                qos_profile=10,
            )
        self.create_subscription(
            msg_type=Bool,
            topic=FIRE_SOLENOID_TOPIC,
            callback=self.__fire_solenoid_callback,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Bool,
            topic=ARM_FAULT_RESET_TOPIC,
            callback=self.__fault_reset_callback,
            qos_profile=10,
        )

    def publish_can(self, can_message: Message) -> bool:
        """Encode and publish one arm CAN frame."""
        if can_message is None:
            return False

        packet = TeensyCommunication.encode_can_message(can_message)
        if packet is None:
            self.get_logger().error("Failed to encode CAN message")
            return False

        publisher = self.__can_publishers.get(can_message.id)
        if publisher is None:
            self.get_logger().error(
                f"No publisher for {can_message.name}")
            return False

        publisher.publish(packet)
        return True

    def decode_can_packet(self, msg: Can) -> Message | None:
        """Decode an incoming CAN packet into a Message."""
        try:
            return TeensyCommunication.decode_can_packet(msg)
        except Exception as e:
            self.get_logger().error(f"Failed to decode CAN message: {e}")
            return None

    def __send_standard_values(self, message_id, values):
        """Build and send one standard-CAN frame with explicit signals."""
        template = TEENSY_CAN_MESSAGES.get(message_id)
        if template is None:
            self.get_logger().error(f"Unknown CAN message {message_id}")
            return False
        try:
            frame = build_can_frame(template, values)
        except KeyError as error:
            self.get_logger().error(
                f"{template.name} has no signal {error}")
            return False
        return self.publish_can(frame)

    def __send_standard_angle(self, motor_idx: ArmJoint, angle: float):
        """Send one standard-CAN joint to *angle* [rad]."""
        message_id, signal_name = STANDARD_CAN_ANGLE_SIGNALS[motor_idx]
        return self.__send_standard_values(
            message_id, {signal_name: float(angle)})

    def __send_wrist_targets(self, bend=None, twist=None):
        """Send both wrist axes in one frame.

        ``MOVE_WRIST`` carries both positions.  Sending a frame with only one
        signal set would default the other axis to zero and actively command
        it there.  Both values must therefore always be present.
        """
        if bend is None:
            bend = self.__motors_target_angles[ArmJoint.WRIST_BEND]
        if twist is None:
            twist = self.__motors_target_angles[ArmJoint.WRIST_TWIST]
        if not math.isfinite(bend):
            bend = self.__motors_actual_angles[ArmJoint.WRIST_BEND]
        if not math.isfinite(twist):
            twist = self.__motors_actual_angles[ArmJoint.WRIST_TWIST]
        if not (math.isfinite(bend) and math.isfinite(twist)):
            self.get_logger().error(
                "Refusing a partial MOVE_WRIST frame: both axes must be "
                "finite")
            return False
        for joint, value in (
                (ArmJoint.WRIST_BEND, bend),
                (ArmJoint.WRIST_TWIST, twist)):
            low, high = hardware_angle_limits(joint)
            if value < low or value > high:
                self.get_logger().error(
                    f"Wrist target {value:.4f} rad for {joint.name} is out "
                    f"of limits [{low:.4f}, {high:.4f}] rad")
                return False
        if (self.__motors_target_angles[ArmJoint.WRIST_BEND] == bend
                and self.__motors_target_angles[ArmJoint.WRIST_TWIST]
                == twist):
            return True
        sent = self.__send_standard_values(
            CAN_MESSAGE_IDS.MOVE_WRIST,
            {
                "Position_Bend": float(bend),
                "Position_Twist": float(twist),
            },
        )
        if sent:
            self.__motors_target_angles[ArmJoint.WRIST_BEND] = float(bend)
            self.__motors_target_angles[ArmJoint.WRIST_TWIST] = float(twist)
        return sent

    def __decode_standard_angle(self, can_message: Message) -> float | None:
        """Return the measured angle [rad] from a position frame, else None."""
        try:
            return float(can_message.signals["Position"].value)
        except KeyError:
            return None

    def __target_callback(self, motor_idx: ArmJoint, msg: Float32):
        """Forward one joint target to the backend that owns it."""
        self.__send_motor_command(motor_idx, msg.data)

    def __fire_solenoid_callback(self, msg: Bool):
        """Fire one solenoid strike on a `true` command.

        This is a command, not a state: `true` is one strike, the Teensy
        energizes and retracts the solenoid on its own, `false` is ignored,
        and there is no "solenoid off" command to send.
        """
        if not msg.data or not self.arm_enabled:
            return

        template = TEENSY_CAN_MESSAGES.get(CAN_MESSAGE_IDS.MOVE_SOLENOID)
        if template is None:
            self.get_logger().error("MOVE_SOLENOID is not defined")
            return

        try:
            frame = build_can_frame(template, {"Enabled": 1})
        except KeyError:
            self.get_logger().error(
                f"{template.name} has no Enabled signal")
            return
        self.publish_can(frame)
        self.get_logger().debug("Solenoid strike frame sent")

    def __fault_reset_callback(self, msg: Bool):
        """Start one explicit CiA 402 fault-reset sequence on a `true` edge."""
        if not msg.data:
            self.__fault_reset_latched = False
            return
        if self.__fault_reset_latched:
            return
        self.__fault_reset_latched = True
        if self.__estop:
            self.get_logger().warning(
                "Ignoring fault reset while E-STOP is latched")
            return
        if self.arm_enabled or not self.__torque_enabled:
            self.get_logger().warning(
                "Ignoring fault reset while the arm is enabled or torque "
                "is off")
            return
        if self.__fault_reset_step >= 0:
            return
        if not any(self.__drive_faulted.values()):
            self.get_logger().info(
                "Fault reset requested; no drive fault is latched")
            return
        self.__fault_reset_joints = [
            motor_idx for motor_idx in JOINT_MESSAGE_IDS
            if self.__drive_faulted[motor_idx]]
        # Pull the current error codes before touching the controlword so a
        # failed reset can report why the drive latched the fault.
        for motor_idx in self.__fault_reset_joints:
            self.__open_can.request_error(motor_idx)
        self.__fault_reset_attempts = 1
        self.__fault_reset_step = 0
        self.__fault_reset_wait = 0
        self.get_logger().info(
            f"Resetting OpenCAN drive faults on "
            f"{self.__fault_reset_joint_list(self.__fault_reset_joints)} "
            f"(attempt 1/{FAULT_RESET_ATTEMPTS})")

    def __forget_targets(self):
        """Drop cached targets so a re-enable cannot resume stale motion.

        The cache exists only to suppress duplicate frames.  After an
        E-stop or a disable there is no current target any more, so the next
        target the planner publishes must be sent even when it matches the
        value that was in flight before the stop.
        """
        self.__motors_target_angles = [float("nan")] * len(ArmJoint)

    def __send_motor_command(
        self, motor_idx: ArmJoint, target_angle: float
    ):
        """Validate and send an angle target for one motor."""
        # only send message if arm is enabled
        if not self.arm_enabled:
            return

        target_angle = float(target_angle)
        if not math.isfinite(target_angle):
            self.get_logger().error(
                f"Target angle for motor {motor_idx.name} is not finite")
            return

        # A drive with torque off cannot act on a target.  The wrist and
        # gripper are Teensy-side and unaffected by the OpenCAN torque level.
        if self.__open_can.handles(motor_idx) and not self.__torque_enabled:
            return

        # Final safety envelope.  The master owns the active mode; the
        # hardware accepts the union of the normal and resting windows.
        lower, upper = hardware_angle_limits(motor_idx)
        if target_angle < lower or target_angle > upper:
            self.get_logger().error(
                f"Target angle {target_angle:.4f} rad for motor "
                f"{motor_idx.name} is out of limits "
                f"[{lower:.4f}, {upper:.4f}] rad"
            )
            return

        if motor_idx in (ArmJoint.WRIST_BEND, ArmJoint.WRIST_TWIST):
            if motor_idx == ArmJoint.WRIST_BEND:
                self.__send_wrist_targets(bend=target_angle)
            else:
                self.__send_wrist_targets(twist=target_angle)
            return

        if self.__open_can.handles(motor_idx):
            if self.__open_can.is_pp(motor_idx):
                # Profile Position follows 0x607A: write each new target as
                # it arrives.  There is no interpolation buffer to keep
                # primed, so a repeated target is not re-sent.
                if self.__motors_target_angles[motor_idx] == target_angle:
                    return
                self.__open_can.send_angle(motor_idx, target_angle)
                self.__motors_target_angles[motor_idx] = target_angle
                return
            # Cache the validated target.  The 25 Hz stream sends 0x60C1
            # every control cycle, so a steady target is not deduplicated
            # away and the drive's interpolation buffer stays primed.
            self.__motors_target_angles[motor_idx] = target_angle
            return

        # reject message that are the same as current
        if self.__motors_target_angles[motor_idx] == target_angle:
            return

        if motor_idx in STANDARD_CAN_ANGLE_SIGNALS:
            if not self.__send_standard_angle(motor_idx, target_angle):
                return
        else:
            self.get_logger().error(
                f"No driver for {motor_idx.name}")
            return

        # update the target angle only after a successful send
        self.__motors_target_angles[motor_idx] = target_angle

    def __stream_opencan_targets(self):
        """Write an IP target (or measured hold) to 0x60C1 every cycle.

        IP mode consumes a point from 0x60C1 each interpolation period.  The
        topic callback only caches the newest target, so a steady target is
        still streamed at the control rate instead of being deduplicated
        away.  When no target is cached (for example immediately after the
        enable seed), stream the fresh measured tick so the interpolation
        buffer keeps a zero-motion point.  Only a fully enabled, mode-confirmed
        arm streams, and only joints that run IP mode.
        """
        if not self.arm_enabled or not self.__hold_ready:
            return
        if self.__ip_enable_step >= 0 or self.__fault_reset_step >= 0:
            return
        for motor_idx in JOINT_MESSAGE_IDS:
            if self.__open_can.is_pp(motor_idx):
                # Profile Position only acts on a new 0x607A target; the
                # topic callback already wrote it.
                continue
            target = self.__motors_target_angles[motor_idx]
            if math.isfinite(target):
                self.__open_can.send_angle(motor_idx, float(target))
                continue
            # Do not substitute a stale tick or an old target here.  A
            # transient feedback dropout skips this cycle; a real drive
            # reset is caught by the health poll and the enable path.
            ticks = self.__fresh_open_can_ticks(motor_idx)
            if ticks is not None:
                self.__open_can.hold_ticks(motor_idx, ticks)

    def __on_estop_received(self, msg: Bool):
        """Latch or clear the E-STOP and hold the arm's measured pose."""
        # /ESTOP is level-triggered: True stops the arm, False clears the
        # latch. The node stays alive so the arm can resume after a
        # transient heartbeat loss.
        if not msg.data:
            if not self.__estop:
                return
            self.__estop = False
            self.__enable_ignored_logged = False
            self.get_logger().info("E-STOP cleared: arm can be re-enabled")
            return

        if self.__estop:
            return
        self.__estop = True
        self.get_logger().info("E-STOP latched: holding measured arm pose")

        # A latched stop withdraws the enable request.  The global master
        # republishes its level, so clearing the stop is enough for a still-
        # enabled arm to resume; a stray enable while latched is refused.
        self.__enable_requested = False
        self.__enable_retry_at = 0.0
        self.__fault_reset_step = -1
        # Lock the current pose instead of removing torque.  Send each
        # measured position as the new target while the arm is still
        # enabled, so the drives hold where they are and a later re-enable
        # cannot resume a stale in-flight target.
        self.__forget_targets()
        self.__target_measured_positions()
        self.arm_enabled = False
        # Cancel an in-progress IP confirmation; the drives keep holding.
        self.__ip_enable_step = -1
        self.__publish_armed_state()

    def __on_arm_enable_received(self, msg: Bool):
        """Enable or disable the motors, honouring the E-STOP latch."""
        # An E-STOP latches the arm off; ignore enable requests until the
        # level clears so a stray enable cannot move the arm.
        if self.__estop and msg.data:
            if not self.__enable_ignored_logged:
                self.__enable_ignored_logged = True
                self.get_logger().warning(
                    "Ignoring arm enable while E-STOP is latched")
            return

        if not msg.data:
            # Cancel a pending IP confirmation; disabling must stop it.
            self.__enable_requested = False
            self.__enable_retry_at = 0.0
            self.__ip_enable_step = -1
            self.__forget_targets()
            if not self.arm_enabled:
                return
            # A disable (for example the arm Teensy heartbeat timing out)
            # must not remove OpenCAN torque: the arm would drop under
            # gravity.  Hold the measured pose and only stop accepting new
            # targets until the master re-enables the arm.
            self.__target_measured_positions()
            self.arm_enabled = False
            self.__publish_armed_state()
            self.get_logger().info(
                "Arm disabled; holding measured pose "
                "(OpenCAN torque retained)")
            return

        # A fresh edge should not wait out a backoff scheduled by an older
        # failed attempt.
        if not self.__enable_requested:
            self.__enable_retry_at = 0.0
        self.__enable_requested = True

        if self.arm_enabled:
            # The master republishes this level while the arm is enabled.
            # Re-assert the enable controlword so a dropped frame cannot
            # leave the motors latched off.  Refresh the 0x607A guard first:
            # if a drive reset to Profile Position mid-run, the 0x1F bit 4
            # must mean "hold here", not "go to the power-on zero target".
            if not self.__torque_enabled:
                self.__open_can.set_enabled(False)
                return
            guarded = self.__preload_pp_targets()
            for motor_idx in JOINT_MESSAGE_IDS:
                if self.__open_can.is_pp(motor_idx):
                    # 0x607A is this joint's motion target, so the guard
                    # above skipped it.  Writing the measured pose here
                    # would overwrite the commanded target once a second and
                    # stall the joint; only re-assert the controlword.
                    self.__open_can.set_controlword_for(
                        motor_idx,
                        self.__open_can.enable_controlword(motor_idx))
                elif motor_idx in guarded:
                    self.__open_can.set_controlword_for(
                        motor_idx,
                        self.__open_can.enable_controlword(motor_idx))
                else:
                    # No fresh measured tick, so there is no safe 0x607A
                    # guard for this drive.  Hold it with interpolation
                    # disabled rather than risk a PP "new setpoint" move.
                    self.__open_can.set_controlword_for(motor_idx, 0x0F)
            return

        # Confirm each drive's mode before its enable controlword.
        # __maybe_start_enable also retries from the control timer, so a
        # dropped SDO does not need a new edge.
        self.__maybe_start_enable()

    def __on_torque_enabled_received(self, msg: Bool):
        """Follow the master's OpenCAN torque level.

        The hardware executes the level; it does not own the latch, timeout,
        or restore policy.  A `true` level while the E-stop is latched is
        still refused as a local safety interlock.
        """
        enabled = bool(msg.data)
        if enabled == self.__torque_enabled:
            return

        if enabled and self.__estop:
            self.get_logger().warning(
                "Ignoring torque enable while E-STOP is latched")
            return

        self.__torque_enabled = enabled
        if enabled:
            self.get_logger().info("Torque enabled")
            self.__enable_retry_at = 0.0
            if self.__enable_requested:
                self.__maybe_start_enable()
        else:
            self.get_logger().info("Torque disabled")
            # The only path that removes drive torque: an explicit
            # torque-off request, such as the resting action.
            self.arm_enabled = False
            self.__ip_enable_step = -1
            self.__fault_reset_step = -1
            self.__hold_ready = False
            self.__forget_targets()
            self.__open_can.set_enabled(False)
            self.__publish_armed_state()
        self.__publish_torque_state()

    def __refresh_hold(self):
        """Re-assert the E-stop/disable hold and drive enable level.

        The E-stop and disable handlers latch the hold once.  Repeating it
        keeps the drive from sagging if a frame is lost or if the drive drops
        its controlword after a quiet period.  Torque-off is left alone: the
        arm is intentionally limp in that state.
        """
        if self.arm_enabled and not self.__estop:
            return
        if not self.__torque_enabled:
            return
        # The enable sequence and the fault reset own the target and
        # controlword while they run; the 200 ms hold must not add writes or
        # overwrite their state.  The sequence seeds the measured pose itself
        # before enabling.
        if self.__ip_enable_step >= 0:
            return
        if self.__fault_reset_step >= 0:
            return
        # Write the hold target first so enabling interpolation can never
        # consume a stale 0x60C1 value.
        self.__target_measured_positions()
        if not self.__measured_open_can_ready():
            self.request_position()
        # Per-motor gating: one silent drive must not stop the hold from
        # being re-asserted on the other two.
        ip_value = 0x1F if self.__hold_ready else 0x0F
        for motor_idx in JOINT_MESSAGE_IDS:
            if self.__fresh_open_can_ticks(motor_idx) is None:
                continue
            if self.__open_can.is_pp(motor_idx):
                # Profile Position needs its set-point bit asserted, exactly
                # as the feature/stable-arm-2 hold did.
                self.__open_can.set_controlword_for(
                    motor_idx,
                    self.__open_can.enable_controlword(motor_idx))
                continue
            self.__open_can.set_controlword_for(motor_idx, ip_value)

    def __enforce_pp_modes(self):
        """Keep the Profile Position joints in their configured mode.

        The base drive faults when it is left in IP mode, and the enable
        sequence refuses to run while a fault is latched.  Without this
        self-heal a drive that boots in the wrong mode could never be
        reconfigured and its fault could never be cleared.  It therefore
        runs while the arm is disabled and even while a fault is set.
        """
        if self.__ip_enable_step >= 0 or self.__fault_reset_step >= 0:
            return
        now = time.monotonic()
        if now < self.__pp_enforce_at:
            return
        self.__pp_enforce_at = now + PP_ENFORCE_PERIOD_SEC
        for motor_idx in JOINT_MESSAGE_IDS:
            if not self.__open_can.is_pp(motor_idx):
                continue
            if (self.__motors_mode.get(motor_idx)
                    == self.__open_can.expected_mode(motor_idx)):
                continue
            if motor_idx not in self.__pp_mode_logged:
                self.__pp_mode_logged.add(motor_idx)
                self.get_logger().info(
                    f"{motor_idx.name} running Profile Position "
                    f"(mode {self.__open_can.expected_mode(motor_idx)}, "
                    f"controlword "
                    f"0x{self.__open_can.enable_controlword(motor_idx):02X})")
            if motor_idx not in self.__pp_profile_configured:
                # First pass (or a fresh mode change) needs the drive's
                # velocity/acceleration limits as well as the mode.
                self.__open_can.configure_pp_profile(motor_idx)
                self.__pp_profile_configured.add(motor_idx)
            else:
                # Unconfirmed retries only need the mode; re-sending the
                # whole limit set every second would flood an unresponsive
                # SDO server with aborts.
                self.__open_can.set_mode(
                    motor_idx, self.__open_can.expected_mode(motor_idx))
            self.__open_can.request_modes(motor_idx)

    def __fresh_open_can_ticks(self, motor_idx: ArmJoint) -> int | None:
        """Return fresh raw 0x6064 ticks for one OpenCAN joint, else None.

        A cached tick is only safe to preload while its position sample is
        fresh.  After a drive power-cycle the old tick can point somewhere
        entirely different, so a stale value must never reach 0x60C1/0x607A.
        """
        if not math.isfinite(self.__motors_actual_angles[motor_idx]):
            return None
        received = self.__motors_feedback_at.get(motor_idx, 0.0)
        if time.monotonic() - received > FEEDBACK_TIMEOUT_SEC:
            return None
        return self.__motors_actual_ticks.get(motor_idx)

    def __target_measured_positions(self):
        """Send each measured position as the target.

        Used by the enable preload and the E-stop/disable handlers to lock the
        current pose.  Both backends bypass the safety limits node: the drive
        must hold its measured position even though the node is no longer
        accepting motion.
        """
        for motor_idx in ArmJoint:
            if motor_idx == ArmJoint.WRIST_TWIST:
                # Sent together with wrist bend in one MOVE_WRIST frame.
                continue
            if motor_idx == ArmJoint.WRIST_BEND:
                bend = self.__motors_actual_angles[ArmJoint.WRIST_BEND]
                twist = self.__motors_actual_angles[ArmJoint.WRIST_TWIST]
                if math.isfinite(bend) and math.isfinite(twist):
                    self.__motors_target_angles[motor_idx] = float("nan")
                    self.__send_wrist_targets(bend=bend, twist=twist)
                continue
            measured = self.__motors_actual_angles[motor_idx]
            if not math.isfinite(measured):
                continue
            if self.__open_can.handles(motor_idx):
                ticks = self.__fresh_open_can_ticks(motor_idx)
                if ticks is None:
                    # Never hold a stale post-reset tick.
                    continue
                # Use the raw 0x6064 value: no radian round-trip, no
                # single-turn clamp, and no offset loss on a multi-turn
                # or past-180-degree power-on position.  The write goes to
                # 0x60C1 for IP joints and 0x607A for Profile Position ones.
                self.__motors_target_angles[motor_idx] = float("nan")
                if self.__open_can.is_pp(motor_idx):
                    self.__open_can.set_target_position_ticks(
                        motor_idx, ticks)
                else:
                    self.__open_can.hold_ticks(motor_idx, ticks)
            elif motor_idx in STANDARD_CAN_ANGLE_SIGNALS:
                self.__motors_target_angles[motor_idx] = float("nan")
                if self.__send_standard_angle(motor_idx, float(measured)):
                    self.__motors_target_angles[motor_idx] = float(measured)

    def __preload_pp_targets(self):
        """Write the measured pose to 0x607A as a wrong-mode guard.

        IP mode ignores 0x607A.  If a drive reset to Profile Position, or the
        mode confirmation was stale, controlword bit 4 there is a new
        set-point; a power-on 0x607A of zero would move the joint to tick 0.
        Writing the measured pose first makes that a zero-delta hold.

        Returns the set of joints whose guard was written from fresh
        feedback.  A joint without a fresh sample must not receive 0x1F
        afterwards: bit 4 there would act on an unguarded 0x607A.

        Profile Position joints are skipped: 0x607A is their motion target,
        so rewriting it here with the measured pose once a second would
        overwrite the commanded target and stall the joint.  Their hold is
        written by :meth:`__target_measured_positions` instead.
        """
        preloaded = set()
        for motor_idx in JOINT_MESSAGE_IDS:
            if self.__open_can.is_pp(motor_idx):
                continue
            ticks = self.__fresh_open_can_ticks(motor_idx)
            if ticks is not None:
                self.__open_can.set_target_position_ticks(motor_idx, ticks)
                preloaded.add(motor_idx)
        return preloaded

    def __maybe_start_enable(self):
        """Start the IP enable sequence when all preconditions hold.

        Runs from the enable callback and the control timer.  Keeping it in
        one place means a failed sequence, a torque cycle, or a fault reset
        all recover through the same path instead of depending on a new
        topology edge.
        """
        if not self.__enable_requested:
            return
        if self.__estop or not self.__torque_enabled:
            return
        if self.arm_enabled:
            return
        if self.__ip_enable_step >= 0 or self.__fault_reset_step >= 0:
            return
        if any(self.__drive_faulted.values()):
            return
        if time.monotonic() < self.__enable_retry_at:
            return
        if not self.__measured_open_can_ready():
            self.get_logger().debug(
                "Waiting for OpenCAN feedback before enabling")
            return
        self.__start_ip_enable()

    def __start_ip_enable(self):
        """Begin the paced IP confirmation before enabling interpolation.

        Sets the arm to the disabled state so motion targets are ignored while
        the sequence runs.  The sequence is advanced by the control timer.
        """
        self.arm_enabled = False
        self.__hold_ready = False
        self.__ip_mode_seen = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self.__ip_status_seen = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self.__ip_interp_seen = {
            motor_idx: {1: None, 2: None}
            for motor_idx in JOINT_MESSAGE_IDS}
        self.__ip_enable_step = 0
        self.__ip_enable_wait = 0
        self.__publish_armed_state()
        self.get_logger().info(
            "Arm enable requested; confirming drive modes before enabling")

    def __advance_ip_enable(self):
        """Advance the paced mode-confirmation / enable sequence.

        Runs from the control timer.  It never writes an enable controlword
        until every drive answers 0x6061 with the mode it is configured for,
        so a drive that is still in the other mode cannot read controlword
        bit 4 as a new set-point and move to its zero target.  Every step
        returns explicitly; there is no fall-through increment that can
        double-advance the state machine.  On failure it holds and schedules
        a retry.
        """
        if self.__ip_enable_wait > 0:
            self.__ip_enable_wait -= 1
            return

        if self.__ip_enable_step == 0:
            # Operation enabled with bit 4 clear.  Every drive stays torqued
            # and an IP drive can buffer 0x60C1 records without acting on
            # them; a Profile Position drive does not take a new set-point.
            self.__open_can.set_controlword(0x0F)
            self.__ip_enable_step = 1
            self.__ip_enable_wait = IP_ENABLE_STEP_CYCLES
            return
        if self.__ip_enable_step == 1:
            for motor_idx in JOINT_MESSAGE_IDS:
                if self.__open_can.is_pp(motor_idx):
                    # Mode plus the profile limits the drive's own
                    # trajectory generator needs.
                    self.__open_can.configure_pp_profile(motor_idx)
                    self.__pp_profile_configured.add(motor_idx)
                else:
                    self.__open_can.set_mode(motor_idx, MOTOR_PROFILE_MODE)
            self.__ip_enable_step = 2
            self.__ip_enable_wait = IP_ENABLE_STEP_CYCLES
            return
        if self.__ip_enable_step == 2:
            for motor_idx in JOINT_MESSAGE_IDS:
                if self.__open_can.is_pp(motor_idx):
                    # Profile Position has no interpolation period.
                    continue
                self.__open_can.set_interpolation_time(
                    motor_idx,
                    MOTOR_INTERPOLATION_TIME_VALUE,
                    MOTOR_INTERPOLATION_TIME_EXPONENT,
                )
            self.__ip_enable_step = 3
            self.__ip_enable_wait = IP_ENABLE_STEP_CYCLES
            return
        if self.__ip_enable_step == 3:
            self.__ip_mode_seen = {
                motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
            self.__open_can.request_modes()
            # Status is enough to reject an already-faulted drive.  The
            # error code is diagnostic and the periodic health poll fetches
            # it, so this keeps the enable-time SDO burst smaller.
            self.__open_can.request_status()
            self.__ip_enable_step = 4
            self.__ip_enable_wait = IP_MODE_CONFIRM_CYCLES
            return
        if self.__ip_enable_step == 4:
            if not self.__ip_mode_confirmed():
                missing = ", ".join(
                    motor_idx.name for motor_idx in JOINT_MESSAGE_IDS
                    if self.__ip_mode_seen.get(motor_idx)
                    != self.__open_can.expected_mode(motor_idx))
                self.__ip_enable_failed(
                    f"Drive mode not confirmed on {missing}")
                return
            faulted = [
                motor_idx.name for motor_idx in JOINT_MESSAGE_IDS
                if self.__drive_faulted.get(motor_idx)]
            if faulted:
                self.__ip_enable_failed(
                    f"Drive fault on {', '.join(faulted)}")
                return
            if not self.__measured_open_can_ready():
                self.__ip_enable_failed(
                    "Drive modes confirmed but OpenCAN feedback was lost")
                return
            # Confirm the interpolation period in its own cycle so the SDO
            # burst stays bounded.
            self.__ip_interp_seen = {
                motor_idx: {1: None, 2: None}
                for motor_idx in JOINT_MESSAGE_IDS}
            self.__open_can.request_interpolation_time()
            self.__ip_enable_step = 5
            self.__ip_enable_wait = IP_MODE_CONFIRM_CYCLES
            return
        if self.__ip_enable_step == 5:
            if not self.__ip_interp_confirmed():
                missing = ", ".join(
                    motor_idx.name for motor_idx in JOINT_MESSAGE_IDS
                    if not self.__open_can.is_pp(motor_idx)
                    and (self.__ip_interp_seen.get(motor_idx, {}).get(1)
                         != MOTOR_INTERPOLATION_TIME_VALUE
                         or self.__ip_interp_seen.get(motor_idx, {}).get(2)
                         != MOTOR_INTERPOLATION_TIME_EXPONENT))
                self.__ip_enable_failed(
                    f"Interpolation period not confirmed on {missing}")
                return
            # Mode 7 and the 50 ms period are active.  Seed 0x60C1 with the
            # measured pose.  A second identical seed is written on the next
            # step, one interpolation period apart, so a multi-point
            # FIFO/spline buffer has a valid P(n-1) before 0x1F.  Profile
            # Position joints get the same measured pose in 0x607A.
            self.__target_measured_positions()
            self.__ip_enable_step = 6
            self.__ip_enable_wait = IP_ENABLE_STEP_CYCLES
            return
        if self.__ip_enable_step == 6:
            # Second seed, plus the 0x607A guard.  If the mode confirmation
            # was stale or the drive ignored it, PP bit 4 then holds here
            # instead of moving to the power-on zero target.
            self.__target_measured_positions()
            self.__preload_pp_targets()
            self.__ip_enable_step = 7
            self.__ip_enable_wait = IP_ENABLE_STEP_CYCLES
            return
        if self.__ip_enable_step == 7:
            for motor_idx in JOINT_MESSAGE_IDS:
                self.__open_can.set_controlword_for(
                    motor_idx,
                    self.__open_can.enable_controlword(motor_idx))
            self.__ip_enable_step = 8
            self.__ip_enable_wait = IP_ENABLE_STEP_CYCLES
            return
        if self.__ip_enable_step == 8:
            self.__ip_status_seen = {
                motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
            self.__open_can.request_status()
            self.__ip_enable_step = 9
            self.__ip_enable_wait = IP_MODE_CONFIRM_CYCLES
            return
        if self.__ip_enable_step == 9:
            missing = [
                motor_idx.name for motor_idx in JOINT_MESSAGE_IDS
                if self.__ip_status_seen.get(motor_idx) is None]
            if missing:
                self.__ip_enable_failed(
                    f"No statusword from {', '.join(missing)}")
                return
            not_enabled = [
                motor_idx.name for motor_idx in JOINT_MESSAGE_IDS
                if not (self.__ip_status_seen[motor_idx] & 0x0004)]
            if not_enabled:
                self.__ip_enable_failed(
                    f"Drive not in Operation Enabled: "
                    f"{', '.join(not_enabled)}")
                return
            self.__ip_enable_step = -1
            self.__ip_enable_wait = 0
            self.arm_enabled = True
            self.__hold_ready = True
            self.__enable_retry_at = 0.0
            self.__profile_diag_countdown = PROFILE_DIAG_DELAY_CYCLES
            self.__publish_armed_state()
            self.get_logger().info("Arm enabled (drive modes confirmed)")
            return

        # Unknown step (for example a corrupted state) is treated as a
        # failure rather than silently advancing past the safety checks.
        self.__ip_enable_failed(
            f"Unknown IP enable step {self.__ip_enable_step}")

    def __ip_mode_confirmed(self) -> bool:
        """Return True when every drive reported its configured mode."""
        return all(
            self.__ip_mode_seen.get(motor_idx)
            == self.__open_can.expected_mode(motor_idx)
            for motor_idx in JOINT_MESSAGE_IDS)

    def __ip_interp_confirmed(self) -> bool:
        """Return True when every IP drive reported the configured 0x60C2."""
        return all(
            self.__ip_interp_seen.get(motor_idx, {}).get(1)
            == MOTOR_INTERPOLATION_TIME_VALUE
            and self.__ip_interp_seen.get(motor_idx, {}).get(2)
            == MOTOR_INTERPOLATION_TIME_EXPONENT
            for motor_idx in JOINT_MESSAGE_IDS
            if not self.__open_can.is_pp(motor_idx))

    def __ip_enable_failed(self, reason: str):
        """Hold safely and schedule another enable attempt."""
        self.__open_can.set_controlword(0x0F)
        self.__ip_enable_step = -1
        self.__ip_enable_wait = 0
        self.arm_enabled = False
        self.__hold_ready = False
        self.__enable_retry_at = time.monotonic() + ENABLE_RETRY_SEC
        self.__publish_armed_state()
        self.get_logger().error(
            f"{reason}; holding and retrying in "
            f"{ENABLE_RETRY_SEC:.1f} s")

    def __advance_fault_reset(self):
        """Step the explicit CiA 402 fault-reset sequence.

        Shutdown -> hold the fault-reset edge -> shutdown clears bit 7 ->
        read status and error.  Each phase uses its own settle time because a
        base drive can still be executing its fault reaction long after the
        fault bit is first reported.  A missed edge is retried a few times
        before reporting the reset incomplete.

        Torque is intentionally removed by the reset; the caller must have
        disabled the arm first.  Every step returns explicitly.
        """
        if self.__fault_reset_wait > 0:
            self.__fault_reset_wait -= 1
            return

        if self.__fault_reset_step == 0:
            for motor_idx in self.__fault_reset_joints:
                self.__open_can.set_controlword_for(motor_idx, 0x0006)
            self.__fault_reset_step = 1
            self.__fault_reset_wait = self.__fault_reset_cycles(
                FAULT_RESET_SETTLE_SEC)
            return
        if self.__fault_reset_step == 1:
            for motor_idx in self.__fault_reset_joints:
                self.__open_can.set_controlword_for(motor_idx, 0x0086)
            self.__fault_reset_step = 2
            self.__fault_reset_wait = self.__fault_reset_cycles(
                FAULT_RESET_PULSE_SEC)
            return
        if self.__fault_reset_step == 2:
            for motor_idx in self.__fault_reset_joints:
                self.__open_can.set_controlword_for(motor_idx, 0x0006)
                self.__open_can.request_status(motor_idx)
                self.__open_can.request_error(motor_idx)
            self.__fault_reset_step = 3
            self.__fault_reset_wait = self.__fault_reset_cycles(
                FAULT_RESET_CONFIRM_SEC)
            return
        if self.__fault_reset_step == 3:
            remaining = [
                motor_idx for motor_idx in self.__fault_reset_joints
                if self.__drive_faulted[motor_idx]]
            if not remaining:
                self.__fault_reset_step = -1
                self.__fault_reset_wait = 0
                self.__fault_reset_joints = []
                self.__fault_reset_attempts = 0
                self.get_logger().info("OpenCAN drive faults cleared")
                # The reset leaves the drive in Shutdown, so torque is off.
                # If the master still commands enable, restore it now
                # instead of waiting for the next 1 Hz level republish.
                self.__enable_retry_at = 0.0
                self.__maybe_start_enable()
                self.__publish_fault_state()
                return
            if self.__fault_reset_attempts < FAULT_RESET_ATTEMPTS:
                self.__fault_reset_attempts += 1
                self.__fault_reset_step = 0
                self.__fault_reset_wait = 0
                self.get_logger().warning(
                    f"Fault reset attempt "
                    f"{self.__fault_reset_attempts - 1}/"
                    f"{FAULT_RESET_ATTEMPTS} incomplete on "
                    f"{self.__fault_reset_joint_list(remaining)}; retrying")
                return
            self.__fault_reset_step = -1
            self.__fault_reset_wait = 0
            self.__fault_reset_joints = []
            self.__fault_reset_attempts = 0
            self.get_logger().error(
                f"Fault reset incomplete on "
                f"{self.__fault_reset_joint_list(remaining)} after "
                f"{FAULT_RESET_ATTEMPTS} attempts")
            self.__publish_fault_state()
            return

        self.__fault_reset_step = -1
        self.__fault_reset_wait = 0

    @staticmethod
    def __fault_reset_cycles(seconds):
        """Convert a fault-reset phase duration to control cycles."""
        return max(1, int(round(float(seconds) / DT)))

    def __fault_reset_joint_list(self, joints):
        """Format faulted joints with their last statusword and error code."""
        entries = []
        for motor_idx in joints:
            status = self.__motors_statusword.get(motor_idx)
            error = self.__motors_error_code.get(motor_idx)
            details = []
            if status is not None:
                details.append(f"status 0x{status:04X}")
            if error is not None:
                details.append(f"error 0x{error:04X}")
            suffix = f" ({', '.join(details)})" if details else ""
            entries.append(f"{motor_idx.name}{suffix}")
        return ", ".join(entries)

    def __publish_hardware_state(self):
        """Republish the hardware levels consumed by the arm master."""
        self.__publish_torque_state()
        self.__publish_armed_state()
        self.__publish_fault_state()

    def __publish_armed_state(self):
        """Report whether the drives are actually enabled and streaming."""
        self.__hardware_armed_publisher.publish(
            Bool(data=self.arm_enabled))

    def __publish_torque_state(self):
        """Report the torque level for diagnostics."""
        self.__torque_state_publisher.publish(
            Bool(data=self.__torque_enabled))

    def __publish_fault_state(self):
        """Report faulted / not-operation-enabled OpenCAN joints."""
        faulted = [
            int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS
            if (self.__drive_faulted[motor_idx]
                or self.__drive_not_ready[motor_idx])]
        self.__fault_publisher.publish(
            UInt8MultiArray(data=faulted))

    def __disable_after_fault(self):
        """Stop treating the arm as motion-ready after a drive fault."""
        self.arm_enabled = False
        self.__hold_ready = False
        self.__ip_enable_step = -1
        self.__ip_enable_wait = 0
        self.__forget_targets()
        self.__publish_armed_state()

    def __on_new_CAN_message_received(self, msg: Can):
        """Decode a motor frame and publish the reported angle."""
        # Feedback is published even while the arm is disabled so the
        # controller can initialize and track the real pose.
        # find the motor that owns this feedback message
        resolved = self.__open_can.resolve_message(msg.id)
        if resolved is not None:
            motor_idx = resolved[0]
        else:
            motor_idx = STANDARD_CAN_READ_MOTORS.get(msg.id)

        if motor_idx is None:
            self.get_logger().warning(
                f"Ignoring CAN feedback with unknown ID {msg.id}")
            return

        can_message = self.decode_can_packet(msg)
        if can_message is None:
            return

        # decode with the backend that owns the motor
        if self.__open_can.handles(motor_idx):
            abort = self.__open_can.decode_abort(can_message)
            if abort is not None:
                index, subindex, code = abort
                self.get_logger().error(
                    f"{motor_idx.name} SDO abort 0x{code:08X} for object "
                    f"0x{index:04X}:{subindex:02X}")
                return
            # Position and torque make up almost all incoming traffic, so
            # check them first.  Each decoder rejects frames whose object
            # index does not match, so the order is a pure fast path.
            position = self.__open_can.decode_position(
                motor_idx, can_message)
            if position is not None:
                ticks, angle = position
                if not math.isfinite(angle):
                    self.get_logger().warning(
                        f"Ignoring non-finite feedback for {motor_idx.name}")
                    return
                self.__motors_actual_ticks[motor_idx] = ticks
                self.__motors_feedback_at[motor_idx] = time.monotonic()
                self.__publish_measured_angle(motor_idx, angle)
                return
            torque = self.__open_can.decode_torque(can_message)
            if torque is not None:
                self.__motors_torque[motor_idx] = float(torque)
                self.__torque_publishers[motor_idx].publish(
                    Float32(data=float(torque)))
                return
            if self.__handle_drive_health(motor_idx, can_message):
                return
            if self.__handle_profile_diagnostic(motor_idx, can_message):
                return
            velocity = self.__open_can.decode_velocity(
                motor_idx, can_message)
            if velocity is not None:
                self.__velocity_publishers[motor_idx].publish(
                    Float32(data=velocity))
                return
            current = self.__open_can.decode_current(can_message)
            if current is not None:
                self.__motors_current[motor_idx] = float(current)
                self.__current_publishers[motor_idx].publish(
                    Float32(data=float(current)))
            return

        angle = self.__decode_standard_angle(can_message)
        if angle is None:
            return
        if not math.isfinite(angle):
            self.get_logger().warning(
                f"Ignoring non-finite feedback for {motor_idx.name}")
            return
        self.__publish_measured_angle(motor_idx, angle)

    def __publish_measured_angle(self, motor_idx, angle: float):
        """Publish every real sample so topic age is a liveness signal."""
        self.__motors_actual_angles[motor_idx] = angle
        self.__angle_publishers[motor_idx].publish(Float32(data=angle))
        self.get_logger().debug(
            f"{motor_idx.name} angle {math.degrees(angle):.1f} deg")

    def __handle_profile_diagnostic(self, motor_idx, can_message) -> bool:
        """Track mode/interpolation read-back and log mode changes only."""
        mode = self.__open_can.decode_modes(can_message)
        if mode is not None:
            previous = self.__motors_mode.get(motor_idx)
            self.__motors_mode[motor_idx] = mode
            if self.__ip_enable_step >= 0:
                self.__ip_mode_seen[motor_idx] = mode
            expected = self.__open_can.expected_mode(motor_idx)
            if mode != previous:
                if mode != expected:
                    # The drive lost its mode; the ramp objects are likely
                    # gone too (power cycle), so re-apply the full profile.
                    self.__pp_profile_configured.discard(motor_idx)
                if mode == expected:
                    self.get_logger().info(
                        f"{motor_idx.name} mode {mode} confirmed")
                else:
                    self.get_logger().warning(
                        f"{motor_idx.name} mode {mode}, expected {expected}")
            return True

        supported = self.__open_can.decode_supported_modes(can_message)
        if supported is not None:
            modes = self.__open_can.describe_supported_modes(supported)
            self.get_logger().info(
                f"{motor_idx.name} supported drive modes: "
                f"0x{supported:02X} ({modes})")
            if (not self.__open_can.is_pp(motor_idx)
                    and not supported & (1 << 6)):
                self.get_logger().warning(
                    f"{motor_idx.name} does not advertise IP mode")
            return True

        interpolation = self.__open_can.decode_interpolation_time(
            can_message)
        if interpolation is not None:
            subindex, value = interpolation
            if self.__ip_enable_step >= 0:
                self.__ip_interp_seen.setdefault(
                    motor_idx, {1: None, 2: None})[subindex] = value
            self.get_logger().info(
                f"{motor_idx.name} 0x60C2:{subindex:02d} = {value}")
            return True
        return False

    def __handle_drive_health(self, motor_idx, can_message) -> bool:
        """Track the statusword fault and Operation Enabled bits.

        A drive that trips a following-error or other fault stops following
        0x60C1.  A drive that drops out of Operation Enabled ignores it too.
        Log each transition once, publish the fault state, and stop treating
        the arm as motion-ready until a fresh enable confirms the drive.
        """
        status = self.__open_can.decode_statusword(can_message)
        if status is not None:
            self.__motors_statusword[motor_idx] = status
            if self.__ip_enable_step >= 0:
                self.__ip_status_seen[motor_idx] = status

            faulted = bool(status & (1 << 3))
            fault_changed = faulted != self.__drive_faulted[motor_idx]
            if fault_changed:
                if faulted:
                    error = self.__motors_error_code[motor_idx]
                    error_text = (
                        f", error 0x{error:04X}"
                        if error is not None else "")
                    self.get_logger().error(
                        f"{motor_idx.name} drive fault (statusword "
                        f"0x{status:04X}: {describe_statusword(status)}"
                        f"{error_text}); motion targets are ignored until "
                        f"it is reset")
                    self.__disable_after_fault()
                else:
                    self.get_logger().info(
                        f"{motor_idx.name} drive fault cleared")
                self.__drive_faulted[motor_idx] = faulted

            # Backstop for a drive that leaves Operation Enabled mid-run.
            # Latch it so disarming the arm does not immediately clear the
            # condition; a later status with bit 2 set clears it.
            op_enabled = bool(status & 0x0004)
            if op_enabled or faulted:
                not_ready = False
            else:
                not_ready = (
                    self.__drive_not_ready[motor_idx]
                    or self.arm_enabled)
            not_ready_changed = (
                not_ready != self.__drive_not_ready[motor_idx])
            if not_ready_changed:
                if not_ready:
                    self.get_logger().error(
                        f"{motor_idx.name} lost Operation Enabled "
                        f"(statusword 0x{status:04X})")
                    self.__disable_after_fault()
                else:
                    self.get_logger().info(
                        f"{motor_idx.name} Operation Enabled restored")
                self.__drive_not_ready[motor_idx] = not_ready

            if faulted or not_ready or fault_changed or not_ready_changed:
                self.__publish_fault_state()
            self.get_logger().debug(
                f"{motor_idx.name} statusword 0x{status:04X}"
                + ("" if self.__open_can.is_pp(motor_idx)
                   else f" (IP active={bool(status & (1 << 12))})"))
            return True

        error_code = self.__open_can.decode_error_code(can_message)
        if error_code is not None:
            previous = self.__motors_error_code[motor_idx]
            self.__motors_error_code[motor_idx] = error_code
            if (self.__drive_faulted[motor_idx] and error_code
                    and error_code != previous):
                self.get_logger().error(
                    f"{motor_idx.name} drive error 0x{error_code:04X}")
            return True
        return False

    def __measured_open_can_ready(self) -> bool:
        """Return True when every OpenCAN joint has fresh measured feedback."""
        return all(
            self.__fresh_open_can_ticks(motor_idx) is not None
            for motor_idx in JOINT_MESSAGE_IDS)

    def request_position(self):
        """Ask the OpenCAN motors for their current positions.

        This runs even while the arm is disabled so measured angles stay
        available to the controller.  Position and torque are the control
        signals and run every cycle.  Current and health are slower
        diagnostic polls, staggered so they do not all request a burst on
        the same tick.  Velocity is not polled: no node consumes the
        ``/ARM/JOINT/CURRENT_VELOCITY_*`` topics, and the once-per-second
        0x606C request was the only 1 Hz CAN traffic while disarmed.
        """
        self.__open_can.request_positions()
        # Torque is the co-bot control signal, so poll every cycle.
        self.__open_can.request_torque()
        self.__current_poll_counter = (
            (self.__current_poll_counter + 1) % CURRENT_POLL_CYCLES)
        if self.__current_poll_counter == 0:
            self.__open_can.request_current()

        self.__health_poll_counter = (
            (self.__health_poll_counter + 1) % HEALTH_POLL_CYCLES)
        if self.__health_poll_counter == 0:
            self.__open_can.request_health()
            # Mode read-back catches a drive that silently left its
            # configured mode, and feeds the Profile Position self-heal.
            self.__open_can.request_modes()

        self.__enforce_pp_modes()

        if self.__profile_diag_countdown > 0:
            self.__profile_diag_countdown -= 1
        elif self.__profile_diag_countdown == 0:
            self.__profile_diag_countdown = -1
            self.__open_can.request_profile_diagnostics()

        if self.__ip_enable_step >= 0:
            self.__advance_ip_enable()
            # A failed step may have completed the sequence; do not start a
            # new attempt in the same control tick.
        if self.__fault_reset_step >= 0:
            self.__advance_fault_reset()
        self.__maybe_start_enable()
        self.__stream_opencan_targets()

    def destroy_node(self):
        """Leave the arm holding its measured pose on shutdown.

        Torque is only removed by an explicit torque-off request.  Disabling
        here would let a node restart or crash drop the arm under gravity.
        The hold is best-effort: it can only get out while the bus is open.
        """
        try:
            self.arm_enabled = False
            self.__ip_enable_step = -1
            self.__fault_reset_step = -1
            self.__refresh_hold()
        except Exception:
            pass
        return super().destroy_node()

    def run(self):
        """Spin the node until it is shut down."""
        self.get_logger().info("Arm hardware started")
        rclpy.spin(self)
        self.get_logger().info("Arm hardware stopped")


def main():
    """Create and run the arm hardware node."""
    # Keep the rclpy context alive through the SIGINT path so destroy_node()
    # can still publish the final measured-pose hold.  SignalHandlerOptions.ALL
    # tears the context down before destroy_node runs, making that publish a
    # no-op.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    motors = None
    try:
        motors = ArmHardwareNode()
        motors.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if motors is not None:
            try:
                motors.destroy_node()
            except Exception:
                pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
