"""ROS node that owns the arm's CAN hardware link.

The global rover master owns ``/ESTOP`` and ``/ARM/STATE/ENABLED``; the arm
master owns the OpenCAN torque level.  This node only follows those
levels, applies the final hardware envelope, and holds the measured pose on
a stop.  It never publishes command ownership or limit policy.
"""

import math

from helpers.arm_constants import (
    ArmJoint,
    ARM_ENABLED_TOPIC,
    ARM_TORQUE_ENABLED_TOPIC, ARM_TORQUE_STATE_TOPIC,
    CURRENT_ANGLE_TOPICS, CURRENT_VELOCITY_TOPICS, DT,
    ESTOP_TOPIC, FIRE_SOLENOID_TOPIC,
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
from custom_interfaces.msg import Can

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import Bool, Float32

from .open_can_handler import OpenCanHandler

# Measured angles are republished on every position response so consumers can
# use the topic age as a feedback-liveness signal: a stalled drive answers each
# request with the same angle, and suppressing those samples would look like a
# dead feedback path.  A late subscriber still needs the periodic refresh so an
# arm that is not being polled (or an unchanged joint) initializes.
FEEDBACK_REFRESH_CYCLES = max(1, int(round(1.0 / DT)))

# While the arm is disabled or E-stopped the drive is still expected to hold
# its measured pose.  Re-assert that hold and the enable controlword at this
# period so one dropped SDO frame, or a drive that times out its controlword,
# cannot let the arm sag under gravity.
HOLD_REFRESH_SEC = 0.2

# Torque is the co-bot control signal, so poll it every control cycle.  Motor
# current is diagnostic and can run at a much lower rate to save CAN traffic.
CURRENT_POLL_CYCLES = 10

# Number of control cycles to leave between configuration writes so the
# drive's SDO server can process each one.  The mode read-back is given a
# few cycles to arrive before it is evaluated.
IP_CONFIG_STEP_CYCLES = 2
IP_MODE_RESPONSE_CYCLES = 4
# How many times to re-run the IP configuration when 0x6061 does not report
# mode 7.  After this many attempts the arm stays disabled.
IP_CONFIG_RETRIES = 3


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
        # Torque is a hardware execution level owned by the action driver.
        # The hardware follows it and does not latch or time it out.
        self.__torque_enabled = True
        self.__velocity_toggle = False
        self.__feedback_refresh_counter = 0
        self.__current_poll_counter = 0
        # IP configuration/enable handshake.  The arm stays disabled until
        # every drive reports mode 7 in 0x6061 and the CiA 402 enable
        # sequence has been written.
        self.__enable_pending = False
        self.__enable_failed = False
        self.__ip_config_step = -1
        self.__ip_config_wait = 0
        self.__ip_config_retries = 0
        self.__ip_mode_seen = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self.__ip_enable_step = -1
        self.__ip_enable_wait = 0
        self.__motors_target_angles = [float("nan")] * len(ArmJoint)
        self.__motors_actual_angles = [float("nan")] * len(ArmJoint)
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
        self.create_timer(
            timer_period_sec=TORQUE_STATE_REFRESH_SEC,
            callback=self.__publish_torque_state,
        )
        # Keep the disable/E-stop hold asserted while the arm is not taking
        # new targets.  This is a no-op while the arm is enabled and running.
        self.create_timer(
            timer_period_sec=HOLD_REFRESH_SEC,
            callback=self.__refresh_hold,
        )
        self.__publish_torque_state()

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

        # create subscribers for the arm motor angle commands
        self.create_subscription(
            msg_type=Float32,
            topic=TARGET_ANGLE_TOPICS[ArmJoint.BASE],
            callback=self.__base_callback,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Float32,
            topic=TARGET_ANGLE_TOPICS[ArmJoint.SHOULDER],
            callback=self.__shoulder_callback,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Float32,
            topic=TARGET_ANGLE_TOPICS[ArmJoint.ELBOW],
            callback=self.__elbow_callback,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Float32,
            topic=TARGET_ANGLE_TOPICS[ArmJoint.WRIST_BEND],
            callback=self.__wrist_bend_callback,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Float32,
            topic=TARGET_ANGLE_TOPICS[ArmJoint.WRIST_TWIST],
            callback=self.__wrist_twist_callback,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Float32,
            topic=TARGET_ANGLE_TOPICS[ArmJoint.GRIPPER],
            callback=self.__gripper_callback,
            qos_profile=10,
        )
        self.create_subscription(
            msg_type=Bool,
            topic=FIRE_SOLENOID_TOPIC,
            callback=self.__fire_solenoid_callback,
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

    def __base_callback(self, msg: Float32):
        """Send the requested base angle to the motor."""
        self.__send_motor_command(ArmJoint.BASE, msg.data)

    def __shoulder_callback(self, msg: Float32):
        """Send the requested shoulder angle to the motor."""
        self.__send_motor_command(ArmJoint.SHOULDER, msg.data)

    def __elbow_callback(self, msg: Float32):
        """Send the requested elbow angle to the motor."""
        self.__send_motor_command(ArmJoint.ELBOW, msg.data)

    def __wrist_bend_callback(self, msg: Float32):
        """Send the requested wrist bend angle to the motor."""
        self.__send_motor_command(ArmJoint.WRIST_BEND, msg.data)

    def __wrist_twist_callback(self, msg: Float32):
        """Send the requested wrist twist angle to the motor."""
        self.__send_motor_command(ArmJoint.WRIST_TWIST, msg.data)

    def __gripper_callback(self, msg: Float32):
        """Send the requested gripper position to the gripper motor."""
        self.__send_motor_command(ArmJoint.GRIPPER, msg.data)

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

        # reject message that are the same as current
        if self.__motors_target_angles[motor_idx] == target_angle:
            return

        # send the angle through the backend that owns this motor
        if self.__open_can.handles(motor_idx):
            self.__open_can.send_angle(motor_idx, target_angle)
        elif motor_idx in STANDARD_CAN_ANGLE_SIGNALS:
            if not self.__send_standard_angle(motor_idx, target_angle):
                return
        else:
            self.get_logger().error(
                f"No driver for {motor_idx.name}")
            return

        # update the target angle only after a successful send
        self.__motors_target_angles[motor_idx] = target_angle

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
        self.__enable_pending = False
        self.__enable_failed = False
        self.__ip_config_step = -1
        self.__ip_enable_step = -1
        self.get_logger().info("E-STOP latched: holding measured arm pose")

        # Lock the current pose instead of removing torque.  Send each
        # measured position as the new target while the arm is still
        # enabled, so the drives hold where they are and a later re-enable
        # cannot resume a stale in-flight target.
        self.__forget_targets()
        self.__target_measured_positions()
        self.arm_enabled = False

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
            self.__enable_pending = False
            self.__enable_failed = False
            self.__ip_config_step = -1
            self.__ip_enable_step = -1
            if not self.arm_enabled:
                return
            # A disable (for example the arm Teensy heartbeat timing out)
            # must not remove OpenCAN torque: the arm would drop under
            # gravity.  Hold the measured pose and only stop accepting new
            # targets until the master re-enables the arm.
            self.__target_measured_positions()
            self.arm_enabled = False
            self.__forget_targets()
            self.get_logger().info(
                "Arm disabled; holding measured pose "
                "(OpenCAN torque retained)")
            return

        if self.__enable_failed:
            return
        if self.__enable_pending:
            # The configuration handshake owns the enable path until it
            # confirms IP mode and writes the CiA 402 enable sequence.
            return
        if self.arm_enabled:
            # The master republishes this level while the arm is enabled.
            # Re-assert the enable controlword so a dropped frame cannot
            # leave the motors latched off.
            self.__open_can.set_enabled(self.__torque_enabled)
            return

        # Pull a fresh position sample before configuration so the first
        # post-enable command never starts from stale feedback.
        self.request_position()
        self.__enable_pending = True
        self.__ip_config_step = 0
        self.__ip_config_wait = IP_CONFIG_STEP_CYCLES
        self.__ip_config_retries = 0
        self.__ip_mode_seen = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self.__ip_enable_step = -1
        self.get_logger().info(
            "Arm enable requested; configuring IP mode before energizing")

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
            if self.arm_enabled:
                self.__open_can.set_enabled(True)
        else:
            self.get_logger().info("Torque disabled")
            self.__enable_pending = False
            self.__ip_config_step = -1
            self.__ip_enable_step = -1
            self.__forget_targets()
            self.__open_can.set_enabled(False)
        self.__publish_torque_state()

    def __refresh_hold(self):
        """Re-assert the E-stop/disable hold and drive enable level.

        The E-stop and disable handlers latch the hold once.  Repeating it
        keeps the drive from sagging if a frame is lost or if the drive drops
        its controlword after a quiet period.  Torque-off is left alone: the
        arm is intentionally limp in that state.
        """
        if self.__enable_pending or self.__enable_failed:
            return
        if self.arm_enabled and not self.__estop:
            return
        if self.__torque_enabled:
            self.__open_can.set_enabled(True)
        self.__target_measured_positions()

    def __target_measured_positions(self):
        """Send each measured position as the target.

        Used by the E-STOP and disable handlers to lock the current pose.
        Both backends bypass the safety limits node: the drive must hold its
        measured position even though the node is no longer accepting motion.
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
            self.__motors_target_angles[motor_idx] = float("nan")
            if self.__open_can.handles(motor_idx):
                self.__open_can.hold_position(
                    motor_idx, float(measured))
            elif motor_idx in STANDARD_CAN_ANGLE_SIGNALS:
                if self.__send_standard_angle(motor_idx, float(measured)):
                    self.__motors_target_angles[motor_idx] = float(measured)

    def __publish_torque_state(self):
        """Report the torque level for diagnostics."""
        self.__torque_state_publisher.publish(
            Bool(data=self.__torque_enabled))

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
            if self.__handle_profile_diagnostic(motor_idx, can_message):
                return
            angle = self.__open_can.decode_angle(motor_idx, can_message)
            if angle is None:
                # Not a position response.  Try the velocity object (0x606C)
                # from the diagnostic poll, then the co-bot torque/current
                # objects (0x6077 / 0x6078).  Each decoder rejects frames
                # whose object index does not match.
                velocity = self.__open_can.decode_velocity(
                    motor_idx, can_message)
                if velocity is not None:
                    self.__velocity_publishers[motor_idx].publish(
                        Float32(data=velocity))
                    return
                torque = self.__open_can.decode_torque(can_message)
                if torque is not None:
                    self.__motors_torque[motor_idx] = float(torque)
                    self.__torque_publishers[motor_idx].publish(
                        Float32(data=float(torque)))
                    return
                current = self.__open_can.decode_current(can_message)
                if current is not None:
                    self.__motors_current[motor_idx] = float(current)
                    self.__current_publishers[motor_idx].publish(
                        Float32(data=float(current)))
                return
        else:
            angle = self.__decode_standard_angle(can_message)
        if angle is None:
            return
        if not math.isfinite(angle):
            self.get_logger().warning(
                f"Ignoring non-finite feedback for {motor_idx.name}")
            return

        # Publish every received sample, even when the angle is unchanged,
        # so consumers can use the topic age as a feedback-liveness signal;
        # a joint stalled against a stop still answers every request with
        # the same angle.
        self.__motors_actual_angles[motor_idx] = angle
        self.__angle_publishers[motor_idx].publish(Float32(data=angle))
        self.get_logger().debug(
            f"{motor_idx.name} angle {math.degrees(angle):.1f} deg")

    def __handle_profile_diagnostic(self, motor_idx, can_message) -> bool:
        """Log one enable-time mode/interpolation read-back, if it matches."""
        mode = self.__open_can.decode_modes(can_message)
        if mode is not None:
            self.__ip_mode_seen[motor_idx] = mode
            if mode == MOTOR_PROFILE_MODE:
                self.get_logger().info(
                    f"{motor_idx.name} mode display: {mode} (IP)")
            else:
                self.get_logger().warning(
                    f"{motor_idx.name} mode display {mode}, expected "
                    f"{MOTOR_PROFILE_MODE} (IP)")
            return True

        supported = self.__open_can.decode_supported_modes(can_message)
        if supported is not None:
            modes = self.__open_can.describe_supported_modes(supported)
            self.get_logger().info(
                f"{motor_idx.name} supported drive modes: "
                f"0x{supported:02X} ({modes})")
            if not supported & (1 << 6):
                self.get_logger().warning(
                    f"{motor_idx.name} does not advertise IP mode")
            return True

        interpolation = self.__open_can.decode_interpolation_time(
            can_message)
        if interpolation is not None:
            subindex, value = interpolation
            self.get_logger().info(
                f"{motor_idx.name} 0x60C2:{subindex:02d} = {value}")
            return True

        status = self.__open_can.decode_statusword(can_message)
        if status is not None:
            self.get_logger().info(
                f"{motor_idx.name} statusword 0x{status:04X} "
                f"(IP active={bool(status & (1 << 12))})")
            return True
        return False

    def __advance_ip_sequence(self):
        """Advance the paced IP configuration / enable handshake.

        Runs one step per control cycle so each SDO has time to be processed.
        The drive is never explicitly disabled: if it was enabled before the
        enable request it keeps torque while the mode and interpolation
        period are updated.  The arm only starts accepting motion targets
        after every drive answers 0x6061 with mode 7, the measured pose has
        been written to 0x60C1:01, and the 0x1F controlword (Enable
        Operation + Enable Interpolation) has been sent.
        """
        if self.__ip_config_step >= 0:
            if self.__ip_config_wait > 0:
                self.__ip_config_wait -= 1
                return

            if self.__ip_config_step == 0:
                for motor_idx in JOINT_MESSAGE_IDS:
                    self.__open_can.set_mode(
                        motor_idx, MOTOR_PROFILE_MODE)
            elif self.__ip_config_step == 1:
                for motor_idx in JOINT_MESSAGE_IDS:
                    self.__open_can.set_interpolation_time(
                        motor_idx,
                        MOTOR_INTERPOLATION_TIME_VALUE,
                        MOTOR_INTERPOLATION_TIME_EXPONENT,
                    )
            elif self.__ip_config_step == 2:
                self.__ip_mode_seen = {
                    motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
                # Only the mode read is needed for the handshake.  Keeping
                # this to one frame per motor avoids overrunning the drive's
                # SDO server with the larger diagnostic set.
                for motor_idx in JOINT_MESSAGE_IDS:
                    self.__open_can.request_modes(motor_idx)
                self.__ip_config_step = 3
                self.__ip_config_wait = IP_MODE_RESPONSE_CYCLES
                return
            elif self.__ip_config_step == 3:
                self.__evaluate_ip_configuration()
                return

            self.__ip_config_step += 1
            self.__ip_config_wait = IP_CONFIG_STEP_CYCLES
            return

        if self.__ip_enable_step >= 0:
            if self.__ip_enable_wait > 0:
                self.__ip_enable_wait -= 1
                return
            if not self.__measured_open_can_ready():
                self.get_logger().debug(
                    "Waiting for OpenCAN angle feedback before enabling IP")
                return
            # Preload the IP target with the current pose so enabling the
            # interpolator cannot send the arm to zero or a stale target.
            self.__target_measured_positions()
            # 0x0F enables operation; bit 4 (0x10) enables interpolation.
            # Do not first write 0: the drive keeps torque throughout.
            self.__open_can.set_controlword(0x1F)
            self.__ip_enable_step = -1
            self.__enable_pending = False
            self.arm_enabled = True
            self.get_logger().info("Arm enabled in IP mode (0x1F)")
            # One-time diagnostic read-back for the log.  It does not gate
            # motion; the mode handshake already passed.
            self.__open_can.request_profile_diagnostics()

    def __measured_open_can_ready(self) -> bool:
        """Return True once every OpenCAN joint has a measured angle."""
        return all(
            math.isfinite(self.__motors_actual_angles[motor_idx])
            for motor_idx in JOINT_MESSAGE_IDS)

    def __evaluate_ip_configuration(self):
        """Check the 0x6061 mode read-back and retry or fail the enable."""
        missing = [
            motor_idx for motor_idx, mode in self.__ip_mode_seen.items()
            if mode != MOTOR_PROFILE_MODE]
        if not missing:
            self.get_logger().info(
                "IP mode confirmed on base, shoulder, and elbow; "
                "holding measured pose before enabling")
            self.__ip_config_step = -1
            self.__ip_enable_step = 0
            self.__ip_enable_wait = IP_CONFIG_STEP_CYCLES
            return

        names = ", ".join(motor_idx.name for motor_idx in missing)
        self.__ip_config_retries += 1
        if self.__ip_config_retries < IP_CONFIG_RETRIES:
            self.get_logger().warning(
                f"IP mode not confirmed on {names}; retrying "
                f"({self.__ip_config_retries}/{IP_CONFIG_RETRIES})")
            self.__ip_config_step = 0
            self.__ip_config_wait = IP_CONFIG_STEP_CYCLES
            return

        self.get_logger().error(
            f"IP mode not confirmed on {names} after "
            f"{IP_CONFIG_RETRIES} attempts; leaving the drives in their "
            f"previous enable state")
        self.__ip_config_step = -1
        self.__enable_pending = False
        self.__enable_failed = True

    def request_position(self):
        """Ask the OpenCAN motors for their current positions.

        This runs even while the arm is disabled so measured angles stay
        available to the controller.  Velocity is a slow diagnostic poll:
        one of the shoulder/elbow velocity objects is requested on the same
        cadence as the late-subscriber feedback refresh.
        """
        self.__open_can.request_positions()
        # Torque is the co-bot control signal, so poll every cycle.
        self.__open_can.request_torque()
        self.__current_poll_counter = (
            (self.__current_poll_counter + 1) % CURRENT_POLL_CYCLES)
        if self.__current_poll_counter == 0:
            self.__open_can.request_current()

        self.__feedback_refresh_counter = (
            (self.__feedback_refresh_counter + 1) % FEEDBACK_REFRESH_CYCLES)
        if self.__feedback_refresh_counter == 0:
            self.__publish_measured_angles()
            self.__velocity_toggle = not self.__velocity_toggle
            self.__open_can.request_velocity(
                ArmJoint.SHOULDER if self.__velocity_toggle
                else ArmJoint.ELBOW)

        if self.__enable_pending:
            self.__advance_ip_sequence()

    def __publish_measured_angles(self):
        """Republish the latest measured angles for late subscribers.

        Position responses are published as they arrive, but a consumer that
        starts after the arm, or a joint that is not currently being polled,
        would otherwise never initialize from a stationary pose.
        """
        for motor_idx in ArmJoint:
            angle = self.__motors_actual_angles[motor_idx]
            if math.isfinite(angle):
                self.__angle_publishers[motor_idx].publish(
                    Float32(data=angle))
        for motor_idx in PRIMARY_ARM_JOINTS:
            torque = self.__motors_torque[motor_idx]
            if math.isfinite(torque):
                self.__torque_publishers[motor_idx].publish(
                    Float32(data=torque))
            current = self.__motors_current[motor_idx]
            if math.isfinite(current):
                self.__current_publishers[motor_idx].publish(
                    Float32(data=current))

    def destroy_node(self):
        """Disable the motors before shutting the node down."""
        # This node owns OpenCAN torque, including the shutdown disable.
        # The CAN transport no longer sends the arm-drive defaults, so a
        # full-stack shutdown relies on this best-effort frame getting out
        # while the bus is still open.
        try:
            self.arm_enabled = False
            self.__open_can.set_enabled(False)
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
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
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
