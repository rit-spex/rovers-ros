"""Arm action driver node.

Owns the discrete arm actions: homing, side flips, the zenith pose, and the
resting collapse/restore sequence.  It consumes the measured joint angles and
publishes an ``ArmJointsPose`` with ``source = "action_driver"`` on
``/ARM/JOINTS/REQUEST`` while an action is active.  The master arbitrates the
pose, attaches the authoritative ``ArmState``, and forwards it to the safety
limits node, which applies limits, locks, and the final acceleration ceiling.

The node does not publish hardware joint targets or hardware torque levels
and does not choose the limit mode.  It reports its action state on
``/ARM/ACTION/ACTIVE``, requests torque on
``/ARM/ACTION/TORQUE_REQUEST``, reads the mode, locks, flipped state, and
admission the master publishes, and sends a target pose.  The action driver
owns its own per-joint setpoint ramp; safety is only the ceiling and hard
enforcement point.

Joint targets are pose-only: this node never consumes velocity.  A manual
takeover cancels an active action through ``/ARM/ACTION/CANCEL`` rather than
overloading the velocity input topic as a control-flow signal.
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from custom_interfaces.msg import ArmJointsPose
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
    ACTION_ACTIVE_IDLE,
    ACTION_ACTIVE_TOPIC,
    ACTION_ACTIVE_ZENITH,
    ACTION_ADMIT_TOPIC,
    ACTION_MOVE_SPEED_RAD_S,
    ACTION_OUTPUT_RATE_HZ,
    ARM_ACTION_CANCEL_TOPIC,
    ARM_ACTION_TORQUE_REQUEST_TOPIC,
    ARM_COMMAND_TOPIC,
    ARM_CONTROL_SOURCE_TOPIC,
    ARM_ENABLED_TOPIC,
    ARM_ERROR_REASON_TOPIC,
    ARM_ERROR_REJECTED,
    ARM_ERROR_TOPIC,
    ARM_ERROR_UNKNOWN_COMMAND,
    ARM_FLIPPED_TOPIC,
    ARM_JOINT_NAMES,
    ARM_JOINTS_REQUEST_TOPIC,
    ARM_LIMIT_MODE_TOPIC,
    ARM_LOCKED_JOINTS_TOPIC,
    ARM_PLANAR_TOPIC,
    ARM_POSE_SOURCE_ACTION_DRIVER,
    ARM_READY_TOPIC,
    ARM_TORQUE_STATE_TOPIC,
    DT,
    ESTOP_TOPIC,
    FEEDBACK_TIMEOUT_SEC,
    JOINT_CURRENT_TOPICS,
    ArmControlSource,
    ArmLimitMode,
    is_action_command,
)
from helpers.angles import wrap2pi
from helpers.limit_policy import limit_mode_limits
from helpers.regions import is_resting_pose, is_zenith_pose

from arm_action_driver.actions import ACTION_CONFIG_CLASSES
from arm_action_driver.actions.homing import HomingConfiguration
from arm_action_driver.actions.resting import RestingConfiguration
from arm_action_driver.actions.zenith import ZenithConfiguration
from arm_action_driver.latches import RestingLatches
from arm_action_driver.motion import MoveController
from arm_action_driver.resting_engine import RestingEngine

MANUAL_MOTION_TIMEOUT_SEC = 0.5
# A fresh action may only reuse the driver's last setpoint when it is still
# close to measured.  A larger gap means another owner moved the arm while
# the driver was idle; starting from that old pose would command a jump.
HOLD_REFERENCE_MAX_DIVERGENCE_DEG = 10.0
# A brief readiness gap should pause the action, not discard its goal.  The
# feedback timeout still catches a real loss before the grace window expires.
READY_LOSS_GRACE_SEC = 0.5


class ArmActionDriverNode(Node):
    """Drive the arm's discrete actions and publish their poses."""

    def __init__(self):
        """Create the ROS interfaces and control timer."""
        super().__init__("arm_action_driver")

        # Measured joint angles and the wall time of each sample.
        self.measured = [float("nan")] * len(ARM_JOINT_NAMES)
        self.measured_at = [0.0] * len(ARM_JOINT_NAMES)

        # Mirrored arm state.
        self.estop = False
        self.enabled = False
        self.ready = False
        self.control_source = None
        self._not_ready_since = None
        self.planar = False
        self.flipped = False
        self.limit_mode = None
        self.locked = [False] * len(ARM_JOINT_NAMES)
        self.admitted = ACTION_ACTIVE_IDLE
        self.admitted_mode = None
        self.torque_state = False

        # Action state.
        self.active = ACTION_ACTIVE_IDLE

        # Motion submanagers.
        self.move = MoveController(self)

        # An explicit cancel (or manual takeover) clears a remembered goal.
        self._manual_motion = False
        self._manual_motion_at = 0.0

        # Startup adoption.
        self._adopted = False
        self._motion_started = False

        # Last pose this driver published.  The driver is completely
        # isolated from the safety limits node: its own output is the only
        # ramp start/hold reference, so releasing or pausing an action
        # continues from the setpoint this node last commanded.
        self._last_command_pose = None
        self._last_command_speed = ACTION_MOVE_SPEED_RAD_S

        # Rejection logging and basestation error-event sequencing.
        self._last_reject = None
        self._arm_error_seq = 0

        # Action registry.
        self._actions = [cls() for cls in ACTION_CONFIG_CLASSES]
        self._by_active = {
            config.active_value: config for config in self._actions
        }
        self.homing = self._find(HomingConfiguration)
        self.resting = self._find(RestingConfiguration)
        self._zenith = self._find(ZenithConfiguration)

        self.resting_engine = RestingEngine(self, self.resting)
        self.latches = RestingLatches(self)
        self._engines = {
            "move": self.move,
            "resting": self.resting_engine,
        }

        self._create_interfaces()
        self.create_timer(DT, self._update)
        # Keep a slow setpoint refresh between control ticks for late
        # subscribers; it never changes the motion.
        self.create_timer(
            1.0 / max(1.0, ACTION_OUTPUT_RATE_HZ),
            self._republish_setpoint)
        self.get_logger().info("Arm action driver started")

    def _find(self, cls):
        """Return the registered configuration instance of ``cls``."""
        for config in self._actions:
            if isinstance(config, cls):
                return config
        raise RuntimeError(
            f"Action configuration {cls.__name__} is not registered")

    def engine_for(self, config):
        """Return the motion engine that drives ``config``."""
        return self._engines[config.engine]

    # ------------------------------------------------------------------
    # ROS interfaces
    # ------------------------------------------------------------------

    def _create_interfaces(self):
        """Create the action publishers and subscriptions."""
        self._pose_publisher = self.create_publisher(
            ArmJointsPose, ARM_JOINTS_REQUEST_TOPIC, 10)
        self._active_publisher = self.create_publisher(
            Int8, ACTION_ACTIVE_TOPIC, 10)
        self._torque_publisher = self.create_publisher(
            Bool, ARM_ACTION_TORQUE_REQUEST_TOPIC, 10)
        # Basestation telemetry consumes this existing arm error stream.
        self._error_publisher = self.create_publisher(
            UInt32, ARM_ERROR_TOPIC, 10)
        self._error_reason_publisher = self.create_publisher(
            String, ARM_ERROR_REASON_TOPIC, 10)

        self.create_subscription(
            String, ARM_COMMAND_TOPIC, self._on_command, 10)
        self.create_subscription(
            UInt8, ARM_CONTROL_SOURCE_TOPIC,
            self._on_control_source, 10)
        self.create_subscription(
            String, ARM_ACTION_CANCEL_TOPIC, self._on_cancel, 10)
        self.create_subscription(Bool, ESTOP_TOPIC, self._on_estop, 10)
        self.create_subscription(
            Bool, ARM_ENABLED_TOPIC, self._on_enabled, 10)
        self.create_subscription(
            Bool, ARM_READY_TOPIC, self._on_ready, 10)
        self.create_subscription(
            Bool, ARM_PLANAR_TOPIC, self._on_planar, 10)
        self.create_subscription(
            Bool, ARM_FLIPPED_TOPIC, self._on_flipped, 10)
        self.create_subscription(
            UInt8MultiArray, ACTION_ADMIT_TOPIC, self._on_admit, 10)
        self.create_subscription(
            UInt8, ARM_LIMIT_MODE_TOPIC, self._on_limit_mode, 10)
        self.create_subscription(
            UInt8MultiArray, ARM_LOCKED_JOINTS_TOPIC, self._on_locked, 10)
        self.create_subscription(
            Bool, ARM_TORQUE_STATE_TOPIC, self._on_torque_state, 10)
        for joint in ARM_JOINT_NAMES:
            self.create_subscription(
                Float32,
                JOINT_CURRENT_TOPICS[joint],
                self._on_measured(joint),
                10,
            )

    # ------------------------------------------------------------------
    # Input callbacks
    # ------------------------------------------------------------------

    def _on_measured(self, joint):
        """Build the measured-angle callback for one joint."""
        index = ARM_JOINT_NAMES.index(joint)

        def callback(msg: Float32):
            """Store one measured joint angle and its arrival time."""
            value = float(msg.data)
            if not math.isfinite(value):
                self.measured[index] = float("nan")
                self.measured_at[index] = 0.0
                return
            self.measured[index] = wrap2pi(value)
            self.measured_at[index] = time.monotonic()

        return callback

    def _on_estop(self, msg: Bool):
        """Abort action motion on E-stop; never auto-resume on clear."""
        estop = bool(msg.data)
        if estop == self.estop:
            return
        self.estop = estop
        if estop:
            self._force_stop_active_action("E-stop latched: action aborted")
            self.get_logger().info("E-STOP latched: action driver stopped")
        else:
            self.get_logger().info(
                "E-STOP cleared: action driver idle until a new command")

    def _on_enabled(self, msg: Bool):
        """Track the global arm enable level and stop a move on disable."""
        enabled = bool(msg.data)
        if enabled == self.enabled:
            return
        self.enabled = enabled
        if not enabled:
            self._force_stop_active_action(
                "Arm disabled; action stopped")

    def _on_ready(self, msg: Bool):
        """Track the master's arm-wide motion gate."""
        self.ready = bool(msg.data)
        if self.ready:
            self._not_ready_since = None

    def _on_control_source(self, msg: UInt8):
        """Track who owns arm motion so actions cannot steal co-bot."""
        try:
            self.control_source = ArmControlSource(int(msg.data))
        except ValueError:
            self.control_source = None

    def _on_planar(self, msg: Bool):
        """Track the master's planar-mode flag."""
        self.planar = bool(msg.data)

    def _on_flipped(self, msg: Bool):
        """Track the master's authoritative side."""
        self.flipped = bool(msg.data)

    def _on_admit(self, msg: UInt8MultiArray):
        """Track the master's admission action and limit mode."""
        self.admitted = int(msg.data[0]) if len(msg.data) > 0 else (
            ACTION_ACTIVE_IDLE)
        self.admitted_mode = int(msg.data[1]) if len(msg.data) > 1 else None

    def _on_limit_mode(self, msg: UInt8):
        """Track the limit mode the master is publishing."""
        try:
            self.limit_mode = ArmLimitMode(int(msg.data))
        except ValueError:
            self.limit_mode = None

    def _on_locked(self, msg: UInt8MultiArray):
        """Track the master's effective list of locked joint indices."""
        locked = {int(index) for index in msg.data}
        self.locked = [
            index in locked for index in range(len(ARM_JOINT_NAMES))
        ]

    def _on_torque_state(self, msg: Bool):
        """Track the hardware torque level."""
        self.torque_state = bool(msg.data)

    def _on_cancel(self, msg: String):
        """Stop the active action immediately.

        Cancel is a command channel, not an implicit side effect of a motion
        input topic.  Any payload is accepted as a cancel edge.
        """
        self._manual_motion = True
        self._manual_motion_at = time.monotonic()
        self._force_stop_active_action("Action cancelled")

    def _on_command(self, msg: String):
        """Dispatch one action command from the shared command topic."""
        command = msg.data.strip()
        if command and is_action_command(command):
            self._handle_command(command)

    # ------------------------------------------------------------------
    # Command handling
    # ------------------------------------------------------------------

    def _handle_command(self, command):
        """Validate and route one action command."""
        if not self.initialized():
            self.reject(
                f"Action command '{command}' ignored: arm not initialized")
            return
        if self.estop:
            self.reject(
                f"Action command '{command}' ignored: e-stop active")
            return
        source = getattr(self, "control_source", None)
        if source in (
                ArmControlSource.COBOT, ArmControlSource.CALIBRATION):
            self.reject(
                f"Action command '{command}' ignored: "
                f"{source.name.lower()} owns the arm")
            return
        if command in ("hold", "stop"):
            self._abort_action("Action held by command")
            return

        config = self._match_command(command)
        if config is None:
            self.reject(
                f"Unknown action command '{command}'",
                ARM_ERROR_UNKNOWN_COMMAND)
            return
        if config.is_release(command):
            self._handle_release(config)
            return
        self.trigger_action(config, command)

    def _match_command(self, command):
        """Return the action configuration that owns ``command``."""
        for config in self._actions:
            if config.matches(command):
                return config
        return None

    def trigger_action(self, config, command=None):
        """Start or re-trigger one action through the normal gate."""
        if config.requires_enabled and not self.enabled:
            self.reject(f"{config.name} blocked: the arm is disabled")
            return
        if self.move.completed_hold == config.active_value:
            return
        if config.is_active(self):
            self._repeat(config, command)
            return
        ok, reason = self._can_trigger(config)
        if not ok:
            self.reject(reason)
            return
        self.begin_action(config, command)

    def _can_trigger(self, config):
        """Return whether ``config`` may start over the active action."""
        if self.active == ACTION_ACTIVE_IDLE:
            return True, ""
        if self.active in config.preempts:
            return True, ""
        reason = config.blocked_reasons.get(self.active)
        if reason is not None:
            return False, reason
        return False, f"{config.name} blocked: another action is running"

    def _handle_release(self, config):
        """Apply a key-up/release event for ``config``."""
        self.engine_for(config).release(config)

    def _repeat(self, config, command=None):
        """Handle a trigger command while this action is already active."""
        self.engine_for(config).repeat(config, command)

    # ------------------------------------------------------------------
    # Startup adoption
    # ------------------------------------------------------------------

    def _adopt_startup_pose(self):
        """Adopt an inferred zenith or resting pose.  Runs at most once."""
        if self._adopted:
            return
        self._adopted = True
        if self.active != ACTION_ACTIVE_IDLE:
            return
        if is_zenith_pose(self.measured):
            self.begin_action(self._zenith, adopted=True)
        elif is_resting_pose(self.measured):
            self.begin_action(self.resting, adopted=True)

    # ------------------------------------------------------------------
    # Action lifecycle
    # ------------------------------------------------------------------

    def begin_action(self, config, command=None, adopted=False):
        """Start an action through the engine its configuration selects."""
        self._motion_started = False
        self._not_ready_since = None
        self.engine_for(config).begin(
            config, command=command, adopted=adopted)

    def in_zenith(self):
        """Return True while the zenith holding pose owns the arm."""
        return self.active == ACTION_ACTIVE_ZENITH

    def initialized(self):
        """Return True once every joint has a finite measured angle."""
        return all(math.isfinite(angle) for angle in self.measured)

    def feedback_fresh(self):
        """Return True when every measured joint sample is fresh."""
        now = time.monotonic()
        return all(
            received > 0.0 and now - received <= FEEDBACK_TIMEOUT_SEC
            for received in self.measured_at)

    def limits_ready(self, config):
        """Return True once the master admits this action in its mode."""
        return (self.limit_mode is not None
                and self.admitted == config.active_value
                and (self.admitted_mode is None
                     or self.admitted_mode == int(self.limit_mode)))

    def action_limits(self, config=None):
        """Return the limits for the master-published action mode.

        The action driver never infers the mode.  It only plans once the
        master has admitted the action and published its limit mode; the
        fallback exists only for defensive clamping before that point.
        """
        mode = self.limit_mode
        if mode is None:
            mode = ArmLimitMode.FULL_RANGE
        return limit_mode_limits(mode)

    # ------------------------------------------------------------------
    # Control cycle
    # ------------------------------------------------------------------

    def _update(self, dt=None):
        """Run one control cycle: latches, adoption, and action stepping."""
        now = time.monotonic()
        last = getattr(self, "_last_update_at", now)
        self._last_update_at = now
        if dt is None:
            dt = now - last
        dt = max(1e-4, min(0.1, float(dt)))
        # Both engines read the same measured period from the driver.
        self.move.dt = dt
        self.resting_engine.dt = dt
        self.latches.update(now)

        if not self.estop and self.active != ACTION_ACTIVE_IDLE \
                and not self.initialized():
            self._force_stop_active_action(
                "Measured feedback lost; action stopped")

        if not self.estop and self.initialized():
            if not self._adopted and self.feedback_fresh():
                self._adopt_startup_pose()
            self._consume_manual_motion()

            config = self._by_active.get(self.active)
            if config is not None:
                if config.engine == "move" \
                        and self.move.state.pausing:
                    # A release/cancel always takes precedence, even before
                    # the master has admitted the move.
                    self.engine_for(config).step(config)
                elif not self.ready:
                    if config.engine == "resting":
                        # Resting is allowed to be not-ready while torque is
                        # off.  Its own state machine decides whether that is
                        # a legitimate collapsed state or a feedback abort.
                        self.engine_for(config).step(config)
                    elif self._motion_started:
                        not_ready_since = getattr(
                            self, "_not_ready_since", None)
                        if not_ready_since is None:
                            self._not_ready_since = now
                        elif now - not_ready_since > READY_LOSS_GRACE_SEC:
                            self._force_stop_active_action(
                                "Arm not ready; action stopped")
                    # An unadmitted action simply waits without publishing.
                elif self.limits_ready(config):
                    self._motion_started = True
                    self.engine_for(config).step(config)
                else:
                    # The master has not admitted the action yet.  Publish no
                    # moving pose; a pre-admission hold could differ from the
                    # admitted plan and look like a target reversal.
                    pass

        self.publish_active()

    def _consume_manual_motion(self):
        """Clear a remembered goal on an explicit cancel edge."""
        if not self._manual_motion:
            return
        self._manual_motion = False
        if time.monotonic() - self._manual_motion_at \
                > MANUAL_MOTION_TIMEOUT_SEC:
            return
        state = self.move.state
        if state.goal is not None:
            state.goal = None
            self.get_logger().info("Remembered action goal cleared")

    # ------------------------------------------------------------------
    # Publishing
    # ------------------------------------------------------------------

    def publish_pose(self, angles, max_speed,
                     source=ARM_POSE_SOURCE_ACTION_DRIVER):
        """Publish one action pose and its write-path speed cap."""
        wrapped = [float(wrap2pi(angle)) for angle in angles]
        self._pose_publisher.publish(ArmJointsPose(
            **dict(zip(ARM_JOINT_NAMES, wrapped)),
            source=source,
            max_joint_speed=float(max_speed),
        ))
        self._last_command_pose = list(wrapped)
        self._last_command_speed = float(max_speed)

    def _republish_setpoint(self):
        """Republish the current setpoint between control ticks.

        While an action owns the arm, resend the exact pose and speed cap
        this driver last published.  This keeps the target stream alive
        between control ticks without advancing the ramp, so it cannot
        change the motion or the requested speed.
        """
        if self.active == ACTION_ACTIVE_IDLE or not self.ready:
            return
        if self.admitted != self.active:
            return
        if self._last_command_pose is None:
            return
        self._pose_publisher.publish(ArmJointsPose(
            **dict(zip(ARM_JOINT_NAMES, self._last_command_pose)),
            source=ARM_POSE_SOURCE_ACTION_DRIVER,
            max_joint_speed=self._last_command_speed,
        ))

    def hold_reference(self):
        """Return the pose this driver should hold untouched joints at.

        The driver's own last published setpoint is the in-flight command
        reference.  Using it for joints the action does not move prevents a
        single-joint command from being dragged by feedback lag.  Measured
        is only the fallback before this driver has published any setpoint
        (for example at the first action after startup).

        The last setpoint never ages out.  A pause may last much longer than
        one control cycle, and resuming from lagging measured feedback would
        step the target backward instead of continuing from the frozen
        command.  The one exception is a joint whose command is no longer
        close to measured: another owner may have moved the arm while this
        driver was idle, so measured is the honest fresh reference for that
        joint.  The fallback is per-joint; one diverged joint must not drag
        the others off their command reference.
        """
        command = getattr(self, "_last_command_pose", None)
        if command is None or not all(
                math.isfinite(angle) for angle in command):
            return list(self.measured)
        tolerance = math.radians(HOLD_REFERENCE_MAX_DIVERGENCE_DEG)
        reference = []
        for angle, measured in zip(command, self.measured):
            if math.isfinite(measured) \
                    and abs(wrap2pi(angle - measured)) <= tolerance:
                reference.append(float(angle))
            else:
                reference.append(float(measured))
        return reference

    def publish_hold(self, angles=None, max_speed=ACTION_MOVE_SPEED_RAD_S):
        """Publish the frozen setpoint as this driver's hold pose.

        With ``angles`` the hold is the exact last action setpoint, so the
        action stops where its own motion generator stopped.  Without it the
        driver's last published setpoint is used.  The pose keeps the normal
        action-driver source: there is no cross-node hold protocol, and the
        safety limits node treats it like any other producer pose.
        """
        pose = self.hold_reference() if angles is None else list(angles)
        self.publish_pose(pose, max_speed)

    def publish_torque(self, enabled):
        """Publish a torque request to the arm master."""
        self._torque_publisher.publish(Bool(data=bool(enabled)))

    def publish_latches(self):
        """Refresh the torque request/latch intent."""
        self.latches.publish()

    def publish_active(self):
        """Publish the active action enum."""
        self._active_publisher.publish(Int8(data=int(self.active)))

    # ------------------------------------------------------------------
    # Hold / rejection
    # ------------------------------------------------------------------

    def _abort_action(self, reason):
        """Release target ownership and hold the last commanded pose."""
        config = self._by_active.get(self.active)
        if config is None or not config.abort_on_hold:
            return
        self.engine_for(config).stop(config)
        self.get_logger().info(reason)

    def _force_stop_active_action(self, reason):
        """Stop any active engine, including resting, and clear ownership."""
        config = self._by_active.get(self.active)
        if config is not None:
            self.engine_for(config).stop(config)
        self._motion_started = False
        self._not_ready_since = None
        if self.active != ACTION_ACTIVE_IDLE:
            self.active = ACTION_ACTIVE_IDLE
            self.publish_active()
        self.get_logger().info(reason)

    def reject(self, reason, code=ARM_ERROR_REJECTED):
        """Log a rejection and publish basestation telemetry."""
        # Suppress duplicate ROS logs, never duplicate error events.
        if reason != self._last_reject:
            self.get_logger().warning(reason)
        self._last_reject = reason
        if code == ARM_ERROR_REJECTED \
                and reason.lower().startswith("unknown action command"):
            code = ARM_ERROR_UNKNOWN_COMMAND

        sequence = (getattr(self, "_arm_error_seq", 0) + 1) & 0xFF
        self._arm_error_seq = sequence
        payload = (sequence << 16) | ((code & 0xFF) << 8)
        # Reason first: the basestation refreshes its banner when the
        # sequence changes, so the matching text must already be there.
        reason_publisher = getattr(self, "_error_reason_publisher", None)
        if reason_publisher is not None:
            reason_publisher.publish(String(data=reason))
        publisher = getattr(self, "_error_publisher", None)
        if publisher is not None:
            publisher.publish(UInt32(data=payload))

    def run(self):
        """Spin the node until shutdown."""
        rclpy.spin(self)


def main():
    """Run the arm action driver node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmActionDriverNode()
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
