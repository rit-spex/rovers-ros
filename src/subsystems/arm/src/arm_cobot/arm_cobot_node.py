"""Position-admittance co-bot mode for the SPEX arm.

The node only produces an ``ArmJointsPose``.  It never writes joint targets:
the master authorizes the pose and the safety limits node enforces limits,
locks, and slew.  The loop compares measured OpenCAN torque with the calibrated
gravity model, filters the residual, and integrates a virtual joint reference
in the direction of the external push.

Control law, per primary joint:

    external_torque = measured_torque - gravity_model(measured_angles)
    filtered        = low_pass(external_torque)
    driven          = deadband(filtered)
    reference      += admittance_gain * driven * dt

``measured_torque`` and ``external_torque`` are in N m.  The gravity model
converts the drive's raw 0x6077 samples into N m using the calibrated scale
and bias.  The reference is then clamped by the operator's limit mode, joint
locks, and a +/-30 deg window centred on the pose where the mode was entered.

Compliance is deliberately limited to base, shoulder, and elbow.  The wrist
joints are held at their measured angles and the gripper stays under the
end-effector node.

Ownership and recovery:

* the node starts only while the master reports the COBOT control source;
* toggling co-bot off and on re-centres the +/-30 deg window on the new pose;
* E-stop, a sustained readiness loss, stale torque, or excessive external
  torque stops the loop and latches it off until the operator toggles again;
* a short readiness gap pauses output and reseeds the reference when ready
  returns, so feedback jitter does not discard the mode or jump the target.
"""

import math
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float32, UInt8, UInt8MultiArray

from custom_interfaces.msg import ArmJointsPose
from helpers.arm_constants import (
    ARM_CONTROL_SOURCE_TOPIC,
    ARM_JOINTS_REQUEST_TOPIC,
    ARM_LIMIT_MODE_TOPIC,
    ARM_LOCKED_JOINTS_TOPIC,
    ARM_POSE_SOURCE_COBOT,
    ARM_READY_TOPIC,
    COBOT_ADMITTANCE_GAIN_RAD_S_PER_NM,
    COBOT_DEFLECTION_LIMIT_RAD,
    COBOT_MAX_EXTERNAL_TORQUE_NM,
    COBOT_MAX_JOINT_SPEED_RAD_S,
    COBOT_MODEL_FILE,
    COBOT_READY_GRACE_SEC,
    COBOT_TORQUE_DEADBAND_NM,
    COBOT_TORQUE_FILTER_HZ,
    COBOT_TORQUE_TIMEOUT_SEC,
    DT,
    ESTOP_TOPIC,
    JOINT_CURRENT_TOPICS,
    JOINT_TORQUE_TOPICS,
    ArmControlSource,
    ArmLimitMode,
)
from helpers.gravity import GravityModel
from helpers.limit_policy import limit_mode_limits

PRIMARY_JOINTS = ("base", "shoulder", "elbow")
ALL_JOINTS = ("base", "shoulder", "elbow", "wrist_bend", "wrist_twist")


class ArmCobotNode(Node):
    """Run the admittance loop while COBOT owns the arm."""

    def __init__(self):
        """Create the torque/pose interfaces and the control timer."""
        super().__init__("arm_cobot")

        # The fitted model is mandatory in normal operation.  The CAD seed is
        # accepted only in simulation or explicit bring-up, because a stale
        # gravity model would look like a permanent external push.
        default_model = os.path.join(
            get_package_share_directory("arm"), COBOT_MODEL_FILE)
        self.declare_parameter("model_path", default_model)
        self.declare_parameter("allow_seed_model", False)
        model_path = self.get_parameter(
            "model_path").get_parameter_value().string_value
        self.__model = GravityModel.load(model_path)
        allow_seed = self.get_parameter(
            "allow_seed_model").get_parameter_value().bool_value
        self.__model_ready = (
            self.__model.source not in ("seed", "cad_seed")
            or allow_seed
        )
        if not self.__model_ready:
            self.get_logger().error(
                f"No calibrated gravity model at {model_path}; co-bot "
                "will not activate (set allow_seed_model:=true to override)")
        elif self.__model.source in ("seed", "cad_seed"):
            self.get_logger().warning(
                f"Using the uncalibrated CAD gravity seed from {model_path}")

        # Mirrored ROS state.  Every measured joint is kept because the
        # wrist angles still contribute to the shoulder/elbow gravity model,
        # even though those joints are not driven by co-bot.
        self.__source = None
        self.__ready = False
        self.__estop = False
        self.__limit_mode = None
        self.__locked = [False] * len(ALL_JOINTS)
        self.__measured = [float("nan")] * len(ALL_JOINTS)
        self.__torque = [float("nan")] * len(PRIMARY_JOINTS)
        self.__torque_at = [None] * len(PRIMARY_JOINTS)

        # Admittance state.  q_ref is the five-joint pose this node asks the
        # master to authorize; start_angles is the +/-30 deg window centre.
        self.__active = False
        self.__latched_off = False
        self.__q_ref = [float("nan")] * len(ALL_JOINTS)
        self.__start_angles = None
        self.__filtered_torque = [0.0] * len(PRIMARY_JOINTS)
        self.__last_tick = time.monotonic()
        # A short readiness gap pauses output without ending the mode.  The
        # reseed flag prevents a jump if the arm moved during that gap.
        self.__not_ready_since = None
        self.__reseed_on_ready = False

        self.__pose_publisher = self.create_publisher(
            ArmJointsPose, ARM_JOINTS_REQUEST_TOPIC, 10)

        for index, name in enumerate(ALL_JOINTS):
            self.create_subscription(
                Float32,
                JOINT_CURRENT_TOPICS[name],
                self.__make_angle_callback(index),
                10,
            )
        for index, name in enumerate(PRIMARY_JOINTS):
            self.create_subscription(
                Float32,
                JOINT_TORQUE_TOPICS[name],
                self.__make_torque_callback(index),
                10,
            )
        self.create_subscription(
            UInt8, ARM_CONTROL_SOURCE_TOPIC,
            self.__on_control_source, 10)
        self.create_subscription(
            Bool, ARM_READY_TOPIC, self.__on_ready, 10)
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop, 10)
        self.create_subscription(
            UInt8, ARM_LIMIT_MODE_TOPIC, self.__on_limit_mode, 10)
        self.create_subscription(
            UInt8MultiArray, ARM_LOCKED_JOINTS_TOPIC,
            self.__on_locked_joints, 10)

        self.create_timer(DT, self.__update)
        self.get_logger().info("Co-bot controller ready")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------

    def __make_angle_callback(self, index):
        """Build a callback that stores one measured joint angle."""
        def callback(msg: Float32):
            """Store one measured joint angle."""
            self.__measured[index] = float(msg.data)
        return callback

    def __make_torque_callback(self, index):
        """Build a callback that latches one raw torque sample."""
        def callback(msg: Float32):
            """Store one raw torque sample and its timestamp."""
            # The timestamp, not just the value, is required: a long-frozen
            # topic must stop the loop instead of looking like a steady hold.
            self.__torque[index] = float(msg.data)
            self.__torque_at[index] = time.monotonic()
        return callback

    def __on_control_source(self, msg: UInt8):
        """Start or stop on the effective control source."""
        try:
            source = ArmControlSource(int(msg.data))
        except ValueError:
            source = None
        previous = self.__source
        self.__source = source

        # Any source other than COBOT ends the mode and clears the latch, so
        # the next COBOT request is a fresh entry with a new +/-30 deg window.
        if source != ArmControlSource.COBOT:
            if self.__active:
                self.get_logger().info("Co-bot control released")
            self.__active = False
            self.__latched_off = False
            return
        if previous != ArmControlSource.COBOT:
            self.__latched_off = False
        if not self.__latched_off:
            self.__try_start()

    def __on_ready(self, msg: Bool):
        """Stop compliant motion when the arm is no longer ready."""
        ready = bool(msg.data)
        if ready == self.__ready:
            return
        self.__ready = ready
        if ready:
            # Returning inside the grace window: keep the mode, but reseed
            # from the current pose so the target cannot jump.
            if self.__not_ready_since is not None:
                self.__reseed_on_ready = True
            self.__not_ready_since = None
        elif self.__active and self.__not_ready_since is None:
            self.__not_ready_since = time.monotonic()

    def __on_estop(self, msg: Bool):
        """Stop and latch off on E-stop."""
        estop = bool(msg.data)
        if estop == self.__estop:
            return
        self.__estop = estop
        if estop and self.__active:
            # E-stop is never auto-resumed; a fresh COBOT toggle is needed.
            self.__fault("E-stop")

    def __on_limit_mode(self, msg: UInt8):
        """Track the active limit mode."""
        try:
            self.__limit_mode = ArmLimitMode(int(msg.data))
        except ValueError:
            self.__limit_mode = None

    def __on_locked_joints(self, msg: UInt8MultiArray):
        """Track the master's effective locked-joint flags."""
        # The safety node still enforces the lock; mirroring it here keeps
        # the virtual reference from winding up against a locked joint.
        flags = [False] * len(ALL_JOINTS)
        for index in msg.data:
            if 0 <= int(index) < len(flags):
                flags[int(index)] = True
        self.__locked = flags

    # ------------------------------------------------------------------
    # State
    # ------------------------------------------------------------------

    def __measured_ready(self):
        """Return True when every measured joint angle is finite."""
        return all(math.isfinite(value) for value in self.__measured)

    def __try_start(self):
        """Seed the reference and enter active co-bot motion."""
        if self.__active or self.__latched_off:
            return
        if not self.__model_ready:
            return
        if self.__estop or not self.__ready:
            return
        if not self.__measured_ready():
            return
        # Entry pose is both the initial reference and the centre of the
        # +/-30 deg compliance window.  Re-entering the mode runs this again,
        # which is what re-centres the window.
        self.__q_ref = list(self.__measured)
        self.__start_angles = list(self.__measured)
        self.__filtered_torque = [0.0] * len(PRIMARY_JOINTS)
        self.__active = True
        self.__last_tick = time.monotonic()
        self.__not_ready_since = None
        self.__reseed_on_ready = False
        self.get_logger().info("Co-bot control active")

    def __fault(self, reason):
        """Stop motion and require a fresh toggle before resuming."""
        if not self.__active:
            return
        self.__active = False
        self.__latched_off = True
        self.get_logger().warning(f"Co-bot stopped: {reason}")

    def __stop(self, reason):
        """Stop without latching when control ownership changed."""
        if self.__active:
            self.get_logger().info(f"Co-bot stopped: {reason}")
        self.__active = False

    # ------------------------------------------------------------------
    # Control loop
    # ------------------------------------------------------------------

    def __torque_fresh(self, now):
        """Return True when all three torque samples are inside the timeout."""
        return all(
            received is not None
            and now - received <= COBOT_TORQUE_TIMEOUT_SEC
            for received in self.__torque_at)

    def __clamp_reference(self):
        """Keep the virtual reference inside limits and joint locks."""
        # The clamp is the intersection of three envelopes:
        #   1. the master's active limit mode;
        #   2. the +/-30 deg window from the mode-entry pose;
        #   3. the operator's joint locks (handled separately below).
        # Applying the window here, rather than to the measured pose, stops
        # the reference integrator from winding up outside the allowed range.
        limits = (
            limit_mode_limits(self.__limit_mode)
            if self.__limit_mode is not None
            else None
        )
        for index in range(len(self.__q_ref)):
            if self.__locked[index]:
                # A locked joint follows measured; the safety node enforces
                # the same hold, so the reference must not keep integrating.
                self.__q_ref[index] = self.__measured[index]
                continue
            low = -math.inf
            high = math.inf
            if limits is not None:
                low, high = limits[index]
            if (self.__start_angles is not None
                    and index < len(PRIMARY_JOINTS)):
                start = self.__start_angles[index]
                low = max(low, start - COBOT_DEFLECTION_LIMIT_RAD)
                high = min(high, start + COBOT_DEFLECTION_LIMIT_RAD)
            self.__q_ref[index] = max(
                low, min(high, self.__q_ref[index]))
        # The wrist joints are held, never driven, in co-bot mode.
        self.__q_ref[3] = self.__measured[3]
        self.__q_ref[4] = self.__measured[4]

    def __update(self):
        """Advance one admittance cycle and publish the pose."""
        # Clamp dt so a stalled executor or a debugger pause cannot create
        # a huge admittance step; the safety ramp still has the final say.
        now = time.monotonic()
        dt = max(1e-4, min(0.2, now - self.__last_tick))
        self.__last_tick = now

        # Inactive: retry entry while COBOT owns the arm, but never override
        # a latched-off state.  This covers the case where the control source
        # arrives slightly before joint feedback.
        if not self.__active:
            if (self.__source == ArmControlSource.COBOT
                    and not self.__latched_off):
                self.__try_start()
            return
        if self.__source != ArmControlSource.COBOT:
            self.__stop("control source changed")
            return
        if self.__estop:
            self.__fault("E-stop")
            return

        # Readiness can flicker for a single feedback gap.  Pause output
        # during the grace window, but keep the mode alive; only a sustained
        # loss latches it off.
        if not self.__ready:
            if self.__not_ready_since is None:
                self.__not_ready_since = now
            if now - self.__not_ready_since >= COBOT_READY_GRACE_SEC:
                self.__fault("arm not ready")
            return
        self.__not_ready_since = None
        if self.__reseed_on_ready:
            # The arm may have drifted while output was paused.  Start the
            # integrator from the measured pose instead of the old target.
            self.__q_ref = list(self.__measured)
            self.__filtered_torque = [0.0] * len(PRIMARY_JOINTS)
            self.__reseed_on_ready = False
        if not self.__measured_ready():
            self.__fault("joint feedback missing")
            return
        if not self.__torque_fresh(now):
            self.__fault("torque feedback stale")
            return

        # Residual torque is measured minus the calibrated gravity model.
        # A large residual is treated as a fault, not as a command, so a
        # bad model or a snagged arm cannot run away.
        external = self.__model.external_nm(self.__torque, self.__measured)
        if any(abs(value) > COBOT_MAX_EXTERNAL_TORQUE_NM
               for value in external):
            self.__fault("external torque limit")
            return

        # First-order low-pass.  alpha is the fraction of the new sample
        # admitted per cycle for the configured cutoff frequency.
        alpha = dt / (
            dt + 1.0 / (2.0 * math.pi * max(1e-3, COBOT_TORQUE_FILTER_HZ)))
        deadband = float(COBOT_TORQUE_DEADBAND_NM)
        gain = float(COBOT_ADMITTANCE_GAIN_RAD_S_PER_NM)
        for index, torque in enumerate(external):
            self.__filtered_torque[index] = (
                alpha * torque
                + (1.0 - alpha) * self.__filtered_torque[index])
            filtered = self.__filtered_torque[index]
            # Ignore small residuals (friction/model error) and subtract the
            # deadband from larger ones so the response starts smoothly.
            if abs(filtered) <= deadband:
                continue
            driven = math.copysign(abs(filtered) - deadband, filtered)
            self.__q_ref[index] += gain * driven * dt

        # Clamp before publishing so the master never receives a target the
        # co-bot window or safety mode would reject.
        self.__clamp_reference()
        self.__pose_publisher.publish(ArmJointsPose(
            base=float(self.__q_ref[0]),
            shoulder=float(self.__q_ref[1]),
            elbow=float(self.__q_ref[2]),
            wrist_bend=float(self.__q_ref[3]),
            wrist_twist=float(self.__q_ref[4]),
            source=ARM_POSE_SOURCE_COBOT,
            max_joint_speed=float(COBOT_MAX_JOINT_SPEED_RAD_S),
        ))

    def run(self):
        """Spin until shutdown."""
        rclpy.spin(self)


def main():
    """Run the co-bot node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmCobotNode()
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
