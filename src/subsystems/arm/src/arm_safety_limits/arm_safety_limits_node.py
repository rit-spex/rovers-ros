"""Arm safety limits node: limit enforcement and target writer.

The master is the sole owner of arm state and the sole publisher of the
authorized pose.  Every ``ArmJointsRequest`` pairs an ``ArmJointsPose``
(five joint angles and provenance source) with an ``ArmState`` snapshot
holding the active limit mode, joint locks, and planar/flipped flags.  The
safety limits node selects limits from the state only, enforces the supplied
locks and the per-joint acceleration ceiling, and is the only writer of the
five ``/ARM/JOINT/TARGET_*`` topics.

It does not own or transition state, route commands, or arbitrate producers,
and it never derives policy from the source.  ``source`` is only copied
through for provenance.  When the authorized pose stream goes quiet it
decelerates to zero and holds instead of dropping to silence.

Inputs:
    /ARM/JOINTS/POSE           custom_interfaces/ArmJointsRequest
    /ARM/READY                 std_msgs/Bool
    /ARM/JOINT/CURRENT_*       std_msgs/Float32
    /ESTOP                     std_msgs/Bool

Outputs:
    /ARM/JOINT/TARGET_*        std_msgs/Float32
    /ARM/JOINTS/BOUNDED_POSE   custom_interfaces/ArmJointsRequest
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float32

from custom_interfaces.msg import ArmJointsPose, ArmJointsRequest
from helpers.angles import wrap2pi
from helpers.arm_constants import (
    ARM_JOINTS_BOUNDED_POSE_TOPIC,
    ARM_JOINTS_POSE_TOPIC,
    ARM_JOINT_NAMES,
    ARM_MOTOR_MAX_ANG_VEL,
    ARM_READY_TOPIC,
    ArmLimitMode,
    DT,
    ESTOP_TOPIC,
    JOINT_CURRENT_TOPICS,
    JOINT_TARGET_TOPICS,
    POSE_TIMEOUT_SEC,
    SAFETY_MAX_ACCEL_RAD_S2,
)
from helpers.limit_policy import limit_mode_limits
from helpers.slew import SlewLimiter

# Republish an unchanged target periodically so a late hardware bridge still
# receives it.
TARGET_REFRESH_CYCLES = max(1, int(round(1.0 / DT)))


class LimitEnforcer:
    """Apply the final lock, limit, and acceleration policy to one pose.

    This is the pure write-path stage between the master's authorized
    ``ArmJointsRequest`` and the five hardware target topics.  It does not
    publish, sleep, or read ROS state: the safety limits node supplies the
    master state and measured feedback each cycle.  The only state this
    class owns is the command reference and the captured lock holds.

    Enforcement order:

    1. Reject a missing, malformed, or non-finite target or measurement.
    2. Capture any newly locked joint at its measured angle.
    3. Clamp the target into the active limit mode.
    4. Advance the per-joint command reference under the acceleration and
       velocity ceiling.
    5. Force every locked joint to its captured hold.

    A lock is absolute.  The first finite measured angle seen while a joint
    is locked becomes its fixed hold until the joint unlocks.  The command
    reference is pinned to that hold, so unlocking continues from the held
    angle rather than jumping to a pre-lock lead.

    The enforcer never chooses a policy.  ``limits`` and ``locked`` already
    come from the master's ``ArmState``; the requested speed comes from the
    producer's pose, not from the producer name.
    """

    def __init__(self):
        """Create the command reference and derive the joint caps."""
        joint_count = len(ARM_JOINT_NAMES)
        self.ramp = SlewLimiter(
            ARM_MOTOR_MAX_ANG_VEL[:joint_count],
            SAFETY_MAX_ACCEL_RAD_S2[:joint_count],
        )
        self.caps = [
            float(value) for value in ARM_MOTOR_MAX_ANG_VEL[:joint_count]
        ]
        # Control period for the ramp.  The node updates it from the measured
        # tick period each cycle.
        self.dt = DT
        # Per-joint fixed hold angle captured on the first cycle a joint is
        # locked.  ``None`` means the joint is free or has no reference yet.
        self.__lock_hold = [None] * joint_count

    def reset(self):
        """Drop the command reference after a stop or limit-mode handover."""
        self.ramp.reset()
        self.__lock_hold = [None] * len(ARM_JOINT_NAMES)

    def enforce(self, target, measured, limits, locked, requested_speed):
        """Enforce limits, locks, and the acceleration ceiling on one pose.

        Returns five enforced angles in ``ARM_JOINT_NAMES`` order, or
        ``None`` when the target, measurement, or lock state cannot be
        enforced safely.  The step size comes from ``self.dt``.
        """
        count = len(ARM_JOINT_NAMES)
        if target is None or len(target) != count:
            return None
        if measured is None or len(measured) != count:
            return None
        values = [float(angle) for angle in target]
        feedback = [float(angle) for angle in measured]
        if any(not math.isfinite(angle) for angle in values):
            return None
        if any(not math.isfinite(angle) for angle in feedback):
            return None
        if not self.__capture_lock_holds(feedback, locked):
            return None

        caps = [
            self.__joint_cap(motor_cap, requested_speed)
            for motor_cap in self.caps
        ]
        return self.ramp.step(
            values, feedback, limits, locked, self.__lock_hold, caps,
            self.dt)

    def stop(self, limits, locked, requested_speed, measured=None):
        """Decelerate to zero and hold after the pose stream goes quiet."""
        if self.ramp.command is None:
            return None
        capture_from = self.ramp.command if measured is None else measured
        if not self.__capture_lock_holds(capture_from, locked):
            return None
        return self.ramp.stop(
            limits, locked, self.__lock_hold, self.dt)

    def __capture_lock_holds(self, measured, locked):
        """Capture one fixed hold angle per newly locked joint."""
        for index, flag in enumerate(locked):
            if not flag:
                self.__lock_hold[index] = None
                continue
            if self.__lock_hold[index] is not None:
                continue
            if not math.isfinite(float(measured[index])):
                return False
            self.__lock_hold[index] = wrap2pi(float(measured[index]))
        return True

    def __joint_cap(self, motor_cap, requested_speed):
        """Return the velocity cap for one joint."""
        requested = float(requested_speed)
        if not math.isfinite(requested) or requested <= 0.0:
            return float(motor_cap)
        return min(float(motor_cap), requested)


class ArmSafetyLimitsNode(Node):
    """Validate the master state and write the hardware targets."""

    def __init__(self):
        """Create the target publishers and input subscriptions."""
        super().__init__("arm_safety_limits")

        # Runtime stop conditions from the master.
        self.__estop = False
        self.__ready = False

        # Latest authorized pose and the master state that came with it.
        self.__authorized_angles = None
        self.__provenance_source = ""
        self.__requested_speed = 0.0
        self.__pose_received_at = 0.0
        self.__state = None
        self.__last_limit_mode = None
        self.__last_update_at = time.monotonic()

        # Measured feedback is used for locked-joint holds and to seed the
        # ramp's first reference.
        self.__measured_angles = [float("nan")] * len(ARM_JOINT_NAMES)

        # Suppress duplicate target frames, but refresh periodically so a
        # late hardware subscriber still receives them.
        self.__last_target_payload = None
        self.__refresh_counter = 0
        # Previous lock flags, so a newly locked joint can receive one stop
        # target and then go silent for the rest of the lock.
        self.__last_locked_mask = [False] * len(ARM_JOINT_NAMES)

        # Final limit/lock/slew stage shared by every control cycle.
        self.enforcer = LimitEnforcer()

        self.__set_publishers()
        self.__set_subscribers()
        self.create_timer(DT, self.__update)

    # ------------------------------------------------------------------
    # ROS interfaces
    # ------------------------------------------------------------------

    def __set_publishers(self):
        """Create the target and bounded-pose publishers."""
        # One target topic per arm joint; no other node writes these.
        self.__target_publishers = {
            joint: self.create_publisher(
                Float32, JOINT_TARGET_TOPICS[joint], 10)
            for joint in ARM_JOINT_NAMES
        }
        # Diagnostic echo of the pose actually enforced on the targets.
        self.__bounded_pose_publisher = self.create_publisher(
            ArmJointsRequest, ARM_JOINTS_BOUNDED_POSE_TOPIC, 10)

    def __set_subscribers(self):
        """Create the pose, readiness, E-stop, and feedback subscriptions."""
        # Master-owned motion inputs.
        self.create_subscription(
            ArmJointsRequest, ARM_JOINTS_POSE_TOPIC,
            self.__on_joints_request_received, 10)
        self.create_subscription(
            Bool, ARM_READY_TOPIC, self.__on_ready_received, 10)
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop_received, 10)

        # Per-joint feedback drives locked holds and seeds the ramp.
        for joint in ARM_JOINT_NAMES:
            self.create_subscription(
                Float32,
                JOINT_CURRENT_TOPICS[joint],
                self.__on_joint_angle_received(joint),
                10,
            )

    # ------------------------------------------------------------------
    # Input callbacks
    # ------------------------------------------------------------------

    def __on_estop_received(self, msg: Bool):
        """Stop writing targets while the E-stop is asserted."""
        # /ESTOP is level-triggered; only an edge changes the node state.
        estop = bool(msg.data)
        if estop == self.__estop:
            return
        self.__estop = estop
        # A stop or resume invalidates both the ramp reference and the
        # duplicate-suppression cache.
        self.__reset_write_path()
        if estop:
            self.get_logger().info("E-STOP latched: safety limits paused")
        else:
            self.get_logger().info("E-STOP cleared: safety limits resumed")

    def __on_ready_received(self, msg: Bool):
        """Track the master's arm-wide motion gate."""
        # READY already folds in enable, torque, E-stop, and feedback
        # freshness.  Drop the write-path state on either edge so a
        # re-enable starts from measured feedback, not an old reference.
        ready = bool(msg.data)
        if ready == self.__ready:
            return
        self.__ready = ready
        self.__reset_write_path()
        if not ready:
            self.get_logger().warning(
                "Arm not ready: safety limits hold until feedback returns")

    def __on_joints_request_received(self, msg: ArmJointsRequest):
        """Validate and latch the authorized pose and its state snapshot."""
        # The state snapshot selects limits and locks.  A bad snapshot makes
        # the whole pose unusable, so drop it before latching any angles.
        if not self.__valid_state(msg.state):
            self.get_logger().warning(
                "Ignoring arm pose with invalid state snapshot")
            return
        # A limit-mode change is a write-path handover.  Keep the in-flight
        # command reference when the new envelope still contains it; a joint
        # the producer did not select is targeting that reference, and
        # resetting to measured would drag it back by the feedback lag.
        # Only a reference outside the new envelope has to be reseeded.
        mode = int(msg.state.limit_mode)
        if mode != self.__last_limit_mode:
            self.__last_limit_mode = mode
            self.__mode_handover(msg.state)
        # Copy the five angles out of the request's pose.  The node does no
        # angle policy here; only the enforcer changes values.
        angles = [
            float(getattr(msg.pose, joint)) for joint in ARM_JOINT_NAMES
        ]
        # source is copied through untouched for provenance.  The node does
        # not validate it or use it to choose a policy or reset the ramp.
        self.__provenance_source = msg.pose.source
        speed = float(msg.pose.max_joint_speed)
        self.__requested_speed = (
            speed if math.isfinite(speed) and speed > 0.0 else 0.0)
        self.__authorized_angles = angles
        self.__state = msg.state
        self.__pose_received_at = time.monotonic()

    def __valid_state(self, state):
        """Return True when the master state snapshot is usable."""
        # Unknown limit modes would make the policy lookup fail later.
        try:
            ArmLimitMode(int(state.limit_mode))
        except ValueError:
            return False
        # The lock list must cover exactly the five modeled joints.
        return len(state.locked_joints) == len(ARM_JOINT_NAMES)

    def __on_joint_angle_received(self, joint: str):
        """Build the measured-angle callback for one joint."""
        # Resolve the joint index once; the callback only writes feedback.
        index = ARM_JOINT_NAMES.index(joint)

        def callback(msg: Float32):
            """Store one measured joint angle."""
            self.__measured_angles[index] = float(msg.data)

        return callback

    # ------------------------------------------------------------------
    # Control cycle
    # ------------------------------------------------------------------

    def __update(self):
        """Enforce the master state and write one target frame."""
        # No target writes while stopped or while the master says the arm is
        # not safe to move.  The hardware owns the E-stop/disable hold.
        if self.__estop or not self.__ready:
            return
        now = time.monotonic()
        last_update = getattr(
            self, "_ArmSafetyLimitsNode__last_update_at", now)
        dt = max(1e-4, min(0.1, now - last_update))
        self.__last_update_at = now
        self.enforcer.dt = dt
        # A stale producer must not keep commanding the hardware.  Once a
        # pose has been seen, decelerate to zero and hold instead of going
        # silent mid-motion.
        target = self.__fresh_pose()
        if target is None:
            if self.__authorized_angles is None or self.__state is None:
                return
            limits, locked = self.__enforcement_policy()
            command = self.enforcer.stop(
                limits, locked, self.__requested_speed,
                self.__measured_angles)
            if command is None:
                return
            self.__publish_bounded_pose(command, self.__provenance_source)
            self.__publish_joint_targets(command, locked, force=True)
            return
        # Limits and locks come from the master state snapshot; speed comes
        # from the producer's pose.
        limits, locked = self.__enforcement_policy()
        # The enforcer is the only place that clamps, holds locks, or ramps.
        command = self.enforcer.enforce(
            target, self.__measured_angles,
            limits, locked, self.__requested_speed)
        if command is None:
            return
        # Publish the enforced pose for diagnostics, then the real targets.
        self.__publish_bounded_pose(command, self.__provenance_source)
        self.__publish_joint_targets(command, locked)

    def __fresh_pose(self):
        """Return the current authorized pose, or None when it is stale."""
        # No authorized pose has arrived yet, or no usable state came with it.
        if self.__authorized_angles is None or self.__state is None:
            return None
        # The producer went quiet; stop writing instead of holding a stale
        # target indefinitely.
        if time.monotonic() - self.__pose_received_at > POSE_TIMEOUT_SEC:
            return None
        return self.__authorized_angles

    def __enforcement_policy(self):
        """Return ``(limits, locked)`` from the master state snapshot.

        The limit mode is the sole selector.  Locks are enforced exactly as
        supplied; the node never releases or adds one.  ``source`` is not
        consulted here, only copied to the bounded pose.
        """
        state = self.__state
        # limit_mode is the only policy selector; source never changes limits.
        mode = ArmLimitMode(int(state.limit_mode))
        # Locks are passed through exactly as the master supplied them.
        locked = [bool(flag) for flag in state.locked_joints]
        return limit_mode_limits(mode), locked

    def __mode_handover(self, state):
        """Keep the command reference across a limit-mode change.

        The producer only changes the selected joint's target.  Every other
        joint is holding the write-path reference.  Dropping that reference
        because the limit mode changed reseeds it from measured feedback,
        which makes those held joints take a step backward.

        Only a joint whose reference falls outside the new envelope is
        clamped, and only when that joint is not locked.  A lock is
        absolute: a mode change never moves a locked joint, even one whose
        reference would fall outside the new envelope.
        """
        mode = ArmLimitMode(int(state.limit_mode))
        limits = limit_mode_limits(mode)
        locked = [bool(flag) for flag in state.locked_joints]
        command = self.enforcer.ramp.command
        # Force the next frame out even if it matches the last one.
        self.__last_target_payload = None
        if command is None:
            return
        self.enforcer.ramp.command = [
            value if locked[index]
            else max(low, min(high, float(value)))
            for index, (value, (low, high)) in enumerate(
                zip(command, limits))
        ]

    def __reset_write_path(self):
        """Forget the suppression cache and ramp after a handover."""
        # Force the next frame to be sent even if it matches the last one.
        self.__last_target_payload = None
        self.__last_locked_mask = [False] * len(ARM_JOINT_NAMES)
        # Drop the ramp reference so it reseeds from measured feedback.
        self.enforcer.reset()
        self.__last_update_at = time.monotonic()

    def __publish_bounded_pose(self, angles, source):
        """Publish the post-limit, post-lock, post-ramp target pose."""
        self.__bounded_pose_publisher.publish(ArmJointsRequest(
            pose=ArmJointsPose(
                **dict(zip(
                    ARM_JOINT_NAMES,
                    # Wrap for consumers; targets use the same form.
                    (wrap2pi(float(angle)) for angle in angles))),
                source=source,
                max_joint_speed=self.__requested_speed,
            ),
            state=self.__state,
        ))

    def __publish_joint_targets(self, angles, locked, force=False):
        """Publish the five joint targets, including locked-joint holds.

        A locked joint keeps the captured hold as its target.  That hold is
        republished every control cycle while any joint is locked, so a
        drive or bridge never has to infer a stop from a silent topic.  When
        nothing is locked, an unchanged payload is still suppressed except
        for the periodic refresh frame for late subscribers.
        """
        # Wrap once so every joint topic sees the same canonical angle.
        payload = tuple(wrap2pi(angle) for angle in angles)
        self.__refresh_counter += 1
        # Periodically resend an unchanged frame for late subscribers.
        force = bool(force) or (
            self.__refresh_counter % TARGET_REFRESH_CYCLES == 0)
        edges = [
            bool(flag) != bool(previous)
            for flag, previous in zip(locked, self.__last_locked_mask)
        ]
        # While a lock is active, keep a steady target stream flowing to
        # every joint.  Silence is the one thing a locked hold must not
        # depend on, and republishing a constant hold is harmless.
        if payload == self.__last_target_payload and not force \
                and not any(edges) and not any(locked):
            return
        self.__last_target_payload = payload
        for index, joint in enumerate(ARM_JOINT_NAMES):
            self.__target_publishers[joint].publish(
                Float32(data=payload[index]))
        self.__last_locked_mask = [bool(flag) for flag in locked]

    def run(self):
        """Spin the node until shutdown."""
        self.get_logger().info("Arm safety limits started")
        rclpy.spin(self)
        self.get_logger().info("Arm safety limits stopped")


def main():
    """Run the arm safety limits node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmSafetyLimitsNode()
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
