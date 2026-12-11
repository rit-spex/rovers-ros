"""Arm route planner: Cartesian teleop and IK into one producer pose.

The planner is only a pose producer.  It mirrors the master's limit mode and
lock set so its IK plans against the same bounds enforcement will apply, then
publishes ``ArmJointsPose(source="route_planner")`` on
``/ARM/JOINTS/REQUEST`` while the operator is actively driving.  It publishes
the final zero-velocity pose once when input ends and then goes quiet, so an
idle planner cannot keep a stale latch fresh over another producer.  The
master remains the sole owner of the authorized pose, ownership, state,
errors, and the write path.
"""

import math
import time
from typing import cast

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from custom_interfaces.msg import ArmJointsPose, Pose, Velocity
from std_msgs.msg import (
    Bool,
    Float32,
    String,
    UInt8,
    UInt8MultiArray,
    UInt32,
)

from helpers.arm_constants import (
    ARM_COMMAND_TOPIC,
    ARM_FLIPPED_TOPIC,
    ARM_ERROR_REASON_TOPIC,
    ARM_ERROR_REJECTED,
    ARM_ERROR_TOPIC,
    ARM_JOINTS_REQUEST_TOPIC,
    LEFT_HIGH,
    LEFT_LOW,
    RIGHT_HIGH,
    RIGHT_LOW,
    ARM_JOINT_NAMES,
    ARM_LIMIT_MODE_TOPIC,
    ARM_LOCKED_JOINTS_TOPIC,
    ARM_MOTOR_MAX_ANG_VEL,
    ARM_POSE_SOURCE_ROUTE_PLANNER,
    ARM_STATE_POSE_TOPIC,
    ArmJoint,
    ArmLimitMode,
    DT,
    END_EFFECTOR_MIN_Z,
    ESTOP_TOPIC,
    JOINT_CURRENT_TOPICS,
    MAX_TRANSLATION_DELTA,
    METERS_PER_INCH,
    OCTANT_NORMAL_ALLOWED,
    OCTANT_PLANAR_ALLOWED,
    OCTANT_PLANAR_FLIPPED_ALLOWED,
    OCTANT_RECOVERY_EPS_IN,
    OCTANT_SIDE_MARGIN_DEG,
    POSE_PUBLISH_DIVIDER,
    SAFETY_MAX_ACCEL_RAD_S2,
    TELEOP_ACCEL_IN_S2,
    TELEOP_ANG_ACCEL_RAD_S2,
    TELEOP_DECEL_IN_S2,
    TELEOP_LEAD_LIMIT_DEG,
    TELEOP_LEAD_STALL_CYCLES,
    TELEOP_RUNAWAY_CYCLES,
    TELEOP_RUNAWAY_LIMIT_DEG,
    TELEOP_STALL_MESSAGE,
    TELEOP_STALL_MOVE_DEG,
    TELEOP_STOP_EPSILON,
    TRACK_ORI_TOL,
    TRACK_POS_TOL,
    VELOCITY_TIMEOUT_SEC,
    VELOCITY_TOPIC,
    is_planner_command,
)
from helpers.angles import wrap2pi
from helpers.kinematics.linkage_models import (
    OrientationMatrix,
    rotation_to_rpy,
)
from helpers.kinematics.model import build_arm_solver_object
from helpers.limit_policy import limit_mode_limits
from helpers.regions import octant_from_position, octant_region_distance
from helpers.slew import SlewLimiter


class RoverArmController:
    """Own the IK target, teleop reference, and Cartesian pose state."""

    def __init__(self):
        """Create the FK model, IK solver, and target state."""
        self.model, self.solver = build_arm_solver_object()
        self.joint_drive = False
        self.position_locked = False
        self.orientation_locked = False
        self._orientation_lock_rotation: np.ndarray | None = None
        self.limit_mode = ArmLimitMode.PNP_NORMAL
        self.planar = False
        self.flipped = False
        self.last_failure: str | None = None
        # Control period used by the per-cycle ramps.  The node updates this
        # from its measured tick period; keeping it on the controller means
        # every ramp/teleop call shares the same value without threading it
        # through each signature.
        self.dt = DT

        self._initialized = False
        self._angles: list[float] | None = None
        self.max_ang_vel = list(
            ARM_MOTOR_MAX_ANG_VEL[:len(limit_mode_limits(self.limit_mode))])
        # The teleop reference uses the same acceleration-limited follower as
        # the safety write path.  Matching the algorithm, not just the
        # parameters, keeps the reference from outrunning safety and makes
        # the lead/stall guard meaningful.
        self.teleop_ramp = SlewLimiter(
            self.max_ang_vel,
            SAFETY_MAX_ACCEL_RAD_S2[:len(self.max_ang_vel)])
        self.stall_events = 0
        self.target_angles: list[float] = cast(list[float], None)
        self._joint_intent: list[float] | None = None

        self.teleop_reference: list[float] | None = None
        self.teleop_velocity = [0.0] * 6
        self.teleop_joint_velocity = [0.0] * 5
        self.teleop_lead_cycles = 0
        self.teleop_runaway_cycles = 0
        self._last_stall_measured = None
        self._teleop_needs_reset = True
        self._teleop_stalled = False
        self._idle_held = True

        self.target_frame: OrientationMatrix = cast(OrientationMatrix, None)
        self.target_pos: list[float] = cast(list[float], None)

    @classmethod
    def from_measured(cls, angles):
        """Build a controller initialized from measured joint angles."""
        controller = cls()
        controller.sync_angles(angles, reset_target=True)
        return controller

    @property
    def angles(self) -> list[float] | None:
        """Return the latest measured angles, or None before the first sync."""
        if not self._initialized or self._angles is None:
            return None
        return list(self._angles)

    @property
    def initialized(self) -> bool:
        """Return True once measured joint angles have been adopted."""
        return self._initialized

    def _require_initialized(self) -> bool:
        if self.initialized:
            return True
        return self._fail("Arm not initialized")

    def intent_angles(self) -> list[float] | None:
        """Return the desired joint angles for the master."""
        if not self.initialized:
            return None
        if self.joint_drive and self._joint_intent is not None:
            result = list(self._joint_intent)
        else:
            result = list(self.target_angles)
        return [wrap2pi(angle) for angle in result]

    def observe(self, angles):
        """Store the latest measured angles without changing the target."""
        angles = [float(angle) for angle in angles]
        expected = len(limit_mode_limits(self.limit_mode))
        if len(angles) != expected:
            raise ValueError(
                f"Expected {expected} angles, got {len(angles)}")
        self._angles = angles

    def sync_angles(self, angles, reset_target=False):
        """Adopt measured joint angles; optionally snap the target to them."""
        self.observe(angles)
        self._teleop_needs_reset = True
        first_sync = not self._initialized
        self._initialized = True
        if first_sync:
            self.last_failure = None
        if reset_target or first_sync:
            self.target_angles = list(angles)
            self._joint_intent = list(angles)
            self._sync_target_to_angles(angles)
            self._idle_held = True

    def _sync_target_to_angles(self, angles):
        """Snap the target frame to an explicit joint vector."""
        self.target_angles = list(angles)
        frame = self.model.solve_forward_kinematics(self.target_angles)
        self.target_frame = self._frame_with_orientation_lock(frame)
        self.target_pos = list(self.target_frame.position())

    def measured_pose(self):
        """Return measured position [in] and RPY [rad], or None."""
        if self._angles is None:
            return None
        frame = self.model.solve_forward_kinematics(self._angles)
        return list(frame.position()), rotation_to_rpy(
            frame.rotation_matrix())

    def apply_limit_mode(self, mode):
        """Mirror the master's limit mode for planning and IK bounds."""
        self.limit_mode = ArmLimitMode(mode)
        self.planar = self.limit_mode in (
            ArmLimitMode.PLANAR, ArmLimitMode.PLANAR_FLIPPED)
        if self.limit_mode in (
                ArmLimitMode.PNP_NORMAL, ArmLimitMode.PNP_FLIPPED,
                ArmLimitMode.PLANAR, ArmLimitMode.PLANAR_FLIPPED):
            self.flipped = self.limit_mode in (
                ArmLimitMode.PNP_FLIPPED, ArmLimitMode.PLANAR_FLIPPED)

    def set_flipped(self, flipped):
        """Mirror the master's authoritative side for teleop direction."""
        self.flipped = bool(flipped)

    @property
    def effective_limits(self):
        """Return the per-joint limits for the mirrored master mode."""
        return limit_mode_limits(self.limit_mode)

    def _fail(self, message):
        self.last_failure = message
        return False

    def take_failure(self):
        """Return and clear the last rejection message."""
        message = self.last_failure
        self.last_failure = None
        return message

    def take_stall_event(self):
        """Return True once per new teleop stall episode."""
        count = self.stall_events
        self.stall_events = 0
        return count > 0

    def toggle_position_lock(self):
        """Toggle locking the target's translation."""
        self.position_locked = not self.position_locked
        return self.position_locked

    def toggle_orientation_lock(self):
        """Toggle locking the target's rotation."""
        if not self._require_initialized():
            return False
        self.orientation_locked = not self.orientation_locked
        if self.orientation_locked:
            self._orientation_lock_rotation = (
                self.target_frame.rotation_matrix().copy())
        else:
            self._orientation_lock_rotation = None
        return self.orientation_locked

    def _locked_orientation(self):
        if not self.orientation_locked:
            return None
        if self._orientation_lock_rotation is None:
            self._orientation_lock_rotation = (
                self.target_frame.rotation_matrix().copy())
        return self._orientation_lock_rotation

    def _frame_with_orientation_lock(self, frame):
        rotation = self._locked_orientation()
        return frame if rotation is None else frame.with_rotation(rotation)

    def set_joint_drive(self, enabled):
        """Select joint drive (True) or Cartesian position drive (False)."""
        self.joint_drive = bool(enabled)

    def toggle_joint_drive(self):
        """Toggle between joint drive and position drive."""
        self.set_joint_drive(not self.joint_drive)

    def _clamp_target(self, frame):
        """Apply the global end-effector height floor."""
        if frame.position()[2] >= END_EFFECTOR_MIN_Z:
            return frame
        return self._at_z(frame, END_EFFECTOR_MIN_Z)

    @staticmethod
    def _at_z(frame, z):
        rotation = frame.rotation_matrix()
        position = list(frame.position())
        position[2] = z
        return OrientationMatrix([
            [rotation[0, 0], rotation[0, 1], rotation[0, 2], position[0]],
            [rotation[1, 0], rotation[1, 1], rotation[1, 2], position[1]],
            [rotation[2, 0], rotation[2, 1], rotation[2, 2], position[2]],
            [0.0, 0.0, 0.0, 1.0],
        ])

    @staticmethod
    def _at_position(frame, position):
        rotation = frame.rotation_matrix()
        return OrientationMatrix([
            [rotation[0, 0], rotation[0, 1], rotation[0, 2], position[0]],
            [rotation[1, 0], rotation[1, 1], rotation[1, 2], position[1]],
            [rotation[2, 0], rotation[2, 1], rotation[2, 2], position[2]],
            [0.0, 0.0, 0.0, 1.0],
        ])

    def _match_teleop_position(self, command, desired, limits):
        """Correct a ramped teleop command back onto the desired position.

        A joint-space ramp between two orientations can slide the TCP away
        from a fixed Cartesian point.  Re-solving from the ramped command
        with the same orientation but the commanded position keeps rx/ry as
        pure orientation input instead of letting it drift the arm down.
        """
        frame = self.model.solve_forward_kinematics(command)
        error = [
            float(desired.position()[index] - frame.position()[index])
            for index in range(3)
        ]
        if math.sqrt(sum(value * value for value in error)) <= TRACK_POS_TOL:
            return list(command)
        target = self._at_position(frame, desired.position())
        self.solver.joint_limits = limits
        corrected, _, _, _ = self.solver.solve(
            command, target,
            start_pos_tol=TRACK_POS_TOL, start_ori_tol=TRACK_ORI_TOL)
        if corrected is None:
            return list(command)
        return [float(angle) for angle in corrected]

    def command_pose(self, position, rotation):
        """Command a full Cartesian target pose in inches and radians."""
        if not self._require_initialized():
            return False
        if len(position) != 3:
            return self._fail("Command blocked: invalid position")
        desired = OrientationMatrix([
            [rotation[0][0], rotation[0][1], rotation[0][2], position[0]],
            [rotation[1][0], rotation[1][1], rotation[1][2], position[1]],
            [rotation[2][0], rotation[2][1], rotation[2][2], position[2]],
            [0.0, 0.0, 0.0, 1.0],
        ])
        return self._solve_desired_frame(self._clamp_target(desired))

    def hold(self):
        """Drop the current target and hold the measured pose."""
        if not self.initialized or self._angles is None:
            return False
        self._teleop_needs_reset = True
        self.teleop_ramp.command = list(self._angles)
        self._clear_stall_counters()
        self._sync_target_to_angles(self._angles)
        self._idle_held = True
        return True

    def idle(self):
        """Hold once for an idle cycle; repeated idle calls do nothing."""
        if self._idle_held:
            return False
        return self.hold()

    def update_joint(self, deltas=None):
        """Advance joint drive, or report idle without moving the target."""
        if not self.initialized:
            return False
        if deltas is None:
            return False
        self._update_joint_drive(deltas)
        self._idle_held = False
        return True

    def begin_joint_drive(self):
        """Anchor a new joint-drive push at the latest measured pose."""
        if not self.initialized or self._angles is None:
            return False
        self._joint_intent = list(self._angles)
        self._sync_target_to_angles(self._angles)
        self._idle_held = True
        return True

    def update_position(self, deltas):
        """Advance Cartesian position drive by one target delta."""
        if not self.initialized:
            return False
        self._update_position_drive(deltas)
        self._idle_held = False
        return True

    def _update_joint_drive(self, deltas):
        """Apply direct joint deltas and publish the commanded target."""
        base = self._joint_intent
        if base is None:
            base = self._angles
        commanded = list(base)
        commanded[2] += deltas.get("drx", 0.0)
        commanded[1] += deltas.get("dry", 0.0)
        commanded[0] -= deltas.get("drz", 0.0)
        limits = self.effective_limits
        commanded = [
            max(lo, min(hi, angle))
            for angle, (lo, hi) in zip(commanded, limits)
        ]
        if self._workspace_blocked(commanded):
            return
        self._joint_intent = list(commanded)
        self._sync_target_to_angles(commanded)

    def _measured_position(self):
        """Return the measured end-effector position, or None."""
        if self._angles is None:
            return None
        return self.model.solve_forward_kinematics(self._angles).position()

    def _position_blocked(self, position):
        """Reject a Cartesian target below the floor or outside the octants."""
        if position[2] < END_EFFECTOR_MIN_Z - 1e-9:
            return self._fail(
                f"Height limit: end effector must stay above "
                f"{END_EFFECTOR_MIN_Z:.0f} in")
        return self._octant_blocked(position, self._measured_position())

    def _workspace_blocked(self, angles):
        position = self.model.solve_forward_kinematics(angles).position()
        return self._position_blocked(position)

    @staticmethod
    def _clearly_side(position):
        """Return True when a horizontal position is inside a side sector."""
        if position is None or len(position) < 2:
            return False
        x = abs(float(position[0]))
        y = abs(float(position[1]))
        major = max(x, y)
        minor = min(x, y)
        if major <= OCTANT_RECOVERY_EPS_IN:
            return False
        limit = math.tan(math.radians(45.0 - OCTANT_SIDE_MARGIN_DEG))
        return minor <= major * limit

    @staticmethod
    def _recovery_allowed(position, measured_position, allowed):
        """Return True when a move reduces an already-invalid octant error.

        Recovery is only available once the measured pose is itself outside
        the allowed set.  This check is on the classified octant, not only on
        the distance: a valid pose can sit exactly on a front/side boundary
        where a point below z = 0 has zero distance to an allowed side-low
        octant.  Without this guard that boundary would let a straight-down
        teleop step cross the z = 0 plane.
        """
        if measured_position is None:
            return False
        measured_octant = octant_from_position(measured_position)
        if measured_octant is None or measured_octant in allowed:
            return False
        current = octant_region_distance(measured_position, allowed)
        candidate = octant_region_distance(position, allowed)
        if current <= OCTANT_RECOVERY_EPS_IN:
            # The measured pose is on an allowed boundary that the octant
            # classifier rounded into an invalid octant.  Let it slide along
            # that boundary instead of trapping it there.
            return candidate <= OCTANT_RECOVERY_EPS_IN
        return candidate < current - OCTANT_RECOVERY_EPS_IN

    def _octant_blocked(self, position, measured_position=None):
        """Reject a candidate pose outside the active mode's octant set.

        If the measured pose is already outside that set, a candidate that
        moves measurably closer to it is allowed.  This lets the operator
        nudge a joint out of an invalid octant instead of locking every
        direction until it somehow crosses the boundary.
        """
        if self.limit_mode in (
                ArmLimitMode.FULL_RANGE, ArmLimitMode.RESTING):
            # Action-owned travel modes have their own path constraints.
            return False
        octant = octant_from_position(position)
        if octant is None:
            return False
        if self.planar:
            allowed = (
                OCTANT_PLANAR_FLIPPED_ALLOWED if self.flipped
                else OCTANT_PLANAR_ALLOWED)
        else:
            allowed = OCTANT_NORMAL_ALLOWED
        candidate_allowed = octant in allowed
        if (candidate_allowed
                and measured_position is not None
                and octant in (RIGHT_LOW, LEFT_LOW)):
            measured_octant = octant_from_position(measured_position)
            if (measured_octant in allowed
                    and measured_octant not in (RIGHT_HIGH, LEFT_HIGH)):
                # A front/back-high pose must move sideways into a side-high
                # octant before descending.
                self._fail(
                    "High/low plane: move into a side octant before "
                    "descending")
                return True
            if measured_octant in (RIGHT_HIGH, LEFT_HIGH):
                matching = (
                    RIGHT_LOW if measured_octant == RIGHT_HIGH
                    else LEFT_LOW)
                if octant != matching or not self._clearly_side(
                        measured_position):
                    # Boundary positions can jitter into a side-high octant.
                    # Require real side-sector clearance before descending.
                    self._fail(
                        "High/low plane: move clear of the front/back "
                        "boundary before descending")
                    return True
        if candidate_allowed:
            return False
        if self._recovery_allowed(position, measured_position, allowed):
            return False
        if self.planar:
            if self.flipped:
                self._fail("Planar flipped limited to octants 3, 7")
            else:
                self._fail("Planar limited to octants 1, 5")
        else:
            side = "Flipped" if self.flipped else "Normal"
            self._fail(
                f"{side} blocked: octant {octant} requires Planar")
        return True

    def _solve_desired_frame(self, desired):
        if self._position_blocked(desired.position()):
            return False
        limits = self.effective_limits
        self.solver.joint_limits = limits
        new_target, _, _, _ = self.solver.solve(
            self.target_angles, desired,
            start_pos_tol=TRACK_POS_TOL, start_ori_tol=TRACK_ORI_TOL)
        if self._workspace_blocked(new_target):
            return False
        self.target_angles = new_target
        self._sync_target_to_angles(self.target_angles)
        return True

    def _update_position_drive(self, deltas):
        if self.position_locked:
            for axis in ("dx", "dy", "dz"):
                deltas[axis] = 0.0
        if self.orientation_locked:
            for axis in ("drx", "dry", "drz"):
                deltas[axis] = 0.0
        for axis in ("dx", "dy", "dz"):
            delta = deltas.get(axis, 0.0)
            deltas[axis] = max(
                -MAX_TRANSLATION_DELTA, min(MAX_TRANSLATION_DELTA, delta))
        desired = self.target_frame.apply_delta(deltas)
        locked = self._locked_orientation()
        if locked is not None:
            desired = desired.with_rotation(locked)
        self._solve_desired_frame(self._clamp_target(desired))

    def invalidate_teleop_reference(self):
        """Restart the teleop reference from the next measured pose."""
        self._teleop_needs_reset = True
        self._teleop_stalled = False
        self.teleop_ramp.reset()
        self._clear_stall_counters()

    def _clear_stall_counters(self):
        """Reset the lead/runaway counters and the measured-motion sample."""
        self.teleop_lead_cycles = 0
        self.teleop_runaway_cycles = 0
        self._last_stall_measured = None

    def teleop_idle(self):
        """Observe an idle teleop input without generating or publishing motion.

        The planner publishes nothing while the operator is idle, so this
        explicit hook is what clears a stall latch and arms the next
        reference reset.  Without it a stalled stream could never recover.
        """
        self._teleop_needs_reset = True
        self._teleop_stalled = False
        self.teleop_velocity = [0.0] * 6
        self.teleop_joint_velocity = [0.0] * len(
            self.teleop_joint_velocity)
        self.teleop_ramp.reset()
        self._clear_stall_counters()
        return True

    @property
    def teleop_motion_active(self) -> bool:
        """Return True while the teleop stage still has speed to spend."""
        if self.teleop_reference is None:
            return False
        if any(abs(v) > TELEOP_STOP_EPSILON for v in self.teleop_velocity):
            return True
        return any(abs(v) > TELEOP_STOP_EPSILON
                   for v in self.teleop_joint_velocity)

    def reset_teleop_reference(self, angles):
        """Snap the teleop reference to measured angles and clear speed."""
        if not self.initialized or angles is None or self._angles is None:
            return False
        angles = [wrap2pi(float(angle)) for angle in angles]
        if len(angles) != len(self._angles):
            return False
        self.teleop_reference = list(angles)
        self.teleop_velocity = [0.0] * 6
        self.teleop_joint_velocity = [0.0] * len(angles)
        self._clear_stall_counters()
        # Seed the same follower safety uses so the first teleop cycle
        # starts from the measured pose with zero velocity.
        self.teleop_ramp.command = list(angles)
        self._teleop_needs_reset = False
        self._teleop_stalled = False
        self._sync_target_to_angles(angles)
        return True

    @staticmethod
    def _ramp_component(value, target, accel, decel, dt):
        if target == value:
            return value
        slowing = abs(target) < abs(value) or target * value < 0.0
        limit = decel if slowing else accel
        step = limit * dt
        delta = target - value
        if abs(delta) <= step:
            return target
        return value + math.copysign(step, delta)

    @staticmethod
    def _rotate_planar(dx, dy, yaw):
        """Rotate a planar delta into the measured base heading."""
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        return (
            cos_yaw * dx - sin_yaw * dy,
            sin_yaw * dx + cos_yaw * dy,
        )

    @staticmethod
    def _lock_flags(locked, count):
        """Normalize a planning lock set, or None when it is malformed."""
        if locked is None:
            return [False] * count
        flags = [bool(value) for value in locked]
        if len(flags) != count:
            return None
        return flags

    @staticmethod
    def _hold_locked_joints(command, holds, locked):
        """Keep planner-held joints exactly at their measured angle."""
        return [
            wrap2pi(float(holds[index])) if locked[index]
            else float(angle)
            for index, angle in enumerate(command)
        ]

    def update_teleop(self, velocity, locked=None):
        """Advance the rate-limited teleop reference by one control cycle.

        The step size comes from ``self.dt``.  ``locked`` mirrors the
        master's effective lock set for planning.  Locked joints are held at
        the measured angle in the internal reference as well as in the
        published intent, so safety's intended hold is not reported as a
        tracking stall.  Enforcement still belongs to the safety limits node.
        """
        if not self.initialized or self._angles is None:
            return False
        measured = self._angles
        target = [float(value) for value in velocity]
        if len(target) != 6:
            return False
        lock_flags = self._lock_flags(locked, len(measured))
        if lock_flags is None:
            return self._fail("Teleop lock set mismatch")
        moving_target = any(abs(v) > TELEOP_STOP_EPSILON for v in target)
        free_joints = [
            index for index, flag in enumerate(lock_flags) if not flag
        ]

        if self._teleop_stalled:
            if not moving_target:
                self._teleop_stalled = False
                self._teleop_needs_reset = True
            self.teleop_velocity = [0.0] * 6
            self.teleop_joint_velocity = [0.0] * len(
                self.teleop_joint_velocity)
            self.teleop_ramp.reset()
            self._clear_stall_counters()
            self.idle()
            return False
        if self._teleop_needs_reset:
            if not moving_target:
                self.idle()
                return False
            if not self.reset_teleop_reference(measured):
                self.idle()
                return False
        elif self.teleop_reference is None:
            if not self.reset_teleop_reference(measured):
                self.idle()
                return False

        if self.position_locked:
            target[0:3] = [0.0, 0.0, 0.0]
        if self.orientation_locked:
            target[3:6] = [0.0, 0.0, 0.0]

        linear = (TELEOP_ACCEL_IN_S2,) * 3
        decel = (TELEOP_DECEL_IN_S2,) * 3
        angular = (TELEOP_ANG_ACCEL_RAD_S2,) * 3
        accel_all = linear + angular
        decel_all = decel + angular
        self.teleop_velocity = [
            self._ramp_component(v, t, accel_all[i], decel_all[i], self.dt)
            for i, (v, t) in enumerate(zip(self.teleop_velocity, target))
        ]
        if (all(abs(v) <= TELEOP_STOP_EPSILON
                for v in self.teleop_velocity)
                and all(abs(v) <= TELEOP_STOP_EPSILON
                        for v in self.teleop_joint_velocity)):
            self.teleop_velocity = [0.0] * 6
            self.teleop_joint_velocity = [0.0] * len(
                self.teleop_joint_velocity)
            # The last reference is the zero-velocity pose.  Keep it as the
            # target so the one final publish stops exactly where teleop
            # finished, instead of snapping backward to lagging feedback.
            self._teleop_needs_reset = True
            return False

        reference = list(self.teleop_reference)
        frame = self.model.solve_forward_kinematics(reference)
        frame = self._frame_with_orientation_lock(frame)
        # Linear teleop is arm-relative: the operator's left/forward is the
        # measured base heading, not the rover heading.  The flipped side
        # mirrors that heading.  Keep z vertical and leave the angular axes
        # in the existing frame.
        yaw = float(measured[ArmJoint.BASE])
        if self.flipped:
            yaw = -yaw
        dx, dy = self._rotate_planar(
            self.teleop_velocity[0] * self.dt,
            self.teleop_velocity[1] * self.dt,
            yaw,
        )
        desired = frame.apply_delta({
            "dx": dx,
            "dy": dy,
            "dz": self.teleop_velocity[2] * self.dt,
            "drx": self.teleop_velocity[3] * self.dt,
            "dry": self.teleop_velocity[4] * self.dt,
            "drz": self.teleop_velocity[5] * self.dt,
        })
        desired = self._clamp_target(desired)
        if self._position_blocked(desired.position()):
            self.teleop_velocity = [0.0] * 6
            self.teleop_joint_velocity = [0.0] * len(
                self.teleop_joint_velocity)
            self.idle()
            return False
        limits = self.effective_limits
        self.solver.joint_limits = limits
        ik_target, _, _, _ = self.solver.solve(
            reference, desired,
            start_pos_tol=TRACK_POS_TOL, start_ori_tol=TRACK_ORI_TOL)
        if self._workspace_blocked(ik_target):
            self.teleop_velocity = [0.0] * 6
            self.teleop_joint_velocity = [0.0] * len(
                self.teleop_joint_velocity)
            self.idle()
            return False

        command = self.teleop_ramp.step(
            ik_target, measured, limits, lock_flags, list(measured),
            self.max_ang_vel, self.dt)
        if command is None:
            self.teleop_velocity = [0.0] * 6
            self.teleop_joint_velocity = [0.0] * len(
                self.teleop_joint_velocity)
            self.idle()
            return False
        command = self._match_teleop_position(command, desired, limits)
        # The position correction re-solves with every joint free.  Put the
        # locked joints back on their measured hold so the reference, the
        # published intent, and the stall guard all agree.
        command = self._hold_locked_joints(command, measured, lock_flags)
        # Keep the follower state aligned with the corrected command so the
        # next ramp starts where the arm was actually told to go.
        self.teleop_ramp.position = list(command)

        self.teleop_joint_velocity = [
            float(value) for value in self.teleop_ramp.velocity
        ]
        # A locked joint is intentionally not following the reference, so it
        # must not contribute to the stall/runaway evidence.  Only free
        # joints can prove that the arm is or is not tracking.
        moving_reference = any(
            abs(self.teleop_ramp.velocity[index]) > TELEOP_STOP_EPSILON
            for index in free_joints)
        if self._last_stall_measured is None or not free_joints:
            measured_moved = True
        else:
            measured_moved = any(
                abs(wrap2pi(
                    measured[index] - self._last_stall_measured[index]))
                > math.radians(TELEOP_STALL_MOVE_DEG)
                for index in free_joints)
        self._last_stall_measured = list(measured)

        max_lead = max(
            (abs(wrap2pi(command[index] - measured[index]))
             for index in free_joints),
            default=0.0,
        )
        # A constant lagging offset while the arm is moving is normal
        # feedback latency.  Only latch a stall when the reference still
        # wants motion and the measured joints have stopped moving.
        if (moving_reference
                and max_lead > math.radians(TELEOP_LEAD_LIMIT_DEG)
                and not measured_moved):
            self.teleop_lead_cycles += 1
        else:
            self.teleop_lead_cycles = 0
        if max_lead > math.radians(TELEOP_RUNAWAY_LIMIT_DEG):
            self.teleop_runaway_cycles += 1
        else:
            self.teleop_runaway_cycles = 0

        if (self.teleop_lead_cycles > TELEOP_LEAD_STALL_CYCLES
                or self.teleop_runaway_cycles > TELEOP_RUNAWAY_CYCLES):
            self.teleop_velocity = [0.0] * 6
            self.teleop_joint_velocity = [0.0] * len(
                self.teleop_joint_velocity)
            self.teleop_ramp.reset()
            self._clear_stall_counters()
            self._teleop_stalled = True
            self.stall_events += 1
            self._fail(TELEOP_STALL_MESSAGE)
            self.idle()
            return False

        # Integrate the next Cartesian step from the corrected command.  A
        # pure orientation step now holds the TCP position, so rx/ry rotate
        # the end effector instead of sliding it away from the target point.
        self.teleop_reference = list(command)
        self._sync_target_to_angles(command)
        self._idle_held = False
        return True


class ArmRoutePlanner(Node):
    """Generate the route planner's desired joint pose."""

    def __init__(self):
        """Create the controller and its ROS interfaces."""
        super().__init__("arm_route_planner")

        self.__arm = RoverArmController()
        self.__measured = [float("nan")] * len(ARM_JOINT_NAMES)
        self.__locked = [False] * len(ARM_JOINT_NAMES)
        self.__limit_mode = None
        self.__velocity = None
        self.__velocity_at = 0.0
        self.__estop = False
        self.__pose_divider = 0
        self.__last_failure = None
        self.__error_seq = 0
        # True only between the first moving input and the final zero-velocity
        # pose.  An idle planner publishes nothing, so it cannot keep a stale
        # planner latch alive over another producer.
        self.__publishing = False
        # Zero lets safety use each joint's own motor cap.  A scalar cap here
        # would throttle fast joints to the slowest joint in the arm.
        self.__max_joint_speed = 0.0
        # Ramp/integration steps use the measured period, not the nominal DT,
        # so a late timer cycle does not command a short step and then a long
        # catch-up step.  The value is published to the controller once per
        # tick rather than threaded through every method.
        self.__last_update_at = time.monotonic()
        self.__dt = DT

        self.__pose_publisher = self.create_publisher(
            ArmJointsPose, ARM_JOINTS_REQUEST_TOPIC, 10)
        self.__measured_pose_publisher = self.create_publisher(
            Pose, ARM_STATE_POSE_TOPIC, 10)
        # Stall events are the planner's own failure; publish them on the
        # existing arm-error stream so the basestation banner shows the real
        # reason instead of a generic rejection.
        self.__error_publisher = self.create_publisher(
            UInt32, ARM_ERROR_TOPIC, 10)
        self.__error_reason_publisher = self.create_publisher(
            String, ARM_ERROR_REASON_TOPIC, 10)

        for joint in ARM_JOINT_NAMES:
            self.create_subscription(
                Float32,
                JOINT_CURRENT_TOPICS[joint],
                self.__on_joint_angle_received(joint),
                10,
            )
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop_received, 10)
        self.create_subscription(
            String, ARM_COMMAND_TOPIC, self.__on_command_received, 10)
        self.create_subscription(
            Velocity, VELOCITY_TOPIC, self.__on_velocity_received, 10)
        self.create_subscription(
            UInt8, ARM_LIMIT_MODE_TOPIC,
            self.__on_limit_mode_received, 10)
        self.create_subscription(
            Bool, ARM_FLIPPED_TOPIC,
            self.__on_flipped_received, 10)
        self.create_subscription(
            UInt8MultiArray, ARM_LOCKED_JOINTS_TOPIC,
            self.__on_locked_received, 10)
        self.create_timer(DT, self.__update)

    # ------------------------------------------------------------------
    # Input callbacks
    # ------------------------------------------------------------------

    def __on_joint_angle_received(self, joint: str):
        """Build the measured-angle callback for one joint."""
        index = ARM_JOINT_NAMES.index(joint)

        def callback(msg: Float32):
            value = float(msg.data)
            self.__measured[index] = (
                wrap2pi(value) if math.isfinite(value) else float("nan"))

        return callback

    def __on_velocity_received(self, msg: Velocity):
        """Latch the master's arbitrated Cartesian velocity."""
        self.__velocity = msg
        self.__velocity_at = time.monotonic()

    def __on_limit_mode_received(self, msg: UInt8):
        """Mirror the master's limit mode for IK planning."""
        try:
            mode = ArmLimitMode(int(msg.data))
        except ValueError:
            return
        if mode != self.__limit_mode:
            self.__limit_mode = mode
            self.__arm.apply_limit_mode(mode)

    def __on_flipped_received(self, msg: Bool):
        """Mirror the master's authoritative side for teleop direction."""
        self.__arm.set_flipped(bool(msg.data))

    def __on_locked_received(self, msg: UInt8MultiArray):
        """Track the master's effective lock set."""
        locked = {int(index) for index in msg.data}
        self.__locked = [
            index in locked for index in range(len(ARM_JOINT_NAMES))
        ]

    def __on_estop_received(self, msg: Bool):
        """Pause planning on E-stop and re-anchor when it clears."""
        estop = bool(msg.data)
        if estop == self.__estop:
            return
        self.__estop = estop
        self.__arm.invalidate_teleop_reference()
        if estop:
            self.__publishing = False
            self.get_logger().info("E-STOP latched: route planner paused")
            return
        self.get_logger().info("E-STOP cleared: route planner resumed")
        if self.__feedback_ready():
            self.__arm.sync_angles(
                list(self.__measured), reset_target=True)

    def __on_command_received(self, msg: String):
        """Handle action commands owned by the planner."""
        command = msg.data.strip()
        if not command or not is_planner_command(command):
            return
        if command in ("hold", "stop"):
            self.__hold()
            return
        if command in ("sync", "sync_target"):
            if self.__feedback_ready():
                self.__arm.sync_angles(
                    list(self.__measured), reset_target=True)
            return
        if command == "joint_drive":
            self.__publishing = False
            self.__arm.toggle_joint_drive()
            return
        if command == "position_drive":
            self.__publishing = False
            self.__arm.set_joint_drive(False)
            return
        if command == "toggle_position_lock":
            self.__arm.toggle_position_lock()
            return
        if command == "toggle_orientation_lock":
            self.__arm.toggle_orientation_lock()
        self.__report_failure()

    # ------------------------------------------------------------------
    # Control cycle
    # ------------------------------------------------------------------

    def __feedback_ready(self) -> bool:
        """Return True when every joint and the master policy are available."""
        return (
            self.__limit_mode is not None
            and all(math.isfinite(angle) for angle in self.__measured)
        )

    def __velocity_is_fresh(self) -> bool:
        """Return True when the arbitrated velocity sample is current."""
        return (
            self.__velocity is not None
            and time.monotonic() - self.__velocity_at
            <= VELOCITY_TIMEOUT_SEC
        )

    def __teleop_velocity(self) -> tuple:
        """Return teleop as (in/s, in/s, in/s, rad/s, rad/s, rad/s)."""
        if not self.__velocity_is_fresh():
            return (0.0,) * 6
        velocity = self.__velocity
        return (
            float(velocity.linear_x) / METERS_PER_INCH,
            float(velocity.linear_y) / METERS_PER_INCH,
            float(velocity.linear_z) / METERS_PER_INCH,
            float(velocity.angular_x),
            float(velocity.angular_y),
            float(velocity.angular_z),
        )

    def __teleop_input_active(self) -> bool:
        """Return True only while the operator is actually pushing an axis."""
        return self.__velocity_is_fresh() and any(
            abs(value) > TELEOP_STOP_EPSILON
            for value in self.__teleop_velocity())

    def __next_deltas(self):
        """Return one cycle of Cartesian deltas, or None when idle."""
        if not self.__teleop_input_active():
            return None
        velocity = self.__teleop_velocity()
        return {
            "dx": velocity[0] * self.__dt,
            "dy": velocity[1] * self.__dt,
            "dz": velocity[2] * self.__dt,
            "drx": velocity[3] * self.__dt,
            "dry": velocity[4] * self.__dt,
            "drz": velocity[5] * self.__dt,
        }

    def __hold(self):
        """Drop motion, hold the measured pose, and publish that pose once."""
        self.__velocity = None
        self.__velocity_at = 0.0
        self.__publishing = False
        if self.__arm.hold() and self.__feedback_ready():
            self.__publish_intent()

    def __update(self, dt=None):
        """Run one planner control cycle."""
        now = time.monotonic()
        last = getattr(self, "_ArmRoutePlanner__last_update_at", now)
        self.__last_update_at = now
        if dt is None:
            dt = now - last
        dt = max(1e-4, min(0.1, float(dt)))
        self.__dt = dt
        self.__arm.dt = dt
        if self.__feedback_ready():
            self.__publish_measured_pose()
        if self.__estop or not self.__feedback_ready():
            return
        if not self.__arm.initialized:
            self.__arm.sync_angles(
                list(self.__measured), reset_target=True)
        else:
            self.__arm.observe(self.__measured)

        self.__pose_divider += 1
        if self.__arm.joint_drive:
            self.__update_joint_drive()
        else:
            self.__update_teleop()

        self.__report_failure()

    def __update_joint_drive(self):
        """Publish joint-drive intent only while the operator is pushing."""
        deltas = self.__next_deltas()
        if deltas is not None:
            if not self.__publishing:
                self.__arm.begin_joint_drive()
            self.__arm.update_joint(deltas)
            self.__publish_intent()
            self.__publishing = True
            return
        if self.__publishing:
            # Publish the final commanded position once, then go quiet.
            self.__publish_intent()
            self.__publishing = False

    def __update_teleop(self):
        """Publish teleop intent from the first input through the stop pose."""
        if self.__teleop_input_active() or self.__arm.teleop_motion_active:
            had_stream = self.__publishing
            self.__arm.update_teleop(
                self.__teleop_velocity(), locked=self.__locked)
            motion = self.__arm.teleop_motion_active
            # Publish moving intent, plus the single hold pose on the cycle
            # an open stream stops or stalls.  A stalled stream with the
            # stick still deflected does not keep republishing that hold.
            if motion or had_stream:
                self.__publish_intent()
            self.__publishing = motion
            return
        # The operator is idle and nothing is published, but the controller
        # still has to see that input ended so a stall latch can clear and the
        # next push starts from fresh feedback.
        self.__arm.teleop_idle()
        if self.__publishing:
            # A stream was open but no motion remains: publish the current
            # target once and go quiet.
            self.__publish_intent()
            self.__publishing = False

    def __publish_intent(self):
        """Publish the desired joint pose for master arbitration."""
        commanded = self.__arm.intent_angles()
        if commanded is None:
            return
        targets = [
            wrap2pi(float(self.__measured[index])
                    if self.__locked[index] else float(angle))
            for index, angle in enumerate(commanded)
        ]
        self.__pose_publisher.publish(ArmJointsPose(
            **dict(zip(ARM_JOINT_NAMES, targets)),
            source=ARM_POSE_SOURCE_ROUTE_PLANNER,
            max_joint_speed=float(self.__max_joint_speed),
        ))

    def __publish_measured_pose(self):
        """Publish measured FK for basestation telemetry."""
        if self.__pose_divider % POSE_PUBLISH_DIVIDER:
            return
        if not self.__feedback_ready():
            return
        pose = self.__arm.measured_pose()
        if pose is None:
            return
        (x, y, z), (roll, pitch, yaw) = pose
        self.__measured_pose_publisher.publish(Pose(
            x=x * METERS_PER_INCH,
            y=y * METERS_PER_INCH,
            z=z * METERS_PER_INCH,
            roll=roll,
            pitch=pitch,
            yaw=yaw,
        ))

    def __report_failure(self):
        """Log a new controller failure and publish a stall error event."""
        failure = self.__arm.take_failure()
        if failure is not None and failure != self.__last_failure:
            self.__last_failure = failure
            self.get_logger().warning(f"Route planner: {failure}")
        if self.__arm.take_stall_event():
            self.__publish_error(failure or TELEOP_STALL_MESSAGE)

    def __publish_error(self, reason):
        """Publish one numeric arm error and its human-readable reason."""
        self.__error_seq = (self.__error_seq + 1) & 0xFF
        payload = (self.__error_seq << 16) | (ARM_ERROR_REJECTED << 8)
        # Reason first: the basestation refreshes its banner when the
        # sequence changes, so the matching text must already be there.
        self.__error_reason_publisher.publish(String(data=reason))
        self.__error_publisher.publish(UInt32(data=payload))

    def run(self):
        """Spin the node until shutdown."""
        self.get_logger().info("Arm route planner started")
        rclpy.spin(self)
        self.get_logger().info("Arm route planner stopped")


def main():
    """Run the arm route planner node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    planner = None
    try:
        planner = ArmRoutePlanner()
        planner.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if planner is not None:
            try:
                planner.destroy_node()
            except Exception:
                pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
