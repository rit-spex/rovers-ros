"""Compact motion controller for the arm action driver.

Homing, flip, and zenith all reduce to the same operation: pick a final pose,
pick which joints are allowed to move, advance a per-joint setpoint toward
that pose, hold every other joint at the write path's current reference, and
stop on arrival, release, or timeout.

There are three poses:

* ``target`` is the full action pose used for arrival checks.
* ``command`` is the masked final pose (the goal the setpoint is advancing
  toward).  Joints outside ``mask`` keep the write path's hold reference.
  A single-joint command is the exception: every other joint is held at its
  measured angle so shift-number homing never drags the rest of the arm.
* ``output`` is the setpoint actually published this cycle.  It advances
  toward ``command`` at the per-joint motor speed cap, so the action driver
  itself owns the motion.  Releasing or stopping the action simply stops
  advancing ``output``; the hold pose is the last setpoint, so the arm stops
  where it is even when the safety limits node has its ramp disabled.
* ``goal`` is the masked command remembered across a pause/resume.

The safety limits node still applies locks, limits, and (when enabled) its
own write-path ramp.  This controller never writes hardware targets and never
decides the limit mode.
"""

import math
import time

from helpers.angles import wrap2pi
from helpers.arm_constants import (
    ACTION_ACTIVE_IDLE,
    ACTION_MOVE_SPEED_RAD_S,
    ARM_JOINT_NAMES,
    ARM_MOTOR_MAX_ANG_VEL,
    DT,
    SAFETY_MAX_DECEL_RAD_S2,
)
from helpers.ramp import synchronized_speeds
from helpers.regions import is_side_octant

_BAD_INDEX = -1

# A joint this close to its target bypasses the synchronized ramp and snaps
# directly to it.  It is a travel threshold, not a speed: a nearly-centered
# base should finish quickly instead of forcing the whole move to crawl.
SNAP_TOL_RAD = math.radians(10.0)


class MoveState:
    """State of one waypoint move."""

    def __init__(self):
        """Create an idle move state."""
        self.reset()

    def reset(self):
        """Clear every field for the next move."""
        self.target = None
        self.command = None
        self.output = None
        self.speeds = None
        self.mask = None
        self.goal = None
        self.single_index = None
        self.plan_pending = False
        self.command_at = 0.0
        self.pausing = False
        self.exiting = False
        self.exit_target = None


class MoveController:
    """Drive homing, flip, and zenith from one masked target."""

    def __init__(self, host):
        """Bind the controller to its action-driver host."""
        self.host = host
        self.state = MoveState()
        self.completed_hold = None

    # ------------------------------------------------------------------
    # Masking
    # ------------------------------------------------------------------

    def unlocked_mask(self):
        """Return the joints the operator locks leave free."""
        return [not locked for locked in self.host.locked]

    def current_mask(self):
        """Return the joints this move may still drive."""
        mask = self.unlocked_mask()
        index = self.state.single_index
        if index is None:
            return mask
        return [position == index and mask[index]
                for position in range(len(mask))]

    def single_joint_index(self, config, command):
        """Parse a single-joint command index, or return None/_BAD_INDEX."""
        if config.single_joint_prefix is None or not command \
                or not command.startswith(config.single_joint_prefix):
            return None
        try:
            index = int(command.partition(":")[2])
        except ValueError:
            return _BAD_INDEX
        if not 0 <= index < len(ARM_JOINT_NAMES):
            return _BAD_INDEX
        return index

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def begin(self, config, command=None, adopted=False):
        """Start one move and defer planning until the master admits it."""
        host = self.host
        index = self.single_joint_index(config, command)
        if index == _BAD_INDEX:
            host.reject(f"Unknown action command '{command}'")
            return

        # Multi-joint actions hold unselected joints at the write-path
        # reference so feedback lag cannot drag them.  A single-joint command
        # is different: every other joint must stay exactly where it is
        # measured now, even if the driver's last action setpoint is stale.
        hold = host.hold_reference()
        mask = self.unlocked_mask()
        if index is not None:
            if not mask[index]:
                host.reject(
                    f"{config.name} blocked: joint "
                    f"{ARM_JOINT_NAMES[index]} ({index}) is locked")
                return
            hold = [float(angle) for angle in host.measured]
            mask = [position == index for position in range(len(mask))]

        resumed = False
        if (not adopted and config.resume_on_repeat
                and self.state.goal is not None):
            # Reuse the full target saved when the move was paused.  Using
            # only the masked goal would lose the target of a joint that was
            # locked at pause time.
            target = list(self.state.target) \
                if self.state.target is not None else list(self.state.goal)
            resumed = True
        else:
            if (config.octant_requires_planar and not host.planar
                    and not is_side_octant(host.measured)):
                host.reject(
                    f"{config.name} blocked: front/back octant requires "
                    "planar")
                return
            target, reason = config.target_or_reason(host)
            if target is None:
                host.reject(reason)
                return
            target = [wrap2pi(angle) for angle in target]

        command_pose = [
            target[i] if mask[i] else hold[i]
            for i in range(len(target))
        ]
        if not resumed:
            self.state.goal = (
                list(command_pose) if config.resume_on_repeat else None)
        self.state.target = list(target)
        self.state.command = command_pose
        # The published setpoint starts at the write-path reference and is
        # advanced only after the master admits the action.  Planning is
        # deferred so a small-offset snap cannot be emitted under the old
        # operator limit mode.
        self.state.output = list(hold)
        self.state.speeds = None
        self.state.mask = list(mask)
        self.state.single_index = index
        self.state.plan_pending = True
        self.state.command_at = time.monotonic()
        self.state.pausing = False
        self.state.exiting = False
        self.state.exit_target = None
        if config.remember_entry_side:
            config.entry_side = host.flipped

        host.active = config.active_value
        host.publish_active()
        if adopted:
            host.get_logger().info(
                f"{config.name} inferred from startup pose")
        elif resumed:
            host.get_logger().info(f"{config.name} resumed")
        elif index is not None:
            host.get_logger().info(
                f"{config.name} joint {ARM_JOINT_NAMES[index]} ({index})")
        else:
            host.get_logger().info(f"{config.name} started")

    def ensure_plan(self, config):
        """Clamp and plan the move once the master has admitted it."""
        if not self.state.plan_pending:
            return
        limits = self.host.action_limits(config)
        target = [
            max(low, min(high, float(angle)))
            for angle, (low, high) in zip(self.state.target, limits)
        ]
        if any(abs(a - b) > 1e-9
               for a, b in zip(target, self.state.target)):
            self.host.get_logger().warning(
                f"{config.name} target clamped to the active limits")
        mask = self.current_mask()
        hold = list(self.state.output)
        command_pose = [
            target[i] if mask[i] else hold[i]
            for i in range(len(target))
        ]
        self.state.target = target
        self.state.command = command_pose
        self.state.mask = list(mask)
        self.state.output, self.state.speeds = self._plan_motion(
            hold, command_pose, mask, self.host.measured)
        self.state.plan_pending = False

    def step(self, config):
        """Publish one command or finish/pause the move."""
        host = self.host
        self.ensure_plan(config)
        if config.hold_key and config.hold_timeout_sec:
            if time.monotonic() - self.state.command_at \
                    > config.hold_timeout_sec:
                self.stop(config)
                return

        if self.state.pausing:
            self.pause(config)
            return

        if self.state.exiting:
            target = self.state.exit_target
            if target is None:
                self.end_move()
                return
            mask = self.current_mask()
            output = self.advance_output(target, mask)
            host.publish_pose(output, ACTION_MOVE_SPEED_RAD_S)
            tolerance = (
                config.exit_arrive_tol
                if config.exit_arrive_tol is not None
                else config.waypoint_tol)
            if self.arrived(target, tolerance, mask):
                self.finish(config)
            return

        if self.state.command is None or self.state.target is None:
            self.end_move()
            return
        mask = self.current_mask()
        # A joint released mid-move joins at its intended target, not at the
        # hold pose it had while it was locked when the move was planned.
        for index in range(len(mask)):
            if mask[index] and not self.state.mask[index]:
                self.state.command[index] = self.state.target[index]
        self.state.mask = list(mask)
        output = self.advance_output(self.state.command, mask)
        host.publish_pose(output, ACTION_MOVE_SPEED_RAD_S)
        if config.hold_mode:
            return
        tolerance = (
            config.arrive_tol
            if config.arrive_tol is not None
            else config.waypoint_tol)
        if self.arrived(self.state.target, tolerance, mask):
            self.finish(config)

    def _plan_motion(self, output, goal, mask, measured):
        """Plan per-joint speeds, bypassing synchronization under 10 degrees.

        Args:
            output: Current published setpoint per joint.
            goal: Masked final pose the setpoint is advancing toward.
            mask: Joints free to move this move.
            measured: Measured pose used to detect a small start offset.

        Returns:
            ``(output, speeds)``.  A free joint whose measured start is less
            than ``SNAP_TOL_RAD`` from its target is excluded from the shared
            synchronization period and gets its own capped speed.  It is not
            moved to the target in one cycle.  The remaining moving joints
            get speeds scaled so they arrive together.  Targets are never
            altered by the scaling.
        """
        output = list(output)
        travels = [0.0] * len(output)
        snap = [False] * len(output)
        caps = [
            min(ACTION_MOVE_SPEED_RAD_S,
                float(ARM_MOTOR_MAX_ANG_VEL[index]))
            if mask[index] else 0.0
            for index in range(len(output))
        ]
        for index in range(len(output)):
            if not mask[index]:
                continue
            start_delta = abs(wrap2pi(goal[index] - measured[index]))
            output_delta = abs(wrap2pi(goal[index] - output[index]))
            if start_delta < SNAP_TOL_RAD:
                snap[index] = True
                continue
            # The planned period must cover the real start-to-target travel
            # even when the last command reference differs from measured.
            travels[index] = max(start_delta, output_delta)

        speeds = synchronized_speeds(travels, caps)
        for index in range(len(output)):
            if snap[index]:
                speeds[index] = caps[index]
        return output, speeds

    def advance_output(self, goal, mask):
        """Advance the published setpoint one cycle toward ``goal``.

        Each selected joint moves at its planned synchronized speed;
        unselected or locked joints keep their current setpoint.  The step
        never overshoots ``goal`` and never reverses.
        """
        output = list(self.state.output)
        speeds = self.state.speeds or [0.0] * len(output)
        for index in range(len(output)):
            if not mask[index]:
                continue
            speed = float(speeds[index])
            delta = wrap2pi(goal[index] - output[index])
            if speed <= 0.0:
                # A joint that was locked when the move was planned has no
                # synchronized speed.  If it is released mid-move, let it
                # join at its own capped speed instead of never moving.
                if abs(delta) <= 1e-9:
                    continue
                speed = min(
                    ACTION_MOVE_SPEED_RAD_S,
                    float(ARM_MOTOR_MAX_ANG_VEL[index]))
            # Land with the same constant deceleration used by the planner,
            # safety write path, and drives instead of snapping at the end.
            decel = float(SAFETY_MAX_DECEL_RAD_S2[
                min(index, len(SAFETY_MAX_DECEL_RAD_S2) - 1)])
            stopping_speed = math.sqrt(2.0 * decel * abs(delta))
            step = min(speed, stopping_speed) * DT
            if abs(delta) <= step:
                output[index] = goal[index]
            else:
                output[index] = wrap2pi(
                    output[index] + math.copysign(step, delta))
        self.state.output = output
        return output

    # ------------------------------------------------------------------
    # Release, pause, resume
    # ------------------------------------------------------------------

    def repeat(self, config, command=None):
        """Handle a trigger while this action is already active."""
        if config.toggle_on_repeat:
            self.begin_exit(config)
        elif config.restart_on_repeat:
            self.refresh(config, command)

    def release(self, config):
        """Apply a key-up event."""
        if self.completed_hold == config.active_value:
            self.completed_hold = None
        if self.host.active != config.active_value:
            return
        if config.stop_on_release:
            self.stop(config)
        elif config.pause_on_release and not self.state.pausing \
                and not self.state.exiting:
            self.state.pausing = True

    def refresh(self, config, command=None):
        """Handle a held-key repeat without restarting the move.

        A repeat of the same command only refreshes the hold timer.  In
        particular a lock or unlock between repeats must not re-plan the
        move: the planned per-joint speeds stay fixed, so stopping one
        joint can never rescale another.  Locked joints are skipped by
        ``advance_output`` through the live mask, not by re-planning.
        """
        if not self.state.pausing and not self.state.exiting \
                and self.state.target is not None:
            index = self.single_joint_index(config, command)
            if index == self.state.single_index:
                self.state.mask = self.current_mask()
                self.state.command_at = time.monotonic()
                return
        self.host.begin_action(config, command)

    def begin_exit(self, config):
        """Start the toggle-exit move for a holding action."""
        if self.state.exiting:
            return
        target = config.exit_target(self.host)
        if target is None:
            return
        self.state.exiting = True
        self.state.pausing = False
        self.state.exit_target = target
        # The exit is a new move from the current setpoint, so it needs its
        # own synchronized plan rather than the entry move's speeds.
        self.state.output, self.state.speeds = self._plan_motion(
            self.state.output, target, self.current_mask(),
            self.host.measured)
        self.host.get_logger().info(f"{config.name} exit started")

    def pause(self, config):
        """Stop in place while keeping the remembered goal."""
        self.end_move(keep_goal=self.state.goal is not None)
        self.host.get_logger().info(f"{config.name} paused")

    def stop(self, config):
        """Stop and hand target ownership back to the master."""
        self.end_move()
        self.host.get_logger().info(f"{config.name} released; stopped")

    def finish(self, config):
        """Finish the move and hand target ownership back."""
        if config.pause_on_release:
            self.completed_hold = config.active_value
        self.end_move()
        self.host.get_logger().info(f"{config.name} complete")

    def end_move(self, keep_goal=False):
        """Publish the hold pose and return ownership to the master."""
        host = self.host
        # Hold the exact setpoint the action last published.  This is what
        # makes a release stop the action immediately: the driver stops
        # advancing its own motion, independent of the safety ramp.
        host.publish_hold(self.state.output)
        if keep_goal:
            self.state.pausing = False
        else:
            self.state.reset()
        host.active = ACTION_ACTIVE_IDLE
        host.publish_active()

    # ------------------------------------------------------------------
    # Arrival
    # ------------------------------------------------------------------

    def arrived(self, target, tolerance, mask):
        """Return True when output and measured are both at the target."""
        output = self.state.output
        return all(
            not mask[index]
            or (abs(wrap2pi(target[index] - output[index])) <= tolerance
                and abs(wrap2pi(target[index] - self.host.measured[index]))
                <= tolerance)
            for index in range(len(target)))
