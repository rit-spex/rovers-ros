"""Pure resting collapse/restore state machine.

This module has no ROS imports and no action-driver dependencies.  It is
driven by ``RestingEngine`` with measured angles, a control period, feedback
freshness, and the enable level.  Each ``update`` returns a joint target, a
per-cycle step cap, and transition events.

Phases:

    IDLE -> CROUCH -> PUSH_SHOULDER -> BACKOFF_SHOULDER
         -> PUSH_ELBOW -> BACKOFF_ELBOW -> COLLAPSED (torque off)
    COLLAPSED / HOLD --R--> TORQUE_ON -> MOVE_OUT -> DONE
"""

import math

from helpers.angles import wrap2pi
from helpers.arm_constants import (
    ARM_JOINT_NAMES,
    DT,
    ELBOW,
    RESTING_BACKOFF_ANGLE,
    RESTING_CROUCH_TARGET,
    RESTING_ELBOW_PUSH,
    RESTING_LIMITS,
    RESTING_MOVE_ANG_VEL,
    RESTING_MOVE_TIMEOUT_SEC,
    RESTING_PUSH_ARRIVE_TOL,
    RESTING_PUSH_RATE,
    RESTING_PUSH_TIMEOUT_SEC,
    RESTING_FEEDBACK_TIMEOUT_SEC,
    RESTING_SHOULDER_PUSH,
    RESTING_STALL_MOVE_EPS,
    RESTING_STALL_WINDOW_SEC,
    RESTING_START_GRACE_SEC,
    SAFETY_MAX_DECEL_RAD_S2,
    SHOULDER,
    WAYPOINT_TOL,
)
from helpers.regions import is_resting_pose


def inferred_resting_entry(adopted, angles, torque_enabled):
    """Return True when a resting command should adopt an existing pose."""
    if adopted:
        return True
    return not torque_enabled and is_resting_pose(angles)


def _ramped_step(target, angle, rate, decel, dt):
    """Step ``angle`` toward ``target`` with a constant-deceleration landing."""
    diff = wrap2pi(target - angle)
    if abs(diff) <= 1e-12:
        return float(target)
    speed = max(0.0, float(rate))
    if decel > 0.0:
        speed = min(speed, math.sqrt(2.0 * decel * abs(diff)))
    step = speed * dt
    if abs(diff) <= step:
        return float(target)
    return angle + math.copysign(step, diff)


def _joint_decel(index):
    """Return the shared braking ceiling for a joint index."""
    return float(SAFETY_MAX_DECEL_RAD_S2[
        min(index, len(SAFETY_MAX_DECEL_RAD_S2) - 1)])


def joint_label(index):
    """Return a human-readable motor name and joint index."""
    if 0 <= int(index) < len(ARM_JOINT_NAMES):
        return f"{ARM_JOINT_NAMES[int(index)]} (joint {int(index)})"
    return f"unknown joint {index}"


def format_deg(radians):
    """Format an angle in degrees with two decimal places."""
    return f"{math.degrees(float(radians)):.2f} deg"


class RestingController:
    """State machine and slow-step generator for the RESTING operation."""

    name = "Resting"

    PHASE_IDLE = "IDLE"
    PHASE_CROUCH = "CROUCH"
    PHASE_PUSH_SHOULDER = "PUSH_SHOULDER"
    PHASE_BACKOFF_SHOULDER = "BACKOFF_SHOULDER"
    PHASE_PUSH_ELBOW = "PUSH_ELBOW"
    PHASE_BACKOFF_ELBOW = "BACKOFF_ELBOW"
    PHASE_COLLAPSED = "COLLAPSED"
    PHASE_HOLD = "HOLD"
    PHASE_TORQUE_ON = "TORQUE_ON"
    PHASE_MOVE_OUT = "MOVE_OUT"
    PHASE_DONE = "DONE"

    _MOVE_PHASES = (
        PHASE_CROUCH, PHASE_PUSH_SHOULDER, PHASE_BACKOFF_SHOULDER,
        PHASE_PUSH_ELBOW, PHASE_BACKOFF_ELBOW, PHASE_MOVE_OUT,
    )
    _PUSH_PHASES = (PHASE_PUSH_SHOULDER, PHASE_PUSH_ELBOW)

    def __init__(self, crouch=RESTING_CROUCH_TARGET, limits=RESTING_LIMITS,
                 move_speed=RESTING_MOVE_ANG_VEL,
                 push_speed=RESTING_PUSH_RATE):
        """Create the controller with the crouch pose, limits, and speeds."""
        self.crouch = [float(angle) for angle in crouch]
        self.limits = [tuple(pair) for pair in limits]
        self.move_speed = float(move_speed)
        self.push_speed = float(push_speed)
        self.phase = self.PHASE_IDLE
        self.error = None

        self._push_joint = None
        self._push_target = 0.0
        self._push_start_angle = 0.0
        self._push_elapsed = 0.0
        self._window = []
        self._backoff_target = None

        self._path = None
        self._path_idx = 0
        self._path_max_steps = None

        self._torque_on_emitted = False
        self._phase_elapsed = 0.0
        self._reference = None

    @property
    def active(self):
        """Return True while the resting operation owns the arm."""
        return self.phase not in (self.PHASE_IDLE, self.PHASE_DONE)

    @property
    def collapsed(self):
        """Return True while torque has been removed."""
        return self.phase == self.PHASE_COLLAPSED

    @property
    def holding(self):
        """Return True after an abort with torque still on."""
        return self.phase == self.PHASE_HOLD

    def _reset(self):
        """Clear every push, path, and reference field for a new sequence."""
        self.error = None
        self._push_joint = None
        self._push_target = 0.0
        self._push_start_angle = 0.0
        self._push_elapsed = 0.0
        self._window = []
        self._backoff_target = None
        self._path = None
        self._path_idx = 0
        self._path_max_steps = None
        self._torque_on_emitted = False
        self._phase_elapsed = 0.0
        self._reference = None

    def begin_collapse(self):
        """Start the collapse sequence.  Return False if already active."""
        if self.active:
            return False
        self._reset()
        self.phase = self.PHASE_CROUCH
        return True

    def request_restore(self):
        """Begin restore from COLLAPSED or HOLD.  Return False otherwise."""
        if self.phase not in (self.PHASE_COLLAPSED, self.PHASE_HOLD):
            return False
        self._reset()
        self.phase = self.PHASE_TORQUE_ON
        return True

    def abort(self, message):
        """Abort an active sequence: hold the pose, torque stays on."""
        self.error = message
        self.phase = self.PHASE_HOLD

    def stop(self):
        """Stop and clear the sequence so a new one can start later."""
        self.phase = self.PHASE_IDLE
        self._reset()

    def torque_confirmed(self):
        """Move TORQUE_ON to MOVE_OUT once the hardware restored torque."""
        if self.phase != self.PHASE_TORQUE_ON:
            return False
        self.phase = self.PHASE_MOVE_OUT
        self._phase_elapsed = 0.0
        return True

    def set_path(self, waypoints, max_steps):
        """Give the controller a planned joint path to follow."""
        self._path = [list(point) for point in waypoints]
        self._path_idx = 0
        self._path_max_steps = list(max_steps)

    def update(self, angles, dt=DT, feedback_fresh=True, enabled=True):
        """Advance one control cycle.

        Returns ``(target, max_step, events)`` for the driver.
        """
        if not self.active:
            return None, None, []
        events = []
        self._phase_elapsed += dt

        if self._reference is None:
            self._reference = [float(angle) for angle in angles]

        if self.phase in (self.PHASE_COLLAPSED, self.PHASE_HOLD):
            return None, None, events

        if self.phase == self.PHASE_TORQUE_ON:
            if not self._torque_on_emitted:
                self._torque_on_emitted = True
                events.append("torque_on")
            return None, None, events

        if not enabled:
            self.abort(
                f"Resting aborted: arm disabled during phase {self.phase}")
            return None, None, ["abort:" + self.error]

        if self.phase in (self.PHASE_CROUCH, self.PHASE_MOVE_OUT):
            if not self._all_fresh(feedback_fresh, 3):
                self.abort(
                    f"Resting aborted: position feedback lost during "
                    f"{self.phase} (required: base, shoulder, elbow; "
                    f"timeout={RESTING_FEEDBACK_TIMEOUT_SEC:.2f} s)")
                return None, None, ["abort:" + self.error]

        if self.phase in self._PUSH_PHASES or self.phase in (
                self.PHASE_BACKOFF_SHOULDER, self.PHASE_BACKOFF_ELBOW):
            if self._push_joint is not None and not self._is_fresh(
                    feedback_fresh, self._push_joint):
                self.abort(
                    f"Resting aborted: position feedback lost during "
                    f"{self.phase} for {joint_label(self._push_joint)} "
                    f"(timeout={RESTING_FEEDBACK_TIMEOUT_SEC:.2f} s)")
                return None, None, ["abort:" + self.error]

        if self.phase in (self.PHASE_CROUCH, self.PHASE_MOVE_OUT):
            target, max_step, phase_events = self._step_waypoint_move(
                angles, dt, self.crouch)
            events.extend(phase_events)
            return target, max_step, events

        if self.phase in self._PUSH_PHASES:
            target, max_step, phase_events = self._step_push(angles, dt)
            events.extend(phase_events)
            return target, max_step, events

        if self.phase in (self.PHASE_BACKOFF_SHOULDER,
                          self.PHASE_BACKOFF_ELBOW):
            target, max_step, phase_events = self._step_backoff(angles, dt)
            events.extend(phase_events)
            return target, max_step, events

        return None, None, events

    def _is_fresh(self, feedback_fresh, joint):
        """Return True when ``joint`` has a fresh sample."""
        if isinstance(feedback_fresh, (list, tuple)):
            return bool(feedback_fresh[joint])
        return bool(feedback_fresh)

    def _all_fresh(self, feedback_fresh, count=None):
        """Return True when the first ``count`` joints are fresh."""
        if isinstance(feedback_fresh, (list, tuple)):
            values = (feedback_fresh if count is None
                      else feedback_fresh[:count])
            return all(bool(value) for value in values)
        return bool(feedback_fresh)

    def _start_push(self, joint, push_target, angles):
        """Begin a push of one joint from its measured start angle."""
        if self._reference is None:
            self._reference = [float(angle) for angle in angles]
        self._push_joint = joint
        self._push_target = push_target
        self._push_start_angle = float(angles[joint])
        self._push_elapsed = 0.0
        self._window = []
        self._phase_elapsed = 0.0

    def _slow_target(self, joint, target, rate, dt):
        """Step one reference joint toward ``target`` at ``rate``."""
        lo, hi = self.limits[joint]
        clamped = max(lo, min(hi, float(target)))
        self._reference[joint] = max(lo, min(hi, _ramped_step(
            clamped, self._reference[joint], rate,
            _joint_decel(joint), dt)))
        return list(self._reference)

    def _step_push(self, angles, dt):
        """Step the pushed joint and run the stall/abort windowing."""
        joint = self._push_joint
        measured = float(angles[joint])
        self._push_elapsed += dt
        self._window.append((self._push_elapsed, measured))
        keep = RESTING_STALL_WINDOW_SEC + dt
        while (self._window
               and self._push_elapsed - self._window[0][0] > keep):
            self._window.pop(0)

        lo, hi = self.limits[joint]
        direction = (
            1.0 if self._push_target >= self._push_start_angle else -1.0)

        if self._push_elapsed >= RESTING_START_GRACE_SEC:
            progress = abs(measured - self._push_start_angle)
            signed_progress = (
                measured - self._push_start_angle) * direction
            if progress < RESTING_STALL_MOVE_EPS:
                self.abort(
                    f"Resting aborted [{joint_label(joint)}]: no motion "
                    f"during start grace ({RESTING_START_GRACE_SEC:.2f} s); "
                    f"start={format_deg(self._push_start_angle)}, "
                    f"measured={format_deg(measured)}, "
                    f"moved={format_deg(progress)} < "
                    f"{format_deg(RESTING_STALL_MOVE_EPS)}, "
                    f"target={format_deg(self._push_target)} "
                    "(motor disabled or feedback dead?)")
                return None, None, ["abort:" + self.error]
            if signed_progress < -RESTING_STALL_MOVE_EPS:
                self.abort(
                    f"Resting aborted [{joint_label(joint)}]: moved wrong "
                    f"direction during start grace; "
                    f"start={format_deg(self._push_start_angle)}, "
                    f"measured={format_deg(measured)}, "
                    f"progress={format_deg(signed_progress)}, "
                    f"target={format_deg(self._push_target)} "
                    f"(expected direction {int(direction):+d})")
                return None, None, ["abort:" + self.error]

            if self._push_elapsed >= RESTING_PUSH_TIMEOUT_SEC:
                self.abort(
                    f"Resting aborted [{joint_label(joint)}]: push timeout "
                    f"after {self._push_elapsed:.2f} s "
                    f"(limit {RESTING_PUSH_TIMEOUT_SEC:.2f} s); "
                    f"start={format_deg(self._push_start_angle)}, "
                    f"measured={format_deg(measured)}, "
                    f"target={format_deg(self._push_target)}")
                return None, None, ["abort:" + self.error]

            reached_target = (
                (measured - self._push_target) * direction
                >= -RESTING_PUSH_ARRIVE_TOL)
            if reached_target:
                self.abort(
                    f"Resting aborted [{joint_label(joint)}]: reached push "
                    f"target without stalling (stop missing); "
                    f"start={format_deg(self._push_start_angle)}, "
                    f"measured={format_deg(measured)}, "
                    f"target={format_deg(self._push_target)}, "
                    f"tolerance={format_deg(RESTING_PUSH_ARRIVE_TOL)}")
                return None, None, ["abort:" + self.error]

            at_low = measured <= lo + RESTING_PUSH_ARRIVE_TOL
            at_high = measured >= hi - RESTING_PUSH_ARRIVE_TOL
            if at_low or at_high:
                self.abort(
                    f"Resting aborted [{joint_label(joint)}]: reached "
                    f"resting limit without stalling; "
                    f"measured={format_deg(measured)}, "
                    f"limits=[{format_deg(lo)}, {format_deg(hi)}], "
                    f"push_target={format_deg(self._push_target)}, "
                    f"tolerance={format_deg(RESTING_PUSH_ARRIVE_TOL)}")
                return None, None, ["abort:" + self.error]

            if (len(self._window) >= 2
                    and self._push_elapsed - self._window[0][0]
                    >= RESTING_STALL_WINDOW_SEC - 1e-9):
                moved = abs(self._window[-1][1] - self._window[0][1])
                if moved < RESTING_STALL_MOVE_EPS:
                    self._backoff_target = measured + (
                        RESTING_BACKOFF_ANGLE if joint == SHOULDER
                        else -RESTING_BACKOFF_ANGLE)
                    self.phase = (
                        self.PHASE_BACKOFF_SHOULDER if joint == SHOULDER
                        else self.PHASE_BACKOFF_ELBOW)
                    self._phase_elapsed = 0.0
                    return None, None, []

        target = self._slow_target(
            joint, self._push_target, self.push_speed, dt)
        return target, self.push_speed * dt, []

    def _step_backoff(self, angles, dt):
        """Step to the backoff angle and hand over to the next phase."""
        joint = self._push_joint
        target = self._backoff_target
        if self._phase_elapsed >= RESTING_PUSH_TIMEOUT_SEC:
            self.abort(
                f"Resting aborted [{joint_label(joint)}]: backoff timeout "
                f"after {self._phase_elapsed:.2f} s "
                f"(limit {RESTING_PUSH_TIMEOUT_SEC:.2f} s); "
                f"measured={format_deg(angles[joint])}, "
                f"backoff_target={format_deg(target)}")
            return None, None, ["abort:" + self.error]

        result = self._slow_target(joint, target, self.push_speed, dt)
        if abs(wrap2pi(target - float(angles[joint]))) \
                <= RESTING_PUSH_ARRIVE_TOL:
            if joint == SHOULDER:
                self._start_push(ELBOW, RESTING_ELBOW_PUSH, angles)
                self.phase = self.PHASE_PUSH_ELBOW
            else:
                self.phase = self.PHASE_COLLAPSED
                return None, None, ["torque_off"]
        return result, self.push_speed * dt, []

    def _step_waypoint_move(self, angles, dt, goal):
        """Step the internal reference toward the crouch/restore goal."""
        tol = WAYPOINT_TOL
        if self._phase_elapsed >= RESTING_MOVE_TIMEOUT_SEC:
            self.abort(
                f"Resting aborted: move timeout during {self.phase} after "
                f"{self._phase_elapsed:.2f} s "
                f"(limit {RESTING_MOVE_TIMEOUT_SEC:.2f} s)")
            return None, None, ["abort:" + self.error]

        target = list(goal)
        if self._path is not None:
            target = list(self._path[self._path_idx])

        if self._reference is None:
            self._reference = [float(angle) for angle in angles]
        max_step = self.move_speed * dt
        for index in range(len(self._reference)):
            low, high = self.limits[index]
            clamped = max(low, min(high, target[index]))
            self._reference[index] = max(low, min(high, _ramped_step(
                clamped, self._reference[index], self.move_speed,
                _joint_decel(index), dt)))
        self._reference = [
            max(low, min(high, value))
            for value, (low, high) in zip(self._reference, self.limits)
        ]

        if all(abs(wrap2pi(target_angle - reference)) <= tol
               for target_angle, reference
               in zip(target, self._reference)):
            if self._path is not None:
                self._path_idx += 1
                if self._path_idx >= len(self._path):
                    self._path = None
                    self._path_max_steps = None
            else:
                if self.phase == self.PHASE_CROUCH:
                    self._start_push(
                        SHOULDER, RESTING_SHOULDER_PUSH, self._reference)
                    self.phase = self.PHASE_PUSH_SHOULDER
                else:
                    # The restore ends at the crouch pose.  It does not run
                    # the homing move; the operator can home from here.
                    self.phase = self.PHASE_DONE
        return list(self._reference), max_step, []
