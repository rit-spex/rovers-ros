"""Per-joint acceleration-limited write-path follower.

The safety limits node owns the final command reference.  Its reference is
integrated from its own previous position and velocity at a bounded
acceleration and velocity, instead of being rebuilt from measured feedback
every cycle.  Encoder noise and feedback latency therefore do not appear in
the published setpoint.

The limiter is strictly per-joint.  One joint's lock, limit, target, or ramp
never changes another joint's command.  Measured feedback is used only to
seed the reference on the first cycle after construction or reset, never to
pull a moving command backward.

The velocity target is derived from the remaining travel and the stopping
distance ``v**2 / (2*a)``.  A gentle incoming profile therefore passes
through at its own speed; only a step or a profile steeper than the ceiling
is clamped.  The follower lands exactly on a target instead of overshooting
it.

The velocity ceiling also eases over the last few degrees before a position
limit, so a fast joint does not arrive at the stop at full speed.  The easing
is direction-aware: retreating from the limit keeps the full cap.
"""

import math

from helpers.angles import wrap2pi
from helpers.arm_constants import (
    JOINT_LIMIT_SPEED_MARGIN_DEG,
    JOINT_LIMIT_SPEED_MIN_SCALE,
    WRITE_PATH_STARTUP_TOL_DEG,
)

_EPS = 1e-9


def _clamp(value, low, high):
    """Clamp ``value`` to the finite or infinite interval ``[low, high]``."""
    return max(low, min(high, float(value)))


def limit_speed_scale(position, goal, low, high):
    """Return the velocity scale for a joint approaching a position limit.

    The cap stays at full speed outside the margin band.  Inside the band it
    ramps linearly from ``1.0`` at the band edge to
    ``JOINT_LIMIT_SPEED_MIN_SCALE`` at the limit.  Retreating from a limit
    uses the opposite limit's distance, so it is not slowed down.
    """
    if goal > position:
        distance = float(high) - float(position)
    elif goal < position:
        distance = float(position) - float(low)
    else:
        return 1.0

    margin = math.radians(JOINT_LIMIT_SPEED_MARGIN_DEG)
    if margin <= 0.0 or distance >= margin:
        return 1.0
    if distance <= 0.0:
        return JOINT_LIMIT_SPEED_MIN_SCALE
    fraction = distance / margin
    return (JOINT_LIMIT_SPEED_MIN_SCALE
            + (1.0 - JOINT_LIMIT_SPEED_MIN_SCALE) * fraction)


class SlewLimiter:
    """Acceleration-limited position follower for the safety write path."""

    def __init__(self, max_vel, max_accel, max_decel=None):
        """Create a limiter with per-joint velocity and acceleration caps.

        ``max_decel`` is an optional separate braking ceiling so a joint can
        accelerate smoothly and still stop promptly when the operator
        releases the controller.  It defaults to ``max_accel``.
        """
        self.max_vel = [float(value) for value in max_vel]
        self.max_accel = [float(value) for value in max_accel]
        self.max_decel = (
            list(self.max_accel) if max_decel is None
            else [float(value) for value in max_decel])
        self.count = len(self.max_vel)
        self.position = None
        # Per-joint command velocity [rad/s].
        self.velocity = [0.0] * self.count
        # Previous target, used to follow the producer's velocity profile
        # instead of catching up and re-timing the pose stream.
        self.last_target = None

    @property
    def command(self):
        """Return the current command position, or None before seeding."""
        return None if self.position is None else list(self.position)

    @command.setter
    def command(self, values):
        """Replace the command reference and stop any in-flight motion.

        A mode handover may clamp the reference into a new envelope.  Zeroing
        the velocity keeps a clamped reference from continuing a stale ramp
        into the new mode.
        """
        if values is None:
            self.position = None
            self.velocity = [0.0] * self.count
            self.last_target = None
            return
        self.position = [float(value) for value in values]
        self.velocity = [0.0] * self.count
        self.last_target = None

    def reset(self):
        """Drop the command reference; the next step seeds from measured."""
        self.position = None
        self.velocity = [0.0] * self.count
        self.last_target = None

    def step(self, target, measured, limits, locked, holds, caps, dt):
        """Advance one control cycle.

        Args:
            target: Desired joint angles [rad].
            measured: Measured joint angles [rad], used only to seed a cold
                reference.
            limits: Per-joint ``(low, high)`` position bounds [rad].
            locked: Per-joint lock flags.  ``True`` forces ``holds[i]``.
            holds: Captured lock angles, or ``None`` when no finite hold is
                available.
            caps: Per-joint velocity caps [rad/s], already capped by the
                producer's requested speed and the motor limit.
            dt: Actual cycle time [s].

        Returns:
            list[float] | None: Command angles, or ``None`` when the command
            cannot be established safely.
        """
        dt = max(0.0, float(dt))
        if dt <= 0.0:
            return self.command

        if self.position is None:
            if len(measured) != self.count or any(
                    not math.isfinite(float(angle)) for angle in measured):
                return None
            self.position = [wrap2pi(float(angle)) for angle in measured]
            self.velocity = [0.0] * self.count
            # A cold seed can be noisy.  Adopt a target that is already very
            # close to the measured seed instead of commanding a small move
            # in the opposite direction on the first frame.  This is a
            # startup alignment only; after the seed, the limiter never
            # follows measured feedback.
            startup_tol = math.radians(WRITE_PATH_STARTUP_TOL_DEG)
            for index in range(self.count):
                if locked[index]:
                    continue
                low, high = limits[index]
                goal = _clamp(target[index], low, high)
                if abs(wrap2pi(goal - self.position[index])) <= startup_tol:
                    self.position[index] = goal

        result = list(self.position)
        for index in range(self.count):
            if locked[index]:
                hold = holds[index]
                if hold is None or not math.isfinite(float(hold)):
                    # A lock without a finite hold must not let the requested
                    # target through.  Fail closed for the whole frame.
                    return None
                result[index] = float(hold)
                self.velocity[index] = 0.0
                continue

            low, high = limits[index]
            goal = _clamp(target[index], low, high)
            error = goal - result[index]
            if abs(error) <= _EPS:
                self.velocity[index] = 0.0
                continue

            vmax = min(self.max_vel[index], float(caps[index]))
            vmax *= limit_speed_scale(result[index], goal, low, high)
            accel = max(0.0, float(self.max_accel[index]))
            decel = max(0.0, float(self.max_decel[index]))
            if vmax <= 0.0 or accel <= 0.0 or decel <= 0.0:
                # No safe motion is available for this joint.  Hold position.
                self.velocity[index] = 0.0
                continue

            if self.last_target is None:
                target_delta = 0.0
            else:
                target_delta = wrap2pi(goal - self.last_target[index])
            target_moving = abs(target_delta) > _EPS

            if target_moving:
                # Follow the producer's velocity profile directly.  The
                # safety layer is a ceiling, not a trajectory generator; it
                # must not catch a lagging joint up and re-time the stream.
                desired = max(-vmax, min(vmax, target_delta / dt))
                if error * desired < 0.0:
                    # The command is already ahead of the target.  Wait for
                    # the target to catch up instead of reversing.
                    desired = 0.0
                rate = decel
            else:
                # A stationary target still needs a bounded stopping
                # approach so the command lands on it.  Braking uses the
                # deceleration ceiling, which may be higher than accel.
                stop_speed = math.sqrt(2.0 * decel * abs(error))
                desired = math.copysign(min(vmax, stop_speed), error)
                if (self.velocity[index] != 0.0
                        and math.copysign(1.0, error)
                        != math.copysign(1.0, self.velocity[index])):
                    # Never reverse while the target is stationary.  Hold
                    # the current position and let the target move again.
                    desired = 0.0
                    self.velocity[index] = 0.0

                slowing = (
                    desired * self.velocity[index] < 0.0
                    or abs(desired) < abs(self.velocity[index]))
                rate = decel if slowing else accel
            velocity = max(
                self.velocity[index] - rate * dt,
                min(self.velocity[index] + rate * dt, desired))
            step = velocity * dt
            if abs(step) >= abs(error):
                if target_moving and error * step < 0.0:
                    # Do not cross the target on a moving stream.
                    self.velocity[index] = 0.0
                    continue
                # Land exactly on the target.  Never cross it.
                result[index] = goal
                self.velocity[index] = 0.0
            else:
                result[index] = _clamp(
                    result[index] + step, low, high)
                self.velocity[index] = velocity

        self.last_target = [
            _clamp(target[index], limits[index][0], limits[index][1])
            for index in range(self.count)
        ]
        self.position = result
        return list(result)

    def stop(self, limits, locked, holds, dt):
        """Decelerate every free joint to zero and hold the resulting pose.

        Used when the authorized pose stream goes quiet.  This is not a
        position-hold servo: the command simply coasts to a stop at the
        acceleration ceiling and then remains fixed.
        """
        dt = max(0.0, float(dt))
        if self.position is None:
            return None
        if dt <= 0.0:
            return self.command

        result = list(self.position)
        for index in range(self.count):
            if locked[index]:
                hold = holds[index]
                if hold is None or not math.isfinite(float(hold)):
                    return None
                result[index] = float(hold)
                self.velocity[index] = 0.0
                continue

            low, high = limits[index]
            velocity = self.velocity[index]
            decel = max(0.0, float(self.max_decel[index]))
            if abs(velocity) <= decel * dt:
                velocity = 0.0
            else:
                velocity -= math.copysign(decel * dt, velocity)
            result[index] = _clamp(
                result[index] + velocity * dt, low, high)
            self.velocity[index] = velocity

        self.position = result
        self.last_target = None
        return list(result)
