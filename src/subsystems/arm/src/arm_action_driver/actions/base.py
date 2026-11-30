"""Declarative action configuration base for the arm action driver.

Each action is a parameter block.  The engine owns the motion behaviour -
target wrapping and clamping, arrival detection, pause/resume, hold-key
timeouts, and release modes - and reads these parameters to decide *how* to
move.  Adding an action means declaring the parameters and appending the
class to the registry.
"""

from helpers.arm_constants import (
    ACTION_ACTIVE_IDLE,
    WAYPOINT_TOL,
    ArmLimitMode,
)


class ActionConfiguration:
    """Parameter block describing one arm action."""

    # Identity and routing
    name = "action"
    active_value = ACTION_ACTIVE_IDLE
    trigger_commands = ()
    release_commands = ()
    single_joint_prefix = None

    # Movement
    target_angles = None
    waypoint_tol = WAYPOINT_TOL
    arrive_tol = None
    exit_arrive_tol = None
    hold_mode = False

    # Behaviour
    limit_mode = ArmLimitMode.FULL_RANGE
    requires_enabled = True
    abort_on_hold = True
    requires_planar = False
    planar_except_inferred = False
    # Refuse a flip started from a front or back octant unless planar mode
    # is active.  A direct flip is only safe from a side octant.
    octant_requires_planar = False
    hold_key = False
    hold_timeout_sec = 0.0
    restart_on_repeat = False
    pause_on_release = False
    stop_on_release = False
    resume_on_repeat = False
    cancel_on_manual = False
    toggle_on_repeat = False
    preempts = ()
    blocked_reasons = {}
    remember_entry_side = False

    # Engine selection
    engine = "move"

    # Runtime state owned by the engine.
    entry_side = False

    def matches(self, command):
        """Return True when this action handles ``command``."""
        return (command in self.trigger_commands
                or command in self.release_commands
                or (self.single_joint_prefix is not None
                    and command.startswith(self.single_joint_prefix)))

    def is_release(self, command):
        """Return True when ``command`` is a release/pause event."""
        return command in self.release_commands

    def is_active(self, driver):
        """Return True when this action currently owns the arm."""
        return driver.active == self.active_value

    def target(self, driver):
        """Return the final target pose for the action."""
        if self.target_angles is None:
            raise NotImplementedError(
                f"{self.name}: declare target_angles or override target()")
        return list(self.target_angles)

    def target_or_reason(self, driver):
        """Return ``(target, None)`` or ``(None, reason)`` when it cannot plan.

        Most actions have a static target and never fail here.  A computed
        action such as guide can veto the move before ownership changes.
        """
        return self.target(driver), None

    def exit_target(self, driver):
        """Return the toggle-exit pose, or None when there is no exit."""
        return None
