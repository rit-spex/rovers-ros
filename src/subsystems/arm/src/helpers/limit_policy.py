"""Single source of the write-path joint limit policy.

The master owns and transitions the joint limit policy; the safety limits node
enforces it and the route planner plans against it.  That keeps the producers
and the enforcement point from drifting apart without giving the planner any
authority over the policy.

Planning-space octants are used by the master for mode transitions and by the
route planner for movement gating; both need forward/inverse-kinematics
context.  This module only maps ``ArmLimitMode`` values to per-joint
``(min, max)`` bounds.  Action identity never appears here; the action driver
reports only the limit mode it needs.
"""

from helpers.arm_constants import (
    ArmLimitMode,
    FULL_RANGE_LIMITS,
    PICK_AND_PLACE_FLIPPED_LIMITS,
    PICK_AND_PLACE_LIMITS,
    PLANAR_LIMITS,
    RESTING_LIMITS,
)

_MODE_LIMITS = {
    ArmLimitMode.PNP_NORMAL: PICK_AND_PLACE_LIMITS,
    ArmLimitMode.PNP_FLIPPED: PICK_AND_PLACE_FLIPPED_LIMITS,
    ArmLimitMode.PLANAR: PLANAR_LIMITS,
    ArmLimitMode.PLANAR_FLIPPED: PLANAR_LIMITS,
    ArmLimitMode.RESTING: RESTING_LIMITS,
    ArmLimitMode.FULL_RANGE: FULL_RANGE_LIMITS,
}


def limit_mode_limits(mode):
    """Return the per-joint ``(min, max)`` pairs for an arm limit mode."""
    return [tuple(pair) for pair in _MODE_LIMITS[ArmLimitMode(mode)]]


def limit_mode_from_flags(planar=False, flipped=False):
    """Return the ``ArmLimitMode`` matching the two policy modifiers.

    Planar overrides the side.  Action modes such as ``FULL_RANGE`` and
    ``RESTING`` are selected by the master from the action state, not by
    these planner modifiers.
    """
    if planar:
        if flipped:
            return ArmLimitMode.PLANAR_FLIPPED
        return ArmLimitMode.PLANAR
    if flipped:
        return ArmLimitMode.PNP_FLIPPED
    return ArmLimitMode.PNP_NORMAL
