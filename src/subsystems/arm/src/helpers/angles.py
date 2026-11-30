"""Small angle helpers shared by the safety limits node and future motion
nodes.

They sit at the bottom of the arm dependency graph so the node can enforce
limits and slew without importing the planner's kinematics package.
"""

import math


def wrap2pi(angle):
    """Wrap an angle to [-pi, pi]."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def limit_respecting_diff(current, diff, lo, hi):
    """Choose the signed travel that stays inside ``[lo, hi]``.

    ``diff`` is the shortest angular difference (``wrap2pi(target -
    current)``).  A joint limit can block that shortest path: asking the
    elbow to travel from +135 deg to -130 deg gives +95 deg, which would run
    into the +135 deg stop.  Stepping the other way once and then re-picking
    the shortest path next cycle makes the joint oscillate on the boundary
    forever.  This helper checks the whole path up front and returns the
    opposite direction (the long way around) when only that path stays
    inside the limits.

    Args:
        current: Current joint angle [rad].
        diff: Shortest signed angular distance to the target [rad].
        lo: Lower joint bound [rad]; may be -inf.
        hi: Upper joint bound [rad]; may be +inf.

    Returns:
        float: ``diff`` or the opposite-direction equivalent
        (``diff -/+ 2*pi``) that stays inside the bounds.
    """
    if abs(diff) <= 1e-12:
        return diff
    eps = 1e-9
    end = current + diff
    if not math.isfinite(lo) or not math.isfinite(hi):
        return diff
    if lo - eps <= end <= hi + eps:
        return diff
    alternate = diff - math.copysign(2 * math.pi, diff)
    alternate_end = current + alternate
    if lo - eps <= alternate_end <= hi + eps:
        return alternate
    return diff
