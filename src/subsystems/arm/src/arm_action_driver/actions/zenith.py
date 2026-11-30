"""Zenith action configuration.

``zenith`` enters the straight-up holding pose; sending the command again
starts the controlled exit back into the Pick-and-Place limits.
"""

import math

from helpers.arm_constants import (
    ACTION_ACTIVE_ZENITH,
    BASE,
    ELBOW,
    ELBOW_DEADBAND,
    MECHANICAL_LIMITS,
    PICK_AND_PLACE_FLIPPED_LIMITS,
    PICK_AND_PLACE_LIMITS,
    SHOULDER,
    WRIST_BEND,
    WRIST_TWIST,
)

from arm_action_driver.actions.base import ActionConfiguration

_ZENITH_EXIT_ARRIVE_TOL = 1e-3


class ZenithConfiguration(ActionConfiguration):
    """Hold the straight-up pose and run the controlled exit."""

    name = "Zenith"
    active_value = ACTION_ACTIVE_ZENITH
    trigger_commands = ("zenith", "zenith_mode", "toggle_zenith")
    release_commands = ("zenith_release",)

    toggle_on_repeat = True
    hold_mode = True
    stop_on_release = True
    remember_entry_side = True

    holding_shoulder = math.pi / 2
    exit_arrive_tol = _ZENITH_EXIT_ARRIVE_TOL

    def target(self, driver):
        """Return the zenith pose, preserving the entry base and twist."""
        return [
            driver.measured[BASE],
            self.holding_shoulder,
            0.0,
            0.0,
            driver.measured[WRIST_TWIST],
        ]

    def exit_target(self, driver):
        """Return the controlled exit pose inside the Pick-and-Place limits."""
        angles = list(driver.measured)
        if self.entry_side:
            shoulder_limits = PICK_AND_PLACE_FLIPPED_LIMITS[SHOULDER]
            elbow = max(angles[ELBOW], ELBOW_DEADBAND)
        else:
            shoulder_limits = PICK_AND_PLACE_LIMITS[SHOULDER]
            elbow = min(angles[ELBOW], -ELBOW_DEADBAND)
        wrist_lo, wrist_hi = MECHANICAL_LIMITS[WRIST_BEND]
        twist_lo, twist_hi = MECHANICAL_LIMITS[WRIST_TWIST]
        return [
            angles[BASE],
            max(shoulder_limits[0], min(shoulder_limits[1], angles[SHOULDER])),
            elbow,
            max(wrist_lo, min(wrist_hi, angles[WRIST_BEND])),
            max(twist_lo, min(twist_hi, angles[WRIST_TWIST])),
        ]
