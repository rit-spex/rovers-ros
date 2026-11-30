"""Side-flip action configuration.

``flip`` starts or resumes the move to the mirrored side; ``flip_release``
pauses it in place with the goal remembered.  Manual motion drops the goal.
"""

import math

from helpers.arm_constants import ACTION_ACTIVE_FLIPPING

from arm_action_driver.actions.base import ActionConfiguration


class FlipConfiguration(ActionConfiguration):
    """Drive the arm to the mirrored Pick-and-Place side."""

    name = "Flip"
    active_value = ACTION_ACTIVE_FLIPPING
    trigger_commands = ("flip",)
    release_commands = ("flip_release",)

    pause_on_release = True
    resume_on_repeat = True
    cancel_on_manual = True
    octant_requires_planar = True

    def target(self, driver):
        """Mirror the measured pose around home, keeping base and wrists."""
        angles = list(driver.measured)
        return [
            angles[0],
            math.pi - angles[1],
            -angles[2],
            angles[3],
            angles[4],
        ]
