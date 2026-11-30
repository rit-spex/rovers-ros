"""Homing action configuration.

Hold-to-run homing: ``homing``/``home`` start it, held repeats refresh the
hold timer without restarting the motion, and ``home_release`` stops it.
``home_joint:<n>`` homes a single joint.
"""

import math

from helpers.arm_constants import (
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_HOMING,
    ACTION_ACTIVE_RESTING,
    ACTION_ACTIVE_ZENITH,
    ACTION_HOME_JOINT_PREFIX,
    HOMING_ARRIVE_TOL,
    HOMING_HOLD_TIMEOUT_SEC,
    HOMING_TARGET,
)

from arm_action_driver.actions.base import ActionConfiguration


class HomingConfiguration(ActionConfiguration):
    """Drive the measured joints to the side-aware home target."""

    name = "Homing"
    active_value = ACTION_ACTIVE_HOMING
    trigger_commands = ("homing", "home")
    release_commands = ("home_release",)
    single_joint_prefix = ACTION_HOME_JOINT_PREFIX

    hold_key = True
    hold_timeout_sec = HOMING_HOLD_TIMEOUT_SEC
    stop_on_release = True
    restart_on_repeat = True
    preempts = (ACTION_ACTIVE_ZENITH,)
    blocked_reasons = {
        ACTION_ACTIVE_FLIPPING: "Homing blocked: a flip is running",
        ACTION_ACTIVE_RESTING: "Homing blocked: resting is active",
    }

    target_angles = list(HOMING_TARGET)
    arrive_tol = HOMING_ARRIVE_TOL

    def target(self, driver):
        """Return the normal home, mirrored when the arm is flipped."""
        target = list(self.target_angles)
        if driver.flipped and not driver.in_zenith():
            target[1] = math.pi - target[1]
            target[2] = -target[2]
        return target
