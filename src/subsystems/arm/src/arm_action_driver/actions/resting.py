"""Resting action configuration.

An operator command requires planar mode.  Startup adoption of an already
collapsed pose bypasses that check because no motion is started.
"""

from helpers.arm_constants import (
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_HOMING,
    ACTION_ACTIVE_RESTING,
    ACTION_ACTIVE_ZENITH,
    RESTING_CROUCH_TARGET,
    ArmLimitMode,
)

from arm_action_driver.actions.base import ActionConfiguration
from arm_action_driver.resting_controller import RestingController


class RestingConfiguration(ActionConfiguration):
    """Resting collapse/de-torque/restore action.

    An operator command requires planar mode.  Startup adoption of an
    already-collapsed pose bypasses that check because no motion is started.
    """

    name = "Resting"
    active_value = ACTION_ACTIVE_RESTING
    trigger_commands = ("toggle_resting", "rest", "resting")
    limit_mode = ArmLimitMode.RESTING
    requires_enabled = False
    abort_on_hold = False

    requires_planar = True
    planar_except_inferred = True
    blocked_reasons = {
        ACTION_ACTIVE_HOMING: "Resting blocked: homing is active",
        ACTION_ACTIVE_FLIPPING: "Resting blocked: a flip is active",
        ACTION_ACTIVE_ZENITH: "Resting blocked: zenith is active",
    }

    engine = "resting"
    controller_class = RestingController
    crouch_target = list(RESTING_CROUCH_TARGET)
