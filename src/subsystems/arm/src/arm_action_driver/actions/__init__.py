"""Action registry for the arm action driver."""

from arm_action_driver.actions.base import ActionConfiguration
from arm_action_driver.actions.flip import FlipConfiguration
from arm_action_driver.actions.guide import GuideConfiguration
from arm_action_driver.actions.homing import HomingConfiguration
from arm_action_driver.actions.resting import RestingConfiguration
from arm_action_driver.actions.zenith import ZenithConfiguration
from arm_action_driver.resting_controller import RestingController

ACTION_CONFIG_CLASSES = (
    HomingConfiguration,
    FlipConfiguration,
    ZenithConfiguration,
    RestingConfiguration,
    GuideConfiguration,
)

__all__ = [
    "ActionConfiguration",
    "ACTION_CONFIG_CLASSES",
    "FlipConfiguration",
    "GuideConfiguration",
    "HomingConfiguration",
    "RestingConfiguration",
    "RestingController",
    "ZenithConfiguration",
]
