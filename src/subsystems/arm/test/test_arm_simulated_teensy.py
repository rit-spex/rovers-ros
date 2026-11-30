"""Behaviour tests for the simulated arm Teensy enable path."""

from std_msgs.msg import Bool

from arm_hardware.arm_simulated_teensy_node import ArmSimulatedTeensy


class _Log:
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(message)


def _make_node():
    """Build a bare simulated Teensy with only the enable fields set."""
    node = object.__new__(ArmSimulatedTeensy)
    node._ArmSimulatedTeensy__enabled = False
    node._ArmSimulatedTeensy__estop = False
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


def test_enable_level_turns_the_simulated_teensy_on():
    node = _make_node()

    node._ArmSimulatedTeensy__on_enable_received(Bool(data=True))
    assert node._ArmSimulatedTeensy__enabled is True

    node._ArmSimulatedTeensy__on_enable_received(Bool(data=False))
    assert node._ArmSimulatedTeensy__enabled is False


def test_estop_always_wins_over_an_enable_level():
    """An asserted E-stop must not be overridden by /ARM/STATE/ENABLED."""
    node = _make_node()
    node._ArmSimulatedTeensy__on_estop_received(Bool(data=True))
    assert node._ArmSimulatedTeensy__estop is True
    assert node._ArmSimulatedTeensy__enabled is False

    node._ArmSimulatedTeensy__on_enable_received(Bool(data=True))
    assert node._ArmSimulatedTeensy__enabled is False

    node._ArmSimulatedTeensy__on_estop_received(Bool(data=False))
    node._ArmSimulatedTeensy__on_enable_received(Bool(data=True))
    assert node._ArmSimulatedTeensy__enabled is True
