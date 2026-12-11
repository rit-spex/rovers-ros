"""Tests for the arm teleop input shaping and SI command conversion.

The shaping helpers have no ROS dependency and are tested directly.  The
output conversion is exercised on a bare node so the m/s and rad/s boundary
is covered without starting an executor.
"""

import math
import time

import pytest
from custom_interfaces.msg import SpaceMouseAxes, Velocity

from arm_teleop.arm_teleop_node import (
    ArmTeleopNode,
    AxisHold,
    AxisShaper,
    clamp_vector_norm,
    is_stale,
    normalize,
)
from helpers.arm_constants import (
    METERS_PER_INCH,
    RAW_MAX,
    ROTATION_SENS,
    SPACEMOUSE_AXIS_NAMES,
    TELEOP_PUBLISH_RATE_HZ,
    TRANSLATION_SENS,
)


class _Publisher:
    """Minimal publisher stand-in that records published messages."""

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class _Log:
    """Minimal logger stand-in."""

    def info(self, message):
        pass

    def warning(self, message):
        pass


def _make_node(raw_axes):
    """Build a bare teleop node with shaping disabled for the output test."""
    node = object.__new__(ArmTeleopNode)
    node._ArmTeleopNode__axes = {
        axis: int(raw_axes.get(axis, 0)) for axis in SPACEMOUSE_AXIS_NAMES
    }
    node._ArmTeleopNode__axes_received_at = dict.fromkeys(
        SPACEMOUSE_AXIS_NAMES, None)
    node._ArmTeleopNode__stale_axes = set()
    node._ArmTeleopNode__axis_holds = {
        axis: AxisHold(0.0) for axis in SPACEMOUSE_AXIS_NAMES
    }
    node._ArmTeleopNode__shapers = {
        axis: AxisShaper(deadzone=0.0, exponent=1.0, hysteresis=0.0)
        for axis in SPACEMOUSE_AXIS_NAMES
    }
    node._ArmTeleopNode__translation_sens = TRANSLATION_SENS
    node._ArmTeleopNode__rotation_sens = ROTATION_SENS
    node._ArmTeleopNode__input_timeout = 0.0
    node._ArmTeleopNode__velocity_publisher = _Publisher()
    node._ArmTeleopNode__publish_period = 1.0 / TELEOP_PUBLISH_RATE_HZ
    node._ArmTeleopNode__last_publish_at = 0.0
    node._ArmTeleopNode__stale_published = False
    node.get_logger = lambda: _Log()
    return node


def _publish(node):
    node._ArmTeleopNode__publish_commands()
    message = node._ArmTeleopNode__velocity_publisher.messages[-1]
    assert isinstance(message, Velocity)
    return message


# ---------------------------------------------------------------------------
# Output conversion
# ---------------------------------------------------------------------------


def test_zero_axes_publish_a_zero_velocity():
    message = _publish(_make_node({}))
    assert message.linear_x == 0.0
    assert message.linear_y == 0.0
    assert message.linear_z == 0.0
    assert message.angular_x == 0.0
    assert message.angular_y == 0.0
    assert message.angular_z == 0.0


def test_axis_signs_and_sensitivity_convert_to_si_units():
    message = _publish(_make_node({
        "x": RAW_MAX,
        "rz": RAW_MAX,
    }))
    translation = TRANSLATION_SENS * METERS_PER_INCH
    assert message.linear_x == pytest.approx(translation)
    assert message.angular_z == pytest.approx(ROTATION_SENS)

    # The basestation owns device orientation, so every axis arrives already
    # signed and arm teleop consumes it as-is.  In particular, the negative
    # basestation signs must not be inverted again here.
    message = _publish(_make_node({"y": RAW_MAX}))
    assert message.linear_y == pytest.approx(translation)

    message = _publish(_make_node({
        "y": -RAW_MAX,
        "z": -RAW_MAX,
        "ry": -RAW_MAX,
        "rz": -RAW_MAX,
    }))
    diagonal = 1.0 / math.sqrt(2.0)
    assert message.linear_y == pytest.approx(-translation * diagonal)
    assert message.linear_z == pytest.approx(-translation * diagonal)
    assert message.angular_y == pytest.approx(
        -ROTATION_SENS * diagonal)
    assert message.angular_z == pytest.approx(
        -ROTATION_SENS * diagonal)


def test_diagonal_push_is_scaled_to_unit_magnitude():
    message = _publish(_make_node({
        "x": RAW_MAX,
        "y": RAW_MAX,
        "z": RAW_MAX,
    }))
    translation = TRANSLATION_SENS * METERS_PER_INCH
    expected = translation / math.sqrt(3.0)
    assert message.linear_x == pytest.approx(expected)
    assert message.linear_y == pytest.approx(expected)
    assert message.linear_z == pytest.approx(expected)


# ---------------------------------------------------------------------------
# Input shaping
# ---------------------------------------------------------------------------


def close(a, b, tol=1e-9):
    """Compare two floats with an absolute tolerance."""
    return math.isclose(a, b, rel_tol=0.0, abs_tol=tol)


def test_normalize():
    assert close(normalize(32767, 127), 1.0)
    assert close(normalize(-32767, 127), -1.0)
    assert close(normalize(127, 127), 1.0)
    assert close(normalize(5, 0), 0.0)


def test_deadzone_and_hysteresis():
    shaper = AxisShaper(deadzone=0.05, exponent=1.0, hysteresis=0.02)
    assert close(shaper.process(0.0), 0.0)
    assert close(shaper.process(0.04), 0.0)
    assert close(shaper.process(0.06), 0.0)
    assert not shaper.active

    enter = shaper.process(0.08)
    assert enter > 0.0
    assert shaper.active

    hold = shaper.process(0.06)
    assert hold > 0.0
    assert shaper.active

    drop = shaper.process(0.04)
    assert close(drop, 0.0)
    assert not shaper.active

    shaper.process(0.08)
    shaper.reset()
    assert not shaper.active


def test_curve():
    shaper = AxisShaper(deadzone=0.05, exponent=2.0, hysteresis=0.0)
    assert close(shaper.process(1.0), 1.0)

    shaper.reset()
    half = shaper.process(0.5)
    expected = ((0.5 - 0.05) / 0.95) ** 2
    assert close(half, expected)
    assert close(shaper.process(-0.5), -half)


def test_vector_norm():
    assert close(clamp_vector_norm([1.0, 0.0, 0.0])[0], 1.0)
    assert clamp_vector_norm([0.0, 0.0, 0.0]) == (0.0, 0.0, 0.0)

    diagonal = clamp_vector_norm([1.0, 1.0, 0.0])
    assert close(math.hypot(diagonal[0], diagonal[1]), 1.0)
    assert close(diagonal[0], diagonal[1])

    small = clamp_vector_norm([0.3, 0.4, 0.0])
    assert close(math.hypot(small[0], small[1]), 0.5)


def test_staleness():
    assert is_stale(None, 10.0, 0.5)
    assert not is_stale(9.8, 10.0, 0.5)
    assert is_stale(9.4, 10.0, 0.5)
    assert not is_stale(None, 10.0, 0.0)


def test_stale_axis_does_not_replay_its_old_value_on_reconnect():
    """A link outage must clear the dropout hold, not replay stale motion."""
    node = _make_node({})
    node._ArmTeleopNode__input_timeout = 0.5
    now = time.monotonic()
    node._ArmTeleopNode__axes["x"] = 100
    node._ArmTeleopNode__axes_received_at["x"] = now - 10.0
    node._ArmTeleopNode__axis_holds["x"]._held = 100

    node._ArmTeleopNode__fresh_axes()

    message = SpaceMouseAxes()
    message.x = 0
    node._ArmTeleopNode__on_axes_received(message)
    assert node._ArmTeleopNode__axes["x"] == 0


def test_axes_sample_publishes_the_command_immediately():
    """The control command follows the axes sample, not a timer."""
    node = _make_node({})
    message = SpaceMouseAxes()
    message.x = RAW_MAX

    node._ArmTeleopNode__on_axes_received(message)

    velocity = node._ArmTeleopNode__velocity_publisher.messages[-1]
    assert velocity.linear_x == pytest.approx(
        TRANSLATION_SENS * METERS_PER_INCH)


def test_axes_samples_are_throttled_to_the_control_rate():
    node = _make_node({})
    node._ArmTeleopNode__last_publish_at = time.monotonic()
    message = SpaceMouseAxes()
    message.x = RAW_MAX

    node._ArmTeleopNode__on_axes_received(message)

    assert node._ArmTeleopNode__velocity_publisher.messages == []


def test_release_is_published_immediately_despite_the_rate_gate():
    """The only zero sample after a release must not be rate-limited away."""
    node = _make_node({"x": RAW_MAX})
    node._ArmTeleopNode__last_publish_at = time.monotonic()

    node._ArmTeleopNode__on_axes_received(SpaceMouseAxes())

    velocity = node._ArmTeleopNode__velocity_publisher.messages[-1]
    assert velocity.linear_x == 0.0
    assert velocity.linear_y == 0.0
    assert velocity.linear_z == 0.0


def test_watchdog_publishes_zero_once_when_the_axes_go_stale():
    node = _make_node({})
    node._ArmTeleopNode__input_timeout = 0.5
    node._ArmTeleopNode__axes["x"] = RAW_MAX
    node._ArmTeleopNode__axes_received_at["x"] = time.monotonic() - 10.0

    node._ArmTeleopNode__watchdog()

    velocity = node._ArmTeleopNode__velocity_publisher.messages[-1]
    assert velocity.linear_x == 0.0
    count = len(node._ArmTeleopNode__velocity_publisher.messages)
    node._ArmTeleopNode__watchdog()
    assert len(node._ArmTeleopNode__velocity_publisher.messages) == count


def test_axis_hold_bridges_a_dropout():
    """A brief zero sample is a sensor dropout, not a release."""
    hold = AxisHold(0.1)
    assert hold.process(60, 0.0) == 60
    assert hold.process(0, 0.02) == 60
    assert hold.process(0, 0.11) == 60
    assert hold.process(0, 0.13) == 0


def test_axis_hold_resets_on_a_new_value():
    hold = AxisHold(0.1)
    assert hold.process(60, 0.0) == 60
    assert hold.process(0, 0.02) == 60
    assert hold.process(-60, 0.03) == -60
    assert hold.process(0, 0.04) == -60


def test_axis_hold_leaves_rest_at_zero():
    hold = AxisHold(0.1)
    assert hold.process(0, 0.0) == 0
    assert hold.process(0, 1.0) == 0


def test_raw_range_uses_the_full_stick_throw():
    assert normalize(RAW_MAX, RAW_MAX) == 1.0
    assert normalize(RAW_MAX / 2.0, RAW_MAX) == 0.5
    assert normalize(RAW_MAX * 2.0, RAW_MAX) == 1.0
    assert normalize(-RAW_MAX, RAW_MAX) == -1.0
