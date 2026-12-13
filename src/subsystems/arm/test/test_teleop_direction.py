"""Direction regression for basestation teleop at the home pose.

These tests send the same ``SpaceMouseAxes`` sample the basestation publishes,
run it through the real teleop shaping, and feed the resulting velocity into
the route planner's controller.  The planned end-effector position must move
the way the operator pushed.  At home the arm must sit forward and up:
``x == 0``, ``y > 0``, ``z > 0``.

The limit mode is full range so the assertion is about the input sign, not
about the octant policy.  The octant gate has its own tests.
"""

import pytest

from arm_route_planner.arm_route_planner_node import RoverArmController
from arm_teleop.arm_teleop_node import ArmTeleopNode, AxisHold, AxisShaper
from custom_interfaces.msg import Velocity
from helpers.arm_constants import (
    HOMING_TARGET,
    METERS_PER_INCH,
    RAW_MAX,
    ROTATION_SENS,
    SPACEMOUSE_AXIS_NAMES,
    TRANSLATION_SENS,
    ArmLimitMode,
)

CYCLES = 20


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


def _teleop_node(raw_axes):
    """Build a bare teleop node with the production shaping values."""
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
        axis: AxisShaper() for axis in SPACEMOUSE_AXIS_NAMES
    }
    node._ArmTeleopNode__translation_sens = TRANSLATION_SENS
    node._ArmTeleopNode__rotation_sens = ROTATION_SENS
    node._ArmTeleopNode__input_timeout = 0.0
    node._ArmTeleopNode__velocity_publisher = _Publisher()
    node.get_logger = lambda: _Log()
    return node


def _command(axis, raw):
    """Return the Velocity the basestation teleop path would publish."""
    node = _teleop_node({axis: raw})
    node._ArmTeleopNode__publish_commands()
    message = node._ArmTeleopNode__velocity_publisher.messages[-1]
    assert isinstance(message, Velocity)
    return message


def _controller():
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    return controller


def _ee_position(controller):
    frame = controller.model.solve_forward_kinematics(
        controller.target_angles)
    return frame.position()


def test_home_pose_is_forward_and_up():
    """Home is straight ahead of the base: x=0, y>0, z>0."""
    position = _ee_position(_controller())

    assert position[0] == pytest.approx(0.0, abs=0.5)
    assert position[1] > 0.0
    assert position[2] > 0.0


@pytest.mark.parametrize(
    "axis, index",
    (("x", 0), ("y", 1), ("z", 2)),
)
@pytest.mark.parametrize("sign", (1, -1))
def test_translation_moves_the_end_effector_the_same_way(axis, index, sign):
    """A positive/negative push must not move the planned pose backwards."""
    controller = _controller()
    before = _ee_position(controller)
    velocity = _command(axis, sign * RAW_MAX)

    linear = (velocity.linear_x, velocity.linear_y, velocity.linear_z)
    # The planner consumes inches per second; the teleop node publishes m/s.
    teleop = tuple(value / METERS_PER_INCH for value in linear) + (0.0,) * 3
    assert teleop[index] * sign > 0.0

    for _ in range(CYCLES):
        controller.update_teleop(teleop)

    after = _ee_position(controller)
    delta = [a - b for a, b in zip(after, before)]

    assert delta[index] * sign > 0.2, (axis, sign, delta)
    for other in range(3):
        if other == index:
            continue
        assert abs(delta[other]) < 0.25 * abs(delta[index]), (
            axis, sign, delta)
