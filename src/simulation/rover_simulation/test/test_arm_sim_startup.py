"""Temporal tests for the simulated arm's boot/startup behaviour.

The arm spawns at home, but the Gazebo position controller can take a while
to activate.  Until it does the arm sags; once it comes up the simulated
hardware must drive back to home and hold there.  These tests drive the
arm-sim tick loop against a plant that follows the published commands and
check the whole 20 s startup window, not just the initial target.
"""

import math

import pytest
from std_msgs.msg import Bool, Float32

from helpers.arm_constants import (
    ArmJoint,
    CURRENT_VELOCITY_TOPICS,
    HOMING_TARGET,
)
from rover_simulation.arm_sim_node import (
    TICK_PERIOD_SEC,
    ArmSimNode,
    angle_to_ticks,
    ticks_to_angle,
)

# The sag measured in the live boot trace: shoulder/elbow/wrist below home.
SAGGED_POSE = [0.0, 0.335, -0.691, 0.308, 0.0, 0.0]
HOME_POSE = list(HOMING_TARGET) + [0.0]
BOOT_OBSERVATION_SEC = 20.0


class _Publisher:
    """Minimal publisher stand-in that records the last message."""

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class _Log:
    """Logger stand-in for the bare arm-sim node."""

    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(("info", message))

    def warning(self, message):
        self.messages.append(("warning", message))

    def error(self, message):
        self.messages.append(("error", message))


def _make_node(current_angles):
    """Build a bare ArmSimNode with every tick-loop field populated."""
    node = object.__new__(ArmSimNode)
    node._ArmSimNode__arm_enabled = False
    node._ArmSimNode__estop = False
    node._ArmSimNode__enable_ignored_logged = False
    node._ArmSimNode__started = False
    node._ArmSimNode__settling = False
    node._ArmSimNode__settle_ticks = 0
    node._ArmSimNode__torque_enabled = True
    node._ArmSimNode__randomize_start = False
    node._ArmSimNode__sim_torque_enabled = False
    node._ArmSimNode__velocities = [0.0] * len(current_angles)
    node._ArmSimNode__current_ticks = [
        angle_to_ticks(index, angle)
        for index, angle in enumerate(current_angles)
    ]
    node._ArmSimNode__targets_ticks = [float("nan")] * len(current_angles)
    node._ArmSimNode__commands_ticks = [float("nan")] * len(current_angles)
    node._ArmSimNode__command_publisher = _Publisher()
    node._ArmSimNode__current_publishers = {
        ArmJoint(index): _Publisher()
        for index in range(len(current_angles))
    }
    node._ArmSimNode__velocity_publishers = {
        index: _Publisher() for index in CURRENT_VELOCITY_TOPICS
    }
    node._ArmSimNode__torque_state_publisher = _Publisher()
    node._ArmSimNode__armed_publisher = _Publisher()
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


def _step(node):
    """Run one arm-sim tick and let a perfect plant follow the command."""
    node._ArmSimNode__tick()
    command = node._ArmSimNode__command_publisher.messages[-1].data
    node._ArmSimNode__current_ticks = [
        angle_to_ticks(index, angle)
        for index, angle in enumerate(command)
    ]
    return [float(angle) for angle in command]


def test_boot_returns_to_home_and_holds_for_twenty_seconds():
    """A sagged arm must drive home at enable and stay there, not latch sag."""
    node = _make_node(SAGGED_POSE)

    # The controller is still unavailable: keep commanding the known boot
    # pose instead of latching the sagging measured pose.
    for _ in range(10):
        _step(node)
    for index, expected in enumerate(HOME_POSE):
        target = ticks_to_angle(
            index, node._ArmSimNode__targets_ticks[index])
        assert target == pytest.approx(expected, abs=1e-9)

    node._ArmSimNode__on_arm_enable_received(Bool(data=True))
    _step(node)

    # The very first enabled tick must target home, not the sagged pose.
    for index, expected in enumerate(HOME_POSE):
        target = ticks_to_angle(
            index, node._ArmSimNode__targets_ticks[index])
        assert target == pytest.approx(expected, abs=1e-9)

    # Run the whole boot window and track the published/plant pose.
    trace = []
    cycles = int(round(BOOT_OBSERVATION_SEC / TICK_PERIOD_SEC))
    for _ in range(cycles):
        trace.append(_step(node))

    final_pose = trace[-1]
    for index, expected in enumerate(HOME_POSE):
        assert final_pose[index] == pytest.approx(
            expected, abs=math.radians(1.0))
    assert final_pose[1] > SAGGED_POSE[1]
    assert final_pose[2] < SAGGED_POSE[2]

    # The last five seconds must be settled at home, not mid-bounce.
    tail = trace[-int(round(5.0 / TICK_PERIOD_SEC)):]
    shoulder = [pose[1] for pose in tail]
    assert max(shoulder) - min(shoulder) <= math.radians(0.5)


def test_boot_through_a_latched_estop_returns_home_once():
    """An E-stop during the fall must not cause a second move on unlatch."""
    node = _make_node(SAGGED_POSE)
    node._ArmSimNode__on_estop_received(Bool(data=True))

    # The boot target is the known home pose, not the sagging measured pose,
    # so the arm recovers while the E-stop is still latched.  Enable requests
    # are ignored until the level clears.
    for _ in range(30):
        _step(node)
    for index, expected in enumerate(HOME_POSE):
        target = ticks_to_angle(
            index, node._ArmSimNode__targets_ticks[index])
        assert target == pytest.approx(expected, abs=1e-9)
    node._ArmSimNode__on_arm_enable_received(Bool(data=True))
    for _ in range(10):
        _step(node)

    node._ArmSimNode__on_estop_received(Bool(data=False))
    node._ArmSimNode__on_arm_enable_received(Bool(data=True))

    trace = []
    cycles = int(round(BOOT_OBSERVATION_SEC / TICK_PERIOD_SEC))
    for _ in range(cycles):
        trace.append(_step(node))

    for index, expected in enumerate(HOME_POSE):
        assert trace[-1][index] == pytest.approx(
            expected, abs=math.radians(1.0))

    tail = trace[-int(round(5.0 / TICK_PERIOD_SEC)):]
    shoulder = [pose[1] for pose in tail]
    assert max(shoulder) - min(shoulder) <= math.radians(0.5)


def test_estop_after_start_holds_the_measured_pose():
    """Once running, an E-stop freezes the pose it was in, not home."""
    node = _make_node(HOME_POSE)
    node._ArmSimNode__started = True
    held_pose = list(HOME_POSE)
    held_pose[1] += math.radians(20.0)
    node._ArmSimNode__current_ticks = [
        angle_to_ticks(index, angle)
        for index, angle in enumerate(held_pose)
    ]
    node._ArmSimNode__targets_ticks = list(node._ArmSimNode__current_ticks)
    node._ArmSimNode__commands_ticks = list(node._ArmSimNode__current_ticks)

    node._ArmSimNode__on_estop_received(Bool(data=True))

    for index, expected in enumerate(held_pose):
        assert ticks_to_angle(
            index, node._ArmSimNode__targets_ticks[index]
        ) == pytest.approx(expected, abs=1e-9)


def test_targets_are_validated_without_wrapping():
    """The sim rejects a target the real hardware would reject."""
    node = _make_node(HOME_POSE)
    node._ArmSimNode__arm_enabled = True
    node._ArmSimNode__target_callback(0)(Float32(data=2.0 * math.pi))
    assert math.isnan(node._ArmSimNode__targets_ticks[0])


def test_base_target_uses_the_direct_path_not_a_shortest_path_wrap():
    """A direct move between in-window base angles must not stall."""
    start = [-3.0, math.pi / 4, -math.pi / 4, 0.0, 0.0, 0.0]
    node = _make_node(start)
    node._ArmSimNode__started = True
    node._ArmSimNode__arm_enabled = True
    node._ArmSimNode__targets_ticks = list(node._ArmSimNode__current_ticks)
    node._ArmSimNode__commands_ticks = list(node._ArmSimNode__current_ticks)

    node._ArmSimNode__target_callback(0)(Float32(data=1.0))
    pose = None
    for _ in range(250):
        pose = _step(node)

    assert pose[0] == pytest.approx(1.0, abs=math.radians(2.0))


def test_torque_off_drops_only_opencan_targets():
    """The torque level gates the OpenCAN joints, not the Teensy-side ones."""
    node = _make_node(SAGGED_POSE)
    node._ArmSimNode__arm_enabled = True
    node._ArmSimNode__started = True
    node._ArmSimNode__targets_ticks = list(node._ArmSimNode__current_ticks)
    node._ArmSimNode__commands_ticks = list(node._ArmSimNode__current_ticks)
    node._ArmSimNode__on_torque_enabled_received(Bool(data=False))
    assert not node._ArmSimNode__torque_enabled
    assert not node._ArmSimNode__torque_state_publisher.messages[-1].data

    node._ArmSimNode__target_callback(0)(Float32(data=1.0))
    node._ArmSimNode__target_callback(3)(Float32(data=0.3))
    assert node._ArmSimNode__targets_ticks[0] == pytest.approx(
        node._ArmSimNode__current_ticks[0])
    assert node._ArmSimNode__targets_ticks[3] == pytest.approx(
        angle_to_ticks(3, 0.3))


def test_torque_level_does_not_retarget_the_measured_pose():
    """Torque policy is owned outside the hardware; the sim only follows it."""
    node = _make_node(SAGGED_POSE)
    stale = [angle_to_ticks(index, angle + 0.4)
             for index, angle in enumerate(SAGGED_POSE)]
    node._ArmSimNode__targets_ticks = list(stale)
    node._ArmSimNode__commands_ticks = list(stale)

    node._ArmSimNode__on_torque_enabled_received(Bool(data=False))
    node._ArmSimNode__on_torque_enabled_received(Bool(data=True))

    assert node._ArmSimNode__targets_ticks == stale
    assert node._ArmSimNode__commands_ticks == stale


def test_estop_does_not_change_the_torque_level():
    """An E-stop holds pose without touching the torque level."""
    node = _make_node(SAGGED_POSE)
    node._ArmSimNode__on_torque_enabled_received(Bool(data=False))
    node._ArmSimNode__on_estop_received(Bool(data=True))
    assert node._ArmSimNode__estop
    assert not node._ArmSimNode__torque_enabled
    assert not node._ArmSimNode__torque_state_publisher.messages[-1].data

    node._ArmSimNode__on_torque_enabled_received(Bool(data=True))
    assert not node._ArmSimNode__torque_enabled


def test_current_angle_is_the_target_immediately():
    """The kinematic sim must publish current == target in the same tick."""
    node = _make_node(HOME_POSE)
    node._ArmSimNode__started = True
    target = [
        angle_to_ticks(index, angle + 0.1)
        for index, angle in enumerate(HOME_POSE)
    ]
    node._ArmSimNode__targets_ticks = list(target)
    node._ArmSimNode__commands_ticks = list(node._ArmSimNode__current_ticks)

    node._ArmSimNode__publish_targets()

    assert node._ArmSimNode__current_ticks == target
    for index, expected in enumerate(target):
        assert node._ArmSimNode__current_publishers[
            ArmJoint(index)].messages[-1].data == pytest.approx(
                ticks_to_angle(index, expected))
