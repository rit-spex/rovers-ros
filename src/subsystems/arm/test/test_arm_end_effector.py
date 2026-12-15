"""Behaviour tests for the arm end-effector node."""

import math
import time

import pytest
from std_msgs.msg import Bool, Float32, String

from arm_end_effector.arm_end_effector_node import ArmEndEffectorNode
from helpers.arm_constants import (
    DT,
    GRIPPER_JOG_RATE,
    GRIPPER_MAX_ANGLE,
    GRIPPER_MIN_ANGLE,
)


class _Publisher:
    """Minimal publisher stand-in that records message data."""

    def __init__(self):
        self.values = []

    def publish(self, msg):
        self.values.append(msg.data)


class _Log:
    """Logger stand-in for a bare node."""

    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(("info", message))


def _make_node():
    """Build a bare end-effector node with only the fields the tests touch."""
    node = object.__new__(ArmEndEffectorNode)
    node._ArmEndEffectorNode__estop = False
    node._ArmEndEffectorNode__ready = True
    node._ArmEndEffectorNode__measured_gripper = float("nan")
    node._ArmEndEffectorNode__gripper_target = float("nan")
    node._ArmEndEffectorNode__jog_direction = 0.0
    node._ArmEndEffectorNode__jog_until = 0.0
    node._ArmEndEffectorNode__last_gripper_target = None
    node._ArmEndEffectorNode__publish_counter = 0
    node._ArmEndEffectorNode__gripper_angle_publisher = _Publisher()
    node._ArmEndEffectorNode__solenoid_publisher = _Publisher()
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


def _command(node, command):
    node._ArmEndEffectorNode__on_command_received(String(data=command))


def test_fire_solenoid_is_the_only_solenoid_command():
    node = _make_node()
    solenoid = node._ArmEndEffectorNode__solenoid_publisher

    _command(node, "fire_solenoid")
    assert solenoid.values == [True]

    # The removed toggle alias must not fire a second strike.
    _command(node, "toggle_solenoid")
    assert solenoid.values == [True]


def test_gripper_jog_advances_and_clamps():
    node = _make_node()
    node._ArmEndEffectorNode__measured_gripper = 0.0
    node._ArmEndEffectorNode__gripper_target = 0.0

    _command(node, "gripper_down")
    assert node._ArmEndEffectorNode__jog_direction == 1.0
    for _ in range(3):
        node._ArmEndEffectorNode__update_gripper_jog()
    assert node._ArmEndEffectorNode__gripper_target == pytest.approx(
        3 * GRIPPER_JOG_RATE * DT)

    node._ArmEndEffectorNode__gripper_target = GRIPPER_MAX_ANGLE - 0.01
    for _ in range(5):
        node._ArmEndEffectorNode__update_gripper_jog()
    assert node._ArmEndEffectorNode__gripper_target == GRIPPER_MAX_ANGLE


def test_jog_expires_when_the_input_stream_stops():
    node = _make_node()
    node._ArmEndEffectorNode__measured_gripper = 0.0
    node._ArmEndEffectorNode__gripper_target = 0.0

    _command(node, "gripper_down")
    node._ArmEndEffectorNode__jog_until = time.monotonic() - 1.0
    node._ArmEndEffectorNode__update_gripper_jog()

    assert node._ArmEndEffectorNode__jog_direction == 0.0


def test_stop_jog_holds_the_measured_angle():
    node = _make_node()
    node._ArmEndEffectorNode__measured_gripper = 0.3
    node._ArmEndEffectorNode__gripper_target = 0.5
    node._ArmEndEffectorNode__jog_direction = 1.0

    _command(node, "stop_jog")

    assert node._ArmEndEffectorNode__jog_direction == 0.0
    assert node._ArmEndEffectorNode__gripper_target == 0.3


def test_estop_clears_the_jog_and_blocks_commands():
    node = _make_node()
    node._ArmEndEffectorNode__gripper_target = 0.2
    node._ArmEndEffectorNode__jog_direction = 1.0

    node._ArmEndEffectorNode__on_estop_received(Bool(data=True))
    assert node._ArmEndEffectorNode__estop is True
    assert node._ArmEndEffectorNode__jog_direction == 0.0

    _command(node, "fire_solenoid")
    _command(node, "gripper_down")
    assert node._ArmEndEffectorNode__solenoid_publisher.values == []
    assert node._ArmEndEffectorNode__jog_direction == 0.0


def test_readiness_loss_clears_the_jog_and_blocks_motion():
    node = _make_node()
    node._ArmEndEffectorNode__gripper_target = 0.2
    node._ArmEndEffectorNode__jog_direction = 1.0

    node._ArmEndEffectorNode__on_ready_received(Bool(data=False))
    assert node._ArmEndEffectorNode__jog_direction == 0.0

    _command(node, "fire_solenoid")
    _command(node, "gripper_down")
    assert node._ArmEndEffectorNode__solenoid_publisher.values == []
    assert node._ArmEndEffectorNode__jog_direction == 0.0


def test_idle_feedback_tracks_and_clamps_the_measured_angle():
    node = _make_node()

    node._ArmEndEffectorNode__on_gripper_angle_received(Float32(data=0.4))
    assert node._ArmEndEffectorNode__gripper_target == 0.4

    node._ArmEndEffectorNode__on_gripper_angle_received(
        Float32(data=math.pi))
    assert node._ArmEndEffectorNode__gripper_target == GRIPPER_MAX_ANGLE

    node._ArmEndEffectorNode__on_gripper_angle_received(Float32(data=-1.0))
    assert node._ArmEndEffectorNode__gripper_target == GRIPPER_MIN_ANGLE
