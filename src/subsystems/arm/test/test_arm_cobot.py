"""Tests for the co-bot admittance controller."""

import math
import time

import pytest
from std_msgs.msg import UInt8

from arm_cobot.arm_cobot_node import ArmCobotNode
from helpers.arm_constants import (
    COBOT_DEFLECTION_LIMIT_RAD,
    COBOT_TORQUE_DEADBAND_NM,
    DT,
    ArmControlSource,
    ArmLimitMode,
)
from helpers.gravity import GravityModel

HOME = [0.0, math.pi / 4, -math.pi / 4, 0.0, 0.0]


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _Log:
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(("info", message))

    def warning(self, message):
        self.messages.append(("warning", message))


def _node(external_nm=(0.0, 0.0, 0.0)):
    node = object.__new__(ArmCobotNode)
    node._ArmCobotNode__model = GravityModel()
    node._ArmCobotNode__model_ready = True
    node._ArmCobotNode__source = ArmControlSource.COBOT
    node._ArmCobotNode__ready = True
    node._ArmCobotNode__estop = False
    node._ArmCobotNode__limit_mode = ArmLimitMode.FULL_RANGE
    node._ArmCobotNode__locked = [False] * 5
    node._ArmCobotNode__measured = list(HOME)
    node._ArmCobotNode__torque = [
        value + external * node._ArmCobotNode__model.raw_per_nm
        for value, external in zip(
            node._ArmCobotNode__model.raw_torque(HOME), external_nm)
    ]
    node._ArmCobotNode__torque_at = [time.monotonic()] * 3
    node._ArmCobotNode__active = True
    node._ArmCobotNode__latched_off = False
    node._ArmCobotNode__q_ref = list(HOME)
    node._ArmCobotNode__start_angles = list(HOME)
    node._ArmCobotNode__filtered_torque = [0.0] * 3
    node._ArmCobotNode__last_tick = time.monotonic() - DT
    node._ArmCobotNode__not_ready_since = None
    node._ArmCobotNode__reseed_on_ready = False
    node._ArmCobotNode__pose_publisher = _Publisher()
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


def test_positive_external_torque_moves_the_joint_forward():
    """A positive residual moves the virtual reference positive."""
    node = _node(external_nm=(0.0, 5.0, 0.0))
    before = node._ArmCobotNode__q_ref[1]

    node._ArmCobotNode__update()

    assert node._ArmCobotNode__q_ref[1] > before
    assert node._ArmCobotNode__q_ref[0] == pytest.approx(HOME[0])
    assert node._ArmCobotNode__pose_publisher.messages


def test_torque_inside_the_deadband_does_not_move():
    """A residual below the deadband leaves the reference unchanged."""
    node = _node(external_nm=(0.0, COBOT_TORQUE_DEADBAND_NM * 0.5, 0.0))
    before = list(node._ArmCobotNode__q_ref)

    node._ArmCobotNode__update()

    assert node._ArmCobotNode__q_ref == pytest.approx(before)


def test_estop_stops_and_latches_off():
    """E-stop stops the loop and requires a fresh toggle."""
    node = _node(external_nm=(0.0, 5.0, 0.0))
    node._ArmCobotNode__estop = True

    node._ArmCobotNode__update()

    assert not node._ArmCobotNode__active
    assert node._ArmCobotNode__latched_off
    assert not node._ArmCobotNode__pose_publisher.messages


def test_brief_readiness_gap_holds_instead_of_latching_off():
    node = _node(external_nm=(0.0, 5.0, 0.0))
    node._ArmCobotNode__ready = False
    node._ArmCobotNode__not_ready_since = time.monotonic()

    node._ArmCobotNode__update()

    assert node._ArmCobotNode__active
    assert not node._ArmCobotNode__pose_publisher.messages


def test_long_readiness_gap_latches_off():
    node = _node(external_nm=(0.0, 5.0, 0.0))
    node._ArmCobotNode__ready = False
    node._ArmCobotNode__not_ready_since = time.monotonic() - 10.0

    node._ArmCobotNode__update()

    assert not node._ArmCobotNode__active
    assert node._ArmCobotNode__latched_off


def test_stale_torque_stops_and_latches_off():
    """Stale torque feedback stops the loop and latches off."""
    node = _node(external_nm=(0.0, 5.0, 0.0))
    node._ArmCobotNode__torque_at = [0.0] * 3

    node._ArmCobotNode__update()

    assert not node._ArmCobotNode__active
    assert node._ArmCobotNode__latched_off


def test_compliance_window_is_thirty_degrees_from_entry():
    """Each primary joint stays inside +/-30 degrees of the entry pose."""
    node = _node()
    node._ArmCobotNode__q_ref[1] = (
        HOME[1] + COBOT_DEFLECTION_LIMIT_RAD + math.radians(10.0))
    node._ArmCobotNode__q_ref[2] = (
        HOME[2] - COBOT_DEFLECTION_LIMIT_RAD - math.radians(10.0))

    node._ArmCobotNode__clamp_reference()

    assert node._ArmCobotNode__q_ref[1] == pytest.approx(
        HOME[1] + COBOT_DEFLECTION_LIMIT_RAD)
    assert node._ArmCobotNode__q_ref[2] == pytest.approx(
        HOME[2] - COBOT_DEFLECTION_LIMIT_RAD)


def test_reentering_mode_resets_the_compliance_window():
    """Toggling co-bot off and on re-centres the window on the new pose."""
    node = _node()
    new_home = list(HOME)
    new_home[1] += math.radians(10.0)
    node._ArmCobotNode__measured = new_home

    node._ArmCobotNode__on_control_source(UInt8(data=1))
    node._ArmCobotNode__on_control_source(UInt8(data=5))

    assert node._ArmCobotNode__active
    assert node._ArmCobotNode__start_angles == pytest.approx(new_home)
    assert node._ArmCobotNode__q_ref == pytest.approx(new_home)


def test_reference_is_clamped_to_the_active_limit_mode():
    """The virtual reference never escapes the active limit mode."""
    node = _node(external_nm=(0.0, 200.0, 0.0))
    node._ArmCobotNode__limit_mode = ArmLimitMode.PLANAR

    node._ArmCobotNode__update()

    # PLANAR locks the base and bounds the shoulder to 0..pi.
    assert node._ArmCobotNode__q_ref[1] <= math.pi
    assert node._ArmCobotNode__q_ref[0] == pytest.approx(HOME[0])


def test_locked_joint_stays_at_the_measured_angle():
    """A locked joint is held at its measured angle."""
    node = _node(external_nm=(5.0, 5.0, 5.0))
    node._ArmCobotNode__locked[1] = True

    node._ArmCobotNode__update()

    assert node._ArmCobotNode__q_ref[1] == pytest.approx(HOME[1])


def test_entry_seeds_the_reference_from_the_measured_pose():
    """Entering the mode seeds the reference without a jump."""
    node = _node()
    node._ArmCobotNode__active = False

    node._ArmCobotNode__try_start()

    assert node._ArmCobotNode__active
    assert node._ArmCobotNode__q_ref == pytest.approx(HOME)
