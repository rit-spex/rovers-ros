"""Tests for the simulated drive motor deadzone."""

import pytest
from geometry_msgs.msg import Twist

from constants import geometry
from rover_simulation.drivebase_sim_node import apply_motor_deadzone

SEPARATION = geometry.WHEEL_PARALLEL_AXIS_DISTANCE_M
DEADZONE = 0.02


def make_twist(linear: float = 0.0, angular: float = 0.0) -> Twist:
    twist = Twist()
    twist.linear.x = linear
    twist.angular.z = angular
    return twist


def test_zero_command_stays_zero():
    result = apply_motor_deadzone(
        make_twist(), SEPARATION, DEADZONE)
    assert result.linear.x == 0.0
    assert result.angular.z == 0.0


def test_small_linear_command_is_stopped():
    result = apply_motor_deadzone(
        make_twist(linear=DEADZONE / 2.0), SEPARATION, DEADZONE)
    assert result.linear.x == 0.0
    assert result.angular.z == 0.0


def test_linear_command_above_deadzone_passes():
    result = apply_motor_deadzone(
        make_twist(linear=4 * DEADZONE), SEPARATION, DEADZONE)
    assert result.linear.x == pytest.approx(4 * DEADZONE)
    assert result.angular.z == pytest.approx(0.0)


def test_small_rotation_is_stopped():
    # Pure rotation: the wheel speeds are +/- angular * separation / 2.
    angular = DEADZONE / SEPARATION
    result = apply_motor_deadzone(
        make_twist(angular=angular), SEPARATION, DEADZONE)
    assert result.linear.x == 0.0
    assert result.angular.z == 0.0


def test_one_wheel_below_deadzone_only_clamps_that_wheel():
    # Split the command into per-wheel speeds and verify only the wheel that
    # stayed below the deadzone was rounded to zero.
    linear = 0.02
    angular = 0.05
    half_separation = SEPARATION / 2.0
    left = linear - angular * half_separation
    right = linear + angular * half_separation
    assert left < DEADZONE < right

    result = apply_motor_deadzone(
        make_twist(linear=linear, angular=angular), SEPARATION, DEADZONE)
    assert result.linear.x == pytest.approx(right / 2.0)
    assert result.angular.z == pytest.approx(right / SEPARATION)


def test_disabled_deadzone_leaves_the_command_alone():
    twist = make_twist(linear=0.001, angular=0.001)
    assert apply_motor_deadzone(twist, SEPARATION, 0.0) is twist
