"""Tests for the simulated arm's hardware target envelope."""

import math

from helpers.arm_constants import ArmJoint, hardware_angle_limits
from rover_simulation.arm_sim_node import (
    HOMING_TARGET,
    TICK_LIMITS,
    angle_to_ticks,
    startup_target_angles,
    ticks_to_angle,
)

SHOULDER = 1
ELBOW = 2


def test_deterministic_startup_targets_home_not_the_measured_pose():
    """A slow controller start must not latch the gravity sag as home."""
    assert startup_target_angles(False) == list(HOMING_TARGET) + [0.0]


def _inside(ticks, index, tick_limits):
    """True when *ticks* lies inside the ordered tick window."""
    low, high = tick_limits[index]
    return low <= ticks <= high


def test_hardware_envelope_accepts_the_resting_push_points():
    # The gate clamps to the resting mode; the hardware envelope must still
    # accept the push targets, including the shoulder stall and backoff.
    for index, angle in (
        (SHOULDER, math.radians(-15.0)),
        (ELBOW, math.radians(165.0)),
        (SHOULDER, math.radians(-10.0)),
        (SHOULDER, math.radians(-9.5)),
    ):
        assert _inside(
            angle_to_ticks(index, angle), index, TICK_LIMITS)


def test_hardware_envelope_matches_the_shared_limits():
    # The simulator and arm_hardware_node must use the same envelope.
    for index in range(len(ArmJoint)):
        lower, upper = hardware_angle_limits(ArmJoint(index))
        ticks = (
            angle_to_ticks(index, lower),
            angle_to_ticks(index, upper),
        )
        assert TICK_LIMITS[index] == (min(ticks), max(ticks))


def test_hardware_envelope_reaches_the_expected_stall_points():
    # The widened windows (converted back through the calibration) cover the
    # expected stall region on both sides of the normal limits.
    elbow_low_rad = ticks_to_angle(ELBOW, TICK_LIMITS[ELBOW][0])
    elbow_high_rad = ticks_to_angle(ELBOW, TICK_LIMITS[ELBOW][1])
    elbow_min = min(elbow_low_rad, elbow_high_rad)
    elbow_max = max(elbow_low_rad, elbow_high_rad)
    assert elbow_min <= math.radians(-135.0)
    assert elbow_max >= math.radians(160.0)
    shoulder_min = min(
        ticks_to_angle(SHOULDER, TICK_LIMITS[SHOULDER][0]),
        ticks_to_angle(SHOULDER, TICK_LIMITS[SHOULDER][1]))
    assert shoulder_min <= math.radians(-10.0)
