"""Tests for the master-owned limit-mode and joint-lock policy."""

import math

from helpers.arm_constants import (
    ACTION_ACTIVE_IDLE,
    ACTION_ACTIVE_RESTING,
    ACTION_ACTIVE_ZENITH,
    BACK_HIGH,
    FRONT_HIGH,
    FRONT_LOW,
    BACK_LOW,
    ArmLimitMode,
    HOMING_TARGET,
    PICK_AND_PLACE_LIMITS,
)
from helpers.regions import octant_from_position
from helpers.state_policy import ArmPolicy
from helpers.limit_policy import limit_mode_limits


def test_default_policy_is_normal_pick_and_place():
    policy = ArmPolicy()
    assert policy.mode() == ArmLimitMode.PNP_NORMAL
    assert policy.limits() == [
        tuple(pair) for pair in PICK_AND_PLACE_LIMITS
    ]
    assert policy.operator_lock_mask() == 0


def test_startup_inference_keeps_a_flipped_pose_flipped():
    policy = ArmPolicy()
    flipped = [0.0, math.radians(135.0), math.radians(45.0), 0.0, 0.0]

    assert policy.sync(flipped)
    assert policy.flipped
    assert not policy.planar
    assert policy.mode() == ArmLimitMode.PNP_FLIPPED
    assert not policy.sync(flipped)


def test_planar_requires_the_base_band():
    policy = ArmPolicy()
    angles = [math.radians(10.0), 0.5, -0.5, 0.0, 0.0]

    ok, reason = policy.toggle_planar(angles)

    assert not ok
    assert "planar" in reason.lower()
    assert not policy.planar


def test_planar_accepts_a_pose_at_the_wrist_stop():
    # Measured angles round through radians <-> ticks, so a legal pose at
    # the wrist-twist stop can read a few ULPs past +45 deg.
    policy = ArmPolicy()
    angles = [0.0, 0.7018406987190247, -1.1430145502090454,
              -0.5102038979530334, math.pi / 4 + 2e-8]

    ok, reason = policy.toggle_planar(angles)

    assert ok, reason
    assert policy.planar


def test_planar_rejection_names_the_offending_joint_group():
    policy = ArmPolicy()
    angles = [0.0, math.radians(40.0), math.radians(-65.0), 0.0,
              math.radians(50.0)]

    ok, reason = policy.toggle_planar(angles)

    assert not ok
    assert "base" not in reason.lower()
    assert "shoulder" in reason.lower() or "wrists" in reason.lower()
    assert not policy.planar


def test_joint_lock_is_allowed_while_resting_and_blocked_for_zenith_ends():
    policy = ArmPolicy()

    # Locks are absolute; resting does not get a special unlock policy.
    assert policy.toggle_joint_lock(0, ACTION_ACTIVE_RESTING)[0] is True
    assert policy.locked[0] is True
    assert policy.toggle_joint_lock(
        0, ACTION_ACTIVE_ZENITH)[0] is False
    # A non-base, non-twist joint is still lockable in zenith.
    assert policy.toggle_joint_lock(1, ACTION_ACTIVE_ZENITH)[0] is True


def test_effective_locks_preserve_resting_and_force_zenith_ends():
    policy = ArmPolicy()
    policy.locked[2] = True

    assert policy.effective_locks(ACTION_ACTIVE_IDLE) == policy.locked
    assert policy.effective_locks(ACTION_ACTIVE_RESTING) == policy.locked
    zenith = policy.effective_locks(ACTION_ACTIVE_ZENITH)
    assert zenith[0] is True
    assert zenith[-1] is True
    assert zenith[2] is True


def test_zenith_region_locks_the_base_without_locking_the_twist():
    policy = ArmPolicy()

    region = policy.effective_locks(
        ACTION_ACTIVE_IDLE, zenith_region=True)

    assert region[0] is True
    assert region[-1] is False


def test_full_range_is_an_action_limit_mode():
    assert limit_mode_limits(ArmLimitMode.FULL_RANGE)


def test_octant_from_position_covers_all_eight_octants():
    assert octant_from_position([0.0, 10.0, 5.0]) == 1
    assert octant_from_position([10.0, 0.0, 5.0]) == 2
    assert octant_from_position([0.0, -10.0, 5.0]) == 3
    assert octant_from_position([-10.0, 0.0, 5.0]) == 4
    assert octant_from_position([0.0, 10.0, -5.0]) == 5
    assert octant_from_position([10.0, 0.0, -5.0]) == 6
    assert octant_from_position([0.0, -10.0, -5.0]) == 7
    assert octant_from_position([-10.0, 0.0, -5.0]) == 8
    # The z = 0 boundary belongs to the high octants.
    assert octant_from_position([0.0, 10.0, 0.0]) == 1


def test_planar_cannot_be_left_in_a_restricted_octant():
    policy = ArmPolicy()
    policy.planar = True

    ok, reason = policy.toggle_planar(HOMING_TARGET, octant=BACK_HIGH)

    assert not ok
    assert "restricted octant" in reason
    assert policy.planar

    ok, _ = policy.toggle_planar(HOMING_TARGET, octant=FRONT_HIGH)
    assert ok
    assert not policy.planar


def test_planar_side_changes_are_refused_in_a_restricted_octant():
    policy = ArmPolicy()
    policy.planar = True

    assert not policy.set_pnp_normal(
        HOMING_TARGET, octant=FRONT_LOW)[0]
    assert not policy.toggle_flipped(
        HOMING_TARGET, octant=BACK_LOW)[0]
    assert policy.planar


def test_startup_inference_uses_the_measured_octant():
    policy = ArmPolicy()
    angles = [0.0, math.radians(100.0), math.radians(60.0), 0.0, 0.0]

    assert policy.sync(angles, octant=BACK_HIGH)

    assert policy.planar
    assert policy.flipped
