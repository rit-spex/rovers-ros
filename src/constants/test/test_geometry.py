"""Tests for the shared robot geometry constants."""

import pytest

from constants import geometry


def test_arm_linkage_lengths_match_the_chain_symbols():
    """The arm chain symbols and metre lengths agree."""
    assert geometry.A0 == geometry.ARM_LINKAGE_LENGTHS["base_height"]
    assert geometry.A1 == geometry.ARM_LINKAGE_LENGTHS["upper_arm"]
    assert geometry.A2 == geometry.ARM_LINKAGE_LENGTHS["forearm"]
    assert geometry.A3 == geometry.ARM_LINKAGE_LENGTHS["gripper"]
    assert geometry.ARM_LINKAGE_LENGTHS_M["gripper"] == pytest.approx(
        geometry.ARM_GRIPPER_IN * geometry.METERS_PER_INCH)
    assert geometry.ARM_BASE_HEIGHT_M == pytest.approx(
        geometry.ARM_LINKAGE_LENGTHS_M["base_height"])
    assert geometry.ARM_UPPER_ARM_M == pytest.approx(
        geometry.ARM_LINKAGE_LENGTHS_M["upper_arm"])
    assert geometry.ARM_FOREARM_M == pytest.approx(
        geometry.ARM_LINKAGE_LENGTHS_M["forearm"])
    assert geometry.ARM_GRIPPER_M == pytest.approx(
        geometry.ARM_LINKAGE_LENGTHS_M["gripper"])


def test_wheel_geometry_converts_to_si():
    """Wheel dimensions convert from inches to metres."""
    assert geometry.WHEEL_DIAMETER_M == pytest.approx(12.3 * 0.0254)
    assert geometry.WHEEL_RADIUS_M == pytest.approx(
        geometry.WHEEL_DIAMETER_M / 2.0)
    assert geometry.WHEEL_PARALLEL_AXIS_DISTANCE_M == pytest.approx(
        geometry.WHEEL_PARALLEL_AXIS_DISTANCE_IN * 0.0254)
    assert geometry.WHEEL_PERPENDICULAR_CENTER_DISTANCE_M == pytest.approx(
        geometry.WHEEL_PERPENDICULAR_CENTER_DISTANCE_IN * 0.0254)


def test_chassis_geometry_converts_to_si():
    """Chassis dimensions, size tuple, and centre height agree."""
    assert geometry.CHASSIS_LENGTH_M == pytest.approx(
        geometry.CHASSIS_LENGTH_IN * geometry.METERS_PER_INCH)
    assert geometry.CHASSIS_WIDTH_M == pytest.approx(
        geometry.CHASSIS_WIDTH_IN * geometry.METERS_PER_INCH)
    assert geometry.CHASSIS_HEIGHT_M == pytest.approx(
        geometry.CHASSIS_HEIGHT_MM / 1000.0)
    assert geometry.CHASSIS_SIZE_M == pytest.approx((
        geometry.CHASSIS_LENGTH_M,
        geometry.CHASSIS_WIDTH_M,
        geometry.CHASSIS_HEIGHT_M,
    ))
    # The bottom sits BELOW the axle plane, so the centre is half a box
    # above that bottom (half height minus the measured axle drop).
    assert geometry.CHASSIS_CENTER_Z_M == pytest.approx(
        geometry.CHASSIS_HEIGHT_M / 2.0
        - geometry.WHEEL_AXLE_TO_CHASSIS_BOTTOM_M)
    assert geometry.CHASSIS_GROUND_CLEARANCE_M == pytest.approx(
        geometry.WHEEL_RADIUS_M - geometry.WHEEL_AXLE_TO_CHASSIS_BOTTOM_M)
    assert 0.13 <= geometry.CHASSIS_GROUND_CLEARANCE_M <= 0.15
    assert geometry.CHASSIS_LENGTH_M / geometry.CHASSIS_WIDTH_M == \
        pytest.approx(1.6, rel=0.05)


def test_wheel_width_converts_both_ways():
    """The metric wheel width round-trips through inches."""
    assert geometry.WHEEL_WIDTH_M == pytest.approx(
        geometry.WHEEL_WIDTH_MM / 1000.0)
    assert geometry.WHEEL_WIDTH_IN == pytest.approx(
        geometry.WHEEL_WIDTH_M / geometry.METERS_PER_INCH)


def test_suspension_type_is_differential():
    """The simulated rover keeps the CAD differential suspension."""
    assert geometry.SUSPENSION_TYPE == "differential"
