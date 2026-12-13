"""Tests for the arm sniffer formatting helpers."""

from arm_sniffer.arm_sniffer_node import (
    format_angle,
    format_joint_age,
    format_locked_joints,
)
from helpers.arm_constants import ARM_JOINT_NAMES, FEEDBACK_TIMEOUT_SEC


def test_format_angle_uses_degrees_and_waiting_marker():
    assert format_angle(None) == "waiting"
    assert format_angle(0.0).strip() == "0.00"
    assert format_angle(1.5707963267948966).strip() == "90.00"


def test_format_joint_age_marks_samples_past_the_feedback_timeout():
    assert format_joint_age(None) == "waiting"
    assert format_joint_age(0.04) == "0.04"
    assert format_joint_age(FEEDBACK_TIMEOUT_SEC + 0.1).endswith("*")


def test_format_locked_joints_expands_and_handles_empty():
    names = list(ARM_JOINT_NAMES)
    assert format_locked_joints(None, names) == "waiting"
    assert format_locked_joints([], names) == "none"
    assert format_locked_joints([0, 2], names) == "base, elbow"
    assert format_locked_joints([99], names) == "none"
