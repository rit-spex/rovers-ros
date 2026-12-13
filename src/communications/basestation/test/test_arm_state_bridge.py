"""Tests for arm-state key translation in the basestation node."""

from basestation.basestation_node import (
    ARM_STATE_HELD,
    ARM_STATE_JUST_PRESSED,
    ARM_STATE_JUST_RELEASED,
    arm_command_for,
)


def test_just_pressed_maps_edge_actions():
    assert arm_command_for("flip", ARM_STATE_JUST_PRESSED) == "flip"
    assert arm_command_for("rest", ARM_STATE_JUST_PRESSED) == "toggle_resting"
    assert arm_command_for("cobot", ARM_STATE_JUST_PRESSED) == "cobot"
    assert arm_command_for("typing", ARM_STATE_JUST_PRESSED) == "typing"
    assert arm_command_for(
        "calibration", ARM_STATE_JUST_PRESSED) == "calibration"
    assert arm_command_for(
        "toggle_joint_lock_2", ARM_STATE_JUST_PRESSED
    ) == "toggle_joint_lock:2"
    assert arm_command_for(
        "solenoid_strike", ARM_STATE_JUST_PRESSED
    ) == "fire_solenoid"


def test_held_state_only_repeats_hold_to_run_actions():
    assert arm_command_for("home", ARM_STATE_HELD) == "home"
    assert arm_command_for("gripper_up", ARM_STATE_HELD) == "gripper_up"
    assert arm_command_for("flip", ARM_STATE_HELD) is None


def test_release_state_pauses_or_stops_hold_to_run_actions():
    assert arm_command_for("flip", ARM_STATE_JUST_RELEASED) == "flip_release"
    assert arm_command_for(
        "home_joint_3", ARM_STATE_JUST_RELEASED
    ) == "home_release"
    assert arm_command_for("rest", ARM_STATE_JUST_RELEASED) is None
    # Zenith is hold-to-run: key-up stops the drive and holds the achieved
    # pose, matching the new-arm-4 behaviour.
    assert arm_command_for(
        "zenith", ARM_STATE_JUST_RELEASED) == "zenith_release"


def test_legacy_mode_keys_keep_their_new_arm_4_mapping():
    assert arm_command_for(
        "position_drive", ARM_STATE_JUST_PRESSED) == "position_drive"
    assert arm_command_for(
        "joint_drive", ARM_STATE_JUST_PRESSED) == "joint_drive"
    assert arm_command_for(
        "guide_orientation", ARM_STATE_JUST_PRESSED) == "guide_orientation"
    assert arm_command_for(
        "toggle_position_lock",
        ARM_STATE_JUST_PRESSED) == "toggle_position_lock"
    assert arm_command_for(
        "toggle_orientation_lock",
        ARM_STATE_JUST_PRESSED) == "toggle_orientation_lock"
