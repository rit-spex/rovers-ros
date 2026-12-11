"""Tests for arm telemetry encoding in the telemetry uplink node."""

import math
from types import SimpleNamespace

from basestation import telemetry_uplink_node as uplink


def _make_node():
    """Build a bare uplink node with just the arm fields it touches."""
    node = object.__new__(uplink.TelemetryUplink)
    node._arm_encoders = {
        "ID": 241,
        "arm_base_position": 0,
        "shoulder_position": 0,
        "elbow_position": 0,
        "wrist_bend_position": 0,
        "wrist_twist_position": 0,
        "gripper_position": 0,
        "arm_solenoid_toggle": False,
        "arm_operation_mode": 0,
        "locked_joints": 0,
        "homing_joints": 0,
        "arm_flags": 0,
    }
    node._arm_status = {
        "ID": 246,
        "arm_error_code": 0,
        "arm_error_arg": 0,
        "arm_error_seq": 0,
        "arm_operation_mode": 0,
        "locked_joints": 0,
        "homing_joints": 0,
        "arm_flags": 0,
        "arm_error_message": "",
    }
    node._arm_angles_seen = {
        key: True for key in (
            "arm_base_position",
            "shoulder_position",
            "elbow_position",
            "wrist_bend_position",
            "wrist_twist_position",
        )
    }
    node._arm_pose = {
        "ID": 247,
        "pose_x": 0,
        "pose_y": 0,
        "pose_z": 0,
        "pose_roll": 0,
        "pose_pitch": 0,
        "pose_yaw": 0,
    }
    node._arm_pose_seen = False
    node._arm_action = 0
    node._arm_limit_mode = 0
    node._arm_locked = 0
    node._arm_planar = False
    node._arm_zenith = False
    node._arm_control_source = 0
    node.sent = []
    node._send = lambda packet: node.sent.append(dict(packet))
    return node


def test_angle_setter_converts_radians_to_centi_degrees():
    node = _make_node()
    callback = node._angle_setter(
        node._arm_encoders, "shoulder_position")

    callback(SimpleNamespace(data=math.radians(45.0)))

    assert node._arm_encoders["shoulder_position"] == 4500
    assert node.sent[-1]["shoulder_position"] == 4500


def test_error_setter_unpacks_code_arg_and_sequence():
    node = _make_node()
    callback = node._error_setter(node._arm_status)

    callback(SimpleNamespace(data=(5 << 16) | (7 << 8) | 3))

    assert node._arm_status["arm_error_code"] == 7
    assert node._arm_status["arm_error_arg"] == 3
    assert node._arm_status["arm_error_seq"] == 5


def test_error_reason_is_forwarded_with_arm_status():
    node = _make_node()
    node._last_sent = {}

    node._setter(node._arm_status, "arm_error_message")(
        SimpleNamespace(data="Resting blocked: shoulder or elbow is locked"))

    assert node._arm_status["arm_error_message"] == (
        "Resting blocked: shoulder or elbow is locked")
    assert node.sent[-1]["arm_error_message"] == (
        "Resting blocked: shoulder or elbow is locked")


def test_master_planar_rejection_reaches_arm_status():
    node = _make_node()
    reason = "Planar locked: restricted octant requires planar"

    # The master publishes the reason first, then the packed event.
    node._setter(node._arm_status, "arm_error_message")(
        SimpleNamespace(data=reason))
    node._error_setter(node._arm_status)(
        SimpleNamespace(data=(1 << 16) | (23 << 8)))
    node._refresh_arm_state()

    assert node._arm_status["arm_error_message"] == reason
    assert node._arm_status["arm_error_code"] == 23
    assert node._arm_status["arm_error_arg"] == 0
    assert node._arm_status["arm_error_seq"] == 1
    # The packet carrying the new sequence already has the matching reason,
    # which is what the GUI reads when it refreshes the banner.
    status = [packet for packet in node.sent if packet["ID"] == 246][-1]
    assert status["arm_error_seq"] == 1
    assert status["arm_error_code"] == 23
    assert status["arm_error_message"] == reason


def test_pose_setter_converts_metres_to_centi_inches():
    node = _make_node()
    callback = node._pose_setter(node._arm_pose)

    callback(SimpleNamespace(
        x=0.0254, y=0.0508, z=0.0762,
        roll=math.radians(10.0), pitch=math.radians(-20.0),
        yaw=math.radians(30.0)))

    assert node._arm_pose["pose_x"] == 100
    assert node._arm_pose["pose_y"] == 200
    assert node._arm_pose["pose_z"] == 300
    assert node._arm_pose["pose_roll"] == 1000
    assert node._arm_pose_seen is True


def test_locked_joint_list_is_encoded_as_the_protocol_bitmask():
    node = _make_node()

    node._on_arm_locked(SimpleNamespace(data=[0, 2, 4]))

    assert node._arm_locked == 0b10101
    assert node._arm_encoders["locked_joints"] == 0b10101


def test_refresh_sets_zenith_region_flag_without_a_zenith_action():
    node = _make_node()
    node._arm_zenith = True

    node._refresh_arm_state()

    flags = node._arm_encoders["arm_flags"]
    assert flags & (1 << 7)
    assert node._arm_status["arm_flags"] == flags


def test_refresh_sets_typing_cobot_and_calibration_flag_bits():
    for source, bit in (
            (uplink.CONTROL_TYPING, 10),
            (uplink.CONTROL_COBOT, 9),
            (uplink.CONTROL_CALIBRATION, 11)):
        node = _make_node()
        node._arm_control_source = source

        node._refresh_arm_state()

        flags = node._arm_encoders["arm_flags"]
        assert flags & (1 << bit)
        assert node._arm_status["arm_flags"] == flags


def test_refresh_clears_mode_flags_for_teleop():
    node = _make_node()
    node._arm_control_source = uplink.CONTROL_COBOT
    node._refresh_arm_state()

    node._arm_control_source = 1  # teleop
    node._refresh_arm_state()

    flags = node._arm_encoders["arm_flags"]
    assert not flags & ((1 << 9) | (1 << 10) | (1 << 11))


def test_refresh_sets_action_and_master_flag_bits():
    node = _make_node()
    node._arm_action = uplink.ACTION_RESTING
    node._arm_planar = True
    node._arm_locked = 0b10101
    node._arm_limit_mode = 3

    node._refresh_arm_state()

    flags = node._arm_encoders["arm_flags"]
    assert flags & (1 << 2)  # flipped limit mode
    assert flags & (1 << 3)  # planar
    assert flags & (1 << 8)  # resting
    assert node._arm_encoders["locked_joints"] == 0b10101
    assert node._arm_status["arm_flags"] == flags
    assert node._arm_status["arm_operation_mode"] == 3
