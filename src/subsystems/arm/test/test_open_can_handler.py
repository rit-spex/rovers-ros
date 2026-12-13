"""Tests for OpenCAN SDO framing and decoding."""

import math

import pytest

from helpers.arm_constants import (
    ArmJoint,
    ARM_MOTOR_PARAMS,
    JOINT_MESSAGE_IDS,
    MOTOR_IP_JOINTS,
    MOTOR_PROFILE_ACCEL_RAD_S2,
    MOTOR_PROFILE_MODE,
    MOTOR_PP_PROFILE_MODE,
)
from arm_hardware.open_can_handler import OPEN_CAN, OpenCanHandler
from constants.CAN_constants import CAN_MESSAGE_IDS, TEENSY_CAN_MESSAGES


class _Logger:
    def __init__(self):
        self.messages = []

    def error(self, message):
        self.messages.append(message)

    def warning(self, message):
        self.messages.append(message)


class _Node:
    def __init__(self):
        self.logger = _Logger()
        self.sent = None
        self.published = []

    def get_logger(self):
        return self.logger

    def publish_can(self, message):
        self.sent = message
        self.published.append(message)
        return True


def _reply(message_type, object_index, value, size, subindex=0):
    """Build a drive-to-host SDO upload response from the READ template."""
    template = TEENSY_CAN_MESSAGES[CAN_MESSAGE_IDS.READ_BASE]
    message = type(template)(
        id=template.id,
        name=template.name,
        subsystem=template.subsystem,
        signals={
            name: type(signal)(signal.type, signal.default_value)
            for name, signal in template.signals.items()
        },
        isforJetson=template.isforJetson,
    )
    lsb, msb = OPEN_CAN.index_bytes(object_index)
    message.signals["MESSAGE_TYPE"].set_value(message_type)
    message.signals["OPCODE_LSB"].set_value(lsb)
    message.signals["OPCODE_MSB"].set_value(msb)
    message.signals["EMPTY"].set_value(subindex)
    for byte in range(size):
        message.signals[f"DATA{byte + 1}"].set_value(
            (value >> (8 * byte)) & 0xFF)
    return message


def _payload(message):
    return [message.signals[f"DATA{i}"].value for i in range(1, 5)]


def test_send_angle_writes_target_position():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.BASE, 0.5)

    params = ARM_MOTOR_PARAMS[ArmJoint.BASE]
    ticks = int(0.5 * params.ticks_per_rad) + params.tick_offset
    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0x7A
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message) == [
        (ticks >> (8 * byte)) & 0xFF for byte in range(4)]


def test_hold_position_writes_the_measured_angle_as_target():
    """The E-stop hold uses the same target-position write as a move."""
    node = _Node()
    handler = OpenCanHandler(node)
    handler.hold_position(ArmJoint.BASE, 0.25)

    params = ARM_MOTOR_PARAMS[ArmJoint.BASE]
    ticks = int(0.25 * params.ticks_per_rad) + params.tick_offset
    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0x7A
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message) == [
        (ticks >> (8 * byte)) & 0xFF for byte in range(4)]


def test_set_velocity_writes_target_velocity_object():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_velocity(ArmJoint.BASE, 1234)

    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0xFF
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message) == [0xD2, 0x04, 0x00, 0x00]


def test_request_voltage_uses_the_upload_object():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.request_voltage()

    assert len(node.published) == len(JOINT_MESSAGE_IDS)
    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.READ_REQUEST)
    assert message.signals["OPCODE_LSB"].value == 0x79
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message) == [0, 0, 0, 0]


def test_request_can_target_one_motor():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.request_voltage(ArmJoint.ELBOW)

    assert len(node.published) == 1
    message = node.sent
    assert message.id == JOINT_MESSAGE_IDS[ArmJoint.ELBOW]
    assert message.signals["OPCODE_LSB"].value == 0x79
    assert message.signals["OPCODE_MSB"].value == 0x60


def test_request_health_asks_for_status_and_error_everywhere():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.request_health()

    assert len(node.published) == 2 * len(JOINT_MESSAGE_IDS)
    indices = {
        message.signals["OPCODE_LSB"].value
        | (message.signals["OPCODE_MSB"].value << 8)
        for message in node.published
    }
    assert indices == {0x6041, 0x603F}


def test_set_controlword_for_writes_the_raw_value():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_controlword_for(ArmJoint.BASE, 0x0086)

    message = node.sent
    assert message.id == JOINT_MESSAGE_IDS[ArmJoint.BASE]
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_2)
    assert message.signals["OPCODE_LSB"].value == 0x40
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message) == [0x86, 0x00, 0x00, 0x00]


def test_request_profile_diagnostics_asks_for_mode_and_modes_bitmask():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.request_profile_diagnostics()

    assert len(node.published) == 2 * len(JOINT_MESSAGE_IDS)
    indices = {
        message.signals["OPCODE_LSB"].value
        | (message.signals["OPCODE_MSB"].value << 8)
        for message in node.published
    }
    assert indices == {0x6061, 0x6502}


def test_decode_supported_modes_reads_the_bitmask():
    handler = OpenCanHandler(_Node())
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        0x6502,
        0b0100_0111,
        2,
    )
    assert handler.decode_supported_modes(message) == 0b0100_0111


def test_describe_supported_modes_lists_the_advertised_modes():
    text = OPEN_CAN.describe_supported_modes(0b0100_0111)
    assert "Profile Position" in text
    assert "Interpolated Position" in text
    assert "Torque" not in text


def test_request_object_can_read_a_vendor_subindex():
    node = _Node()
    handler = OpenCanHandler(node)
    assert handler.request_object(ArmJoint.BASE, 0x2004, subindex=2)

    message = node.sent
    assert message.signals["OPCODE_LSB"].value == 0x04
    assert message.signals["OPCODE_MSB"].value == 0x20
    assert message.signals["EMPTY"].value == 2


def test_request_and_decode_use_the_same_signal():
    node = _Node()
    handler = OpenCanHandler(node)
    assert handler.request(ArmJoint.BASE, OPEN_CAN.ID.READ_TORQUE)

    message = node.sent
    assert message.signals["OPCODE_LSB"].value == 0x77
    assert message.signals["OPCODE_MSB"].value == 0x60

    reply = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        OPEN_CAN.OBJECT.TORQUE_ACTUAL,
        -250,
        2,
    )
    assert handler.decode(OPEN_CAN.ID.READ_TORQUE, reply) == -250
    assert handler.decode(OPEN_CAN.ID.READ_VOLTAGE, reply) is None


def test_decode_position_matches_the_tick_calibration():
    handler = OpenCanHandler(_Node())
    params = ARM_MOTOR_PARAMS[ArmJoint.BASE]
    ticks = int(0.72 * params.ticks_per_rad) + params.tick_offset
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.POSITION_ACTUAL,
        ticks,
        4,
    )
    angle = handler.decode_angle(ArmJoint.BASE, message)
    # One tick of quantization is the most the encode/decode round trip can
    # lose, so compare at tick resolution rather than sub-tick precision.
    assert angle == pytest.approx(0.72, abs=1.0 / abs(params.ticks_per_rad))


def test_decode_velocity_converts_ticks_per_second_to_radians():
    handler = OpenCanHandler(_Node())
    params = ARM_MOTOR_PARAMS[ArmJoint.BASE]
    velocity_ticks = int(0.5 * params.ticks_per_rad)
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.VELOCITY_ACTUAL,
        velocity_ticks,
        4,
    )
    velocity = handler.decode_velocity(ArmJoint.BASE, message)
    # One tick of quantization is the most the round trip can lose.
    assert velocity == pytest.approx(
        0.5, abs=1.0 / abs(params.ticks_per_rad))


def test_decode_velocity_rejects_a_different_object():
    handler = OpenCanHandler(_Node())
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.POSITION_ACTUAL,
        1234,
        4,
    )
    assert handler.decode_velocity(ArmJoint.BASE, message) is None


def test_decode_torque_is_signed_per_mille():
    handler = OpenCanHandler(_Node())
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        OPEN_CAN.OBJECT.TORQUE_ACTUAL,
        -250,
        2,
    )
    assert handler.decode_torque(message) == -250


def test_decode_voltage_is_millivolts():
    handler = OpenCanHandler(_Node())
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        OPEN_CAN.OBJECT.DC_LINK_VOLTAGE,
        3600,
        2,
    )
    assert handler.decode_voltage_mv(message) == 3600


def test_decode_rejects_a_different_object():
    handler = OpenCanHandler(_Node())
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        OPEN_CAN.OBJECT.TORQUE_ACTUAL,
        100,
        2,
    )
    assert handler.decode_voltage_mv(message) is None


def test_decode_accepts_unspecified_size_response():
    handler = OpenCanHandler(_Node())
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4_UNSPECIFIED,
        OPEN_CAN.OBJECT.TORQUE_ACTUAL,
        -250,
        4,
    )
    assert handler.decode(OPEN_CAN.ID.READ_TORQUE, message) == -250


def test_decode_raw_can_use_unsigned_and_check_subindex():
    handler = OpenCanHandler(_Node())
    message = _reply(OPEN_CAN.MESSAGE_TYPE.READ_2, 0x2004, 0xFFFF, 2,
                     subindex=2)
    assert handler.decode_raw(
        message, 0x2004, signed=False, subindex=2) == 65535
    assert handler.decode_raw(message, 0x2004, subindex=2) == -1
    assert handler.decode_raw(message, 0x2004, subindex=1) is None


def test_abort_response_is_logged():
    node = _Node()
    handler = OpenCanHandler(node)
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.ABORT,
        OPEN_CAN.OBJECT.TORQUE_ACTUAL,
        0x06020000,
        4,
    )
    assert handler.decode(OPEN_CAN.ID.READ_TORQUE, message) is None
    assert any("SDO abort" in text for text in node.logger.messages)


def test_invalid_motor_is_rejected():
    node = _Node()
    handler = OpenCanHandler(node)
    assert not handler.request(
        ArmJoint.WRIST_BEND, OPEN_CAN.ID.READ_TORQUE)
    handler.send_angle(ArmJoint.WRIST_BEND, 0.1)
    assert node.sent is None
    assert node.logger.messages


def test_non_finite_angle_is_rejected():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.BASE, float("nan"))
    assert node.sent is None
    assert node.logger.messages


def test_send_angle_rejects_a_full_turn():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.BASE, math.tau)
    assert node.sent is None
    assert any("360" in text for text in node.logger.messages)

    handler.send_angle(ArmJoint.BASE, -math.tau - 0.1)
    assert node.sent is None


def test_send_angle_allows_a_target_inside_the_calibrated_window():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.SHOULDER, 0.5)
    assert node.sent is not None


def test_send_angle_rejects_a_target_outside_the_calibrated_window():
    node = _Node()
    handler = OpenCanHandler(node)
    # -0.01 rad is within +/-360 deg but below the shoulder's 2-degree limit.
    handler.send_angle(ArmJoint.SHOULDER, -0.01)
    assert node.sent is None
    assert any(
        "calibrated window" in text for text in node.logger.messages)


def test_set_mode_writes_one_byte_to_0x6060():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_mode(ArmJoint.BASE, MOTOR_PROFILE_MODE)

    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_1)
    assert message.signals["OPCODE_LSB"].value == 0x60
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message) == [MOTOR_PROFILE_MODE, 0, 0, 0]


def test_set_profile_acceleration_writes_ticks_to_0x6083():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_profile_acceleration(ArmJoint.BASE, 123456)

    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0x83
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message) == [
        (123456 >> (8 * byte)) & 0xFF for byte in range(4)]


def test_set_profile_deceleration_writes_ticks_to_0x6084():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_profile_deceleration(ArmJoint.SHOULDER, 99)

    message = node.sent
    assert message.signals["OPCODE_LSB"].value == 0x84
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message) == [99, 0, 0, 0]


def test_set_max_acceleration_writes_ticks_to_0x60C5():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_max_acceleration(ArmJoint.ELBOW, 42)

    message = node.sent
    assert message.signals["OPCODE_LSB"].value == 0xC5
    assert message.signals["OPCODE_MSB"].value == 0x60


def test_configure_profiles_splits_ip_and_profile_position_modes():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.configure_profiles()

    # A Profile Position motor gets mode, velocity, and four ramp objects; an
    # IP motor gets mode plus the two 0x60C2 subindices.
    pp_count = len(JOINT_MESSAGE_IDS) - len(MOTOR_IP_JOINTS)
    ip_count = len(MOTOR_IP_JOINTS)
    assert len(node.published) == 6 * pp_count + 3 * ip_count

    modes = {}
    for message in node.published:
        index = (
            message.signals["OPCODE_LSB"].value
            | (message.signals["OPCODE_MSB"].value << 8))
        if index == 0x6060:
            modes[message.id] = _payload(message)[0]
    for motor_idx in JOINT_MESSAGE_IDS:
        expected = (
            MOTOR_PROFILE_MODE if motor_idx in MOTOR_IP_JOINTS
            else MOTOR_PP_PROFILE_MODE)
        assert modes[JOINT_MESSAGE_IDS[motor_idx]] == expected

    # The PP accel payload is converted through the motor's tick calibration
    # and must be positive even when ticks_per_rad is negative.
    params = ARM_MOTOR_PARAMS[ArmJoint.BASE]
    accel = [
        message for message in node.published
        if message.id == JOINT_MESSAGE_IDS[ArmJoint.BASE]
        and (message.signals["OPCODE_LSB"].value
             | (message.signals["OPCODE_MSB"].value << 8)) == 0x6083
    ][0]
    ticks = int(MOTOR_PROFILE_ACCEL_RAD_S2 * abs(params.ticks_per_rad))
    assert _payload(accel) == [
        (ticks >> (8 * byte)) & 0xFF for byte in range(4)]


def test_ip_and_profile_position_modes_are_assigned_per_joint():
    handler = OpenCanHandler(_Node())

    assert handler.is_ip(ArmJoint.SHOULDER)
    assert handler.expected_mode(ArmJoint.SHOULDER) == MOTOR_PROFILE_MODE
    assert not handler.is_ip(ArmJoint.BASE)
    assert handler.expected_mode(ArmJoint.BASE) == MOTOR_PP_PROFILE_MODE
    assert handler.enable_controlword(ArmJoint.SHOULDER) == 0x1F
    assert handler.enable_controlword(ArmJoint.BASE) == 0x2F


def test_ip_target_streams_through_0x60C1():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.SHOULDER, 0.5)

    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0xC1
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert message.signals["EMPTY"].value == 1


def test_ip_hold_streams_through_0x60C1():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.hold_ticks(ArmJoint.SHOULDER, 1234)

    message = node.sent
    assert message.signals["OPCODE_LSB"].value == 0xC1
    assert message.signals["EMPTY"].value == 1
    assert _payload(message)[0] == (1234 & 0xFF)


def test_set_interpolation_time_writes_value_and_exponent():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_interpolation_time(ArmJoint.SHOULDER, 5, -2)

    assert len(node.published) == 2
    assert [m.signals["EMPTY"].value for m in node.published] == [1, 2]
    assert [_payload(m)[0] for m in node.published] == [5, 0xFE]


def test_set_interpolation_time_refuses_a_pp_joint():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_interpolation_time(ArmJoint.BASE, 5, -2)

    assert node.published == []
    assert any(
        "Refusing interpolation" in text for text in node.logger.messages)


def test_request_interpolation_time_asks_only_for_ip_joints():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.request_interpolation_time()

    assert len(node.published) == 2 * len(MOTOR_IP_JOINTS)
    assert {message.id for message in node.published} == {
        JOINT_MESSAGE_IDS[motor_idx] for motor_idx in MOTOR_IP_JOINTS}


def test_decode_interpolation_time_returns_the_subindex():
    handler = OpenCanHandler(_Node())
    first = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_1, 0x60C2, 5, 1, subindex=1)
    second = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_1, 0x60C2, 0xFE, 1, subindex=2)

    assert handler.decode_interpolation_time(first) == (1, 5)
    assert handler.decode_interpolation_time(second) == (2, 0xFE)
