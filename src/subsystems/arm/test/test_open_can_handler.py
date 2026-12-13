"""Tests for OpenCAN SDO framing and decoding."""

import math

import pytest

from helpers.arm_constants import (
    ArmJoint,
    ARM_MOTOR_PARAMS,
    JOINT_MESSAGE_IDS,
    MOTOR_INTERPOLATION_TIME_EXPONENT,
    MOTOR_INTERPOLATION_TIME_VALUE,
    MOTOR_PP_PROFILE_MODE,
    MOTOR_PROFILE_MODE,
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


def test_send_angle_writes_the_interpolated_target_for_an_ip_joint():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.SHOULDER, 0.5)

    params = ARM_MOTOR_PARAMS[ArmJoint.SHOULDER]
    ticks = int(0.5 * params.ticks_per_rad) + params.tick_offset
    assert len(node.published) == 1
    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0xC1
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert message.signals["EMPTY"].value == 1
    assert _payload(message) == [
        (ticks >> (8 * byte)) & 0xFF for byte in range(4)]


def test_send_angle_writes_0x607a_for_a_profile_position_joint():
    """The base drive follows 0x607A, exactly as feature/stable-arm-2 did."""
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.BASE, 0.5)

    params = ARM_MOTOR_PARAMS[ArmJoint.BASE]
    ticks = int(0.5 * params.ticks_per_rad) + params.tick_offset
    assert len(node.published) == 1
    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0x7A
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert message.signals["EMPTY"].value == 0
    assert _payload(message) == [
        (ticks >> (8 * byte)) & 0xFF for byte in range(4)]


def test_mode_and_controlword_follow_the_joint_policy():
    handler = OpenCanHandler(_Node())

    assert handler.is_pp(ArmJoint.BASE)
    assert not handler.is_pp(ArmJoint.SHOULDER)
    assert not handler.is_pp(ArmJoint.ELBOW)
    assert handler.expected_mode(ArmJoint.BASE) == MOTOR_PP_PROFILE_MODE
    assert handler.expected_mode(ArmJoint.SHOULDER) == MOTOR_PROFILE_MODE
    assert handler.enable_controlword(ArmJoint.BASE) == (
        OPEN_CAN.PP_CONTROLWORD)
    assert handler.enable_controlword(ArmJoint.SHOULDER) == (
        OPEN_CAN.ENABLE_CONTROLWORD)


def test_configure_pp_profile_writes_mode_and_drive_limits():
    """Profile Position needs the ramp objects that IP mode does not use."""
    node = _Node()
    handler = OpenCanHandler(node)
    handler.configure_pp_profile(ArmJoint.BASE)

    indices = [
        (message.signals["OPCODE_MSB"].value,
         message.signals["OPCODE_LSB"].value)
        for message in node.published]
    assert indices == [
        (0x60, 0x60),  # 0x6060 modes of operation
        (0x60, 0x81),  # 0x6081 profile velocity
        (0x60, 0x83),  # 0x6083 profile acceleration
        (0x60, 0x84),  # 0x6084 profile deceleration
        (0x60, 0xC5),  # 0x60C5 max acceleration
        (0x60, 0xC6),  # 0x60C6 max deceleration
    ]
    assert _payload(node.published[0]) == [MOTOR_PP_PROFILE_MODE, 0, 0, 0]
    assert node.published[1].signals["DATA1"].value == (
        ARM_MOTOR_PARAMS[ArmJoint.BASE].max_speed & 0xFF)


def test_configure_profiles_uses_each_joints_mode():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.configure_profiles()

    written = {
        (message.signals["OPCODE_MSB"].value,
         message.signals["OPCODE_LSB"].value)
        for message in node.published}
    assert (0x60, 0x60) in written
    assert (0x60, 0xC2) in written
    assert (0x60, 0x81) in written


def test_hold_position_writes_the_measured_angle_as_target():
    """The E-stop hold uses the same target-position write as a move."""
    node = _Node()
    handler = OpenCanHandler(node)
    handler.hold_position(ArmJoint.SHOULDER, 0.25)

    params = ARM_MOTOR_PARAMS[ArmJoint.SHOULDER]
    ticks = int(0.25 * params.ticks_per_rad) + params.tick_offset
    assert len(node.published) == 1
    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0xC1
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert message.signals["EMPTY"].value == 1
    assert _payload(message) == [
        (ticks >> (8 * byte)) & 0xFF for byte in range(4)]


def test_set_target_position_writes_the_pp_guard():
    """0x607A is a measured-pose guard, not the IP motion target."""
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_target_position(ArmJoint.BASE, 0.5)

    params = ARM_MOTOR_PARAMS[ArmJoint.BASE]
    ticks = int(0.5 * params.ticks_per_rad) + params.tick_offset
    assert len(node.published) == 1
    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_4)
    assert message.signals["OPCODE_LSB"].value == 0x7A
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert message.signals["EMPTY"].value == 0
    assert _payload(message) == [
        (ticks >> (8 * byte)) & 0xFF for byte in range(4)]


def test_measured_pose_round_trips_to_the_measured_ticks():
    """Preloading a measured pose must not turn into the joint-zero target."""
    for measured_ticks in (0, 123456, -500000):
        node = _Node()
        handler = OpenCanHandler(node)
        angle = handler._ticks_to_radians(ArmJoint.BASE, measured_ticks)
        handler.set_target_position(ArmJoint.BASE, angle)

        message = node.sent
        written = sum(
            (message.signals[f"DATA{i}"].value & 0xFF) << (8 * (i - 1))
            for i in range(1, 5))
        if written & 0x80000000:
            written -= 0x100000000
        assert abs(written - measured_ticks) <= 1


def test_hold_ticks_writes_the_raw_measurement():
    """The raw-tick hold skips the radian round trip and single-turn clamp."""
    node = _Node()
    handler = OpenCanHandler(node)
    handler.hold_ticks(ArmJoint.SHOULDER, 3000000)

    message = node.sent
    assert message.signals["OPCODE_LSB"].value == 0xC1
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert message.signals["EMPTY"].value == 1
    assert _payload(message) == [
        (3000000 >> (8 * byte)) & 0xFF for byte in range(4)]


def test_hold_ticks_routes_a_profile_position_joint_to_0x607a():
    """A Profile Position drive must never be sent 0x60C1."""
    node = _Node()
    handler = OpenCanHandler(node)
    handler.hold_ticks(ArmJoint.BASE, 3000000)

    message = node.sent
    assert message.signals["OPCODE_LSB"].value == 0x7A
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert message.signals["EMPTY"].value == 0
    assert _payload(message) == [
        (3000000 >> (8 * byte)) & 0xFF for byte in range(4)]


def test_apply_ip_mode_is_refused_for_a_profile_position_joint():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.apply_ip_mode(ArmJoint.BASE)

    assert node.published == []
    assert any(
        "Refusing IP configuration" in text for text in node.logger.messages)


def test_request_interpolation_time_skips_profile_position_joints():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.request_interpolation_time()

    read_ids = {message.id for message in node.published}
    assert JOINT_MESSAGE_IDS[ArmJoint.BASE] not in read_ids
    assert JOINT_MESSAGE_IDS[ArmJoint.SHOULDER] in read_ids
    assert JOINT_MESSAGE_IDS[ArmJoint.ELBOW] in read_ids


def test_set_target_position_ticks_writes_the_raw_guard():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_target_position_ticks(ArmJoint.ELBOW, -7)

    message = node.sent
    assert message.signals["OPCODE_LSB"].value == 0x7A
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert message.signals["EMPTY"].value == 0
    assert _payload(message) == [
        ((-7) >> (8 * byte)) & 0xFF for byte in range(4)]


def test_decode_position_returns_ticks_and_radians():
    handler = OpenCanHandler(_Node())
    params = ARM_MOTOR_PARAMS[ArmJoint.BASE]
    ticks = 123456
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.POSITION_ACTUAL,
        ticks,
        4,
    )

    decoded = handler.decode_position(ArmJoint.BASE, message)

    assert decoded is not None
    decoded_ticks, angle = decoded
    assert decoded_ticks == ticks
    assert angle == pytest.approx(
        (ticks - params.tick_offset) / params.ticks_per_rad)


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


def test_send_angle_rejects_a_target_outside_the_tick_window():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.BASE, 2.0)  # above the base tick window
    assert node.sent is None
    assert any("calibrated window" in text for text in node.logger.messages)

    handler.send_angle(ArmJoint.BASE, -math.tau)
    assert node.sent is None


def test_send_angle_allows_a_target_inside_the_tick_window():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.send_angle(ArmJoint.BASE, 1.5)
    assert node.sent is not None


def test_measured_pose_guard_is_not_limited_by_the_target_window():
    """0x607A must reproduce a past-180-degree measured pose."""
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_target_position(ArmJoint.BASE, 2.0)
    assert node.sent is not None


def test_raw_tick_hold_is_not_limited_by_the_target_window():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.hold_ticks(ArmJoint.BASE, 10**7)
    assert node.sent is not None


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


def test_set_controlword_writes_a_raw_value_to_0x6040():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_controlword(0x1F)

    assert len(node.published) == len(JOINT_MESSAGE_IDS)
    message = node.sent
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_2)
    assert message.signals["OPCODE_LSB"].value == 0x40
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message)[:2] == [0x1F, 0x00]


def test_set_controlword_for_targets_one_motor():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_controlword_for(ArmJoint.SHOULDER, 0x0F)

    assert len(node.published) == 1
    message = node.sent
    assert message.id == JOINT_MESSAGE_IDS[ArmJoint.SHOULDER]
    assert message.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_2)
    assert message.signals["OPCODE_LSB"].value == 0x40
    assert message.signals["OPCODE_MSB"].value == 0x60
    assert _payload(message)[:2] == [0x0F, 0x00]


def test_set_enabled_for_targets_one_motor():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_enabled_for(ArmJoint.ELBOW, True)

    assert len(node.published) == 1
    message = node.sent
    assert message.id == JOINT_MESSAGE_IDS[ArmJoint.ELBOW]
    assert _payload(message)[:2] == [OPEN_CAN.ENABLE_CONTROLWORD, 0x00]


def test_decode_abort_reports_object_subindex_and_code():
    handler = OpenCanHandler(_Node())
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.ABORT, 0x6060, 0x06020000, 4)
    assert handler.decode_abort(message) == (0x6060, 0, 0x06020000)

    reply = _reply(OPEN_CAN.MESSAGE_TYPE.READ_1, 0x6061, 7, 1)
    assert handler.decode_abort(reply) is None


def test_set_interpolation_time_writes_both_subindices():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_interpolation_time(ArmJoint.SHOULDER, 4, -2)

    value_frame, exponent_frame = node.published

    assert value_frame.signals["MESSAGE_TYPE"].value == (
        OPEN_CAN.MESSAGE_TYPE.WRITE_1)
    assert value_frame.signals["OPCODE_LSB"].value == 0xC2
    assert value_frame.signals["OPCODE_MSB"].value == 0x60
    assert value_frame.signals["EMPTY"].value == 1
    assert _payload(value_frame) == [4, 0, 0, 0]

    assert exponent_frame.signals["EMPTY"].value == 2
    assert _payload(exponent_frame) == [0xFE, 0, 0, 0]


def test_set_interpolation_time_is_refused_for_a_profile_position_joint():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.set_interpolation_time(ArmJoint.BASE, 4, -2)

    assert node.published == []
    assert any(
        "Refusing interpolation period" in text
        for text in node.logger.messages)


def test_decode_supported_modes_and_interpolation_time():
    handler = OpenCanHandler(_Node())

    supported = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.SUPPORTED_DRIVE_MODES,
        0xCE,
        4,
    )
    assert handler.decode_supported_modes(supported) == 0xCE
    assert "IP" in handler.describe_supported_modes(0xCE)

    value = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_1,
        OPEN_CAN.OBJECT.INTERPOLATION_TIME_PERIOD,
        4,
        1,
        subindex=1,
    )
    assert handler.decode_interpolation_time(value) == (1, 4)

    exponent = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_1,
        OPEN_CAN.OBJECT.INTERPOLATION_TIME_PERIOD,
        -2,
        1,
        subindex=2,
    )
    assert handler.decode_interpolation_time(exponent) == (2, -2)


def test_configure_profiles_writes_mode_and_interpolation_for_each_motor():
    node = _Node()
    handler = OpenCanHandler(node)
    handler.configure_profiles()

    # IP joints need only the mode and the interpolation value/exponent; the
    # profile/max acceleration objects are deliberately skipped.  The Profile
    # Position base instead gets its mode plus five drive-limit objects.
    frames = node.published
    assert len(frames) == 6 + 3 * (len(JOINT_MESSAGE_IDS) - 1)

    # The base is first in JOINT_MESSAGE_IDS, so its block comes first.
    mode_frame = frames[0]
    assert mode_frame.signals["OPCODE_LSB"].value == 0x60
    assert mode_frame.signals["OPCODE_MSB"].value == 0x60
    assert _payload(mode_frame) == [MOTOR_PP_PROFILE_MODE, 0, 0, 0]

    pp_mode_frame = frames[6]
    assert pp_mode_frame.signals["OPCODE_LSB"].value == 0x60
    assert pp_mode_frame.signals["OPCODE_MSB"].value == 0x60
    assert _payload(pp_mode_frame) == [MOTOR_PROFILE_MODE, 0, 0, 0]

    value_frame = frames[7]
    assert value_frame.signals["OPCODE_LSB"].value == 0xC2
    assert value_frame.signals["EMPTY"].value == 1
    assert _payload(value_frame) == [
        MOTOR_INTERPOLATION_TIME_VALUE, 0, 0, 0]

    exponent_frame = frames[8]
    assert exponent_frame.signals["EMPTY"].value == 2
    assert _payload(exponent_frame) == [
        MOTOR_INTERPOLATION_TIME_EXPONENT & 0xFF, 0, 0, 0]
