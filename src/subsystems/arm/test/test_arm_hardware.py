"""Tests for the arm hardware node: enable latches and feedback refresh."""

import time

import pytest
from std_msgs.msg import Bool

from arm_hardware.arm_hardware_node import ArmHardwareNode, CURRENT_POLL_CYCLES
from arm_hardware.open_can_handler import OPEN_CAN, OpenCanHandler
from constants.CAN_constants import CAN_MESSAGE_IDS, TEENSY_CAN_MESSAGES
from constants.can_encoding import TeensyCommunication
from constants.can_frames import build_can_frame
from helpers.arm_constants import (
    ArmJoint, JOINT_MESSAGE_IDS, MOTOR_MAX_ACCEL_RAD_S2,
    MOTOR_MAX_DECEL_RAD_S2, MOTOR_MOTION_PROFILE_TYPE,
    MOTOR_PROFILE_ACCEL_RAD_S2, MOTOR_PROFILE_DECEL_RAD_S2,
    PRIMARY_ARM_JOINTS)


class _Logger:
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(message)

    def warning(self, message):
        self.messages.append(message)

    def error(self, message):
        self.messages.append(message)

    def debug(self, message):
        self.messages.append(message)


class _Publisher:
    def __init__(self):
        self.values = []

    def publish(self, msg):
        self.values.append(msg.data)


class _Param:
    def __init__(self, value):
        self.value = value


class _Dummy:
    """Minimal stand-in exposing the attributes the latch paths touch."""

    def __init__(self):
        self.arm_enabled = True
        self.held = False
        self.forgot = False
        self.open_can_calls = []
        self.logger = _Logger()
        self._ArmHardwareNode__estop = False
        self._ArmHardwareNode__enable_ignored_logged = False
        self._ArmHardwareNode__torque_enabled = True
        self._ArmHardwareNode__torque_state_publisher = _Publisher()
        self._ArmHardwareNode__open_can = self
        self._ArmHardwareNode__fault_reset_step = -1
        self._ArmHardwareNode__profile_diag_countdown = -1
        self._ArmHardwareNode__preload_wait_logged = False
        self._ArmHardwareNode__motors_target_angles = [
            float("nan")] * len(ArmJoint)
        self._ArmHardwareNode__motors_actual_angles = [
            float("nan")] * len(ArmJoint)
        self.configure_calls = []
        self.params = {
            "profile_accel_rad_s2": MOTOR_PROFILE_ACCEL_RAD_S2,
            "profile_decel_rad_s2": MOTOR_PROFILE_DECEL_RAD_S2,
            "max_accel_rad_s2": MOTOR_MAX_ACCEL_RAD_S2,
            "max_decel_rad_s2": MOTOR_MAX_DECEL_RAD_S2,
            "motion_profile_type": MOTOR_MOTION_PROFILE_TYPE,
            "profile_velocity_scale": 1.0,
        }
        self.published = []

    # The node calls these through their name-mangled attributes.
    def publish_can(self, message):
        self.published.append(message)
        return True

    def _ArmHardwareNode__send_standard_values(self, message_id, values):
        template = TEENSY_CAN_MESSAGES[message_id]
        frame = build_can_frame(template, values)
        return self.publish_can(frame)

    def _ArmHardwareNode__target_measured_positions(self):
        self.held = True

    def _ArmHardwareNode__forget_targets(self):
        self.forgot = True

    def _ArmHardwareNode__publish_torque_state(self):
        self._ArmHardwareNode__torque_state_publisher.publish(
            Bool(data=self._ArmHardwareNode__torque_enabled))

    def configure_profiles(self, **kwargs):
        self.configure_calls.append(kwargs)

    def get_parameter(self, name):
        return _Param(self.params[name])

    def set_enabled(self, enabled):
        self.open_can_calls.append(enabled)

    def get_logger(self):
        return self.logger


def _disable(dummy):
    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=False))


# ---------------------------------------------------------------------------
# Enable / disable and E-stop latches
# ---------------------------------------------------------------------------

def test_disable_holds_the_pose_and_keeps_opencan_torque():
    dummy = _Dummy()

    _disable(dummy)

    assert dummy.arm_enabled is False
    # The measured pose is commanded before the node stops accepting
    # targets, so an in-flight move cannot continue on a disabled arm.
    assert dummy.held
    assert dummy.forgot
    # Crucially, no OpenCAN enable frame was sent: a Teensy heartbeat loss
    # must not drop the arm under gravity.
    assert dummy.open_can_calls == []


def test_estop_holds_the_pose_and_keeps_opencan_torque():
    """The arm package owns the E-stop hold; it does not disable the drives."""
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__on_estop_received(
        dummy, Bool(data=True))

    assert dummy._ArmHardwareNode__estop is True
    assert dummy.arm_enabled is False
    assert dummy.held
    assert dummy.forgot
    assert dummy.open_can_calls == []


def test_refresh_hold_reasserts_drive_enable_and_hold_while_stopped():
    dummy = _Dummy()
    dummy.arm_enabled = False

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert dummy.held
    assert dummy.open_can_calls == [True]


def test_refresh_hold_is_a_no_op_while_running():
    dummy = _Dummy()
    dummy.arm_enabled = True
    dummy._ArmHardwareNode__estop = False

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert not dummy.held
    assert dummy.open_can_calls == []


def test_refresh_hold_does_not_enable_drives_when_torque_is_off():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__torque_enabled = False

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert dummy.held
    assert dummy.open_can_calls == []


def test_repeated_disable_is_a_no_op():
    dummy = _Dummy()
    _disable(dummy)
    dummy.held = False

    _disable(dummy)

    assert not dummy.held


# ---------------------------------------------------------------------------
# Torque level
# ---------------------------------------------------------------------------

def test_torque_level_is_followed_without_latching():
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__on_torque_enabled_received(
        dummy, Bool(data=False))
    assert dummy._ArmHardwareNode__torque_enabled is False
    assert dummy.open_can_calls == [False]
    assert dummy._ArmHardwareNode__torque_state_publisher.values == [False]

    ArmHardwareNode._ArmHardwareNode__on_torque_enabled_received(
        dummy, Bool(data=True))
    assert dummy._ArmHardwareNode__torque_enabled is True
    assert dummy.open_can_calls == [False, True]
    assert dummy._ArmHardwareNode__torque_state_publisher.values == [
        False, True]


def test_torque_enable_is_refused_while_estoped():
    dummy = _Dummy()
    ArmHardwareNode._ArmHardwareNode__on_torque_enabled_received(
        dummy, Bool(data=False))
    dummy._ArmHardwareNode__estop = True
    dummy.open_can_calls.clear()

    ArmHardwareNode._ArmHardwareNode__on_torque_enabled_received(
        dummy, Bool(data=True))

    assert dummy._ArmHardwareNode__torque_enabled is False
    assert dummy.open_can_calls == []


# ---------------------------------------------------------------------------
# Solenoid fire event
# ---------------------------------------------------------------------------

def test_fire_solenoid_sends_one_strike_frame():
    message = TEENSY_CAN_MESSAGES[CAN_MESSAGE_IDS.MOVE_SOLENOID]
    message.signals["Enabled"].set_value(0)
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__fire_solenoid_callback(
        dummy, Bool(data=True))

    # Only the `true` command sends a frame; there is no follow-up "off".
    assert len(dummy.published) == 1
    frame = dummy.published[0]
    assert frame is not message
    assert frame.signals["Enabled"].value == 1
    assert message.signals["Enabled"].value == 0


def test_fire_solenoid_ignores_false_and_disabled():
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__fire_solenoid_callback(
        dummy, Bool(data=False))
    dummy.arm_enabled = False
    ArmHardwareNode._ArmHardwareNode__fire_solenoid_callback(
        dummy, Bool(data=True))

    assert dummy.published == []


def test_shared_wrist_frame_preserves_both_axes():
    """A wrist send must carry both axes, never zero the other one."""
    template = TEENSY_CAN_MESSAGES[CAN_MESSAGE_IDS.MOVE_WRIST]
    template.signals["Position_Bend"].set_value(0.0)
    template.signals["Position_Twist"].set_value(0.0)
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__send_wrist_targets(
        dummy, bend=0.25, twist=-0.5)

    assert len(dummy.published) == 1
    frame = dummy.published[0]
    assert frame.signals["Position_Bend"].value == pytest.approx(0.25)
    assert frame.signals["Position_Twist"].value == pytest.approx(-0.5)
    # A later bend-only update keeps the cached twist target.
    ArmHardwareNode._ArmHardwareNode__send_wrist_targets(
        dummy, bend=0.1)
    assert len(dummy.published) == 2
    frame = dummy.published[1]
    assert frame.signals["Position_Bend"].value == pytest.approx(0.1)
    assert frame.signals["Position_Twist"].value == pytest.approx(-0.5)
    # The shared template is never mutated by a send.
    assert template.signals["Position_Bend"].value == 0.0
    assert template.signals["Position_Twist"].value == 0.0


# ---------------------------------------------------------------------------
# Periodic measured-angle refresh
# ---------------------------------------------------------------------------

def _dummy(angles):
    """Minimal stand-in for the attributes the refresh touches."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__motors_actual_angles = angles
    dummy._ArmHardwareNode__angle_publishers = {
        motor_idx: _Publisher() for motor_idx in ArmJoint
    }
    return dummy


def test_refresh_publishes_every_seen_joint():
    angles = [float("nan")] * len(ArmJoint)
    angles[ArmJoint.WRIST_BEND] = 0.0
    angles[ArmJoint.WRIST_TWIST] = 0.0
    dummy = _dummy(angles)

    ArmHardwareNode._ArmHardwareNode__publish_measured_angles(dummy)

    publishers = dummy._ArmHardwareNode__angle_publishers
    assert publishers[ArmJoint.WRIST_BEND].values == [0.0]
    assert publishers[ArmJoint.WRIST_TWIST].values == [0.0]


def test_refresh_skips_joints_without_feedback():
    angles = [float("nan")] * len(ArmJoint)
    angles[ArmJoint.BASE] = 0.25
    dummy = _dummy(angles)

    ArmHardwareNode._ArmHardwareNode__publish_measured_angles(dummy)

    publishers = dummy._ArmHardwareNode__angle_publishers
    assert publishers[ArmJoint.BASE].values == [0.25]
    for motor_idx in ArmJoint:
        if motor_idx != ArmJoint.BASE:
            assert publishers[motor_idx].values == []


def test_non_finite_target_is_rejected_before_the_envelope_check():
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__send_motor_command(
        dummy, ArmJoint.BASE, float("nan"))

    assert dummy.published == []


# ---------------------------------------------------------------------------
# Torque and motor-current telemetry
# ---------------------------------------------------------------------------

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


def _telemetry_dummy():
    """Build a dummy wired to a real handler and the feedback publishers."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__open_can = OpenCanHandler(dummy)
    dummy._ArmHardwareNode__angle_publishers = {
        motor_idx: _Publisher() for motor_idx in ArmJoint}
    dummy._ArmHardwareNode__velocity_publishers = {
        motor_idx: _Publisher() for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__torque_publishers = {
        motor_idx: _Publisher() for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__current_publishers = {
        motor_idx: _Publisher() for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__drive_faulted = {
        motor_idx: False for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__motors_statusword = {
        motor_idx: None for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__motors_error_code = {
        motor_idx: None for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__motors_mode = {
        motor_idx: None for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: None for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__motors_feedback_at = {
        motor_idx: 0.0 for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__stale_hold_logged = set()
    dummy._ArmHardwareNode__fault_publisher = _Publisher()
    dummy._ArmHardwareNode__fresh_open_can_ticks = (
        lambda motor_idx:
        ArmHardwareNode._ArmHardwareNode__fresh_open_can_ticks(
            dummy, motor_idx))
    dummy._ArmHardwareNode__preload_open_can_targets = (
        lambda: ArmHardwareNode._ArmHardwareNode__preload_open_can_targets(
            dummy))
    dummy._ArmHardwareNode__handle_profile_diagnostic = (
        lambda motor_idx, can_message:
        ArmHardwareNode._ArmHardwareNode__handle_profile_diagnostic(
            dummy, motor_idx, can_message))
    dummy._ArmHardwareNode__handle_drive_health = (
        lambda motor_idx, can_message:
        ArmHardwareNode._ArmHardwareNode__handle_drive_health(
            dummy, motor_idx, can_message))
    dummy._ArmHardwareNode__publish_fault_state = (
        lambda: ArmHardwareNode._ArmHardwareNode__publish_fault_state(dummy))
    dummy.decode_can_packet = TeensyCommunication.decode_can_packet
    return dummy


def _deliver(dummy, message):
    packet = TeensyCommunication.encode_can_message(message)
    ArmHardwareNode._ArmHardwareNode__on_new_CAN_message_received(
        dummy, packet)


def test_torque_response_is_published_not_decoded_as_angle():
    dummy = _telemetry_dummy()
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        OPEN_CAN.OBJECT.TORQUE_ACTUAL,
        -250,
        2,
    )

    _deliver(dummy, message)

    publishers = dummy._ArmHardwareNode__torque_publishers
    assert publishers[ArmJoint.BASE].values == [-250.0]
    # A torque frame must never be mistaken for a position sample.
    angles = dummy._ArmHardwareNode__angle_publishers
    assert angles[ArmJoint.BASE].values == []


def test_motor_current_response_is_published_on_its_own_topic():
    dummy = _telemetry_dummy()
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        OPEN_CAN.OBJECT.CURRENT_ACTUAL,
        600,
        2,
    )

    _deliver(dummy, message)

    publishers = dummy._ArmHardwareNode__current_publishers
    assert publishers[ArmJoint.BASE].values == [600.0]
    torque = dummy._ArmHardwareNode__torque_publishers
    assert torque[ArmJoint.BASE].values == []
    angles = dummy._ArmHardwareNode__angle_publishers
    assert angles[ArmJoint.BASE].values == []


def test_statusword_fault_publishes_the_joint_index():
    dummy = _telemetry_dummy()
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.STATUSWORD,
        0x0008 | 0x0027,
        4,
    )

    _deliver(dummy, message)

    faults = dummy._ArmHardwareNode__fault_publisher.values
    assert [list(value) for value in faults] == [[int(ArmJoint.BASE)]]
    # A fault is reported only; it must not silently disable the arm.
    assert dummy.arm_enabled is True


def test_statusword_without_the_fault_bit_publishes_nothing():
    dummy = _telemetry_dummy()
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.STATUSWORD,
        0x0027,
        4,
    )

    _deliver(dummy, message)

    assert dummy._ArmHardwareNode__fault_publisher.values == []


def test_clearing_the_fault_bit_empties_the_fault_list():
    dummy = _telemetry_dummy()
    fault = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.STATUSWORD,
        0x0008 | 0x0027,
        4,
    )
    healthy = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.STATUSWORD,
        0x0027,
        4,
    )

    _deliver(dummy, fault)
    _deliver(dummy, healthy)

    faults = dummy._ArmHardwareNode__fault_publisher.values
    assert [list(value) for value in faults] == [[int(ArmJoint.BASE)], []]


def test_error_code_is_tracked_for_a_faulted_drive():
    dummy = _telemetry_dummy()
    fault = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.STATUSWORD,
        0x0008 | 0x0027,
        4,
    )
    error = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        OPEN_CAN.OBJECT.ERROR_CODE,
        0x2310,
        2,
    )

    _deliver(dummy, fault)
    _deliver(dummy, error)

    assert dummy._ArmHardwareNode__motors_error_code[
        ArmJoint.BASE] == 0x2310
    assert any("0x2310" in message for message in dummy.logger.messages)


def test_profile_mode_read_back_logs_confirmation():
    dummy = _telemetry_dummy()
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_1,
        OPEN_CAN.OBJECT.MODES_DISPLAY,
        1,
        1,
    )

    _deliver(dummy, message)

    assert dummy._ArmHardwareNode__motors_mode[ArmJoint.BASE] == 1
    assert any(
        "mode 1 confirmed" in text for text in dummy.logger.messages)


def test_profile_mode_read_back_warns_on_a_wrong_mode():
    dummy = _telemetry_dummy()
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_1,
        OPEN_CAN.OBJECT.MODES_DISPLAY,
        2,
        1,
    )

    _deliver(dummy, message)

    assert dummy._ArmHardwareNode__motors_mode[ArmJoint.BASE] == 2
    assert any(
        "expected 1" in text for text in dummy.logger.messages)


def test_supported_drive_modes_are_logged():
    dummy = _telemetry_dummy()
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_2,
        0x6502,
        0b0100_0111,
        2,
    )

    _deliver(dummy, message)

    assert any(
        "supported drive modes" in text for text in dummy.logger.messages)


def test_motion_profile_type_read_back_is_logged():
    dummy = _telemetry_dummy()
    message = _reply(OPEN_CAN.MESSAGE_TYPE.READ_2, 0x6086, 1, 2)

    _deliver(dummy, message)

    assert any(
        "motion profile type 1" in text for text in dummy.logger.messages)


# ---------------------------------------------------------------------------
# Profile tuning parameters
# ---------------------------------------------------------------------------

def test_configure_profiles_reads_the_tuning_parameters():
    dummy = _Dummy()
    dummy.params.update({
        "profile_accel_rad_s2": 0.75,
        "profile_decel_rad_s2": 1.0,
        "max_accel_rad_s2": 0.9,
        "max_decel_rad_s2": 1.2,
        "motion_profile_type": 1,
        "profile_velocity_scale": 0.5,
    })

    ArmHardwareNode._ArmHardwareNode__configure_profiles(dummy)

    assert dummy.configure_calls == [{
        "profile_accel": 0.75,
        "profile_decel": 1.0,
        "max_accel": 0.9,
        "max_decel": 1.2,
        "profile_type": 1,
        "velocity_scale": 0.5,
    }]


# ---------------------------------------------------------------------------
# Measured-tick hold and enable preload
# ---------------------------------------------------------------------------

def _frame_index(frame):
    return (
        frame.signals["OPCODE_LSB"].value
        | (frame.signals["OPCODE_MSB"].value << 8))


def _frame_value(frame):
    value = (
        frame.signals["DATA1"].value
        | (frame.signals["DATA2"].value << 8)
        | (frame.signals["DATA3"].value << 16)
        | (frame.signals["DATA4"].value << 24))
    if value & 0x8000_0000:
        value -= 0x1_0000_0000
    return value


def _target_frames(dummy):
    """Return the (message id, ticks) of every 0x607A write."""
    return [
        (frame.id, _frame_value(frame))
        for frame in dummy.published if _frame_index(frame) == 0x607A]


def _controlword_positions(dummy):
    return [
        index for index, frame in enumerate(dummy.published)
        if _frame_index(frame) == 0x6040]


def _fresh_dummy_with_ticks(ticks=100):
    """Build a dummy where every OpenCAN joint has a fresh position."""
    dummy = _telemetry_dummy()
    angles = [float("nan")] * len(ArmJoint)
    for motor_idx in PRIMARY_ARM_JOINTS:
        angles[motor_idx] = 0.0
        dummy._ArmHardwareNode__motors_actual_ticks[motor_idx] = ticks
        dummy._ArmHardwareNode__motors_feedback_at[motor_idx] = (
            time.monotonic())
    dummy._ArmHardwareNode__motors_actual_angles = angles
    return dummy


def test_position_response_stores_the_raw_tick():
    dummy = _telemetry_dummy()
    message = _reply(
        OPEN_CAN.MESSAGE_TYPE.READ_4,
        OPEN_CAN.OBJECT.POSITION_ACTUAL,
        12345,
        4,
    )

    _deliver(dummy, message)

    assert dummy._ArmHardwareNode__motors_actual_ticks[
        ArmJoint.BASE] == 12345
    assert dummy._ArmHardwareNode__motors_feedback_at[ArmJoint.BASE] > 0.0
    assert dummy._ArmHardwareNode__angle_publishers[
        ArmJoint.BASE].values != []


def test_fresh_open_can_ticks_reject_a_stale_sample():
    dummy = _fresh_dummy_with_ticks(ticks=999)
    dummy._ArmHardwareNode__motors_feedback_at[ArmJoint.BASE] = (
        time.monotonic() - 10.0)

    stale = ArmHardwareNode._ArmHardwareNode__fresh_open_can_ticks(
        dummy, ArmJoint.BASE)
    assert stale is None
    assert ArmHardwareNode._ArmHardwareNode__fresh_open_can_ticks(
        dummy, ArmJoint.SHOULDER) == 999


def test_hold_writes_the_raw_tick_to_the_target_position():
    dummy = _fresh_dummy_with_ticks(ticks=4567)

    ArmHardwareNode._ArmHardwareNode__target_measured_positions(dummy)

    frames = _target_frames(dummy)
    assert {frame_id for frame_id, _ in frames} == {
        JOINT_MESSAGE_IDS[motor_idx] for motor_idx in PRIMARY_ARM_JOINTS}
    assert {ticks for _, ticks in frames} == {4567}


def test_hold_skips_a_drive_without_fresh_feedback():
    dummy = _fresh_dummy_with_ticks(ticks=100)
    dummy._ArmHardwareNode__motors_feedback_at[ArmJoint.BASE] = (
        time.monotonic() - 10.0)

    ArmHardwareNode._ArmHardwareNode__target_measured_positions(dummy)

    ids = {frame_id for frame_id, _ in _target_frames(dummy)}
    assert JOINT_MESSAGE_IDS[ArmJoint.BASE] not in ids
    assert any(
        "no fresh position" in text for text in dummy.logger.messages)


def _enable_dummy():
    """Build a dummy that can run the real enable edge."""
    dummy = _fresh_dummy_with_ticks(ticks=777)
    dummy._ArmHardwareNode__open_can = OpenCanHandler(dummy)
    dummy._ArmHardwareNode__configure_profiles = (
        lambda: ArmHardwareNode._ArmHardwareNode__configure_profiles(dummy))
    dummy.arm_enabled = False
    dummy.request_position = lambda: None
    return dummy


def test_enable_preloads_the_measured_tick_before_the_controlword():
    dummy = _enable_dummy()

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))

    assert dummy.arm_enabled is True
    targets = _target_frames(dummy)
    assert {ticks for _, ticks in targets} == {777}
    target_positions = [
        index for index, frame in enumerate(dummy.published)
        if _frame_index(frame) == 0x607A]
    controlwords = _controlword_positions(dummy)
    assert target_positions and controlwords
    # Every 0x607A preload must reach the drive before the enable write.
    assert max(target_positions) < min(controlwords)
    enable_frame = dummy.published[min(controlwords)]
    assert _frame_value(enable_frame) == 0x2F


def test_enable_is_deferred_until_every_joint_is_fresh():
    dummy = _enable_dummy()
    dummy._ArmHardwareNode__motors_feedback_at[ArmJoint.ELBOW] = 0.0

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))

    assert dummy.arm_enabled is False
    assert _controlword_positions(dummy) == []
    assert any(
        "enable deferred" in text for text in dummy.logger.messages)


class _PollingOpenCan:
    """Record which read polls the timer requests."""

    def __init__(self):
        self.calls = []

    def request_positions(self):
        self.calls.append("positions")

    def request_torque(self):
        self.calls.append("torque")

    def request_current(self):
        self.calls.append("current")

    def request_health(self):
        self.calls.append("health")

    def request_velocity(self, motor_idx):
        self.calls.append("velocity")


def test_request_polls_torque_every_cycle_and_current_slower():
    dummy = _Dummy()
    dummy._ArmHardwareNode__open_can = _PollingOpenCan()
    dummy._ArmHardwareNode__feedback_refresh_counter = 0
    dummy._ArmHardwareNode__current_poll_counter = 0
    dummy._ArmHardwareNode__health_poll_counter = 0

    for _ in range(CURRENT_POLL_CYCLES):
        ArmHardwareNode.request_position(dummy)

    calls = dummy._ArmHardwareNode__open_can.calls
    assert calls.count("positions") == CURRENT_POLL_CYCLES
    # Torque is the co-bot control signal and must not be undersampled.
    assert calls.count("torque") == CURRENT_POLL_CYCLES
    assert calls.count("current") == 1
    assert calls.count("health") == 1


# ---------------------------------------------------------------------------
# Explicit CiA 402 fault reset
# ---------------------------------------------------------------------------

def _reset_dummy():
    """Build a dummy with the fault-reset state and a real handler."""
    dummy = _telemetry_dummy()
    dummy._ArmHardwareNode__motors_statusword = {
        motor_idx: None for motor_idx in PRIMARY_ARM_JOINTS}
    dummy._ArmHardwareNode__fault_reset_step = -1
    dummy._ArmHardwareNode__fault_reset_wait = 0
    dummy._ArmHardwareNode__fault_reset_latched = False
    dummy._ArmHardwareNode__fault_reset_joints = []
    dummy._ArmHardwareNode__fault_reset_attempts = 0
    dummy._ArmHardwareNode__fault_reset_cycles = (
        lambda seconds:
        ArmHardwareNode._ArmHardwareNode__fault_reset_cycles(seconds))
    dummy._ArmHardwareNode__fault_reset_joint_list = (
        lambda joints:
        ArmHardwareNode._ArmHardwareNode__fault_reset_joint_list(
            dummy, joints))
    return dummy


def _start_reset(dummy):
    ArmHardwareNode._ArmHardwareNode__fault_reset_callback(
        dummy, Bool(data=True))


def _run_reset(dummy, clear_fault=False):
    """Advance the reset sequence, optionally clearing the fault at step 2."""
    for _ in range(100):
        if clear_fault and dummy._ArmHardwareNode__fault_reset_step == 2:
            for motor_idx in dummy._ArmHardwareNode__fault_reset_joints:
                dummy._ArmHardwareNode__drive_faulted[motor_idx] = False
        dummy._ArmHardwareNode__fault_reset_wait = 0
        ArmHardwareNode._ArmHardwareNode__advance_fault_reset(dummy)
        if dummy._ArmHardwareNode__fault_reset_step < 0:
            return


def _controlwords(dummy):
    """Return the raw controlword values written to object 0x6040."""
    values = []
    for frame in dummy.published:
        index = (
            frame.signals["OPCODE_LSB"].value
            | (frame.signals["OPCODE_MSB"].value << 8))
        if index != 0x6040:
            continue
        values.append(
            frame.signals["DATA1"].value
            | (frame.signals["DATA2"].value << 8))
    return values


def test_fault_reset_writes_the_cia402_handshake():
    dummy = _reset_dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    _start_reset(dummy)
    assert dummy._ArmHardwareNode__fault_reset_step == 0

    _run_reset(dummy, clear_fault=True)

    assert _controlwords(dummy) == [0x0006, 0x0086, 0x0006]
    assert dummy._ArmHardwareNode__fault_reset_step == -1
    assert any(
        "faults cleared" in message for message in dummy.logger.messages)


def test_fault_reset_requires_a_disabled_arm_and_latched_fault():
    dummy = _reset_dummy()
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    dummy.arm_enabled = True
    _start_reset(dummy)
    assert dummy._ArmHardwareNode__fault_reset_step == -1

    dummy.arm_enabled = False
    dummy._ArmHardwareNode__fault_reset_latched = False
    dummy._ArmHardwareNode__estop = True
    _start_reset(dummy)
    assert dummy._ArmHardwareNode__fault_reset_step == -1

    dummy._ArmHardwareNode__estop = False
    dummy._ArmHardwareNode__fault_reset_latched = False
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = False
    _start_reset(dummy)
    assert dummy._ArmHardwareNode__fault_reset_step == -1


def test_fault_reset_is_edge_triggered():
    dummy = _reset_dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    _start_reset(dummy)
    dummy._ArmHardwareNode__fault_reset_step = 1
    dummy._ArmHardwareNode__fault_reset_wait = 5

    _start_reset(dummy)
    assert dummy._ArmHardwareNode__fault_reset_step == 1
    assert dummy._ArmHardwareNode__fault_reset_wait == 5

    ArmHardwareNode._ArmHardwareNode__fault_reset_callback(
        dummy, Bool(data=False))
    assert dummy._ArmHardwareNode__fault_reset_latched is False


def test_fault_reset_reports_failure_after_all_attempts():
    dummy = _reset_dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    _start_reset(dummy)
    _run_reset(dummy, clear_fault=False)

    assert dummy._ArmHardwareNode__fault_reset_step == -1
    assert any(
        "incomplete" in message for message in dummy.logger.messages)


def test_hold_refresh_is_a_no_op_during_fault_reset():
    dummy = _reset_dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__fault_reset_step = 0

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert dummy.held is False
    assert dummy.published == []
