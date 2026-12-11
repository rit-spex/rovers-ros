"""Tests for the arm hardware node: enable latches and feedback refresh."""

import math

import pytest
from std_msgs.msg import Bool

from arm_hardware.arm_hardware_node import ArmHardwareNode
from constants.CAN_constants import CAN_MESSAGE_IDS, TEENSY_CAN_MESSAGES
from constants.can_frames import build_can_frame
from helpers.arm_constants import (
    ArmJoint,
    MOTOR_PROFILE_MODE,
    PRIMARY_ARM_JOINTS,
)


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


class _Dummy:
    """Minimal stand-in exposing the attributes the latch paths touch."""

    def __init__(self):
        self.arm_enabled = True
        self.held = False
        self.forgot = False
        self.open_can_calls = []
        self.calls = []
        self.logger = _Logger()
        self._ArmHardwareNode__estop = False
        self._ArmHardwareNode__enable_ignored_logged = False
        self._ArmHardwareNode__enable_pending = False
        self._ArmHardwareNode__enable_failed = False
        self._ArmHardwareNode__ip_config_step = -1
        self._ArmHardwareNode__ip_enable_step = -1
        self._ArmHardwareNode__torque_enabled = True
        self._ArmHardwareNode__torque_state_publisher = _Publisher()
        self._ArmHardwareNode__open_can = self
        self._ArmHardwareNode__motors_target_angles = [
            float("nan")] * len(ArmJoint)
        self._ArmHardwareNode__motors_actual_angles = [
            float("nan")] * len(ArmJoint)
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
        self.calls.append(("hold",))

    def set_mode(self, motor_idx, mode):
        self.calls.append(("mode", motor_idx, mode))

    def set_interpolation_time(self, motor_idx, value, exponent):
        self.calls.append(("interp", motor_idx, value, exponent))

    def request_modes(self, motor_idx):
        self.calls.append(("request_modes", motor_idx))

    def set_controlword(self, value):
        self.calls.append(("controlword", value))

    def request_profile_diagnostics(self):
        self.calls.append(("diagnostics",))

    def _ArmHardwareNode__measured_open_can_ready(self):
        return all(
            math.isfinite(self._ArmHardwareNode__motors_actual_angles[index])
            for index in range(3))

    def _ArmHardwareNode__forget_targets(self):
        self.forgot = True

    def _ArmHardwareNode__publish_torque_state(self):
        self._ArmHardwareNode__torque_state_publisher.publish(
            Bool(data=self._ArmHardwareNode__torque_enabled))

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
    dummy._ArmHardwareNode__motors_torque = {
        motor_idx: float("nan") for motor_idx in PRIMARY_ARM_JOINTS
    }
    dummy._ArmHardwareNode__motors_current = {
        motor_idx: float("nan") for motor_idx in PRIMARY_ARM_JOINTS
    }
    dummy._ArmHardwareNode__torque_publishers = {
        motor_idx: _Publisher() for motor_idx in PRIMARY_ARM_JOINTS
    }
    dummy._ArmHardwareNode__current_publishers = {
        motor_idx: _Publisher() for motor_idx in PRIMARY_ARM_JOINTS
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


def test_ip_configuration_never_writes_controlword_zero():
    """Configuring IP must not drop drive torque with a zero controlword."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__ip_config_step = 0
    dummy._ArmHardwareNode__ip_config_wait = 0

    ArmHardwareNode._ArmHardwareNode__advance_ip_sequence(dummy)

    assert ("mode", ArmJoint.BASE, MOTOR_PROFILE_MODE) in dummy.calls
    assert not any(
        call[0] == "controlword" and call[1] == 0 for call in dummy.calls)


def test_ip_enable_preloads_the_hold_before_enabling_interpolation():
    """0x1F must not latch a stale target; write the measured pose first."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__ip_config_step = -1
    dummy._ArmHardwareNode__ip_enable_step = 0
    dummy._ArmHardwareNode__ip_enable_wait = 0
    dummy._ArmHardwareNode__enable_pending = True
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)

    ArmHardwareNode._ArmHardwareNode__advance_ip_sequence(dummy)

    assert dummy.arm_enabled is True
    assert dummy._ArmHardwareNode__enable_pending is False
    hold_index = dummy.calls.index(("hold",))
    controlword_index = dummy.calls.index(("controlword", 0x1F))
    assert hold_index < controlword_index
    assert not any(
        call[0] == "controlword" and call[1] == 0 for call in dummy.calls)


def test_non_finite_target_is_rejected_before_the_envelope_check():
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__send_motor_command(
        dummy, ArmJoint.BASE, float("nan"))

    assert dummy.published == []
