"""Tests for the arm hardware node: enable latches and feedback refresh."""

import math
import time

import pytest
from std_msgs.msg import Bool

from arm_hardware.arm_hardware_node import ArmHardwareNode
from arm_hardware.open_can_handler import OPEN_CAN
from constants.CAN_constants import CAN_MESSAGE_IDS, TEENSY_CAN_MESSAGES
from constants.can_frames import build_can_frame
from helpers.arm_constants import (
    ArmJoint,
    JOINT_MESSAGE_IDS,
    MOTOR_INTERPOLATION_TIME_EXPONENT,
    MOTOR_INTERPOLATION_TIME_VALUE,
    MOTOR_PP_CONTROLWORD,
    MOTOR_PP_JOINTS,
    MOTOR_PP_PROFILE_MODE,
    MOTOR_PROFILE_MODE,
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
        self._ArmHardwareNode__enable_requested = True
        self._ArmHardwareNode__enable_retry_at = 0.0
        self._ArmHardwareNode__hold_ready = True
        self._ArmHardwareNode__profile_diag_countdown = -1
        self._ArmHardwareNode__ip_enable_step = -1
        self._ArmHardwareNode__ip_enable_wait = 0
        self._ArmHardwareNode__ip_mode_seen = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__ip_status_seen = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__ip_interp_seen = {
            motor_idx: {1: None, 2: None}
            for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__fault_reset_step = -1
        self._ArmHardwareNode__fault_reset_wait = 0
        self._ArmHardwareNode__fault_reset_latched = False
        self._ArmHardwareNode__fault_reset_joints = []
        self._ArmHardwareNode__fault_reset_attempts = 0
        self._ArmHardwareNode__torque_enabled = True
        self._ArmHardwareNode__torque_state_publisher = _Publisher()
        self._ArmHardwareNode__hardware_armed_publisher = _Publisher()
        self._ArmHardwareNode__open_can = self
        self._ArmHardwareNode__motors_target_angles = [
            float("nan")] * len(ArmJoint)
        self._ArmHardwareNode__motors_actual_angles = [
            float("nan")] * len(ArmJoint)
        self._ArmHardwareNode__motors_actual_ticks = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__motors_feedback_at = {
            motor_idx: time.monotonic() for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__drive_faulted = {
            motor_idx: False for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__drive_not_ready = {
            motor_idx: False for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__motors_error_code = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__motors_statusword = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__motors_mode = {
            motor_idx: None for motor_idx in JOINT_MESSAGE_IDS}
        self._ArmHardwareNode__pp_enforce_at = 0.0
        self._ArmHardwareNode__pp_mode_logged = set()
        self._ArmHardwareNode__pp_profile_configured = set()
        self._ArmHardwareNode__health_poll_counter = 0
        self.fault_messages = []
        self.published = []

    # The node calls these through their name-mangled attributes.
    def publish_can(self, message):
        self.published.append(message)
        return True

    def _ArmHardwareNode__send_standard_values(self, message_id, values):
        template = TEENSY_CAN_MESSAGES[message_id]
        frame = build_can_frame(template, values)
        return self.publish_can(frame)

    def _ArmHardwareNode__send_wrist_targets(self, bend=None, twist=None):
        self.calls.append(("wrist", bend, twist))

    def _ArmHardwareNode__send_standard_angle(self, motor_idx, angle):
        self.calls.append(("standard_angle", motor_idx, angle))
        return True

    def _ArmHardwareNode__target_measured_positions(self):
        ArmHardwareNode._ArmHardwareNode__target_measured_positions(self)
        self.held = True
        self.calls.append(("hold",))

    def _ArmHardwareNode__start_ip_enable(self):
        ArmHardwareNode._ArmHardwareNode__start_ip_enable(self)

    def _ArmHardwareNode__maybe_start_enable(self):
        ArmHardwareNode._ArmHardwareNode__maybe_start_enable(self)

    def _ArmHardwareNode__publish_armed_state(self):
        self._ArmHardwareNode__hardware_armed_publisher.publish(
            Bool(data=self.arm_enabled))

    def _ArmHardwareNode__preload_pp_targets(self):
        return ArmHardwareNode._ArmHardwareNode__preload_pp_targets(self)

    def _ArmHardwareNode__ip_mode_confirmed(self):
        return ArmHardwareNode._ArmHardwareNode__ip_mode_confirmed(self)

    def _ArmHardwareNode__ip_enable_failed(self, reason):
        ArmHardwareNode._ArmHardwareNode__ip_enable_failed(self, reason)

    def _ArmHardwareNode__ip_interp_confirmed(self):
        return ArmHardwareNode._ArmHardwareNode__ip_interp_confirmed(self)

    def _ArmHardwareNode__fresh_open_can_ticks(self, motor_idx):
        return ArmHardwareNode._ArmHardwareNode__fresh_open_can_ticks(
            self, motor_idx)

    def _ArmHardwareNode__fault_reset_cycles(self, seconds):
        return ArmHardwareNode._ArmHardwareNode__fault_reset_cycles(seconds)

    def _ArmHardwareNode__fault_reset_joint_list(self, joints):
        return ArmHardwareNode._ArmHardwareNode__fault_reset_joint_list(
            self, joints)

    def _ArmHardwareNode__disable_after_fault(self):
        ArmHardwareNode._ArmHardwareNode__disable_after_fault(self)

    def _ArmHardwareNode__publish_fault_state(self):
        self.fault_messages.append([
            int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS
            if (self._ArmHardwareNode__drive_faulted[motor_idx]
                or self._ArmHardwareNode__drive_not_ready[motor_idx])])

    def set_mode(self, motor_idx, mode):
        self.calls.append(("mode", motor_idx, mode))

    def set_interpolation_time(self, motor_idx, value, exponent):
        self.calls.append(("interp", motor_idx, value, exponent))

    def set_target_position(self, motor_idx, angle):
        self.calls.append(("pp_target", motor_idx, angle))

    def hold_ticks(self, motor_idx, ticks):
        self.calls.append(("hold_ticks", motor_idx, ticks))

    def set_target_position_ticks(self, motor_idx, ticks):
        self.calls.append(("pp_target_ticks", motor_idx, ticks))

    def handles(self, motor_idx):
        return motor_idx in JOINT_MESSAGE_IDS

    def is_pp(self, motor_idx):
        return motor_idx in MOTOR_PP_JOINTS

    def expected_mode(self, motor_idx):
        return (MOTOR_PP_PROFILE_MODE if self.is_pp(motor_idx)
                else MOTOR_PROFILE_MODE)

    def enable_controlword(self, motor_idx):
        return (MOTOR_PP_CONTROLWORD if self.is_pp(motor_idx)
                else OPEN_CAN.ENABLE_CONTROLWORD)

    def configure_pp_profile(self, motor_idx):
        self.calls.append(("pp_profile", motor_idx))

    def request_modes(self, motor_idx=None):
        self.calls.append(("request_modes", motor_idx))

    def request_status(self, motor_idx=None):
        self.calls.append(("request_status", motor_idx))

    def request_error(self, motor_idx=None):
        self.calls.append(("request_error", motor_idx))

    def request_interpolation_time(self):
        self.calls.append(("request_interp",))

    def send_angle(self, motor_idx, angle):
        self.calls.append(("send_angle", motor_idx, angle))

    def set_controlword(self, value):
        self.calls.append(("controlword", value))

    def set_controlword_for(self, motor_idx, value):
        self.calls.append(("controlword_for", motor_idx, value))

    def request_profile_diagnostics(self):
        self.calls.append(("diagnostics",))

    def request_position(self):
        self.calls.append(("request_position",))

    def request_health(self):
        self.calls.append(("request_health",))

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

    def set_enabled_for(self, motor_idx, enabled):
        self.calls.append(("enable_for", motor_idx, enabled))

    def get_logger(self):
        return self.logger


def _disable(dummy):
    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=False))


def _run_ip_enable(
    dummy, mode=None, status=0x0027,
    interp=(MOTOR_INTERPOLATION_TIME_VALUE,
            MOTOR_INTERPOLATION_TIME_EXPONENT),
):
    """Drive the paced mode-confirmation sequence to completion.

    ``mode`` may be a single value for every drive or a mapping of joint to
    the mode that drive reports.  When omitted, every drive reports the mode
    it is configured for (7 for IP joints, 1 for Profile Position ones).
    ``status`` is the statusword every drive returns after the enable
    controlword (0x0027 = Operation Enabled, no fault).  ``interp`` is the
    ``(value, exponent)`` every IP drive reports for 0x60C2.
    """
    for _ in range(300):
        if dummy._ArmHardwareNode__ip_enable_step < 0:
            break
        if dummy._ArmHardwareNode__ip_enable_step == 4:
            # The sequence has requested 0x6061; answer as the drives would.
            for motor_idx in JOINT_MESSAGE_IDS:
                if isinstance(mode, dict):
                    reported = mode.get(
                        motor_idx, dummy.expected_mode(motor_idx))
                elif mode is not None:
                    reported = mode
                else:
                    reported = dummy.expected_mode(motor_idx)
                dummy._ArmHardwareNode__ip_mode_seen[motor_idx] = reported
        elif dummy._ArmHardwareNode__ip_enable_step == 5:
            for motor_idx in JOINT_MESSAGE_IDS:
                dummy._ArmHardwareNode__ip_interp_seen[motor_idx] = {
                    1: interp[0], 2: interp[1]}
        elif dummy._ArmHardwareNode__ip_enable_step == 9:
            for motor_idx in JOINT_MESSAGE_IDS:
                dummy._ArmHardwareNode__ip_status_seen[motor_idx] = status
        ArmHardwareNode._ArmHardwareNode__advance_ip_enable(dummy)
    return dummy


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
    # Torque is retained and IP stays configured, so the hold keeps using
    # 0x1F until the next enable re-runs the linear sequence.
    assert dummy._ArmHardwareNode__hold_ready is True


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
    # Torque is retained on a stop; only an explicit torque-off removes it.
    assert dummy._ArmHardwareNode__hold_ready is True


def test_refresh_hold_reasserts_drive_enable_and_hold_while_stopped():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__motors_actual_angles[:3] = [0.0, 0.0, 0.0]
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: 1000 + int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS}

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert dummy.held
    for motor_idx in JOINT_MESSAGE_IDS:
        expected = (MOTOR_PP_CONTROLWORD if motor_idx in MOTOR_PP_JOINTS
                    else OPEN_CAN.ENABLE_CONTROLWORD)
        assert ("controlword_for", motor_idx, expected) in dummy.calls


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

    assert not dummy.held
    assert dummy.open_can_calls == []


def test_repeated_disable_is_a_no_op():
    dummy = _Dummy()
    _disable(dummy)
    dummy.held = False

    _disable(dummy)

    assert not dummy.held


def test_shutdown_holds_the_pose_instead_of_disabling_torque(monkeypatch):
    """Only an explicit torque-off request may remove drive torque."""
    node = object.__new__(ArmHardwareNode)
    node.arm_enabled = True
    calls = []
    node._ArmHardwareNode__refresh_hold = lambda: calls.append("hold")
    monkeypatch.setattr(
        "rclpy.node.Node.destroy_node", lambda self: None)

    ArmHardwareNode.destroy_node(node)

    assert calls == ["hold"]
    assert node.arm_enabled is False


# ---------------------------------------------------------------------------
# Torque level
# ---------------------------------------------------------------------------

def test_torque_level_is_followed_without_latching():
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__on_torque_enabled_received(
        dummy, Bool(data=False))
    assert dummy._ArmHardwareNode__torque_enabled is False
    assert dummy._ArmHardwareNode__hold_ready is False
    assert dummy.open_can_calls == [False]
    assert dummy._ArmHardwareNode__torque_state_publisher.values == [False]

    # With no measured pose the re-enable waits for feedback rather than
    # writing 0x1F with an unloaded 0x60C1 target.
    ArmHardwareNode._ArmHardwareNode__on_torque_enabled_received(
        dummy, Bool(data=True))
    assert dummy._ArmHardwareNode__torque_enabled is True
    assert dummy.arm_enabled is False
    assert dummy.open_can_calls == [False]
    assert dummy._ArmHardwareNode__ip_enable_step == -1
    assert dummy._ArmHardwareNode__torque_state_publisher.values == [
        False, True]


def test_torque_reenable_reconfigures_ip_and_preloads_before_enabling():
    """A torque cycle must not resume 0x1F with a stale 0x60C1 target."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)

    ArmHardwareNode._ArmHardwareNode__on_torque_enabled_received(
        dummy, Bool(data=False))
    ArmHardwareNode._ArmHardwareNode__on_torque_enabled_received(
        dummy, Bool(data=True))

    # The re-enable starts the IP confirmation sequence; 0x1F is deferred.
    assert dummy.arm_enabled is False
    assert dummy._ArmHardwareNode__ip_enable_step == 0

    _run_ip_enable(dummy)

    assert dummy.arm_enabled is True
    assert dummy._ArmHardwareNode__hold_ready is True
    hold_index = dummy.calls.index(("hold",))
    controlword_index = dummy.calls.index(
        ("controlword_for", ArmJoint.SHOULDER, OPEN_CAN.ENABLE_CONTROLWORD))
    assert hold_index < controlword_index
    assert ("controlword_for", ArmJoint.BASE, MOTOR_PP_CONTROLWORD) in dummy.calls
    assert not any(
        call[0] == "controlword" and call[1] == 0 for call in dummy.calls)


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


def test_enable_confirms_mode_preloads_hold_and_enables_each_drive():
    """The linear enable sequence preloads before enabling and never writes 0."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: 1000 + int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS}

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))

    # The request starts the confirmation sequence but does not enable yet.
    assert dummy.arm_enabled is False
    assert dummy._ArmHardwareNode__ip_enable_step == 0

    _run_ip_enable(dummy)

    assert dummy.arm_enabled is True
    assert dummy._ArmHardwareNode__hold_ready is True
    assert dummy._ArmHardwareNode__profile_diag_countdown > 0
    # The base gets Profile Position, the other two get IP.
    assert ("pp_profile", ArmJoint.BASE) in dummy.calls
    assert ("mode", ArmJoint.SHOULDER, MOTOR_PROFILE_MODE) in dummy.calls
    assert ("mode", ArmJoint.ELBOW, MOTOR_PROFILE_MODE) in dummy.calls
    assert ("pp_target_ticks", ArmJoint.BASE, 1000) in dummy.calls
    assert ("hold_ticks", ArmJoint.SHOULDER, 1001) in dummy.calls
    # The Profile Position base must never be sent an IP-only write.
    assert not any(
        call[0] in ("interp", "hold_ticks")
        and call[1] == ArmJoint.BASE
        for call in dummy.calls)
    assert dummy.calls.count(("hold",)) >= 2
    hold_index = dummy.calls.index(("hold",))
    controlword_index = dummy.calls.index(
        ("controlword_for", ArmJoint.SHOULDER, OPEN_CAN.ENABLE_CONTROLWORD))
    pp_index = dummy.calls.index(("pp_target_ticks", ArmJoint.BASE, 1000))
    assert hold_index < controlword_index
    assert pp_index < controlword_index
    assert ("controlword_for", ArmJoint.BASE, MOTOR_PP_CONTROLWORD) in dummy.calls
    assert not any(
        call[0] == "controlword" and call[1] == 0 for call in dummy.calls)


def test_enable_refuses_0x1f_when_ip_mode_is_not_confirmed():
    """A drive still in PP must stay on 0x0F; bit 4 there is a set-point."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))
    _run_ip_enable(dummy, mode=1)

    assert dummy.arm_enabled is False
    assert dummy._ArmHardwareNode__hold_ready is False
    assert dummy._ArmHardwareNode__ip_enable_step == -1
    assert ("controlword", 0x0F) in dummy.calls
    assert ("controlword", 0x1F) not in dummy.calls


def test_enable_refuses_0x1f_when_one_drive_is_not_in_ip():
    """One unconfirmed drive is enough to keep 0x1F from being written."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))
    _run_ip_enable(dummy, mode={ArmJoint.ELBOW: 1})

    assert dummy.arm_enabled is False
    assert ("controlword", 0x1F) not in dummy.calls


def test_enable_refuses_0x1f_when_a_drive_is_faulted():
    """A latched fault must not be papered over with a 0x1F enable."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))
    _run_ip_enable(dummy)

    assert dummy.arm_enabled is False
    assert ("controlword", 0x1F) not in dummy.calls
    assert dummy._ArmHardwareNode__ip_enable_step == -1


def test_enable_falls_back_when_operation_enabled_is_not_confirmed():
    """0x1F without Operation Enabled must not arm the node."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))
    _run_ip_enable(dummy, status=0x0023)  # bit 2 (Operation Enabled) clear

    assert dummy.arm_enabled is False
    assert dummy._ArmHardwareNode__hold_ready is False
    assert dummy.calls[-1] == ("controlword", 0x0F)
    assert any(
        "not in Operation Enabled" in message
        for message in dummy.logger.messages)


def test_enable_refuses_0x1f_when_interp_period_is_not_confirmed():
    """A dropped 0x60C2 write must not silently enable a 25 Hz stream."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))
    _run_ip_enable(dummy, interp=(4, -2))

    assert dummy.arm_enabled is False
    assert ("controlword", 0x1F) not in dummy.calls
    assert any(
        "Interpolation period not confirmed" in message
        for message in dummy.logger.messages)


def test_send_motor_command_caches_ip_target_without_sending():
    """IP targets are streamed by the timer, not from the callback."""
    dummy = _Dummy()
    dummy.arm_enabled = True

    ArmHardwareNode._ArmHardwareNode__send_motor_command(
        dummy, ArmJoint.SHOULDER, 0.1)

    assert (
        dummy._ArmHardwareNode__motors_target_angles[ArmJoint.SHOULDER]
        == 0.1)
    assert not any(call[0] == "send_angle" for call in dummy.calls)


def test_send_motor_command_sends_pp_target_immediately():
    """A Profile Position joint must follow 0x607A as each target arrives."""
    dummy = _Dummy()
    dummy.arm_enabled = True

    ArmHardwareNode._ArmHardwareNode__send_motor_command(
        dummy, ArmJoint.BASE, 0.1)
    ArmHardwareNode._ArmHardwareNode__send_motor_command(
        dummy, ArmJoint.BASE, 0.1)

    assert dummy._ArmHardwareNode__motors_target_angles[ArmJoint.BASE] == 0.1
    assert [
        call for call in dummy.calls if call[0] == "send_angle"] == [
        ("send_angle", ArmJoint.BASE, 0.1)]


def test_stream_opencan_targets_sends_every_cached_ip_target():
    dummy = _Dummy()
    dummy.arm_enabled = True
    dummy._ArmHardwareNode__hold_ready = True
    for motor_idx in JOINT_MESSAGE_IDS:
        dummy._ArmHardwareNode__motors_target_angles[motor_idx] = 0.25

    ArmHardwareNode._ArmHardwareNode__stream_opencan_targets(dummy)

    for motor_idx in JOINT_MESSAGE_IDS:
        if motor_idx in MOTOR_PP_JOINTS:
            continue
        assert ("send_angle", motor_idx, 0.25) in dummy.calls
    assert not any(
        call[0] == "send_angle" and call[1] == ArmJoint.BASE
        for call in dummy.calls)


def test_stream_opencan_targets_is_silent_when_disabled():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = True
    for motor_idx in JOINT_MESSAGE_IDS:
        dummy._ArmHardwareNode__motors_target_angles[motor_idx] = 0.25

    ArmHardwareNode._ArmHardwareNode__stream_opencan_targets(dummy)

    assert not any(call[0] == "send_angle" for call in dummy.calls)


def test_stream_opencan_targets_holds_measured_ticks_without_a_target():
    """An unset IP target must not starve the interpolation buffer."""
    dummy = _Dummy()
    dummy.arm_enabled = True
    dummy._ArmHardwareNode__hold_ready = True
    for motor_idx in JOINT_MESSAGE_IDS:
        dummy._ArmHardwareNode__motors_actual_angles[motor_idx] = 0.0
        dummy._ArmHardwareNode__motors_actual_ticks[motor_idx] = 1234

    ArmHardwareNode._ArmHardwareNode__stream_opencan_targets(dummy)

    for motor_idx in JOINT_MESSAGE_IDS:
        if motor_idx in MOTOR_PP_JOINTS:
            continue
        assert ("hold_ticks", motor_idx, 1234) in dummy.calls


def test_stream_opencan_targets_skips_stale_feedback():
    """A stale tick must never be substituted into 0x60C1."""
    dummy = _Dummy()
    dummy.arm_enabled = True
    dummy._ArmHardwareNode__hold_ready = True
    for motor_idx in JOINT_MESSAGE_IDS:
        dummy._ArmHardwareNode__motors_actual_angles[motor_idx] = 0.0
        dummy._ArmHardwareNode__motors_actual_ticks[motor_idx] = 1234
        dummy._ArmHardwareNode__motors_feedback_at[motor_idx] = (
            time.monotonic() - 10.0)

    ArmHardwareNode._ArmHardwareNode__stream_opencan_targets(dummy)

    assert not any(call[0] == "hold_ticks" for call in dummy.calls)


def test_refresh_hold_does_not_write_during_the_enable_sequence():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__ip_enable_step = 0

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert not dummy.held
    assert not any(call[0] == "controlword_for" for call in dummy.calls)


def test_enable_retry_waits_for_the_backoff_then_starts():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)
    dummy._ArmHardwareNode__enable_retry_at = time.monotonic() + 10.0

    ArmHardwareNode._ArmHardwareNode__maybe_start_enable(dummy)
    assert dummy._ArmHardwareNode__ip_enable_step == -1

    dummy._ArmHardwareNode__enable_retry_at = 0.0
    ArmHardwareNode._ArmHardwareNode__maybe_start_enable(dummy)
    assert dummy._ArmHardwareNode__ip_enable_step == 0


def _run_fault_reset(dummy):
    for _ in range(100):
        if dummy._ArmHardwareNode__fault_reset_step < 0:
            break
        if dummy._ArmHardwareNode__fault_reset_step == 3:
            dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = False
        ArmHardwareNode._ArmHardwareNode__advance_fault_reset(dummy)
    return dummy


def test_fault_reset_writes_the_standard_controlwords():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    ArmHardwareNode._ArmHardwareNode__fault_reset_callback(
        dummy, Bool(data=True))
    _run_fault_reset(dummy)

    assert ("controlword_for", ArmJoint.BASE, 0x0006) in dummy.calls
    assert ("controlword_for", ArmJoint.BASE, 0x0086) in dummy.calls
    assert not any(
        call[0] == "controlword_for" and call[1] == ArmJoint.ELBOW
        for call in dummy.calls)
    assert dummy._ArmHardwareNode__fault_reset_step == -1
    assert any(
        "faults cleared" in message for message in dummy.logger.messages)


def test_fault_reset_retries_and_reports_the_drive_error():
    """A drive that ignores every reset edge must not fail silently."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True
    dummy._ArmHardwareNode__motors_statusword[ArmJoint.BASE] = 0x043F
    dummy._ArmHardwareNode__motors_error_code[ArmJoint.BASE] = 0x2310

    ArmHardwareNode._ArmHardwareNode__fault_reset_callback(
        dummy, Bool(data=True))
    for _ in range(400):
        if dummy._ArmHardwareNode__fault_reset_step < 0:
            break
        ArmHardwareNode._ArmHardwareNode__advance_fault_reset(dummy)

    assert dummy._ArmHardwareNode__fault_reset_step == -1
    assert any(
        "incomplete on BASE" in message
        for message in dummy.logger.messages)
    assert any("0x2310" in message for message in dummy.logger.messages)


def test_fault_reset_rearms_when_enable_is_still_requested():
    """The reset leaves Shutdown; a still-enabled master must get torque back."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__enable_requested = True
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    ArmHardwareNode._ArmHardwareNode__fault_reset_callback(
        dummy, Bool(data=True))
    _run_fault_reset(dummy)

    assert dummy._ArmHardwareNode__ip_enable_step == 0
    assert dummy._ArmHardwareNode__enable_retry_at == 0.0


def test_fault_reset_does_not_rearm_after_a_disable():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__enable_requested = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    ArmHardwareNode._ArmHardwareNode__fault_reset_callback(
        dummy, Bool(data=True))
    _run_fault_reset(dummy)

    assert dummy._ArmHardwareNode__ip_enable_step == -1


def test_hardware_armed_state_tracks_the_enable_sequence():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)

    dummy._ArmHardwareNode__publish_armed_state()
    assert dummy._ArmHardwareNode__hardware_armed_publisher.values == [False]

    ArmHardwareNode._ArmHardwareNode__maybe_start_enable(dummy)
    _run_ip_enable(dummy)
    assert dummy._ArmHardwareNode__hardware_armed_publisher.values[-1] is True

    dummy.arm_enabled = False
    dummy._ArmHardwareNode__publish_armed_state()
    assert dummy._ArmHardwareNode__hardware_armed_publisher.values[-1] is False


def test_fault_reset_callback_refuses_while_enabled():
    dummy = _Dummy()
    dummy.arm_enabled = True
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    ArmHardwareNode._ArmHardwareNode__fault_reset_callback(
        dummy, Bool(data=True))

    assert dummy._ArmHardwareNode__fault_reset_step == -1
    assert any(
        "Ignoring fault reset" in message
        for message in dummy.logger.messages)


def test_enable_reassert_refreshes_the_pp_guard_per_joint():
    """A mid-run drive reset must find 0x607A at the measured pose."""
    dummy = _Dummy()
    dummy.arm_enabled = True
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: 1000 + int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS}

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))

    for motor_idx in JOINT_MESSAGE_IDS:
        if motor_idx in MOTOR_PP_JOINTS:
            continue
        assert (
            "pp_target_ticks", motor_idx, 1000 + int(motor_idx)) in dummy.calls
        assert (
            "controlword_for", motor_idx,
            OPEN_CAN.ENABLE_CONTROLWORD) in dummy.calls
    # The Profile Position base must never have its motion target rewritten
    # from feedback by the once-a-second enable re-assert.
    assert not any(
        call[0] in ("pp_target_ticks", "pp_target")
        and call[1] == ArmJoint.BASE
        for call in dummy.calls)
    assert ("controlword_for", ArmJoint.BASE, MOTOR_PP_CONTROLWORD) in dummy.calls
    assert dummy.open_can_calls == []


def test_enable_reassert_holds_without_0x1f_when_feedback_is_stale():
    """No fresh 0x607A guard means no 0x1F: hold on 0x0F instead."""
    dummy = _Dummy()
    dummy.arm_enabled = True
    # The dummy starts with NaN angles and no ticks, so every guard is
    # skipped.

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))

    assert not any(call[0] == "pp_target" for call in dummy.calls)
    assert not any(call[0] == "enable_for" for call in dummy.calls)
    assert [
        call for call in dummy.calls if call[0] == "controlword_for"] == [
        ("controlword_for", motor_idx,
         MOTOR_PP_CONTROLWORD if motor_idx in MOTOR_PP_JOINTS else 0x0F)
        for motor_idx in JOINT_MESSAGE_IDS]
    assert dummy.open_can_calls == []


def test_start_ip_enable_clears_the_cached_mode():
    """A prior mode 7 must not make a reset drive look confirmed."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__motors_actual_angles = [0.0] * len(ArmJoint)
    for motor_idx in JOINT_MESSAGE_IDS:
        dummy._ArmHardwareNode__ip_mode_seen[motor_idx] = MOTOR_PROFILE_MODE

    ArmHardwareNode._ArmHardwareNode__start_ip_enable(dummy)

    assert all(
        mode is None
        for mode in dummy._ArmHardwareNode__ip_mode_seen.values())


def test_target_measured_positions_uses_raw_ticks():
    """The hold must use 0x6064 directly, not a single-turn radian value."""
    dummy = _Dummy()
    angles = [float("nan")] * len(ArmJoint)
    for motor_idx in JOINT_MESSAGE_IDS:
        angles[motor_idx] = 0.0
    dummy._ArmHardwareNode__motors_actual_angles = angles
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: 1000 + int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS}

    ArmHardwareNode._ArmHardwareNode__target_measured_positions(dummy)

    for motor_idx in JOINT_MESSAGE_IDS:
        ticks = 1000 + int(motor_idx)
        if motor_idx in MOTOR_PP_JOINTS:
            assert ("pp_target_ticks", motor_idx, ticks) in dummy.calls
        else:
            assert ("hold_ticks", motor_idx, ticks) in dummy.calls


def test_target_measured_positions_skips_a_stale_tick():
    """A post-reset cached tick must not be preloaded as the hold."""
    dummy = _Dummy()
    angles = [float("nan")] * len(ArmJoint)
    for motor_idx in JOINT_MESSAGE_IDS:
        angles[motor_idx] = 0.0
    dummy._ArmHardwareNode__motors_actual_angles = angles
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: 1000 + int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS}
    dummy._ArmHardwareNode__motors_feedback_at[ArmJoint.SHOULDER] = 0.0

    ArmHardwareNode._ArmHardwareNode__target_measured_positions(dummy)

    assert ("pp_target_ticks", ArmJoint.BASE, 1000) in dummy.calls
    assert ("hold_ticks", ArmJoint.ELBOW, 1002) in dummy.calls
    assert not any(
        call[0] in ("hold_ticks", "pp_target_ticks")
        and call[1] == ArmJoint.SHOULDER
        for call in dummy.calls)


def test_measured_open_can_ready_requires_fresh_feedback():
    dummy = _Dummy()
    dummy._ArmHardwareNode__motors_actual_angles[:3] = [0.0, 0.0, 0.0]
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: 1000 for motor_idx in JOINT_MESSAGE_IDS}

    assert ArmHardwareNode._ArmHardwareNode__measured_open_can_ready(dummy)

    dummy._ArmHardwareNode__motors_feedback_at[ArmJoint.ELBOW] = 0.0
    assert not ArmHardwareNode._ArmHardwareNode__measured_open_can_ready(
        dummy)


def test_drive_fault_is_logged_once_and_clear_is_logged():
    """A tripped drive must be visible without logging on every poll."""
    dummy = _Dummy()
    dummy.decode_statusword = lambda message: 0x0008
    dummy.decode_error_code = lambda message: None

    ArmHardwareNode._ArmHardwareNode__handle_drive_health(
        dummy, ArmJoint.BASE, object())
    ArmHardwareNode._ArmHardwareNode__handle_drive_health(
        dummy, ArmJoint.BASE, object())

    faults = [
        message for message in dummy.logger.messages
        if "drive fault (statusword" in message]
    assert len(faults) == 1

    dummy.decode_statusword = lambda message: None
    dummy.decode_error_code = lambda message: 0x8611
    ArmHardwareNode._ArmHardwareNode__handle_drive_health(
        dummy, ArmJoint.BASE, object())
    assert any("0x8611" in message for message in dummy.logger.messages)

    dummy.decode_statusword = lambda message: 0x0237
    ArmHardwareNode._ArmHardwareNode__handle_drive_health(
        dummy, ArmJoint.BASE, object())
    assert any(
        "fault cleared" in message for message in dummy.logger.messages)


def test_lost_operation_enabled_latches_and_clears():
    """A drive that leaves Operation Enabled is reported and then cleared."""
    dummy = _Dummy()
    dummy.arm_enabled = True
    dummy.decode_statusword = lambda message: 0x0023  # bit 2 clear
    dummy.decode_error_code = lambda message: None

    ArmHardwareNode._ArmHardwareNode__handle_drive_health(
        dummy, ArmJoint.BASE, object())

    assert dummy.arm_enabled is False
    assert dummy._ArmHardwareNode__drive_not_ready[ArmJoint.BASE] is True
    assert dummy.fault_messages[-1] == [int(ArmJoint.BASE)]

    # Still latched while the drive has not returned to Operation Enabled.
    ArmHardwareNode._ArmHardwareNode__handle_drive_health(
        dummy, ArmJoint.BASE, object())
    assert dummy._ArmHardwareNode__drive_not_ready[ArmJoint.BASE] is True

    dummy.decode_statusword = lambda message: 0x0027  # bit 2 set
    ArmHardwareNode._ArmHardwareNode__handle_drive_health(
        dummy, ArmJoint.BASE, object())

    assert dummy._ArmHardwareNode__drive_not_ready[ArmJoint.BASE] is False
    assert dummy.fault_messages[-1] == []


def test_enable_waits_for_feedback_before_configuring_ip():
    """A boot-time enable must not preload 0 or enable interpolation yet."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__motors_actual_angles = [
        float("nan")] * len(ArmJoint)

    ArmHardwareNode._ArmHardwareNode__on_arm_enable_received(
        dummy, Bool(data=True))

    assert dummy.arm_enabled is False
    assert dummy._ArmHardwareNode__ip_enable_step == -1
    assert ("controlword", 0x1F) not in dummy.calls
    assert any(
        "Waiting for OpenCAN feedback" in message
        for message in dummy.logger.messages)
    assert not any(call[0] == "mode" for call in dummy.calls)
    assert not any(call[0] == "controlword" for call in dummy.calls)


def test_refresh_hold_uses_0f_before_ip_is_ready():
    """Before the preload, hold must not enable interpolation."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = False
    dummy._ArmHardwareNode__motors_actual_angles[:3] = [0.0, 0.0, 0.0]
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: 1000 + int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS}

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert dummy.held is True
    for motor_idx in JOINT_MESSAGE_IDS:
        expected = (MOTOR_PP_CONTROLWORD if motor_idx in MOTOR_PP_JOINTS
                    else 0x0F)
        assert ("controlword_for", motor_idx, expected) in dummy.calls


def test_refresh_hold_waits_for_feedback_before_writing_a_controlword():
    """A boot-time hold must not energize a drive with a 0x60C1 of zero."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__hold_ready = True

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert dummy.held is True
    assert ("request_position",) in dummy.calls
    assert not any(
        call[0] in ("controlword", "controlword_for") for call in dummy.calls)


def test_refresh_hold_skips_only_the_stale_drive():
    """One stale drive must not stop the other two holds."""
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__motors_actual_angles[:3] = [0.0, 0.0, 0.0]
    dummy._ArmHardwareNode__motors_actual_ticks = {
        motor_idx: 1000 + int(motor_idx) for motor_idx in JOINT_MESSAGE_IDS}
    dummy._ArmHardwareNode__motors_feedback_at[ArmJoint.SHOULDER] = 0.0

    ArmHardwareNode._ArmHardwareNode__refresh_hold(dummy)

    assert ("controlword_for", ArmJoint.BASE, MOTOR_PP_CONTROLWORD) in dummy.calls
    assert ("controlword_for", ArmJoint.ELBOW, OPEN_CAN.ENABLE_CONTROLWORD) in dummy.calls
    assert not any(
        call[0] == "controlword_for" and call[1] == ArmJoint.SHOULDER
        for call in dummy.calls)


def test_ip_mode_response_is_captured_while_confirming():
    """The 0x6061 reply must feed the sequence's confirmation check."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__ip_enable_step = 4
    dummy.decode_modes = lambda message: MOTOR_PROFILE_MODE

    ArmHardwareNode._ArmHardwareNode__handle_profile_diagnostic(
        dummy, ArmJoint.BASE, object())

    assert (dummy._ArmHardwareNode__ip_mode_seen[ArmJoint.BASE]
            == MOTOR_PROFILE_MODE)


def test_profile_position_self_heal_configures_a_misreported_base():
    """A base that boots in the wrong mode must be reconfigured even faulted."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__motors_mode[ArmJoint.BASE] = MOTOR_PROFILE_MODE
    dummy._ArmHardwareNode__drive_faulted[ArmJoint.BASE] = True

    ArmHardwareNode._ArmHardwareNode__enforce_pp_modes(dummy)

    assert ("pp_profile", ArmJoint.BASE) in dummy.calls
    assert ("request_modes", ArmJoint.BASE) in dummy.calls
    assert not any(
        call[0] == "pp_profile" and call[1] == ArmJoint.SHOULDER
        for call in dummy.calls)
    assert any(
        "running Profile Position" in message
        for message in dummy.logger.messages)


def test_profile_position_self_heal_is_a_no_op_once_confirmed():
    dummy = _Dummy()
    dummy._ArmHardwareNode__motors_mode[ArmJoint.BASE] = (
        MOTOR_PP_PROFILE_MODE)

    ArmHardwareNode._ArmHardwareNode__enforce_pp_modes(dummy)

    assert not any(call[0] == "pp_profile" for call in dummy.calls)


def test_profile_position_self_heal_retries_with_the_mode_only():
    """An unconfirmed drive must not get the whole limit burst every second."""
    dummy = _Dummy()
    dummy._ArmHardwareNode__motors_mode[ArmJoint.BASE] = MOTOR_PROFILE_MODE

    ArmHardwareNode._ArmHardwareNode__enforce_pp_modes(dummy)
    dummy.calls.clear()
    dummy._ArmHardwareNode__pp_enforce_at = 0.0
    ArmHardwareNode._ArmHardwareNode__enforce_pp_modes(dummy)

    assert not any(call[0] == "pp_profile" for call in dummy.calls)
    assert ("mode", ArmJoint.BASE, MOTOR_PP_PROFILE_MODE) in dummy.calls
    assert ("request_modes", ArmJoint.BASE) in dummy.calls


def test_profile_position_self_heal_does_not_run_during_the_enable_sequence():
    dummy = _Dummy()
    dummy._ArmHardwareNode__motors_mode[ArmJoint.BASE] = MOTOR_PROFILE_MODE
    dummy._ArmHardwareNode__ip_enable_step = 0

    ArmHardwareNode._ArmHardwareNode__enforce_pp_modes(dummy)

    assert not any(call[0] == "pp_profile" for call in dummy.calls)


def test_mode_change_is_logged_only_on_transition():
    """The periodic 0x6061 poll must not log a line per sample."""
    dummy = _Dummy()
    dummy.decode_modes = lambda message: MOTOR_PROFILE_MODE
    dummy.decode_supported_modes = lambda message: None
    dummy.decode_interpolation_time = lambda message: None

    def mode_lines():
        return [
            message for message in dummy.logger.messages
            if "confirmed" in message or "expected" in message]

    for _ in range(5):
        ArmHardwareNode._ArmHardwareNode__handle_profile_diagnostic(
            dummy, ArmJoint.SHOULDER, object())

    assert len(mode_lines()) == 1
    assert "confirmed" in mode_lines()[0]

    dummy.decode_modes = lambda message: MOTOR_PP_PROFILE_MODE
    ArmHardwareNode._ArmHardwareNode__handle_profile_diagnostic(
        dummy, ArmJoint.SHOULDER, object())

    assert len(mode_lines()) == 2
    assert "expected" in mode_lines()[1]


def test_estop_cancels_a_pending_ip_confirmation():
    dummy = _Dummy()
    dummy.arm_enabled = False
    dummy._ArmHardwareNode__ip_enable_step = 3

    ArmHardwareNode._ArmHardwareNode__on_estop_received(
        dummy, Bool(data=True))

    assert dummy._ArmHardwareNode__ip_enable_step == -1


def test_non_finite_target_is_rejected_before_the_envelope_check():
    dummy = _Dummy()

    ArmHardwareNode._ArmHardwareNode__send_motor_command(
        dummy, ArmJoint.BASE, float("nan"))

    assert dummy.published == []
