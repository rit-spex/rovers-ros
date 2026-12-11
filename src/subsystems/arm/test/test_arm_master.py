"""Behaviour tests for arm master ownership, readiness, and arbitration."""

import math
import time

import pytest
from custom_interfaces.msg import ArmJointsPose, Velocity
from std_msgs.msg import Bool, Float32, Int8, String, UInt8, UInt8MultiArray

from arm_master.arm_master_node import (
    ArmMasterNode,
    JointReadiness,
    parse_control_source,
)
from helpers.arm_constants import (
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_GUIDE,
    ACTION_ACTIVE_HOMING,
    ACTION_ACTIVE_IDLE,
    ACTION_ACTIVE_RESTING,
    ACTION_ACTIVE_ZENITH,
    ARM_ACTION_CANCEL_COMMAND,
    ARM_ERROR_REJECTED,
    ARM_ERROR_UNKNOWN_COMMAND,
    ARM_JOINT_NAMES,
    ARM_POSE_SOURCE_ACTION_DRIVER,
    ARM_POSE_SOURCE_CALIBRATION,
    ARM_POSE_SOURCE_COBOT,
    ARM_POSE_SOURCE_ROUTE_PLANNER,
    COBOT_TOGGLE_COMMAND,
    ArmControlSource,
    ArmJoint,
    ArmLimitMode,
    FEEDBACK_TIMEOUT_SEC,
    HOMING_TARGET,
)
from helpers.state_policy import ArmPolicy
from helpers.kinematics.model import build_arm_fk_model


class _Publisher:
    """Minimal publisher stand-in that records message data."""

    def __init__(self):
        self.values = []

    def publish(self, msg):
        self.values.append(msg.data)


class _MessagePublisher:
    """Publisher stand-in that records whole messages."""

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class _Log:
    """Logger stand-in for a bare node."""

    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(("info", message))

    def warning(self, message):
        self.messages.append(("warning", message))

    def error(self, message):
        self.messages.append(("error", message))


def _make_node(ready=True):
    """Build a bare master with the fields the tests touch."""
    node = object.__new__(ArmMasterNode)
    node._ArmMasterNode__estop = False
    node._ArmMasterNode__arm_enabled = True
    node._ArmMasterNode__hardware_armed = True
    node._ArmMasterNode__torque_enabled = True
    node._ArmMasterNode__drive_faulted = False
    node._ArmMasterNode__control_source = ArmControlSource.TELEOP
    node._ArmMasterNode__ready = ready
    node._ArmMasterNode__readiness = JointReadiness(
        5, FEEDBACK_TIMEOUT_SEC)
    if ready:
        now = time.monotonic()
        for index in range(5):
            node._ArmMasterNode__readiness.update(
                index, HOMING_TARGET[index], now)
    node._ArmMasterNode__planner_pose = None
    node._ArmMasterNode__planner_at = 0.0
    node._ArmMasterNode__action_pose = None
    node._ArmMasterNode__action_at = 0.0
    node._ArmMasterNode__cobot_pose = None
    node._ArmMasterNode__cobot_at = 0.0
    node._ArmMasterNode__calibration_pose = None
    node._ArmMasterNode__calibration_at = 0.0
    node._ArmMasterNode__measured = list(HOMING_TARGET)
    node._ArmMasterNode__policy = ArmPolicy()
    node._ArmMasterNode__fk_model = build_arm_fk_model()
    node._ArmMasterNode__action_state = ACTION_ACTIVE_IDLE
    node._ArmMasterNode__action_state_at = 0.0
    node._ArmMasterNode__torque_request = True
    node._ArmMasterNode__last_authorized_pose = None
    node._ArmMasterNode__resting_cancel_sent = False
    node._ArmMasterNode__held_resting_mode = False
    node._ArmMasterNode__zenith_region = False
    node._ArmMasterNode__error_seq = 0
    node._ArmMasterNode__pose_publisher = _MessagePublisher()
    node._ArmMasterNode__velocity_publisher = _MessagePublisher()
    node._ArmMasterNode__ready_publisher = _Publisher()
    node._ArmMasterNode__control_source_publisher = _Publisher()
    node._ArmMasterNode__limit_mode_publisher = _Publisher()
    node._ArmMasterNode__locked_publisher = _Publisher()
    node._ArmMasterNode__planar_publisher = _Publisher()
    node._ArmMasterNode__flipped_publisher = _Publisher()
    node._ArmMasterNode__zenith_publisher = _Publisher()
    node._ArmMasterNode__error_publisher = _MessagePublisher()
    node._ArmMasterNode__error_reason_publisher = _MessagePublisher()
    node._ArmMasterNode__admit_publisher = _Publisher()
    node._ArmMasterNode__torque_publisher = _Publisher()
    node._ArmMasterNode__resting_publisher = _Publisher()
    node._ArmMasterNode__end_effector_publisher = _Publisher()
    node._ArmMasterNode__action_cancel_publisher = _Publisher()
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


def _pose(angles, source, speed=0.0):
    return ArmJointsPose(
        **dict(zip(
            ARM_JOINT_NAMES,
            (float(value) for value in angles))),
        source=source,
        max_joint_speed=speed,
    )


# ---------------------------------------------------------------------------
# Pure helpers
# ---------------------------------------------------------------------------


def test_control_source_parsing():
    assert parse_control_source(1) is ArmControlSource.TELEOP
    assert parse_control_source("2") is ArmControlSource.AUTO
    assert parse_control_source("3") is ArmControlSource.TYPING
    assert parse_control_source("4") is ArmControlSource.ACTION_DRIVER
    assert parse_control_source("5") is ArmControlSource.COBOT
    assert parse_control_source("6") is ArmControlSource.CALIBRATION
    assert parse_control_source(99) is None
    assert parse_control_source("nope") is None


def test_teleop_preempts_auto_when_the_arm_is_ready():
    node = _make_node(ready=True)
    node._ArmMasterNode__control_source = ArmControlSource.AUTO

    source, accepted, _ = node._ArmMasterNode__select_control_source(
        ArmControlSource.TELEOP)

    assert accepted
    assert source is ArmControlSource.TELEOP


def test_every_requested_source_needs_a_ready_arm_and_no_estop():
    for request in (
            ArmControlSource.TELEOP,
            ArmControlSource.AUTO,
            ArmControlSource.TYPING,
            ArmControlSource.COBOT,
            ArmControlSource.CALIBRATION):
        node = _make_node(ready=True)
        source, accepted, _ = node._ArmMasterNode__select_control_source(
            request)
        assert accepted
        assert source is request

        for ready, estop in ((False, False), (True, True)):
            node = _make_node(ready=ready)
            node._ArmMasterNode__estop = estop
            source, accepted, _ = (
                node._ArmMasterNode__select_control_source(request))
            assert not accepted
            assert source is node._ArmMasterNode__control_source


def test_action_driver_cannot_request_control():
    node = _make_node(ready=True)

    source, accepted, _ = node._ArmMasterNode__select_control_source(
        ArmControlSource.ACTION_DRIVER)

    assert not accepted
    assert source is ArmControlSource.TELEOP


def test_cobot_toggle_switches_between_teleop_and_cobot():
    node = _make_node(ready=True)

    node._ArmMasterNode__toggle_cobot()
    assert node._ArmMasterNode__control_source is ArmControlSource.COBOT

    node._ArmMasterNode__toggle_cobot()
    assert node._ArmMasterNode__control_source is ArmControlSource.TELEOP


def test_cobot_toggle_is_rejected_when_not_ready():
    node = _make_node(ready=False)

    node._ArmMasterNode__toggle_cobot()

    assert node._ArmMasterNode__control_source is ArmControlSource.TELEOP


def test_cobot_pose_is_accepted_only_while_cobot_owns():
    node = _make_node(ready=True)
    pose = _pose(HOMING_TARGET, ARM_POSE_SOURCE_COBOT, speed=0.1)

    node._ArmMasterNode__on_producer_pose_received(pose)
    assert node._ArmMasterNode__cobot_pose is None

    node._ArmMasterNode__control_source = ArmControlSource.COBOT
    node._ArmMasterNode__on_producer_pose_received(pose)
    assert node._ArmMasterNode__cobot_pose is not None

    angles, speed, source = node._ArmMasterNode__authorized_pose(
        time.monotonic())
    assert angles == pytest.approx(HOMING_TARGET)
    assert speed == pytest.approx(0.1)
    assert source == ARM_POSE_SOURCE_COBOT


def test_planner_pose_is_rejected_while_cobot_owns():
    node = _make_node(ready=True)
    node._ArmMasterNode__control_source = ArmControlSource.COBOT
    pose = _pose(HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER)

    node._ArmMasterNode__on_producer_pose_received(pose)

    assert node._ArmMasterNode__planner_pose is None


def test_calibration_pose_is_accepted_only_for_calibration():
    node = _make_node(ready=True)
    pose = _pose(HOMING_TARGET, ARM_POSE_SOURCE_CALIBRATION)

    node._ArmMasterNode__on_producer_pose_received(pose)
    assert node._ArmMasterNode__calibration_pose is None

    node._ArmMasterNode__control_source = ArmControlSource.CALIBRATION
    node._ArmMasterNode__on_producer_pose_received(pose)
    assert node._ArmMasterNode__calibration_pose is not None


def test_cobot_command_routes_to_the_toggle():
    node = _make_node(ready=True)
    node._ArmMasterNode__on_command_received(String(data=COBOT_TOGGLE_COMMAND))
    assert node._ArmMasterNode__control_source is ArmControlSource.COBOT


def test_typing_command_toggles_typing_ownership():
    node = _make_node(ready=True)

    node._ArmMasterNode__on_command_received(String(data="typing"))
    assert node._ArmMasterNode__control_source is ArmControlSource.TYPING

    node._ArmMasterNode__on_command_received(String(data="typing"))
    assert node._ArmMasterNode__control_source is ArmControlSource.TELEOP


def test_calibration_command_is_left_to_the_calibration_tool():
    node = _make_node(ready=True)

    node._ArmMasterNode__on_command_received(String(data="calibration"))

    assert node._ArmMasterNode__control_source is ArmControlSource.TELEOP


def test_joint_readiness_expires():
    readiness = JointReadiness(2, 1.0)
    readiness.update(0, 0.1, now=10.0)
    readiness.update(1, 0.2, now=10.0)
    assert readiness.ready(now=10.5)
    assert not readiness.ready(now=11.5)


def test_joint_readiness_rejects_non_finite():
    readiness = JointReadiness(2, 1.0)
    readiness.update(0, 0.1, now=10.0)
    readiness.update(1, float("nan"), now=10.0)
    assert not readiness.ready(now=10.0)


# ---------------------------------------------------------------------------
# Node behaviour
# ---------------------------------------------------------------------------


def test_master_publishes_ready_from_fresh_feedback():
    node = _make_node(ready=True)

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__ready_publisher.values[-1] is True
    assert node._ArmMasterNode__ready is True


def test_master_drops_ready_when_feedback_is_stale():
    node = _make_node(ready=False)

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__ready_publisher.values[-1] is False


def test_master_drops_ready_while_the_arm_is_disabled():
    node = _make_node(ready=True)
    node._ArmMasterNode__arm_enabled = False

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__ready_publisher.values[-1] is False


def test_master_drops_ready_while_hardware_is_not_armed():
    node = _make_node(ready=True)
    node._ArmMasterNode__hardware_armed = False

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__ready_publisher.values[-1] is False


def test_master_tracks_the_hardware_armed_level():
    node = _make_node(ready=True)

    node._ArmMasterNode__on_hardware_armed_received(Bool(data=False))
    assert node._ArmMasterNode__hardware_armed is False

    node._ArmMasterNode__on_hardware_armed_received(Bool(data=True))
    assert node._ArmMasterNode__hardware_armed is True


def test_master_drops_ready_while_torque_is_disabled():
    node = _make_node(ready=True)
    node._ArmMasterNode__torque_enabled = False

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__ready_publisher.values[-1] is False


def test_master_drops_ready_while_a_drive_is_faulted():
    node = _make_node(ready=True)
    node._ArmMasterNode__drive_faulted = True

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__ready_publisher.values[-1] is False


def test_master_tracks_the_hardware_drive_fault():
    node = _make_node()
    node._ArmMasterNode__on_drive_fault_received(
        UInt8MultiArray(data=[0, 2]))
    assert node._ArmMasterNode__drive_faulted is True

    node._ArmMasterNode__on_drive_fault_received(UInt8MultiArray(data=[]))
    assert node._ArmMasterNode__drive_faulted is False


def test_master_tracks_enable_and_torque_levels():
    node = _make_node()

    node._ArmMasterNode__on_arm_enable_received(Bool(data=False))
    node._ArmMasterNode__on_torque_state_received(Bool(data=False))

    assert node._ArmMasterNode__arm_enabled is False
    assert node._ArmMasterNode__torque_enabled is False


def test_master_forwards_planner_pose_with_policy_source():
    node = _make_node()
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.pose.source == ARM_POSE_SOURCE_ROUTE_PLANNER
    assert message.pose.shoulder == pytest.approx(HOMING_TARGET[1])
    assert message.state.limit_mode == 0
    assert message.state.locked_joints == [False] * 5
    assert not message.state.planar


def test_master_forwards_the_requested_speed():
    node = _make_node()
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER, speed=0.3))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.pose.max_joint_speed == pytest.approx(0.3)


def test_master_rejects_a_pose_with_an_unknown_source():
    node = _make_node()
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, "mystery_producer"))

    node._ArmMasterNode__update()

    assert not node._ArmMasterNode__pose_publisher.messages


def test_action_pose_overrides_the_planner_pose():
    node = _make_node()
    planner = [0.0, 0.6, -0.6, 0.0, 0.0]
    action = [0.0, 0.7, -0.7, 0.0, 0.0]
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_HOMING))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(planner, ARM_POSE_SOURCE_ROUTE_PLANNER))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(action, ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.pose.source == ARM_POSE_SOURCE_ACTION_DRIVER
    assert message.pose.shoulder == pytest.approx(action[1])


def test_guide_action_is_admitted_as_a_normal_action():
    """Guide is an action-driver state, not a planner mode."""
    node = _make_node()
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_GUIDE))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.pose.source == ARM_POSE_SOURCE_ACTION_DRIVER
    assert message.state.limit_mode == int(ArmLimitMode.FULL_RANGE)
    assert list(node._ArmMasterNode__admit_publisher.values[-1]) == [
        ACTION_ACTIVE_GUIDE, int(ArmLimitMode.FULL_RANGE)]


def test_action_pose_without_an_active_action_state_is_ignored():
    node = _make_node()
    planner = [0.0, 0.6, -0.6, 0.0, 0.0]
    node._ArmMasterNode__on_producer_pose_received(
        _pose(planner, ARM_POSE_SOURCE_ROUTE_PLANNER))
    node._ArmMasterNode__on_producer_pose_received(
        _pose([0.0, 0.7, -0.7, 0.0, 0.0],
              ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.pose.source == ARM_POSE_SOURCE_ROUTE_PLANNER
    assert message.pose.shoulder == pytest.approx(planner[1])


def test_active_action_blocks_planner_fallback_when_pose_is_stale():
    node = _make_node()
    planner = [0.0, 0.6, -0.6, 0.0, 0.0]
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_HOMING))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(planner, ARM_POSE_SOURCE_ROUTE_PLANNER))
    node._ArmMasterNode__on_producer_pose_received(
        _pose([0.0, 0.7, -0.7, 0.0, 0.0],
              ARM_POSE_SOURCE_ACTION_DRIVER))
    node._ArmMasterNode__action_at = time.monotonic() - 10.0
    published_before = len(node._ArmMasterNode__pose_publisher.messages)

    node._ArmMasterNode__update()

    # The action pose was forwarded when it arrived; a stale one must not be
    # forwarded again or replaced by the planner fallback.
    assert len(
        node._ArmMasterNode__pose_publisher.messages) == published_before


def test_released_control_source_blocks_the_planner_pose():
    node = _make_node()
    node._ArmMasterNode__control_source = ArmControlSource.NONE
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER))

    node._ArmMasterNode__update()

    assert not node._ArmMasterNode__pose_publisher.messages


def test_teleop_takes_priority_and_preempts_every_other_source():
    for source in (
            ArmControlSource.AUTO,
            ArmControlSource.TYPING,
            ArmControlSource.COBOT,
            ArmControlSource.CALIBRATION):
        node = _make_node()
        node._ArmMasterNode__control_source = source
        node._ArmMasterNode__planner_pose = (
            HOMING_TARGET, 0.0)
        node._ArmMasterNode__cobot_pose = (HOMING_TARGET, 0.0)
        node._ArmMasterNode__calibration_pose = (HOMING_TARGET, 0.0)

        node._ArmMasterNode__on_teleop_velocity(
            Velocity(linear_x=0.1))

        assert node._ArmMasterNode__control_source is \
            ArmControlSource.TELEOP
        assert node._ArmMasterNode__planner_pose is None
        assert node._ArmMasterNode__cobot_pose is None
        assert node._ArmMasterNode__calibration_pose is None
        # The handover sends a zero stop first, then the operator input.
        assert node._ArmMasterNode__velocity_publisher.messages[-1].linear_x \
            == pytest.approx(0.1)
        assert (node._ArmMasterNode__control_source_publisher.values[-1]
                == int(ArmControlSource.TELEOP))


def test_teleop_priority_cancels_an_active_action():
    node = _make_node()
    node._ArmMasterNode__control_source = ArmControlSource.TELEOP
    node._ArmMasterNode__action_state = ACTION_ACTIVE_FLIPPING
    node._ArmMasterNode__action_state_at = time.monotonic()

    node._ArmMasterNode__on_teleop_velocity(Velocity(linear_z=0.2))

    assert node._ArmMasterNode__control_source is \
        ArmControlSource.TELEOP
    assert node._ArmMasterNode__action_cancel_publisher.values[-1] \
        == ARM_ACTION_CANCEL_COMMAND
    assert node._ArmMasterNode__velocity_publisher.messages[-1].linear_z \
        == pytest.approx(0.2)


def test_zero_teleop_does_not_change_ownership():
    node = _make_node()
    node._ArmMasterNode__control_source = ArmControlSource.COBOT

    node._ArmMasterNode__on_teleop_velocity(Velocity())

    assert node._ArmMasterNode__control_source is ArmControlSource.COBOT
    assert not node._ArmMasterNode__velocity_publisher.messages


def test_teleop_release_zero_is_forwarded_while_teleop_owns():
    node = _make_node()
    node._ArmMasterNode__control_source = ArmControlSource.TELEOP

    node._ArmMasterNode__on_teleop_velocity(Velocity())

    assert len(node._ArmMasterNode__velocity_publisher.messages) == 1
    forwarded = node._ArmMasterNode__velocity_publisher.messages[0]
    assert forwarded.linear_x == 0.0
    assert forwarded.linear_y == 0.0
    assert forwarded.linear_z == 0.0
    assert forwarded.angular_x == 0.0
    assert forwarded.angular_y == 0.0
    assert forwarded.angular_z == 0.0


def test_teleop_priority_needs_a_ready_arm_and_no_estop():
    node = _make_node(ready=False)

    node._ArmMasterNode__on_teleop_velocity(Velocity(linear_x=0.1))

    assert node._ArmMasterNode__control_source is ArmControlSource.TELEOP
    assert not node._ArmMasterNode__velocity_publisher.messages

    node = _make_node(ready=True)
    node._ArmMasterNode__estop = True
    node._ArmMasterNode__on_teleop_velocity(Velocity(linear_x=0.1))
    assert not node._ArmMasterNode__velocity_publisher.messages


def test_master_applies_gate_commands_and_routes_end_effector():
    node = _make_node()

    node._ArmMasterNode__on_command_received(
        String(data="toggle_joint_lock:0"))
    node._ArmMasterNode__on_command_received(
        String(data="gripper_up"))
    node._ArmMasterNode__on_command_received(
        String(data="something_else"))

    assert node._ArmMasterNode__policy.locked[0] is True
    assert list(node._ArmMasterNode__locked_publisher.values[-1]) == [0]
    assert node._ArmMasterNode__end_effector_publisher.values == [
        "gripper_up"]


def test_master_refuses_to_leave_planar_in_top_back():
    node = _make_node()
    node._ArmMasterNode__measured = [
        0.0, math.radians(100.0), math.radians(60.0), 0.0, 0.0]
    node._ArmMasterNode__policy.planar = True
    node._ArmMasterNode__policy.flipped = True

    node._ArmMasterNode__on_command_received(
        String(data="toggle_planar"))

    assert node._ArmMasterNode__policy.planar is True
    assert "restricted octant" in node.logger.messages[-1][1]


def test_master_publishes_front_low_planar_rejection_for_basestation():
    node = _make_node()
    # [0, 45, -90] puts the end effector front and below the high plane,
    # which is octant 5: one of the restricted octants.
    node._ArmMasterNode__measured = [
        0.0, math.radians(45.0), math.radians(-90.0), 0.0, 0.0]
    node._ArmMasterNode__policy.planar = True
    events = []

    class _Recorder:
        """Record publications from both error topics in one order."""

        def __init__(self, tag):
            self.tag = tag

        def publish(self, message):
            events.append((self.tag, message.data))

    node._ArmMasterNode__error_reason_publisher = _Recorder("reason")
    node._ArmMasterNode__error_publisher = _Recorder("code")

    node._ArmMasterNode__on_command_received(
        String(data="toggle_planar"))

    assert node._ArmMasterNode__policy.planar is True
    # The basestation refreshes on the sequence change, so the reason must
    # arrive first and carry the real policy text.
    assert events == [
        ("reason", "Planar locked: restricted octant requires planar"),
        ("code", (1 << 16) | (ARM_ERROR_REJECTED << 8)),
    ]


def test_master_repeats_a_refusal_as_a_new_error_event():
    node = _make_node()
    node._ArmMasterNode__measured = [
        0.0, math.radians(45.0), math.radians(-90.0), 0.0, 0.0]
    node._ArmMasterNode__policy.planar = True

    node._ArmMasterNode__on_command_received(
        String(data="toggle_planar"))
    node._ArmMasterNode__on_command_received(
        String(data="toggle_planar"))

    errors = node._ArmMasterNode__error_publisher.messages
    assert len(errors) == 2
    assert [error.data >> 16 for error in errors] == [1, 2]
    assert [error.data & 0xFF for error in errors] == [0, 0]
    assert [message.data
            for message in
            node._ArmMasterNode__error_reason_publisher.messages] == [
        "Planar locked: restricted octant requires planar",
        "Planar locked: restricted octant requires planar",
    ]


def test_master_publishes_ignored_gate_command_for_basestation():
    node = _make_node()
    node._ArmMasterNode__estop = True

    node._ArmMasterNode__on_command_received(
        String(data="toggle_planar"))

    error = node._ArmMasterNode__error_publisher.messages[-1]
    assert (error.data >> 8) & 0xFF == ARM_ERROR_REJECTED
    assert error.data >> 16 == 1
    assert "e-stop active" in (
        node._ArmMasterNode__error_reason_publisher.messages[-1].data)


def test_master_publishes_unknown_gate_command_code():
    node = _make_node()

    node._ArmMasterNode__on_command_received(
        String(data="toggle_joint_lock:not-an-index"))

    error = node._ArmMasterNode__error_publisher.messages[-1]
    assert (error.data >> 8) & 0xFF == ARM_ERROR_UNKNOWN_COMMAND
    assert error.data >> 16 == 1
    assert node._ArmMasterNode__error_reason_publisher.messages[-1].data == (
        "Unknown arm command 'toggle_joint_lock:not-an-index'")


def test_master_can_leave_planar_in_an_allowed_octant():
    node = _make_node()
    node._ArmMasterNode__policy.planar = True

    node._ArmMasterNode__on_command_received(
        String(data="toggle_planar"))

    assert node._ArmMasterNode__policy.planar is False


def test_master_startup_inference_uses_the_measured_octant():
    node = _make_node()
    node._ArmMasterNode__measured = [
        0.0, math.radians(100.0), math.radians(60.0), 0.0, 0.0]

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__policy.planar is True
    assert node._ArmMasterNode__policy.flipped is True


def test_zenith_region_locks_base_and_publishes_the_region_flag():
    node = _make_node()
    node._ArmMasterNode__measured = [0.0, math.pi / 2, 0.0, 0.0, 0.2]

    state = node._ArmMasterNode__current_state()
    node._ArmMasterNode__publish_policy_state(state)

    assert state.locked_joints[0] is True
    assert state.locked_joints[-1] is False
    assert node._ArmMasterNode__zenith_publisher.values[-1] is True

    node._ArmMasterNode__measured = list(HOMING_TARGET)
    state = node._ArmMasterNode__current_state()
    node._ArmMasterNode__publish_policy_state(state)

    assert state.locked_joints[0] is False
    assert node._ArmMasterNode__zenith_publisher.values[-1] is False


def test_action_state_is_included_in_the_authorized_pose():
    node = _make_node()
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_ZENITH))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.state.limit_mode == int(ArmLimitMode.FULL_RANGE)
    # Zenith forces the base and twist locks in the state list.
    assert message.state.locked_joints[0] is True
    assert message.state.locked_joints[-1] is True


def test_homing_action_state_selects_full_range_limits():
    node = _make_node()
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_HOMING))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.state.limit_mode == int(ArmLimitMode.FULL_RANGE)
    assert node._ArmMasterNode__limit_mode_publisher.values[-1] == int(
        ArmLimitMode.FULL_RANGE)


def test_planar_mode_stays_selected_while_an_action_runs():
    node = _make_node()
    # Settle startup inference first so the explicit planar selection is
    # not overwritten by the first __update.
    node._ArmMasterNode__policy.sync(node._ArmMasterNode__measured)
    node._ArmMasterNode__policy.planar = True
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_FLIPPING))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.state.limit_mode == int(ArmLimitMode.PLANAR)
    assert node._ArmMasterNode__limit_mode_publisher.values[-1] == int(
        ArmLimitMode.PLANAR)


def test_action_state_reports_the_driver_and_restores_the_requested_source():
    node = _make_node()
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_HOMING))

    assert node._ArmMasterNode__control_source_publisher.values[-1] == int(
        ArmControlSource.ACTION_DRIVER)

    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_IDLE))

    assert node._ArmMasterNode__control_source_publisher.values[-1] == int(
        ArmControlSource.TELEOP)


def test_finishing_a_flip_settles_the_policy_side():
    node = _make_node()
    node._ArmMasterNode__measured = [
        0.0, math.radians(135.0), math.radians(45.0), 0.0, 0.0]
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_FLIPPING))

    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_IDLE))

    assert node._ArmMasterNode__policy.flipped is True
    assert node._ArmMasterNode__policy.mode() == ArmLimitMode.PNP_FLIPPED
    assert node._ArmMasterNode__limit_mode_publisher.values[-1] == int(
        ArmLimitMode.PNP_FLIPPED)


def test_joint_lock_is_accepted_while_an_action_runs():
    node = _make_node()
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_FLIPPING))

    node._ArmMasterNode__on_command_received(
        String(data="toggle_joint_lock:3"))

    assert node._ArmMasterNode__policy.locked[3] is True
    assert list(node._ArmMasterNode__locked_publisher.values[-1]) == [3]


def test_limit_mode_change_waits_for_the_action_to_finish():
    node = _make_node()
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_FLIPPING))

    node._ArmMasterNode__on_command_received(String(data="toggle_planar"))

    assert node._ArmMasterNode__policy.planar is False


def test_joint_lock_does_not_require_complete_feedback():
    node = _make_node()
    node._ArmMasterNode__measured = [float("nan")] * 5

    node._ArmMasterNode__on_command_received(
        String(data="toggle_joint_lock:3"))

    assert node._ArmMasterNode__policy.locked[3] is True
    assert list(node._ArmMasterNode__locked_publisher.values[-1]) == [3]


def test_limit_mode_command_still_requires_feedback():
    node = _make_node()
    node._ArmMasterNode__measured = [float("nan")] * 5

    node._ArmMasterNode__on_command_received(String(data="toggle_planar"))

    assert node._ArmMasterNode__policy.planar is False


def test_action_pose_is_authorized_while_the_action_is_active():
    node = _make_node()
    action = [0.0, math.radians(60.0), math.radians(-60.0), 0.0, 0.0]
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_FLIPPING))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(action, ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.pose.source == ARM_POSE_SOURCE_ACTION_DRIVER
    assert message.pose.shoulder == pytest.approx(action[1])


def test_action_pose_is_not_authorized_after_the_action_goes_idle():
    node = _make_node()
    action = [0.0, math.radians(60.0), math.radians(-60.0), 0.0, 0.0]
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_FLIPPING))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(action, ARM_POSE_SOURCE_ACTION_DRIVER))
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_IDLE))
    published_before = len(node._ArmMasterNode__pose_publisher.messages)

    node._ArmMasterNode__update()

    # The driver freezes its own setpoint; the master has no planner pose
    # and no hold protocol to fall back on, so it writes nothing new.
    assert len(
        node._ArmMasterNode__pose_publisher.messages) == published_before


def test_planner_pose_is_authorized_after_the_action_goes_idle():
    node = _make_node()
    action = [0.0, math.radians(60.0), math.radians(-60.0), 0.0, 0.0]
    planner = [0.0, math.radians(70.0), math.radians(-70.0), 0.0, 0.0]
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_FLIPPING))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(action, ARM_POSE_SOURCE_ACTION_DRIVER))
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_IDLE))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(planner, ARM_POSE_SOURCE_ROUTE_PLANNER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.pose.source == ARM_POSE_SOURCE_ROUTE_PLANNER
    assert message.pose.shoulder == pytest.approx(planner[1])


def test_resting_action_state_preserves_operator_locks():
    node = _make_node()
    node._ArmMasterNode__policy.locked[3] = True
    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_RESTING))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__update()

    message = node._ArmMasterNode__pose_publisher.messages[-1]
    assert message.state.limit_mode == int(ArmLimitMode.RESTING)
    assert message.state.locked_joints[3] is True


def test_typing_source_leaves_the_limit_mode_and_locks_unchanged():
    node = _make_node()
    node._ArmMasterNode__control_source = ArmControlSource.TYPING

    node._ArmMasterNode__update()

    # Typing has no limit set or lock policy of its own.
    assert node._ArmMasterNode__limit_mode_publisher.values[-1] == int(
        ArmLimitMode.PNP_NORMAL)
    assert list(node._ArmMasterNode__locked_publisher.values[-1]) == []
    assert node._ArmMasterNode__policy.locked == [False] * 5
    assert node._ArmMasterNode__policy.planar is False
    assert node._ArmMasterNode__policy.flipped is False


def test_typing_mode_is_not_a_policy_command():
    node = _make_node()

    node._ArmMasterNode__on_command_received(String(data="typing_mode"))

    assert node._ArmMasterNode__policy.mode() == ArmLimitMode.PNP_NORMAL


def test_control_request_changes_ownership_and_stops_the_old_source():
    node = _make_node()
    node._ArmMasterNode__ready = True

    node._ArmMasterNode__on_control_request(
        UInt8(data=int(ArmControlSource.AUTO)))

    assert node._ArmMasterNode__control_source is ArmControlSource.AUTO
    assert node._ArmMasterNode__control_source_publisher.values[-1] == 2
    assert node._ArmMasterNode__velocity_publisher.messages
    assert node._ArmMasterNode__end_effector_publisher.values == [
        "stop_jog"]

    node._ArmMasterNode__on_control_request(
        UInt8(data=int(ArmControlSource.TELEOP)))
    assert node._ArmMasterNode__control_source is ArmControlSource.TELEOP


def test_estop_clears_latched_poses():
    node = _make_node()
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER))
    node._ArmMasterNode__on_producer_pose_received(
        _pose(HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER))

    node._ArmMasterNode__on_estop_received(Bool(data=True))

    assert node._ArmMasterNode__planner_pose is None
    assert node._ArmMasterNode__action_pose is None


def test_non_finite_feedback_never_makes_the_arm_ready():
    node = _make_node(ready=True)
    node._ArmMasterNode__on_joint_angle_received(
        "shoulder")(Float32(data=float("nan")))

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__ready_publisher.values[-1] is False


def test_master_publishes_authoritative_side_and_action_admission():
    node = _make_node()
    node._ArmMasterNode__policy.flipped = True
    node._ArmMasterNode__action_state = ACTION_ACTIVE_HOMING
    node._ArmMasterNode__action_state_at = time.monotonic()

    state = node._ArmMasterNode__current_state()
    node._ArmMasterNode__publish_policy_state(state)
    node._ArmMasterNode__publish_action_admit()

    assert node._ArmMasterNode__flipped_publisher.values[-1] is True
    assert node._ArmMasterNode__admit_publisher.values[-1][0] == (
        ACTION_ACTIVE_HOMING)


def test_master_owns_torque_and_resting_hardware_levels():
    node = _make_node()
    node._ArmMasterNode__action_state = ACTION_ACTIVE_RESTING
    node._ArmMasterNode__publish_hardware_levels()

    assert node._ArmMasterNode__resting_publisher.values[-1] is True
    assert node._ArmMasterNode__torque_publisher.values[-1] is True

    node._ArmMasterNode__on_torque_request_received(Bool(data=False))
    assert node._ArmMasterNode__torque_publisher.values[-1] is False


def test_resting_is_cancelled_when_a_required_joint_is_locked():
    node = _make_node()
    node._ArmMasterNode__policy.locked[ArmJoint.SHOULDER] = True
    node._ArmMasterNode__action_state = ACTION_ACTIVE_RESTING
    node._ArmMasterNode__action_state_at = time.monotonic()

    node._ArmMasterNode__update()

    assert node._ArmMasterNode__action_cancel_publisher.values[-1] == "cancel"
    assert node._ArmMasterNode__admit_publisher.values[-1][0] == (
        ACTION_ACTIVE_IDLE)
    assert node._ArmMasterNode__current_state().locked_joints[
        ArmJoint.SHOULDER] is True


def test_resting_restore_keeps_the_resting_envelope_until_a_new_mode():
    node = _make_node()
    node._ArmMasterNode__measured = [
        0.0, 0.0, math.radians(135.0), 0.0, 0.0]
    node._ArmMasterNode__action_state = ACTION_ACTIVE_RESTING
    node._ArmMasterNode__action_state_at = time.monotonic()

    node._ArmMasterNode__on_action_state_received(
        Int8(data=ACTION_ACTIVE_IDLE))

    state = node._ArmMasterNode__current_state()
    assert state.limit_mode == int(ArmLimitMode.RESTING)
