"""Behaviour tests for the arm action driver."""

import math
import time

import pytest
from std_msgs.msg import Bool, String, UInt8MultiArray

from arm_action_driver.actions import ACTION_CONFIG_CLASSES
from arm_action_driver.actions.guide import GuideConfiguration
from arm_action_driver.actions.homing import HomingConfiguration
from arm_action_driver.actions.resting import RestingConfiguration
from arm_action_driver.actions.zenith import ZenithConfiguration
from arm_action_driver.arm_action_driver_node import ArmActionDriverNode
from arm_action_driver.latches import RestingLatches
from arm_action_driver.motion import MoveController
from arm_action_driver.resting_controller import RestingController
from arm_action_driver.resting_engine import RestingEngine
from helpers.arm_constants import (
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_GUIDE,
    ACTION_ACTIVE_HOMING,
    ACTION_ACTIVE_IDLE,
    ACTION_ACTIVE_RESTING,
    ACTION_ACTIVE_ZENITH,
    ACTION_MOVE_SPEED_RAD_S,
    ARM_POSE_SOURCE_ACTION_DRIVER,
    DT,
    HOMING_TARGET,
    RESTING_CROUCH_TARGET,
    ArmJoint,
    ArmLimitMode,
)
from helpers.kinematics.linkage_models import rotation_to_rpy
from helpers.kinematics.model import build_arm_solver_object


class _Publisher:
    """Minimal publisher stand-in that records whole messages."""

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


def _make_node(measured=None, planar=False):
    """Build a bare action driver with the fields the tests touch."""
    node = object.__new__(ArmActionDriverNode)
    node.measured = list(
        [0.0, math.radians(60.0), math.radians(-60.0), 0.0, 0.0]
        if measured is None else measured)
    node.measured_at = [time.monotonic() for _ in node.measured]
    node.estop = False
    node.enabled = True
    node.ready = True
    node.planar = planar
    node.flipped = False
    node.limit_mode = ArmLimitMode.FULL_RANGE
    node.locked = [False] * 5
    node.admitted = ACTION_ACTIVE_IDLE
    node.admitted_mode = None
    node.torque_state = True
    node.active = ACTION_ACTIVE_IDLE
    node.move = MoveController(node)
    node._manual_motion = False
    node._manual_motion_at = 0.0
    node._adopted = False
    node._motion_started = False
    node._last_command_pose = None
    node._last_command_speed = ACTION_MOVE_SPEED_RAD_S
    node._last_reject = None
    node._arm_error_seq = 0
    node._actions = [cls() for cls in ACTION_CONFIG_CLASSES]
    node._by_active = {
        config.active_value: config for config in node._actions
    }
    node.homing = next(
        config for config in node._actions
        if isinstance(config, HomingConfiguration))
    node.resting = next(
        config for config in node._actions
        if isinstance(config, RestingConfiguration))
    node._zenith = next(
        config for config in node._actions
        if isinstance(config, ZenithConfiguration))
    node.guide = next(
        config for config in node._actions
        if isinstance(config, GuideConfiguration))
    node.resting_engine = RestingEngine(node, node.resting)
    node.latches = RestingLatches(node)
    node._engines = {
        "move": node.move,
        "resting": node.resting_engine,
    }
    node._pose_publisher = _Publisher()
    node._active_publisher = _Publisher()
    node._torque_publisher = _Publisher()
    node._error_publisher = _Publisher()
    node._error_reason_publisher = _Publisher()
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


def _send(node, command):
    node._on_command(String(data=command))


def _run_cycles(node, count=None):
    """Advance enough control cycles (about 2 s) for a short move."""
    if count is None:
        count = int(round(2.0 / DT))
    for _ in range(count):
        if node.active != ACTION_ACTIVE_IDLE and node.ready:
            node.admitted = node.active
        node._update()


def test_homing_publishes_an_action_pose_and_release_stops_it():
    node = _make_node()

    _send(node, "homing")
    assert node.active == ACTION_ACTIVE_HOMING
    assert node._active_publisher.messages[-1].data == ACTION_ACTIVE_HOMING

    _run_cycles(node)

    assert node._pose_publisher.messages
    pose = node._pose_publisher.messages[-1]
    assert pose.source == ARM_POSE_SOURCE_ACTION_DRIVER
    assert pose.shoulder == pytest.approx(HOMING_TARGET[1], abs=1e-3)
    assert pose.max_joint_speed > 0.0

    _send(node, "home_release")
    assert node.active == ACTION_ACTIVE_IDLE


def test_home_joint_moves_only_the_selected_joint():
    node = _make_node(
        measured=[0.1, 0.35, -0.35, 0.2, -0.15])

    _send(node, "home_joint:1")
    _run_cycles(node)

    pose = node._pose_publisher.messages[-1]
    assert pose.shoulder == pytest.approx(HOMING_TARGET[1], abs=1e-3)
    # Every other joint keeps the pose it had when the command began.
    assert pose.base == pytest.approx(node.measured[0])
    assert pose.elbow == pytest.approx(node.measured[2])
    assert pose.wrist_bend == pytest.approx(node.measured[3])
    assert pose.wrist_twist == pytest.approx(node.measured[4])


def test_invalid_action_rejection_is_published_for_basestation():
    node = _make_node()

    _send(node, "home_joint:99")
    _send(node, "home_joint:99")
    _send(node, "not_an_action")

    errors = node._error_publisher.messages
    assert len(errors) == 2
    # Shared protocol: ARM_ERROR_UNKNOWN_COMMAND = 22.
    assert [(error.data >> 8) & 0xFF for error in errors] == [22, 22]
    assert [error.data & 0xFF for error in errors] == [0, 0]
    assert [error.data >> 16 for error in errors] == [1, 2]
    assert len([entry for entry in node.logger.messages
                if entry[0] == "warning"]) == 1
    assert [message.data
            for message in node._error_reason_publisher.messages] == [
        "Unknown action command 'home_joint:99'",
        "Unknown action command 'home_joint:99'",
    ]


def test_home_joint_holds_other_joints_at_measured_not_a_stale_command():
    node = _make_node(
        measured=[0.1, 0.35, -0.35, 0.2, -0.15])
    node._last_command_pose = [0.12, 0.37, -0.33, 0.22, -0.13]

    _send(node, "home_joint:1")
    _run_cycles(node)

    pose = node._pose_publisher.messages[-1]
    assert pose.shoulder == pytest.approx(HOMING_TARGET[1], abs=1e-3)
    # A single-joint command must not drag the other joints toward the
    # driver's last action setpoint.
    assert pose.base == pytest.approx(node.measured[0])
    assert pose.elbow == pytest.approx(node.measured[2])
    assert pose.wrist_bend == pytest.approx(node.measured[3])
    assert pose.wrist_twist == pytest.approx(node.measured[4])


def test_home_joint_does_not_move_the_other_joints_after_several_cycles():
    node = _make_node(
        measured=[0.1, 0.35, -0.35, 0.2, -0.15])

    _send(node, "home_joint:2")
    _run_cycles(node)

    pose = node._pose_publisher.messages[-1]
    assert pose.elbow == pytest.approx(HOMING_TARGET[2], abs=1e-3)
    assert pose.base == pytest.approx(0.1)
    assert pose.shoulder == pytest.approx(0.35)
    assert pose.wrist_bend == pytest.approx(0.2)
    assert pose.wrist_twist == pytest.approx(-0.15)


def test_guide_action_is_owned_by_the_action_driver():
    """Guide runs as a discrete action, not a route-planner mode."""
    measured = [0.0, math.radians(20.0), math.radians(-30.0),
                math.radians(5.0), 0.0]
    node = _make_node(measured=measured)

    _send(node, "guide_orientation")

    assert node.active == ACTION_ACTIVE_GUIDE
    assert node._active_publisher.messages[-1].data == ACTION_ACTIVE_GUIDE


def test_guide_snaps_orientation_and_preserves_position():
    measured = [0.0, math.radians(20.0), math.radians(-30.0),
                math.radians(5.0), 0.0]
    node = _make_node(measured=measured)
    model, _ = build_arm_solver_object()
    before = model.solve_forward_kinematics(measured)

    _send(node, "guide_orientation")
    _run_cycles(node)

    pose = node._pose_publisher.messages[-1]
    target = [pose.base, pose.shoulder, pose.elbow,
              pose.wrist_bend, pose.wrist_twist]
    after = model.solve_forward_kinematics(target)
    roll, pitch, yaw = rotation_to_rpy(after.rotation_matrix())
    assert (roll, pitch, yaw) == pytest.approx((0.0, 0.0, 0.0), abs=1e-2)
    assert after.position() == pytest.approx(before.position(), abs=1e-3)


def test_guide_rejects_a_pose_far_from_an_axis_aligned_orientation():
    measured = [0.0, math.radians(20.0), math.radians(-30.0),
                math.radians(45.0), 0.0]
    node = _make_node(measured=measured)

    _send(node, "guide_orientation")

    assert node.active == ACTION_ACTIVE_IDLE
    assert "not aligned enough" in (
        node._error_reason_publisher.messages[-1].data)


def test_guide_is_blocked_by_the_resting_envelope():
    node = _make_node()
    node.limit_mode = ArmLimitMode.RESTING

    _send(node, "guide_orientation")

    assert node.active == ACTION_ACTIVE_IDLE
    assert "resting mode is active" in (
        node._error_reason_publisher.messages[-1].data)


def test_flip_pauses_on_release_and_resumes_from_the_goal():
    node = _make_node()
    node.planar = True

    _send(node, "flip")
    assert node.active == ACTION_ACTIVE_FLIPPING
    goal = list(node.move.state.goal)

    node._update()
    _send(node, "flip_release")
    assert node.move.state.pausing

    node._update()
    assert node.active == ACTION_ACTIVE_IDLE
    assert node.move.state.goal == pytest.approx(goal)

    _send(node, "flip")
    assert node.active == ACTION_ACTIVE_FLIPPING


def test_flip_preserves_the_wrist_bend_target():
    node = _make_node(
        measured=[0.0, math.radians(60.0), math.radians(-60.0), 0.4, 0.2])
    node.planar = True

    _send(node, "flip")
    _run_cycles(node, count=1)

    pose = node._pose_publisher.messages[-1]
    assert pose.wrist_bend == pytest.approx(0.4)
    assert pose.wrist_twist == pytest.approx(0.2)


def test_release_holds_the_last_driver_setpoint():
    node = _make_node(measured=[0.1, 0.2, 0.3, 0.4, 0.5])
    node._last_command_pose = [0.1, 0.2, 0.3, 0.4, 0.5]

    node.publish_hold()

    pose = node._pose_publisher.messages[-1]
    assert pose.base == pytest.approx(0.1)
    assert pose.shoulder == pytest.approx(0.2)
    assert pose.elbow == pytest.approx(0.3)
    assert pose.wrist_bend == pytest.approx(0.4)
    assert pose.wrist_twist == pytest.approx(0.5)
    # The hold keeps the normal driver source; there is no separate
    # cross-node hold protocol.
    assert pose.source == ARM_POSE_SOURCE_ACTION_DRIVER


def test_driver_setpoint_is_the_hold_reference():
    node = _make_node(measured=[0.6, 0.7, 0.8, 0.9, 1.0])
    node._last_command_pose = [0.6, 0.7, 0.8, 0.9, 1.0]

    reference = node.hold_reference()

    assert reference == pytest.approx([0.6, 0.7, 0.8, 0.9, 1.0])


def test_hold_reference_does_not_age_out_during_a_long_pause():
    # A pause can outlast any timestamp window.  Resuming from measured here
    # would step the target backward, so the last commanded setpoint must
    # remain the reference until the driver publishes a new one.
    node = _make_node(
        measured=[0.0, math.radians(58.0), 0.0, 0.0, 0.0])
    node._last_command_pose = [0.0, math.radians(60.0), 0.0, 0.0, 0.0]

    reference = node.hold_reference()

    assert reference == pytest.approx(
        [0.0, math.radians(60.0), 0.0, 0.0, 0.0])


def test_far_stale_setpoint_falls_back_to_measured():
    # Another owner moved the arm while the driver was idle.  Reusing the
    # old action pose would command a jump back to it.
    node = _make_node(
        measured=[0.0, math.radians(20.0), 0.0, 0.0, 0.0])
    node._last_command_pose = [0.0, math.radians(60.0), 0.0, 0.0, 0.0]

    reference = node.hold_reference()

    assert reference == pytest.approx(node.measured)


def test_zenith_repeat_starts_the_controlled_exit():
    node = _make_node()

    _send(node, "zenith")
    assert node.active == ACTION_ACTIVE_ZENITH

    node._update()
    _send(node, "zenith")
    assert node.move.state.exiting

    _send(node, "zenith_release")
    assert node.active == ACTION_ACTIVE_IDLE


def test_resting_requires_planar_mode():
    node = _make_node(planar=False)

    _send(node, "resting")
    assert node.active == ACTION_ACTIVE_IDLE

    node.planar = True
    _send(node, "resting")
    assert node.active == ACTION_ACTIVE_RESTING
    assert node._torque_publisher.messages[-1].data is True


def test_holding_a_resting_action_does_not_restore_torque():
    node = _make_node(planar=True)

    _send(node, "resting")
    node.latches.torque_intent = False

    _send(node, "hold")

    assert node.active == ACTION_ACTIVE_RESTING
    assert node.latches.torque_intent is False


def test_resting_repeat_starts_the_restore():
    node = _make_node(planar=True)

    _send(node, "resting")
    controller = node.resting_engine.controller
    controller.phase = controller.PHASE_COLLAPSED
    node.latches.torque_intent = False

    _send(node, "resting")

    assert controller.phase == controller.PHASE_TORQUE_ON
    assert node.latches.torque_intent is True


def test_homing_target_is_mirrored_on_the_flipped_side():
    node = _make_node(measured=list(HOMING_TARGET))
    node.flipped = True

    target = node.homing.target(node)

    assert target[1] == pytest.approx(math.pi - HOMING_TARGET[1])
    assert target[2] == pytest.approx(-HOMING_TARGET[2])


def test_action_waits_for_arm_ready():
    node = _make_node()
    node.planar = True
    node.ready = False

    _send(node, "flip")
    node._update()

    assert not node._pose_publisher.messages

    node.ready = True
    _run_cycles(node, count=1)

    assert node._pose_publisher.messages


def test_action_holds_current_setpoint_until_the_master_limit_mode():
    node = _make_node()
    node.planar = True
    node.limit_mode = ArmLimitMode.PNP_NORMAL

    _send(node, "flip")
    node._update()

    # The action may not publish a moving pose before admission.
    assert not node._pose_publisher.messages

    published = len(node._pose_publisher.messages)
    node.limit_mode = ArmLimitMode.FULL_RANGE
    _run_cycles(node)

    assert len(node._pose_publisher.messages) > published
    assert node._pose_publisher.messages[-1].shoulder != pytest.approx(
        node.measured[1])


def test_resting_holds_current_setpoint_until_the_resting_limit_mode():
    node = _make_node(planar=True)
    node.limit_mode = ArmLimitMode.FULL_RANGE

    _send(node, "resting")
    node._update()

    assert node.active == ACTION_ACTIVE_RESTING
    assert not node._pose_publisher.messages

    published = len(node._pose_publisher.messages)
    node.limit_mode = ArmLimitMode.RESTING
    _run_cycles(node)

    assert len(node._pose_publisher.messages) > published


def test_locked_joint_topic_is_a_list_of_indices():
    node = _make_node()

    node._on_locked(UInt8MultiArray(data=[1, 4]))

    assert node.locked == [False, True, False, False, True]


def test_non_action_commands_are_ignored():
    node = _make_node()

    _send(node, "gripper_up")

    assert node.active == ACTION_ACTIVE_IDLE


def test_resting_restore_stops_at_the_crouch_pose():
    controller = RestingController()
    controller.begin_collapse()
    controller.phase = controller.PHASE_MOVE_OUT

    _, _, events = controller.update(
        list(RESTING_CROUCH_TARGET), feedback_fresh=True, enabled=True)

    assert controller.phase == controller.PHASE_DONE
    assert events == []


def test_offsets_within_the_snap_window_bypass_synchronization():
    shoulder = int(ArmJoint.SHOULDER)
    wrist_bend = int(ArmJoint.WRIST_BEND)
    wrist_twist = int(ArmJoint.WRIST_TWIST)
    node = _make_node(measured=[
        0.0,
        math.radians(60.0),
        math.radians(-60.0),
        math.radians(5.0),
        math.radians(20.0),
    ])

    _send(node, "homing")
    node.admitted = node.active
    config = node._by_active[node.active]
    node.move.ensure_plan(config)

    output = node.move.state.output
    speeds = node.move.state.speeds
    # Wrist bend is only 5 degrees from home, so it is excluded from the
    # synchronized period and gets its own capped speed.  It is not moved to
    # the target in one cycle.
    assert output[wrist_bend] != pytest.approx(HOMING_TARGET[wrist_bend])
    assert speeds[wrist_bend] > 0.0
    # Wrist twist is 20 degrees away and must ramp with the synchronized plan.
    assert output[wrist_twist] != pytest.approx(HOMING_TARGET[wrist_twist])
    # The shoulder is far from home and ramps too.
    assert output[shoulder] != pytest.approx(HOMING_TARGET[shoulder])


def test_synchronized_speeds_scale_with_displacement():
    shoulder = int(ArmJoint.SHOULDER)
    elbow = int(ArmJoint.ELBOW)
    # Flip travel: shoulder 60 deg, elbow 30 deg.  Both are longer than the
    # snap window.  The shoulder's per-joint motor cap sets the shared
    # duration, so the elbow runs at half the shoulder speed.
    node = _make_node(measured=[
        0.0, math.radians(60.0), math.radians(-15.0), 0.0, 0.0])
    node.planar = True

    _send(node, "flip")
    node.admitted = node.active
    config = node._by_active[node.active]
    node.move.ensure_plan(config)

    speeds = node.move.state.speeds
    assert speeds[shoulder] > 0.0
    assert speeds[elbow] == pytest.approx(speeds[shoulder] / 2.0, rel=1e-6)
    shoulder_time = abs(node.move.state.command[shoulder] - node.measured[
        shoulder]) / speeds[shoulder]
    elbow_time = abs(node.move.state.command[elbow] - node.measured[
        elbow]) / speeds[elbow]
    assert shoulder_time == pytest.approx(elbow_time, rel=1e-6)


def test_release_freezes_at_the_last_setpoint_not_the_target():
    shoulder = int(ArmJoint.SHOULDER)
    node = _make_node(measured=[
        0.0,
        math.radians(80.0),
        math.radians(-60.0),
        0.0,
        0.0,
    ])

    _send(node, "homing")
    _run_cycles(node, count=4)
    moving = node._pose_publisher.messages[-1]
    assert moving.shoulder != pytest.approx(HOMING_TARGET[shoulder])

    _send(node, "home_release")

    assert node.active == ACTION_ACTIVE_IDLE
    frozen = node._pose_publisher.messages[-1]
    assert frozen.shoulder == pytest.approx(moving.shoulder)
    assert frozen.elbow == pytest.approx(moving.elbow)
    assert frozen.shoulder != pytest.approx(HOMING_TARGET[shoulder])


def test_planar_flip_keeps_the_base_inside_the_planar_band():
    base = int(ArmJoint.BASE)
    shoulder = int(ArmJoint.SHOULDER)
    node = _make_node(planar=True)
    node.limit_mode = ArmLimitMode.PLANAR
    # A stale command from a non-planar pose must not drag the base out of
    # the band when the flip starts.
    node._last_command_pose = [
        math.radians(30.0),
        node.measured[shoulder],
        node.measured[int(ArmJoint.ELBOW)],
        0.0,
        0.0,
    ]

    _send(node, "flip")
    node.admitted = node.active
    flip = node._by_active[ACTION_ACTIVE_FLIPPING]
    assert node.limits_ready(flip)

    _run_cycles(node, count=20)

    published = node._pose_publisher.messages
    assert max(abs(pose.base) for pose in published) <= math.radians(1.0)
    assert published[-1].shoulder > node.measured[shoulder]
    assert published[-1].base == pytest.approx(node.measured[base])


def test_flip_resume_does_not_back_step_to_lagging_feedback():
    shoulder = int(ArmJoint.SHOULDER)
    node = _make_node(measured=[
        0.0,
        math.radians(30.0),
        math.radians(-30.0),
        0.0,
        0.0,
    ])
    node.planar = True
    _send(node, "flip")
    _run_cycles(node, count=3)
    moving = node._pose_publisher.messages[-1].shoulder

    _send(node, "flip_release")
    node._update()
    assert node.active == ACTION_ACTIVE_IDLE

    # A real pause is long enough for measured feedback to lag the frozen
    # command.  Resume must continue from the command, not step back.
    node.measured[shoulder] = moving - math.radians(5.0)
    _send(node, "flip")
    node._update()

    resumed = node._pose_publisher.messages[-1].shoulder
    assert resumed >= moving - 1e-9


def test_joint_locked_at_move_start_resumes_after_unlock():
    shoulder = int(ArmJoint.SHOULDER)
    node = _make_node(measured=[
        0.0,
        math.radians(60.0),
        math.radians(-60.0),
        0.0,
        0.0,
    ])
    node.locked = [False, True, False, False, False]

    _send(node, "homing")
    held = node.move.state.output[shoulder]
    assert held == pytest.approx(node.measured[shoulder])

    node.locked = [False] * 5
    _run_cycles(node, count=6)

    # Unlocking hands the joint back to the move's intended target.
    assert node.move.state.output[shoulder] < held
    assert node.move.state.output[shoulder] > HOMING_TARGET[shoulder]


def test_cancel_command_clears_a_remembered_flip_goal():
    node = _make_node()
    node.planar = True
    _send(node, "flip")
    _run_cycles(node, count=2)
    _send(node, "flip_release")
    node._update()
    assert node.active == ACTION_ACTIVE_IDLE
    assert node.move.state.goal is not None

    node._on_cancel(String(data="cancel"))
    node._update()

    assert node.active == ACTION_ACTIVE_IDLE
    assert node.move.state.goal is None


def test_resting_publishes_only_a_torque_request_not_the_hardware_topic():
    node = _make_node(planar=True)

    _send(node, "resting")

    assert node.active == ACTION_ACTIVE_RESTING
    assert node._torque_publisher.messages[-1].data is True


def test_resting_is_rejected_when_a_required_joint_is_locked():
    node = _make_node(planar=True)
    node.locked[int(ArmJoint.SHOULDER)] = True

    _send(node, "resting")

    assert node.active == ACTION_ACTIVE_IDLE


def test_resting_advances_its_own_setpoint_rather_than_the_final_goal():
    node = _make_node(
        planar=True,
        measured=[0.0, math.radians(30.0), math.radians(-30.0), 0.0, 0.0],
    )
    node.limit_mode = ArmLimitMode.RESTING

    _send(node, "resting")
    node.admitted = node.active
    node._update()

    pose = node._pose_publisher.messages[-1]
    assert pose.shoulder != pytest.approx(RESTING_CROUCH_TARGET[1])
    assert abs(pose.shoulder - math.radians(30.0)) <= math.radians(2.0)


def test_estop_aborts_without_auto_resuming():
    node = _make_node()
    _send(node, "homing")
    _run_cycles(node, count=4)
    assert node.active == ACTION_ACTIVE_HOMING

    node._on_estop(Bool(data=True))
    assert node.active == ACTION_ACTIVE_IDLE
    assert node.estop is True

    node._on_estop(Bool(data=False))
    _run_cycles(node, count=4)

    assert node.active == ACTION_ACTIVE_IDLE


def test_flip_from_a_front_octant_requires_planar():
    node = _make_node(measured=[
        0.0, math.radians(45.0), math.radians(-45.0), 0.0, 0.0])

    _send(node, "flip")

    assert node.active == ACTION_ACTIVE_IDLE
    assert "planar" in node._last_reject


def test_flip_from_a_back_octant_requires_planar():
    node = _make_node(measured=[
        math.pi, math.radians(45.0), math.radians(-45.0), 0.0, 0.0])

    _send(node, "flip")

    assert node.active == ACTION_ACTIVE_IDLE


def test_flip_from_a_front_octant_is_allowed_in_planar():
    node = _make_node(measured=[
        0.0, math.radians(45.0), math.radians(-45.0), 0.0, 0.0])
    node.planar = True

    _send(node, "flip")

    assert node.active == ACTION_ACTIVE_FLIPPING


def test_flip_from_a_side_octant_does_not_require_planar():
    node = _make_node(measured=[
        math.radians(90.0), math.radians(45.0), math.radians(-45.0),
        0.0, 0.0])

    _send(node, "flip")

    assert node.active == ACTION_ACTIVE_FLIPPING


def test_resting_abort_uses_motor_name_and_exact_values():
    controller = RestingController()
    controller.begin_collapse()
    controller.phase = controller.PHASE_PUSH_SHOULDER
    controller._push_joint = int(ArmJoint.SHOULDER)
    controller._push_start_angle = math.radians(60.0)
    controller._push_target = math.radians(-20.0)
    controller._reference = [0.0] * 5
    controller._push_elapsed = 1.0

    controller.update(
        [0.0, math.radians(-23.0), 0.0, 0.0, 0.0],
        feedback_fresh=True, enabled=True)

    assert "shoulder (joint 1)" in controller.error
    assert "-23.00 deg" in controller.error
    assert "-20.00 deg" in controller.error
    assert "reached push target" in controller.error


def test_resting_limit_abort_includes_name_and_limits():
    controller = RestingController()
    controller.begin_collapse()
    controller.phase = controller.PHASE_PUSH_SHOULDER
    controller._push_joint = int(ArmJoint.SHOULDER)
    controller._push_start_angle = math.radians(60.0)
    controller._push_target = math.radians(-30.0)
    controller._reference = [0.0] * 5
    controller._push_elapsed = 1.0

    controller.update(
        [0.0, math.radians(-23.0), 0.0, 0.0, 0.0],
        feedback_fresh=True, enabled=True)

    assert "shoulder (joint 1)" in controller.error
    assert "reached resting limit" in controller.error
    assert "-23.00 deg, 178.00 deg" in controller.error
    assert "push_target=-30.00 deg" in controller.error
