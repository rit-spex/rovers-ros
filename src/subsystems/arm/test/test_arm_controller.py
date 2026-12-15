"""Tests for the route planner's IK and teleop target generation."""

import math

import pytest

from arm_route_planner.arm_route_planner_node import RoverArmController
from helpers.arm_constants import (
    ARM_MOTOR_MAX_ANG_VEL,
    ArmLimitMode,
    DT,
    HOMING_TARGET,
    PLANAR_LIMITS,
    PICK_AND_PLACE_FLIPPED_LIMITS,
    PICK_AND_PLACE_LIMITS,
    SAFETY_MAX_ACCEL_RAD_S2,
    TELEOP_ACCEL_IN_S2,
    TELEOP_DECEL_IN_S2,
    TRANSLATION_SENS,
)
from helpers.kinematics.linkage_models import rotation_to_rpy
from helpers.limit_policy import limit_mode_limits
from helpers.slew import SlewLimiter


def test_from_measured_adopts_feedback_and_target():
    """A controller starts empty and adopts measured angles once available."""
    controller = RoverArmController()
    assert controller.angles is None
    assert not controller.initialized
    assert not controller.update_joint()
    assert not controller.hold()

    measured = [0.0, math.radians(80), math.radians(-70), 0.0, 0.0]
    synced = RoverArmController.from_measured(measured)
    assert synced.initialized
    assert synced.angles == pytest.approx(measured)
    assert synced.target_angles == pytest.approx(measured)
    assert not hasattr(synced, "mechanical")


def test_update_without_input_does_not_invent_motion():
    """The planner target is the desired pose; safety owns the write slew."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    target = list(controller.target_angles)

    assert not controller.update_joint()
    assert controller.target_angles == pytest.approx(target)
    assert controller.angles == pytest.approx(HOMING_TARGET)


def test_measured_angles_do_not_rewrite_the_position_target():
    """A measured sync without reset leaves the commanded IK target alone."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.target_angles = [0.1, 0.2, -0.2, 0.0, 0.0]
    controller.sync_angles(
        [0.3, 0.4, -0.4, 0.0, 0.0], reset_target=False)

    assert controller.target_angles == pytest.approx(
        [0.1, 0.2, -0.2, 0.0, 0.0])
    assert controller.angles == pytest.approx(
        [0.3, 0.4, -0.4, 0.0, 0.0])


@pytest.mark.parametrize(
    "mode, limits",
    [
        (ArmLimitMode.PNP_NORMAL, PICK_AND_PLACE_LIMITS),
        (ArmLimitMode.PNP_FLIPPED, PICK_AND_PLACE_FLIPPED_LIMITS),
        (ArmLimitMode.PLANAR, PLANAR_LIMITS),
        (ArmLimitMode.PLANAR_FLIPPED, PLANAR_LIMITS),
        (ArmLimitMode.FULL_RANGE, None),
        (ArmLimitMode.RESTING, None),
    ],
)
def test_apply_limit_mode_mirrors_master_policy(mode, limits):
    """The planner mirrors the mode but never owns it."""
    controller = RoverArmController.from_measured(HOMING_TARGET)

    controller.apply_limit_mode(mode)

    assert controller.limit_mode is mode
    assert controller.effective_limits
    if limits is not None:
        assert controller.effective_limits == pytest.approx(
            [tuple(pair) for pair in limits])


def reachable_pose():
    """Return a position and rotation that the controller can reach."""
    reference = RoverArmController.from_measured(HOMING_TARGET)
    reference.sync_angles(
        [math.radians(-90), math.radians(60), math.radians(-60), 0.0, 0.0],
        reset_target=True,
    )
    return reference.target_pos, reference.target_frame.rotation_matrix()


def test_command_pose_reaches_a_known_configuration():
    """A full pose command updates the joint target through IK."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    position, rotation = reachable_pose()

    assert controller.command_pose(position, rotation.tolist())
    expected = [
        math.radians(-90), math.radians(60), math.radians(-60), 0.0, 0.0]
    assert controller.target_angles == pytest.approx(expected, abs=1e-3)


def test_command_pose_rejects_a_malformed_position():
    """A bad position is refused instead of moving the arm."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    _, rotation = reachable_pose()
    assert not controller.command_pose([1.0, 2.0], rotation.tolist())


def test_hold_syncs_the_target_to_the_measured_pose():
    """Holding drops the old target and tracks the current angles."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    position, rotation = reachable_pose()
    controller.command_pose(position, rotation.tolist())
    assert controller.hold()
    assert controller.target_angles == controller.angles


def test_intent_angles_do_not_apply_locks():
    """The planner publishes desired angles; safety owns the locks."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.target_angles = [0.2] * 5

    assert controller.intent_angles() == pytest.approx([0.2] * 5)


def test_joint_drive_tracks_direct_joint_delta():
    """Joint drive maps angular teleop onto the three pitch/yaw joints."""
    controller = RoverArmController.from_measured([0.0] * 5)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    controller.set_joint_drive(True)

    controller.update_joint({"drx": 0.1, "dry": 0.2, "drz": 0.3})

    assert controller.intent_angles() == pytest.approx(
        [-0.3, 0.2, 0.1, 0.0, 0.0])


def test_teleop_advances_a_rate_limited_reference():
    """Teleop drives an internal reference instead of snapping to measured."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)

    active = controller.update_teleop(
        (1.0, 0.0, 0.0, 0.0, 0.0, 0.0))

    assert active
    assert controller.teleop_reference != pytest.approx(HOMING_TARGET)
    assert controller.teleop_motion_active


def test_measured_pose_uses_the_controller_fk():
    """The node receives pose data without reaching into the model."""
    controller = RoverArmController.from_measured(HOMING_TARGET)

    position, rotation = controller.measured_pose()

    assert len(position) == 3
    assert len(rotation) == 3
    assert all(math.isfinite(value) for value in position)
    assert all(math.isfinite(value) for value in rotation)


def test_idle_hold_is_one_shot():
    """Idle only re-anchors once; repeated idle calls cannot sag the target."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    moved = [0.1, 0.2, -0.2, 0.0, 0.0]
    controller.observe(moved)
    controller._idle_held = False

    assert controller.idle()
    assert controller.target_angles == pytest.approx(moved)
    assert not controller.idle()


def test_teleop_stop_keeps_the_last_reference():
    """The final target is the zero-velocity reference, not feedback."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    controller.update_teleop((0.5, 0.0, 0.0, 0.0, 0.0, 0.0))

    for _ in range(400):
        if not controller.update_teleop((0.0,) * 6):
            break

    assert not controller.teleop_motion_active
    assert controller.target_angles == pytest.approx(
        controller.teleop_reference)
    assert controller.target_angles != pytest.approx(HOMING_TARGET)


def test_fine_same_direction_teleop_reduction_uses_the_smooth_ramp():
    result = RoverArmController._ramp_component(
        1.0, 0.5, TELEOP_ACCEL_IN_S2, TELEOP_DECEL_IN_S2, 0.01)

    assert result == pytest.approx(1.0 - TELEOP_ACCEL_IN_S2 * 0.01)


def test_teleop_release_uses_the_brake_ramp():
    result = RoverArmController._ramp_component(
        1.0, 0.0, TELEOP_ACCEL_IN_S2, TELEOP_DECEL_IN_S2, 0.01)

    assert result == pytest.approx(1.0 - TELEOP_DECEL_IN_S2 * 0.01)


def test_planar_teleop_rotation_follows_the_measured_base():
    """Linear teleop rotates into the arm heading, not the rover heading."""
    assert RoverArmController._rotate_planar(1.0, 0.0, 0.0) == (
        pytest.approx(1.0), pytest.approx(0.0))
    forward = RoverArmController._rotate_planar(
        1.0, 0.0, math.pi / 2)
    left = RoverArmController._rotate_planar(
        0.0, 1.0, math.pi / 2)

    assert forward == pytest.approx((0.0, 1.0))
    assert left == pytest.approx((-1.0, 0.0))


def test_planar_teleop_rotation_preserves_magnitude():
    dx, dy = RoverArmController._rotate_planar(3.0, 4.0, 0.7)

    assert math.hypot(dx, dy) == pytest.approx(5.0)


def test_teleop_uses_the_measured_base_heading():
    """Forward input at base +90 deg moves the target along world +y."""
    controller = RoverArmController.from_measured([
        math.pi / 2, math.radians(45.0), math.radians(-45.0), 0.0, 0.0])
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    before = list(controller.target_pos)

    for _ in range(10):
        controller.update_teleop((0.5, 0.0, 0.0, 0.0, 0.0, 0.0))

    after = controller.target_pos
    assert after[1] > before[1] + 0.01
    assert abs(after[0] - before[0]) < 0.1


def test_flipped_side_mirrors_the_teleop_heading():
    """On the flipped side the same base angle is negated."""
    controller = RoverArmController.from_measured([
        math.pi / 2, math.radians(45.0), math.radians(-45.0), 0.0, 0.0])
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    controller.set_flipped(True)
    before = list(controller.target_pos)

    for _ in range(10):
        controller.update_teleop((0.5, 0.0, 0.0, 0.0, 0.0, 0.0))

    after = controller.target_pos
    assert after[1] < before[1] - 0.01
    assert abs(after[0] - before[0]) < 0.1


def test_teleop_reference_does_not_outrun_the_safety_ramp():
    """Normal safety lag must not be mistaken for a teleop stall."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    caps = ARM_MOTOR_MAX_ANG_VEL[:len(HOMING_TARGET)]
    limiter = SlewLimiter(caps, SAFETY_MAX_ACCEL_RAD_S2)
    limits = limit_mode_limits(ArmLimitMode.FULL_RANGE)
    # Model three cycles of feedback latency on top of the safety ramp.
    measured_history = [list(HOMING_TARGET) for _ in range(4)]

    for _ in range(60):
        measured = measured_history.pop(0)
        controller.observe(measured)
        controller.update_teleop(
            (0.0, TRANSLATION_SENS / DT, 0.0, 0.0, 0.0, 0.0))
        command = limiter.step(
            controller.intent_angles(), measured, limits,
            [False] * len(caps), [None] * len(caps), caps, DT)
        measured_history.append(list(command))
        assert not controller._teleop_stalled


def test_locked_joint_does_not_trip_the_teleop_stall_guard():
    """Safety holding a locked joint is not a teleop tracking stall."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    locked = [False, True, False, False, False]
    measured = list(HOMING_TARGET)

    for _ in range(60):
        controller.observe(measured)
        assert controller.update_teleop(
            (0.0, 2.0, 0.0, 0.0, 0.0, 0.0),
            locked=locked,
            dt=DT,
        )
        measured = list(controller.intent_angles())
        # Safety holds the locked shoulder; every other joint tracks.
        measured[1] = HOMING_TARGET[1]

    assert not controller._teleop_stalled
    assert controller.stall_events == 0
    assert controller.intent_angles()[1] == pytest.approx(
        HOMING_TARGET[1])


def test_locked_joint_does_not_mask_a_stall_in_free_joints():
    """Free joints that stop tracking must still latch a real stall."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    locked = [False, True, False, False, False]
    measured = list(HOMING_TARGET)

    for _ in range(120):
        controller.observe(measured)
        if not controller.update_teleop(
                (0.0, 0.5, 0.0, 0.0, 0.0, 0.0),
                locked=locked,
                dt=DT):
            break

    assert controller._teleop_stalled
    assert controller.stall_events == 1


def test_unlocking_resumes_from_the_held_angle_without_a_jump():
    """Releasing a lock must not command a large jump from safety's hold."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    locked = [False, True, False, False, False]
    velocity = (0.0, 2.0, 0.0, 0.0, 0.0, 0.0)
    measured = list(HOMING_TARGET)

    for _ in range(30):
        controller.observe(measured)
        assert controller.update_teleop(
            velocity, locked=locked, dt=DT)
        measured = list(controller.intent_angles())
        measured[1] = HOMING_TARGET[1]

    locked[1] = False
    controller.observe(measured)
    assert controller.update_teleop(velocity, locked=locked, dt=DT)
    command = controller.intent_angles()

    assert abs(command[1] - measured[1]) < math.radians(1.0)


@pytest.mark.parametrize("axis", [3, 4])
def test_teleop_rotation_axes_rotate_without_translating(axis):
    """rx/ry are orientation input; they must not slide the TCP away."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)
    start_position = list(controller.target_frame.position())
    start_rpy = rotation_to_rpy(controller.target_frame.rotation_matrix())
    velocity = [0.0] * 6
    velocity[axis] = 1.0

    for _ in range(30):
        controller.observe(controller.intent_angles())
        assert controller.update_teleop(tuple(velocity), dt=DT)

    end_position = list(controller.target_frame.position())
    end_rpy = rotation_to_rpy(controller.target_frame.rotation_matrix())
    rotation_change = sum(
        abs(end - start) for start, end in zip(start_rpy, end_rpy))
    translation = max(
        abs(end - start)
        for start, end in zip(start_position, end_position))

    assert rotation_change > math.radians(0.5)
    assert translation < 0.02


def test_position_lock_suppresses_translation_in_teleop():
    """Position lock freezes the target translation while teleop is active."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    before = list(controller.target_pos)
    controller.toggle_position_lock()

    controller.update_teleop((1.0, 1.0, 1.0, 0.0, 0.0, 0.0))

    assert controller.target_pos == pytest.approx(before)


def test_orientation_lock_holds_the_captured_rotation():
    """Orientation lock keeps the target rotation captured at toggle time."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)
    captured = controller.target_frame.rotation_matrix().copy()
    controller.toggle_orientation_lock()

    controller.update_teleop((0.0, 0.0, 0.0, 0.0, 0.0, 0.5))

    assert controller.target_frame.rotation_matrix() == pytest.approx(
        captured)


def test_teleop_idle_clears_a_stall_latch():
    """Idle input must clear a stall even when no pose is being published."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller._teleop_stalled = True

    assert controller.teleop_idle()

    assert not controller._teleop_stalled
    assert controller._teleop_needs_reset
    assert not controller.teleop_motion_active


def test_stalled_teleop_does_not_keep_reporting_motion():
    """A stalled stream must zero its velocities, not look active forever."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller._teleop_stalled = True
    controller.teleop_velocity = [0.1] * 6
    controller.teleop_joint_velocity = [0.1] * 5

    assert not controller.update_teleop((0.1,) * 6)
    assert not controller.teleop_motion_active


def test_begin_joint_drive_anchors_at_the_latest_measured_pose():
    """A new joint-drive push starts from feedback, not a stale intent."""
    controller = RoverArmController.from_measured(HOMING_TARGET)
    moved = [0.1, 0.2, -0.2, 0.0, 0.0]
    controller.observe(moved)

    assert controller.begin_joint_drive()
    assert controller.intent_angles() == pytest.approx(moved)


def test_normal_mode_blocks_the_top_back_octant():
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)

    blocked = controller._workspace_blocked([
        0.0, math.radians(100.0), math.radians(60.0), 0.0, 0.0])

    assert blocked
    assert "octant 3 requires Planar" in controller.take_failure()


def test_planar_flipped_allows_the_top_back_octant():
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.PLANAR_FLIPPED)

    assert not controller._workspace_blocked([
        0.0, math.radians(100.0), math.radians(60.0), 0.0, 0.0])


def test_restricted_octants_are_blocked_without_planar():
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)

    assert controller._octant_blocked([0.0, 10.0, -5.0])   # front low
    controller.take_failure()
    assert controller._octant_blocked([0.0, -10.0, -5.0])  # back low
    controller.take_failure()


def test_invalid_octant_allows_motion_toward_the_valid_region():
    front_low = [0.0, math.radians(20.0), math.radians(-60.0), 0.0, 0.0]
    controller = RoverArmController.from_measured(front_low)
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)
    measured = controller._measured_position()

    closer = controller.model.solve_forward_kinematics(
        [0.0, math.radians(30.0), math.radians(-70.0), 0.0, 0.0]
    ).position()
    deeper = controller.model.solve_forward_kinematics(
        [0.0, math.radians(30.0), math.radians(-80.0), 0.0, 0.0]
    ).position()
    valid = controller.model.solve_forward_kinematics(
        [0.0, math.radians(60.0), math.radians(-90.0), 0.0, 0.0]
    ).position()

    assert not controller._octant_blocked(closer, measured)
    assert controller._octant_blocked(deeper, measured)
    assert not controller._octant_blocked(valid, measured)


def test_joint_drive_can_nudge_out_of_an_invalid_octant():
    front_low = [0.0, math.radians(20.0), math.radians(-60.0), 0.0, 0.0]
    controller = RoverArmController.from_measured(front_low)
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)
    assert controller.begin_joint_drive()

    assert controller.update_joint({
        "dry": math.radians(10.0),
        "drx": math.radians(-10.0),
    })
    nudged = list(controller._joint_intent)
    assert nudged[1] == pytest.approx(math.radians(30.0))
    assert nudged[2] == pytest.approx(math.radians(-70.0))

    # A second push deeper into the invalid octant is refused.
    controller.update_joint({"drx": math.radians(-10.0)})
    assert controller._joint_intent == pytest.approx(nudged)
    assert "requires Planar" in controller.take_failure()


def test_valid_pose_cannot_enter_an_invalid_octant():
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)
    measured = controller._measured_position()

    invalid = controller.model.solve_forward_kinematics(
        [0.0, math.radians(20.0), math.radians(-60.0), 0.0, 0.0]
    ).position()

    assert controller._octant_blocked(invalid, measured)


def test_front_high_cannot_cross_the_plane_into_a_side_low_octant():
    controller = RoverArmController.from_measured([
        math.radians(-45.0), math.radians(45.0),
        math.radians(-45.0), 0.0, 0.0])
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)
    measured = controller._measured_position()
    below = controller.model.solve_forward_kinematics([
        math.radians(-45.1), math.radians(45.0),
        math.radians(-85.0), 0.0, 0.0]).position()

    assert below[2] < 0.0
    assert controller._octant_blocked(below, measured)
    assert "High/low plane" in controller.take_failure()


def test_side_high_can_descend_into_the_matching_side_low_octant():
    controller = RoverArmController.from_measured([
        math.radians(-90.0), math.radians(45.0),
        math.radians(-45.0), 0.0, 0.0])
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)
    measured = controller._measured_position()
    below = controller.model.solve_forward_kinematics([
        math.radians(-90.0), math.radians(45.0),
        math.radians(-85.0), 0.0, 0.0]).position()

    assert below[2] < 0.0
    assert not controller._octant_blocked(below, measured)


def test_straight_down_teleop_stays_on_the_high_side_of_the_plane():
    controller = RoverArmController.from_measured([
        math.radians(-45.0), math.radians(45.0),
        math.radians(-45.0), 0.0, 0.0])
    controller.apply_limit_mode(ArmLimitMode.PNP_NORMAL)

    for _ in range(120):
        controller.observe(controller.intent_angles())
        controller.update_teleop(
            (0.0, 0.0, -20.0, 0.0, 0.0, 0.0), dt=DT)
        position = controller.model.solve_forward_kinematics(
            controller.intent_angles()).position()
        assert position[2] >= -1e-6


def test_action_travel_modes_skip_the_octant_gate():
    controller = RoverArmController.from_measured(HOMING_TARGET)
    controller.apply_limit_mode(ArmLimitMode.FULL_RANGE)

    assert not controller._octant_blocked([0.0, -10.0, 5.0])
