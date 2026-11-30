"""Behaviour tests for the safety limits node and write-path enforcer."""

import math
import time

import pytest
from custom_interfaces.msg import ArmJointsPose, ArmJointsRequest, ArmState

from arm_safety_limits.arm_safety_limits_node import (
    ArmSafetyLimitsNode,
    LimitEnforcer,
)
from helpers.arm_constants import (
    ARM_JOINT_NAMES,
    ARM_MOTOR_MAX_ANG_VEL,
    ARM_POSE_SOURCE_ACTION_DRIVER,
    ARM_POSE_SOURCE_ROUTE_PLANNER,
    ArmLimitMode,
    DT,
    HOMING_TARGET,
    JOINT_LIMIT_SPEED_MARGIN_DEG,
    JOINT_LIMIT_SPEED_MIN_SCALE,
    MECHANICAL_LIMITS,
    RESTING_LIMITS,
    SAFETY_MAX_ACCEL_RAD_S2,
)
from helpers.slew import SlewLimiter, limit_speed_scale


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


def _state(**overrides):
    """Build a valid master ArmState with sensible defaults."""
    values = {
        "limit_mode": 0,
        "locked_joints": [False] * 5,
        "planar": False,
        "flipped": False,
    }
    values.update(overrides)
    return ArmState(**values)


def _make_node(measured=None):
    """Build a bare node with only the fields the tests touch."""
    node = object.__new__(ArmSafetyLimitsNode)
    node._ArmSafetyLimitsNode__estop = False
    node._ArmSafetyLimitsNode__ready = True
    node._ArmSafetyLimitsNode__authorized_angles = None
    node._ArmSafetyLimitsNode__provenance_source = (
        ARM_POSE_SOURCE_ROUTE_PLANNER)
    node._ArmSafetyLimitsNode__requested_speed = 0.0
    node._ArmSafetyLimitsNode__pose_received_at = 0.0
    node._ArmSafetyLimitsNode__state = None
    node._ArmSafetyLimitsNode__last_limit_mode = None
    node._ArmSafetyLimitsNode__measured_angles = list(
        HOMING_TARGET if measured is None else measured)
    node._ArmSafetyLimitsNode__last_target_payload = None
    node._ArmSafetyLimitsNode__refresh_counter = 0
    node._ArmSafetyLimitsNode__last_locked_mask = [False] * 5
    node.enforcer = LimitEnforcer()
    node._ArmSafetyLimitsNode__target_publishers = {
        joint: _Publisher() for joint in ARM_JOINT_NAMES
    }
    node._ArmSafetyLimitsNode__bounded_pose_publisher = _MessagePublisher()
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


def _send_pose(node, angles, source, state=None, speed=0.0):
    node._ArmSafetyLimitsNode__on_joints_request_received(ArmJointsRequest(
        pose=ArmJointsPose(
            **dict(zip(
                ARM_JOINT_NAMES,
                (float(value) for value in angles))),
            source=source,
            max_joint_speed=speed,
        ),
        state=_state() if state is None else state,
    ))


def _published_targets(node):
    return {
        joint: publisher.values[-1]
        for joint, publisher in
        node._ArmSafetyLimitsNode__target_publishers.items()
    }


# ---------------------------------------------------------------------------
# Write-path enforcer
# ---------------------------------------------------------------------------


def test_enforcer_clamps_and_holds_locked_joints():
    enforcer = LimitEnforcer()
    measured = [0.0, 0.5, -0.5, 0.2, -0.2]
    target = [2.0, 2.0, 2.0, 0.0, 0.0]
    locked = [False, False, False, True, True]

    result = enforcer.enforce(
        target, measured,
        MECHANICAL_LIMITS, locked, requested_speed=0.0)

    for value, (lo, hi) in zip(result, MECHANICAL_LIMITS):
        assert lo <= value <= hi
    assert result[3] == pytest.approx(measured[3])
    assert result[4] == pytest.approx(measured[4])


def test_enforcer_locked_joint_holds_a_fixed_captured_angle():
    enforcer = LimitEnforcer()
    measured = [0.0, 0.0, 0.0, 0.3, 0.0]
    target = [0.0] * 5
    locked = [False, False, False, True, False]

    first = enforcer.enforce(
        target, measured,
        [(-math.pi, math.pi)] * 5, locked, requested_speed=1.0)
    assert first[3] == pytest.approx(0.3)

    # The wrist is carried by gravity while the shoulder/elbow move.  A lock
    # must keep the captured angle, not follow the drifting measurement.
    measured[3] = 0.5
    second = enforcer.enforce(
        target, measured,
        [(-math.pi, math.pi)] * 5, locked, requested_speed=1.0)
    assert second[3] == pytest.approx(0.3)

    # Unlocking resumes toward the target from the held angle under the
    # acceleration ceiling.  It never pulls the command toward the drifted
    # measurement.
    unlocked = [False] * 5
    third = enforcer.enforce(
        target, measured,
        [(-math.pi, math.pi)] * 5, unlocked, requested_speed=1.0)
    first_step = SAFETY_MAX_ACCEL_RAD_S2[3] * 0.05 * 0.05
    assert third[3] == pytest.approx(0.3 - first_step)
    assert abs(third[3] - 0.3) < ARM_MOTOR_MAX_ANG_VEL[3] * 0.05


def test_enforcer_unlock_resumes_from_the_held_angle():
    enforcer = LimitEnforcer()
    limits = [(-math.pi, math.pi)] * 5
    measured = [0.0] * 5
    target = [0.0, 1.0, 0.0, 0.0, 0.0]

    # Let the command reference build up a lead while the plant has not
    # moved yet, which is what a moving joint looks like between samples.
    for _ in range(10):
        enforcer.enforce(
            target, measured, limits, [False] * 5,
            requested_speed=0.0)
    command = float(enforcer.ramp.command[1])
    assert command > 0.0

    locked = [False, True, False, False, False]
    held = enforcer.enforce(
        target, measured, limits, locked, requested_speed=0.0)
    # The lock holds the joint where it physically is.
    assert held[1] == pytest.approx(measured[1])

    # Unlocking resumes from the held angle.  It must not jump forward to the
    # stale pre-lock lead the ramp had planned before the lock engaged.
    first = enforcer.enforce(
        target, measured, limits, [False] * 5,
        requested_speed=0.0)
    assert first[1] <= ARM_MOTOR_MAX_ANG_VEL[1] * 0.05 + 1e-9
    assert first[1] < command


def test_enforcer_uses_the_requested_speed_cap():
    enforcer = LimitEnforcer()

    result = enforcer.enforce(
        [0.0, 1.0, 0.0, 0.0, 0.0],
        [0.0] * 5,
        [(-math.pi, math.pi)] * 5, [False] * 5,
        requested_speed=0.1)

    assert 0.0 < result[1] <= 0.1 * 0.05 + 1e-9


def test_limit_speed_scale_ramps_down_over_the_last_five_degrees():
    margin = math.radians(JOINT_LIMIT_SPEED_MARGIN_DEG)
    low, high = 0.0, 1.0

    assert limit_speed_scale(
        high - margin, high, low, high) == pytest.approx(1.0)
    assert limit_speed_scale(
        high - margin / 2.0, high, low, high) == pytest.approx(
            (1.0 + JOINT_LIMIT_SPEED_MIN_SCALE) / 2.0)
    assert limit_speed_scale(
        high, high + 1.0, low, high) == pytest.approx(
            JOINT_LIMIT_SPEED_MIN_SCALE)
    # Pulling away from the limit still gets the full cap.
    assert limit_speed_scale(
        high - margin / 2.0, low, low, high) == pytest.approx(1.0)


def test_slew_limiter_applies_the_near_limit_speed_scale():
    high = 1.0
    margin = math.radians(JOINT_LIMIT_SPEED_MARGIN_DEG)
    start = high - margin / 2.0
    limiter = SlewLimiter([1.0], [1000.0])
    limiter.command = [start]

    limiter.step(
        [high], [start], [(0.0, high)], [False], [None], [1.0], 0.01)

    expected_scale = (1.0 + JOINT_LIMIT_SPEED_MIN_SCALE) / 2.0
    assert limiter.velocity[0] == pytest.approx(
        expected_scale, rel=1e-6)


def test_enforcer_rejects_non_finite_targets():
    enforcer = LimitEnforcer()

    assert enforcer.enforce(
        [0.0, 0.0, float("nan"), 0.0, 0.0],
        [0.0] * 5,
        MECHANICAL_LIMITS, [False] * 5, requested_speed=0.0) is None


def test_enforcer_ramps_planner_intent_from_measured():
    enforcer = LimitEnforcer()
    measured = [0.0] * 5
    target = [0.0, 1.0, 0.0, 0.0, 0.0]

    result = enforcer.enforce(
        target, measured,
        [(-math.pi, math.pi)] * 5, [False] * 5, requested_speed=0.0)

    assert 0.0 < result[1] < 1.0
    assert result[1] <= ARM_MOTOR_MAX_ANG_VEL[1] * 0.05 + 1e-9


# ---------------------------------------------------------------------------
# Node behaviour
# ---------------------------------------------------------------------------


def test_gate_holds_targets_until_ready():
    node = _make_node()
    node._ArmSafetyLimitsNode__ready = False
    _send_pose(node, HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER)

    node._ArmSafetyLimitsNode__update()
    assert all(
        not publisher.values
        for publisher in node._ArmSafetyLimitsNode__target_publishers.values()
    )

    node._ArmSafetyLimitsNode__ready = True
    node._ArmSafetyLimitsNode__update()
    assert all(
        publisher.values
        for publisher in node._ArmSafetyLimitsNode__target_publishers.values()
    )


def test_gate_does_not_write_while_estopped():
    node = _make_node()
    node._ArmSafetyLimitsNode__estop = True
    _send_pose(node, HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER)

    node._ArmSafetyLimitsNode__update()

    assert all(
        not publisher.values
        for publisher in node._ArmSafetyLimitsNode__target_publishers.values()
    )


def test_gate_accepts_any_source_as_provenance():
    node = _make_node()
    _send_pose(node, HOMING_TARGET, "autonomy")

    assert node._ArmSafetyLimitsNode__authorized_angles is not None
    assert node._ArmSafetyLimitsNode__state is not None

    node._ArmSafetyLimitsNode__update()

    message = node._ArmSafetyLimitsNode__bounded_pose_publisher.messages[-1]
    assert message.pose.source == "autonomy"


def test_gate_ignores_an_invalid_limit_mode():
    node = _make_node()
    _send_pose(node, HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER,
               _state(limit_mode=99))

    assert node._ArmSafetyLimitsNode__authorized_angles is None


def test_planner_pose_uses_master_limit_mode_and_locks():
    node = _make_node()
    target = [0.1, 0.6, -0.6, 0.0, 0.0]
    _send_pose(node, target, ARM_POSE_SOURCE_ROUTE_PLANNER)

    node._ArmSafetyLimitsNode__update()

    published = _published_targets(node)
    # The write-path slew moves toward the target from the measured pose.
    assert 0.0 < published["base"] < target[0]
    # The state is passed through unchanged on the bounded response.
    message = node._ArmSafetyLimitsNode__bounded_pose_publisher.messages[-1]
    assert message.state.limit_mode == 0
    assert message.state.locked_joints == [False] * 5
    assert message.pose.source == ARM_POSE_SOURCE_ROUTE_PLANNER


def test_gate_uses_the_requested_pose_speed():
    node = _make_node(measured=[0.0] * 5)
    _send_pose(
        node, [0.0, 1.0, 0.0, 0.0, 0.0],
        ARM_POSE_SOURCE_ROUTE_PLANNER, speed=0.1)

    node._ArmSafetyLimitsNode__update()

    published = _published_targets(node)
    assert 0.0 < published["shoulder"] <= 0.1 * 0.05 + 1e-9


def test_planner_limits_come_from_the_master_limit_mode():
    node = _make_node()

    node._ArmSafetyLimitsNode__on_joints_request_received(ArmJointsRequest(
        pose=ArmJointsPose(
            **dict(zip(
                ARM_JOINT_NAMES,
                (float(value) for value in [0.0, 1.2, -0.5, 0.0, 0.0]))),
            source=ARM_POSE_SOURCE_ROUTE_PLANNER,
        ),
        state=_state(limit_mode=1),
    ))

    node._ArmSafetyLimitsNode__update()

    assert node._ArmSafetyLimitsNode__target_publishers["shoulder"].values


def test_full_range_mode_ramps_through_the_mechanical_envelope():
    target = [0.0, math.radians(100.0), math.radians(-30.0), 0.0, 0.0]
    node = _make_node(measured=target)
    _send_pose(
        node, target, ARM_POSE_SOURCE_ACTION_DRIVER,
        _state(limit_mode=int(ArmLimitMode.FULL_RANGE)))

    node._ArmSafetyLimitsNode__update()

    published = _published_targets(node)
    assert published["shoulder"] == pytest.approx(math.radians(100.0))
    assert published["elbow"] == pytest.approx(math.radians(-30.0))


def test_resting_state_releases_locks_and_widens_limits():
    target = [0.0, math.radians(170.0), math.radians(-110.0), 0.0, 0.0]
    node = _make_node(measured=target)
    _send_pose(
        node, target, ARM_POSE_SOURCE_ACTION_DRIVER,
        _state(
            limit_mode=int(ArmLimitMode.RESTING),
            locked_joints=[False] * 5))

    node._ArmSafetyLimitsNode__update()

    published = _published_targets(node)
    assert published["shoulder"] == pytest.approx(math.radians(170.0))
    assert published["elbow"] == pytest.approx(math.radians(-110.0))


def test_action_source_does_not_override_the_state_limit_mode():
    node = _make_node(
        measured=[0.0, math.radians(170.0), math.radians(-30.0), 0.0, 0.0])
    target = [0.0, math.radians(170.0), math.radians(-30.0), 0.0, 0.0]
    _send_pose(
        node, target, ARM_POSE_SOURCE_ACTION_DRIVER,
        _state(
            limit_mode=int(ArmLimitMode.PNP_NORMAL),
            locked_joints=[False] * 5))

    node._ArmSafetyLimitsNode__update()

    published = _published_targets(node)
    # PNP_NORMAL caps the shoulder at 90 degrees even for an action source.
    assert published["shoulder"] == pytest.approx(math.radians(90.0))


def test_resting_mode_still_honors_the_master_lock_list():
    measured = [0.0, math.radians(160.0), math.radians(-110.0), 0.0, 0.0]
    target = [0.0, math.radians(170.0), math.radians(-110.0), 0.0, 0.0]
    node = _make_node(measured=measured)
    _send_pose(
        node, target, ARM_POSE_SOURCE_ACTION_DRIVER,
        _state(
            limit_mode=int(ArmLimitMode.RESTING),
            locked_joints=[False, True, False, False, False]))

    node._ArmSafetyLimitsNode__update()

    published = _published_targets(node)
    # The node enforces the supplied lock instead of forcing a release.
    assert published["shoulder"] == pytest.approx(math.radians(160.0))
    assert published["elbow"] == pytest.approx(math.radians(-110.0))


def test_gate_publishes_no_bounded_pose_when_not_ready():
    node = _make_node()
    node._ArmSafetyLimitsNode__ready = False
    _send_pose(node, HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER)

    node._ArmSafetyLimitsNode__update()

    assert not node._ArmSafetyLimitsNode__bounded_pose_publisher.messages


def test_mode_change_keeps_a_reference_that_fits_the_new_limits():
    node = _make_node(measured=[
        0.0, math.radians(5.0), math.radians(-5.0), 0.0, 0.0])
    target = [0.1, 0.2, -0.2, 0.0, 0.0]
    for _ in range(10):
        _send_pose(node, target, ARM_POSE_SOURCE_ROUTE_PLANNER)
        node._ArmSafetyLimitsNode__update()
    moving = [
        node._ArmSafetyLimitsNode__target_publishers[joint].values[-1]
        for joint in ARM_JOINT_NAMES
    ]
    assert moving[0] > 0.0
    # The shoulder must already be above full-range's 2 degree lower stop,
    # otherwise the mode change legitimately clamps it.
    assert abs(moving[1]) > math.radians(2.0)

    # FULL_RANGE contains the in-flight reference.  The mode change must not
    # reseed it from measured and pull the unselected joints backward.
    _send_pose(
        node, moving, ARM_POSE_SOURCE_ROUTE_PLANNER,
        _state(limit_mode=int(ArmLimitMode.FULL_RANGE)))
    node._ArmSafetyLimitsNode__update()

    after = [
        node._ArmSafetyLimitsNode__target_publishers[joint].values[-1]
        for joint in ARM_JOINT_NAMES
    ]
    assert after == pytest.approx(moving)


def test_mode_change_only_clamps_the_joint_outside_the_new_limits():
    node = _make_node(measured=[0.0] * 5)
    target = [0.1, 0.2, -0.2, 0.0, 0.0]
    _send_pose(node, target, ARM_POSE_SOURCE_ROUTE_PLANNER)
    node._ArmSafetyLimitsNode__update()
    moving = [
        node._ArmSafetyLimitsNode__target_publishers[joint].values[-1]
        for joint in ARM_JOINT_NAMES
    ]
    # The shoulder reference is still below full-range's 2 degree stop.
    assert moving[1] < math.radians(2.0)

    _send_pose(
        node, moving, ARM_POSE_SOURCE_ROUTE_PLANNER,
        _state(limit_mode=int(ArmLimitMode.FULL_RANGE)))
    node._ArmSafetyLimitsNode__update()

    after = [
        node._ArmSafetyLimitsNode__target_publishers[joint].values[-1]
        for joint in ARM_JOINT_NAMES
    ]
    # Only the out-of-envelope shoulder clamps; the others keep the exact
    # reference they were holding.
    assert after[0] == pytest.approx(moving[0])
    assert after[2] == pytest.approx(moving[2])
    assert after[1] == pytest.approx(math.radians(2.0))


def test_mode_change_clamps_a_joint_that_is_actually_commanded_to_move():
    node = _make_node(measured=[0.0] * 5)
    _send_pose(
        node, [0.1, 0.2, -0.2, 0.0, 0.0],
        ARM_POSE_SOURCE_ROUTE_PLANNER)
    node._ArmSafetyLimitsNode__update()
    moving = [
        node._ArmSafetyLimitsNode__target_publishers[joint].values[-1]
        for joint in ARM_JOINT_NAMES
    ]
    assert moving[1] < math.radians(2.0)

    # A real command to move the shoulder takes it to the envelope edge.
    _send_pose(
        node, [0.0, 0.2, -0.2, 0.0, 0.0],
        ARM_POSE_SOURCE_ROUTE_PLANNER,
        _state(limit_mode=int(ArmLimitMode.FULL_RANGE)))
    node._ArmSafetyLimitsNode__update()

    published = _published_targets(node)
    # It is pulled up to the envelope edge and then takes one normal ramp
    # step toward the newly commanded target.
    assert published["shoulder"] >= math.radians(2.0)
    assert published["shoulder"] <= (
        math.radians(2.0) + ARM_MOTOR_MAX_ANG_VEL[1] * 0.05 + 1e-9)


def test_mode_change_never_clamps_a_locked_joint():
    node = _make_node(measured=[0.0, 0.01, -0.5, 0.2, 0.0])
    locked = [False, True, False, False, False]
    pose = [0.0, 0.01, -0.5, 0.2, 0.0]
    _send_pose(node, pose, ARM_POSE_SOURCE_ROUTE_PLANNER,
               _state(locked_joints=locked))
    node._ArmSafetyLimitsNode__update()
    # The locked shoulder reference sits below full-range's 2 degree floor.
    assert node.enforcer.ramp.command[1] == pytest.approx(0.01)

    _send_pose(
        node, pose, ARM_POSE_SOURCE_ROUTE_PLANNER,
        _state(limit_mode=int(ArmLimitMode.FULL_RANGE),
               locked_joints=locked))
    node._ArmSafetyLimitsNode__update()

    # A lock is absolute: the mode change must not pull the locked joint's
    # reference into the new envelope, and its published target stays the
    # captured hold.
    assert node.enforcer.ramp.command[1] == pytest.approx(0.01)
    assert _published_targets(node)["shoulder"] == pytest.approx(0.01)


def test_gate_republishes_a_locked_joint_hold_not_its_target():
    node = _make_node(measured=[0.0, 0.5, -0.5, 0.2, 0.0])
    state = _state(locked_joints=[False, False, False, True, False])
    _send_pose(node, HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER, state)

    node._ArmSafetyLimitsNode__update()
    captured = node._ArmSafetyLimitsNode__target_publishers[
        "wrist_bend"].values[-1]

    # A locked joint keeps receiving its captured hold every cycle, never
    # the moving target.
    for _ in range(5):
        _send_pose(
            node, HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER, state)
        node._ArmSafetyLimitsNode__update()
    values = node._ArmSafetyLimitsNode__target_publishers[
        "wrist_bend"].values
    assert len(values) == 6
    assert all(value == pytest.approx(captured) for value in values)
    assert captured == pytest.approx(
        node._ArmSafetyLimitsNode__measured_angles[3])
    assert node._ArmSafetyLimitsNode__target_publishers["shoulder"].values


def test_gate_resumes_a_joint_target_when_it_unlocks():
    node = _make_node(measured=[0.0, 0.5, -0.5, 0.2, 0.0])
    locked = _state(locked_joints=[False, False, False, True, False])
    _send_pose(node, HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER, locked)
    node._ArmSafetyLimitsNode__update()

    unlocked = _state(locked_joints=[False] * 5)
    _send_pose(node, HOMING_TARGET, ARM_POSE_SOURCE_ACTION_DRIVER, unlocked)
    node._ArmSafetyLimitsNode__update()

    assert len(
        node._ArmSafetyLimitsNode__target_publishers["wrist_bend"].values
    ) == 2


def test_gate_republishes_locked_holds_every_cycle():
    node = _make_node(measured=[0.0] * 5)
    locked = _state(locked_joints=[True] * 5)
    target = [0.5, 0.5, 0.5, 0.5, 0.5]
    _send_pose(
        node, target, ARM_POSE_SOURCE_ROUTE_PLANNER, locked)

    for _ in range(6):
        node._ArmSafetyLimitsNode__pose_received_at = time.monotonic()
        node._ArmSafetyLimitsNode__update()

    values = node._ArmSafetyLimitsNode__target_publishers[
        "shoulder"].values
    # A locked hold is a steady target stream, not a one-shot edge.
    assert len(values) == 6
    assert all(value == pytest.approx(values[0]) for value in values)


def test_gate_stops_writing_a_stale_authorized_pose():
    node = _make_node()
    _send_pose(node, HOMING_TARGET, ARM_POSE_SOURCE_ROUTE_PLANNER)
    node._ArmSafetyLimitsNode__pose_received_at = time.monotonic() - 10.0

    node._ArmSafetyLimitsNode__update()

    assert all(
        not publisher.values
        for publisher in node._ArmSafetyLimitsNode__target_publishers.values()
    )


def test_resting_limits_are_the_widest_envelope():
    for index, (lo, hi) in enumerate(RESTING_LIMITS):
        mechanical_lo, mechanical_hi = MECHANICAL_LIMITS[index]
        assert lo <= mechanical_lo
        assert hi >= mechanical_hi


def test_planner_target_is_smoothed_only_by_the_safety_slew():
    """A producer step is rate-limited by safety, not by the planner."""
    enforcer = LimitEnforcer()
    measured = [0.0] * 5
    target = [0.0, 0.5, 0.0, 0.0, 0.0]
    limits = [(-math.pi, math.pi)] * 5

    first = enforcer.enforce(
        target, measured, limits, [False] * 5, requested_speed=0.0)
    max_step = SAFETY_MAX_ACCEL_RAD_S2[1] * DT

    assert first is not None
    assert 0.0 < first[1] < target[1]
    assert first[1] <= max_step + 1e-9

    command = list(first)
    for _ in range(2000):
        command = enforcer.enforce(
            target, measured, limits, [False] * 5, requested_speed=0.0)
    assert command[1] == pytest.approx(target[1], abs=1e-6)


def test_enforcer_rejects_non_finite_measurements():
    enforcer = LimitEnforcer()

    assert enforcer.enforce(
        [0.0] * 5,
        [0.0, 0.0, float("nan"), 0.0, 0.0],
        MECHANICAL_LIMITS, [False] * 5, requested_speed=0.0) is None


def test_lock_captures_measured_not_the_in_flight_command_lead():
    enforcer = LimitEnforcer()
    measured = [0.0] * 5
    target = [0.0, 1.0, 0.0, 0.0, 0.0]

    # Build a command lead while the shoulder is free.
    for _ in range(20):
        enforcer.enforce(
            target, measured, [(-math.pi, math.pi)] * 5,
            [False] * 5, requested_speed=0.0)
    assert enforcer.ramp.command[1] > 0.0

    locked = [False, True, False, False, False]
    result = enforcer.enforce(
        target, measured, [(-math.pi, math.pi)] * 5,
        locked, requested_speed=0.0)

    assert result[1] == pytest.approx(measured[1])
    assert result[1] < 0.001


def test_stale_pose_decelerates_and_holds_instead_of_going_silent():
    node = _make_node(measured=[0.0] * 5)
    _send_pose(node, [0.0, 1.0, 0.0, 0.0, 0.0],
               ARM_POSE_SOURCE_ROUTE_PLANNER)
    for _ in range(20):
        node._ArmSafetyLimitsNode__pose_received_at = time.monotonic()
        node._ArmSafetyLimitsNode__update()
    assert node._ArmSafetyLimitsNode__target_publishers[
        "shoulder"].values

    first = node._ArmSafetyLimitsNode__target_publishers[
        "shoulder"].values[-1]
    node._ArmSafetyLimitsNode__pose_received_at = time.monotonic() - 10.0
    node._ArmSafetyLimitsNode__update()

    values = node._ArmSafetyLimitsNode__target_publishers[
        "shoulder"].values
    assert len(values) >= 2
    assert math.isfinite(values[-1])
    # The stopping command remains in the last direction, never reverses.
    assert values[-1] >= first - 1e-9
