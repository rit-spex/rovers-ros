"""Route planner producer contract tests."""

import math
import time

import pytest
from std_msgs.msg import Bool, String, UInt8, UInt8MultiArray

from arm_route_planner.arm_route_planner_node import (
    ArmRoutePlanner,
    RoverArmController,
)
from helpers.arm_constants import (
    ARM_JOINTS_REQUEST_TOPIC,
    ARM_POSE_SOURCE_ROUTE_PLANNER,
    ARM_STATE_POSE_TOPIC,
    TELEOP_STALL_MESSAGE,
    ArmLimitMode,
    DT,
    HOMING_TARGET,
    METERS_PER_INCH,
)


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class _Log:
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(("info", message))

    def warning(self, message):
        self.messages.append(("warning", message))


def _make_node(measured=None, mode=ArmLimitMode.FULL_RANGE):
    node = object.__new__(ArmRoutePlanner)
    measured = list(HOMING_TARGET if measured is None else measured)
    node._ArmRoutePlanner__arm = RoverArmController.from_measured(measured)
    node._ArmRoutePlanner__arm.apply_limit_mode(mode)
    node._ArmRoutePlanner__measured = measured
    node._ArmRoutePlanner__locked = [False] * 5
    node._ArmRoutePlanner__limit_mode = mode
    node._ArmRoutePlanner__velocity = None
    node._ArmRoutePlanner__velocity_at = 0.0
    node._ArmRoutePlanner__estop = False
    node._ArmRoutePlanner__pose_divider = 0
    node._ArmRoutePlanner__last_failure = None
    node._ArmRoutePlanner__publishing = False
    node._ArmRoutePlanner__max_joint_speed = 0.0
    node._ArmRoutePlanner__pose_publisher = _Publisher()
    node._ArmRoutePlanner__measured_pose_publisher = _Publisher()
    node._ArmRoutePlanner__error_publisher = _Publisher()
    node._ArmRoutePlanner__error_reason_publisher = _Publisher()
    node._ArmRoutePlanner__error_seq = 0
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


def test_intent_publishes_route_planner_pose_only():
    node = _make_node()
    node._ArmRoutePlanner__arm.target_angles = [0.1, 0.2, -0.2, 0.0, 0.0]

    node._ArmRoutePlanner__publish_intent()

    pose = node._ArmRoutePlanner__pose_publisher.messages[-1]
    assert pose.source == ARM_POSE_SOURCE_ROUTE_PLANNER
    assert pose.base == pytest.approx(0.1)
    assert pose.shoulder == pytest.approx(0.2)
    assert pose.elbow == pytest.approx(-0.2)
    assert pose.max_joint_speed == pytest.approx(0.0)
    assert ARM_JOINTS_REQUEST_TOPIC == "/ARM/JOINTS/REQUEST"
    assert ARM_STATE_POSE_TOPIC == "/ARM/STATE/POSE"


def test_locked_joint_is_held_at_measured_angle_in_intent():
    node = _make_node()
    node._ArmRoutePlanner__locked[2] = True
    node._ArmRoutePlanner__arm.target_angles = [0.1, 0.2, 0.3, 0.0, 0.0]

    node._ArmRoutePlanner__publish_intent()

    pose = node._ArmRoutePlanner__pose_publisher.messages[-1]
    assert pose.elbow == pytest.approx(node._ArmRoutePlanner__measured[2])
    assert pose.shoulder == pytest.approx(0.2)


def test_limit_mode_is_mirrored_not_modified():
    node = _make_node(mode=ArmLimitMode.PNP_NORMAL)

    node._ArmRoutePlanner__on_limit_mode_received(
        UInt8(data=int(ArmLimitMode.PLANAR)))

    assert node._ArmRoutePlanner__limit_mode is ArmLimitMode.PLANAR
    assert node._ArmRoutePlanner__arm.limit_mode is ArmLimitMode.PLANAR
    assert node._ArmRoutePlanner__arm.effective_limits


def test_flipped_state_reaches_the_controller():
    node = _make_node()

    node._ArmRoutePlanner__on_flipped_received(Bool(data=True))

    assert node._ArmRoutePlanner__arm.flipped is True


def test_locked_joint_list_is_tracked_as_flags():
    node = _make_node()

    node._ArmRoutePlanner__on_locked_received(
        UInt8MultiArray(data=[0, 3, 4]))

    assert node._ArmRoutePlanner__locked == [True, False, False, True, True]


def test_idle_cycle_publishes_nothing():
    """An unused planner must not keep a stale planner latch alive."""
    node = _make_node()

    node._ArmRoutePlanner__update(DT)
    node._ArmRoutePlanner__update(DT)

    assert not node._ArmRoutePlanner__pose_publisher.messages
    assert node._ArmRoutePlanner__measured_pose_publisher.messages


def test_planner_ignores_commands_outside_its_partition():
    node = _make_node()
    active = node._ArmRoutePlanner__arm.joint_drive

    for command in ("flip", "toggle_planar", "fire_solenoid",
                    "guide_orientation", "toggle_joint_lock:2"):
        node._ArmRoutePlanner__on_command_received(String(data=command))

    assert node._ArmRoutePlanner__arm.joint_drive == active


def test_planner_commands_select_drive_and_locks():
    node = _make_node()

    node._ArmRoutePlanner__on_command_received(String(data="joint_drive"))
    assert node._ArmRoutePlanner__arm.joint_drive

    node._ArmRoutePlanner__on_command_received(String(data="position_drive"))
    assert not node._ArmRoutePlanner__arm.joint_drive

    node._ArmRoutePlanner__on_command_received(
        String(data="toggle_position_lock"))
    assert node._ArmRoutePlanner__arm.position_locked


def test_measured_pose_telemetry_uses_the_controller_boundary():
    node = _make_node()

    node._ArmRoutePlanner__publish_measured_pose()

    pose = node._ArmRoutePlanner__measured_pose_publisher.messages[-1]
    assert all(
        math.isfinite(value)
        for value in (pose.x, pose.y, pose.z,
                      pose.roll, pose.pitch, pose.yaw))


def _set_velocity(node, linear=(0.0, 0.0, 0.0), angular=(0.0, 0.0, 0.0)):
    """Latch a fresh arbitrated velocity sample on a bare planner."""
    node._ArmRoutePlanner__velocity = type("V", (), {
        "linear_x": linear[0],
        "linear_y": linear[1],
        "linear_z": linear[2],
        "angular_x": angular[0],
        "angular_y": angular[1],
        "angular_z": angular[2],
    })()
    node._ArmRoutePlanner__velocity_at = time.monotonic()


def test_fresh_velocity_drives_the_teleop_reference():
    node = _make_node()
    _set_velocity(node, angular=(0.0, 0.0, 0.2))

    node._ArmRoutePlanner__update(DT)

    assert node._ArmRoutePlanner__arm.teleop_reference is not None
    assert node._ArmRoutePlanner__pose_publisher.messages


def test_teleop_passes_locks_to_the_controller():
    """The node must give the controller the master's effective locks."""
    node = _make_node()
    node._ArmRoutePlanner__locked[1] = True
    _set_velocity(node, linear=(0.0, 2.0 * METERS_PER_INCH, 0.0))
    measured = list(node._ArmRoutePlanner__measured)

    for _ in range(60):
        node._ArmRoutePlanner__measured = measured
        node._ArmRoutePlanner__velocity_at = time.monotonic()
        node._ArmRoutePlanner__update(DT)
        measured = list(node._ArmRoutePlanner__arm.intent_angles())
        measured[1] = HOMING_TARGET[1]

    assert not node._ArmRoutePlanner__arm._teleop_stalled
    assert not node._ArmRoutePlanner__error_publisher.messages


def test_teleop_publishes_while_active_and_then_one_stop_pose():
    """Active teleop streams; the zero-velocity pose is published once."""
    node = _make_node()
    _set_velocity(node, angular=(0.0, 0.0, 0.2))

    node._ArmRoutePlanner__update(DT)
    node._ArmRoutePlanner__update(DT)
    assert len(node._ArmRoutePlanner__pose_publisher.messages) == 2

    _set_velocity(node)
    for _ in range(200):
        if not node._ArmRoutePlanner__arm.teleop_motion_active:
            break
        node._ArmRoutePlanner__update(DT)
    stopped = len(node._ArmRoutePlanner__pose_publisher.messages)
    assert stopped >= 2

    node._ArmRoutePlanner__update(DT)
    node._ArmRoutePlanner__update(DT)
    assert len(node._ArmRoutePlanner__pose_publisher.messages) == stopped


def test_teleop_release_stops_well_inside_one_second():
    """A forwarded zero must end the ramp within the operator's stop budget."""
    node = _make_node()
    _set_velocity(node, angular=(0.0, 0.0, 0.2))
    for _ in range(30):
        node._ArmRoutePlanner__update(DT)
    assert node._ArmRoutePlanner__arm.teleop_motion_active

    cycles = 0
    while (node._ArmRoutePlanner__arm.teleop_motion_active
           and cycles < int(1.0 / DT) + 1):
        _set_velocity(node)  # master forwards a fresh zero every cycle
        node._ArmRoutePlanner__update(DT)
        cycles += 1

    assert not node._ArmRoutePlanner__arm.teleop_motion_active
    assert cycles * DT < 1.0


def test_idle_input_clears_a_stalled_teleop_without_publishing():
    node = _make_node()
    node._ArmRoutePlanner__arm._teleop_stalled = True
    _set_velocity(node)

    node._ArmRoutePlanner__update(DT)

    assert not node._ArmRoutePlanner__arm._teleop_stalled
    assert not node._ArmRoutePlanner__pose_publisher.messages


def test_stalled_teleop_publishes_the_hold_only_once():
    """A stalled stream stops publishing instead of holding every cycle."""
    node = _make_node()
    _set_velocity(node, angular=(0.0, 0.0, 0.2))
    node._ArmRoutePlanner__update(DT)
    assert len(node._ArmRoutePlanner__pose_publisher.messages) == 1

    node._ArmRoutePlanner__arm._teleop_stalled = True
    node._ArmRoutePlanner__update(DT)
    stopped = len(node._ArmRoutePlanner__pose_publisher.messages)
    assert stopped == 2

    node._ArmRoutePlanner__update(DT)
    node._ArmRoutePlanner__update(DT)
    assert len(node._ArmRoutePlanner__pose_publisher.messages) == stopped


def test_teleop_stall_publishes_a_basestation_error():
    """A stall must reach the same error stream the basestation reads."""
    node = _make_node()
    node._ArmRoutePlanner__arm._teleop_stalled = True
    node._ArmRoutePlanner__arm.last_failure = TELEOP_STALL_MESSAGE
    node._ArmRoutePlanner__arm.stall_events = 1
    _set_velocity(node)

    node._ArmRoutePlanner__update(DT)

    error = node._ArmRoutePlanner__error_publisher.messages[-1]
    assert ((error.data >> 8) & 0xFF) == 23
    assert error.data >> 16 == 1
    reason = node._ArmRoutePlanner__error_reason_publisher.messages[-1]
    assert reason.data == TELEOP_STALL_MESSAGE

    # A second stall episode must be a new event, not a suppressed repeat.
    node._ArmRoutePlanner__arm.stall_events = 1
    node._ArmRoutePlanner__update(DT)

    error = node._ArmRoutePlanner__error_publisher.messages[-1]
    assert error.data >> 16 == 2
    reason = node._ArmRoutePlanner__error_reason_publisher.messages[-1]
    assert reason.data == TELEOP_STALL_MESSAGE


def test_joint_drive_publishes_one_pose_after_input_returns_to_zero():
    node = _make_node()
    node._ArmRoutePlanner__arm.set_joint_drive(True)
    _set_velocity(node, angular=(0.0, 0.0, 0.2))

    node._ArmRoutePlanner__update(DT)
    node._ArmRoutePlanner__update(DT)
    assert len(node._ArmRoutePlanner__pose_publisher.messages) == 2

    _set_velocity(node)
    node._ArmRoutePlanner__update(DT)
    stopped = len(node._ArmRoutePlanner__pose_publisher.messages)
    assert stopped == 3

    node._ArmRoutePlanner__update(DT)
    assert len(node._ArmRoutePlanner__pose_publisher.messages) == stopped


def test_estop_pauses_intent_publication():
    node = _make_node()
    node._ArmRoutePlanner__on_estop_received(Bool(data=True))
    node._ArmRoutePlanner__update(DT)

    assert not node._ArmRoutePlanner__pose_publisher.messages
