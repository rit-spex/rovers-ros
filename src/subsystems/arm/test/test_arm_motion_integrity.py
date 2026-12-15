"""Closed-loop motion-integrity tests for locked joints and write-path ramps.

These tests run the real action driver, the master's policy state machine, and
the safety-limits enforcer against a rate-limited joint plant.  They are
deliberately not pass/fail on a single call: every cycle is recorded and the
following are hard failures:

* a locked joint moves at all (beyond the plant's one-cycle feedback lag),
* the commanded target steps by more than one cycle of motor travel,
* a joint reverses direction while its target is unchanged, or
* a joint crosses its target (overshoot) and has to come back.

The plant is a position-controlled joint at the motor speed cap, with an
optional one-cycle feedback delay to model encoder/CAN latency.  That is the
same assumption the hardware makes: the drive follows the target and is not
backdriven by gravity while torqued.
"""

import math
import time

import pytest
from std_msgs.msg import String

from arm_action_driver.actions import ACTION_CONFIG_CLASSES
from arm_action_driver.actions.homing import HomingConfiguration
from arm_action_driver.actions.resting import RestingConfiguration
from arm_action_driver.actions.zenith import ZenithConfiguration
from arm_action_driver.arm_action_driver_node import ArmActionDriverNode
from arm_action_driver.latches import RestingLatches
from arm_action_driver.motion import MoveController
from arm_action_driver.resting_engine import RestingEngine
from arm_safety_limits.arm_safety_limits_node import LimitEnforcer
from helpers.arm_constants import (
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_HOMING,
    ACTION_ACTIVE_IDLE,
    ACTION_ACTIVE_RESTING,
    ACTION_MOVE_SPEED_RAD_S,
    ARM_JOINT_NAMES,
    ARM_MOTOR_MAX_ANG_VEL,
    DT,
    HOMING_TARGET,
    ArmLimitMode,
)
from helpers.limit_policy import limit_mode_limits
from helpers.state_policy import ArmPolicy

# A locked joint may not move more than this in one cycle.  With zero
# feedback delay the hold is exact; one cycle of lag is the allowance for
# a measurement that arrived just before the lock.
LOCK_STEP_TOL_RAD = 1e-6
LOCK_LAG_STEP_TOL_RAD = max(ARM_MOTOR_MAX_ANG_VEL) * DT + 1e-6

# A target step bigger than one motor cycle is a command discontinuity.
TARGET_STEP_TOL_RAD = max(ARM_MOTOR_MAX_ANG_VEL) * DT + 1e-6

# Arrival tolerance used by the action driver's waypoint moves.
ARRIVE_TOL_RAD = math.radians(1.0)


class _Publisher:
    """Publisher stand-in that records messages."""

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


def _make_driver(measured):
    """Build a bare ArmActionDriverNode with the fields the rig touches."""
    node = object.__new__(ArmActionDriverNode)
    node.measured = list(measured)
    node.measured_at = [time.monotonic()] * len(measured)
    node.estop = False
    node.enabled = True
    node.ready = True
    node.planar = False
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
    node.resting_engine = RestingEngine(node, node.resting)
    node.latches = RestingLatches(node)
    node._engines = {
        "move": node.move,
        "resting": node.resting_engine,
    }
    node._pose_publisher = _Publisher()
    node._active_publisher = _Publisher()
    node._resting_publisher = _Publisher()
    node._torque_publisher = _Publisher()
    node.logger = _Log()
    node.get_logger = lambda: node.logger
    return node


class JointPlant:
    """Rate-limited position plant with optional one-cycle feedback lag."""

    def __init__(self, angles, caps=None, feedback_lag=0):
        self.angles = [float(angle) for angle in angles]
        self.caps = list(caps if caps is not None else ARM_MOTOR_MAX_ANG_VEL)
        self.feedback_lag = int(feedback_lag)
        # One entry per cycle: the plant position before that cycle's step.
        self.history = [list(self.angles)]

    def feedback(self):
        """Return the measured pose, optionally delayed by ``feedback_lag``."""
        index = max(0, len(self.history) - 1 - self.feedback_lag)
        return list(self.history[index])

    def step(self, command, dt=DT):
        """Move each joint toward ``command`` by at most its motor cap."""
        next_angles = []
        for index, angle in enumerate(self.angles):
            max_step = self.caps[index] * dt
            delta = float(command[index]) - angle
            next_angles.append(
                angle + max(-max_step, min(max_step, delta)))
        self.angles = next_angles
        self.history.append(list(self.angles))


class PolicyRig:
    """Mirror the master's limit-mode and effective-lock state."""

    def __init__(self, angles):
        self.policy = ArmPolicy()
        self.policy.sync(angles)
        self.active = ACTION_ACTIVE_IDLE
        self.mode = self.policy.mode()
        self.locks = list(self.policy.effective_locks(self.active))

    def update(self, active, measured):
        """Apply one action-state transition exactly like arm_master."""
        previous = self.active
        self.active = active
        if (active == ACTION_ACTIVE_IDLE
                and previous in (
                    ACTION_ACTIVE_FLIPPING, ACTION_ACTIVE_HOMING)):
            self.policy.settle_side(measured)
        if active == ACTION_ACTIVE_RESTING:
            self.mode = ArmLimitMode.RESTING
        elif active != ACTION_ACTIVE_IDLE:
            self.mode = ArmLimitMode.FULL_RANGE
        else:
            self.mode = self.policy.mode()
        self.locks = list(self.policy.effective_locks(active))


class MotionMonitor:
    """Record every cycle and fail on lock drift, jumps, or ramping faults."""

    def __init__(self, feedback_lag=0):
        self.feedback_lag = int(feedback_lag)
        self.rows = []

    def record(self, cycle, command, measured, actual, locked, target, mode):
        self.rows.append({
            "cycle": cycle,
            "command": list(command),
            "measured": list(measured),
            "actual": list(actual),
            "locked": list(locked),
            "target": None if target is None else list(target),
            "mode": int(mode),
        })

    def check(self):
        """Raise AssertionError with the first integrity violation."""
        self._check_locked_joints()
        self._check_target_steps()
        self._check_ramp_direction()

    def _check_locked_joints(self):
        """A lock must freeze the measured angle for its whole interval."""
        capture = [None] * len(ARM_JOINT_NAMES)
        tolerance = (
            LOCK_LAG_STEP_TOL_RAD if self.feedback_lag
            else LOCK_STEP_TOL_RAD)
        previous = None
        for row in self.rows:
            actual = row["actual"]
            if previous is not None:
                for index, locked in enumerate(row["locked"]):
                    if not locked:
                        capture[index] = None
                        continue
                    if capture[index] is None:
                        capture[index] = actual[index]
                        continue
                    moved = abs(actual[index] - capture[index])
                    assert moved <= tolerance, (
                        f"locked joint {ARM_JOINT_NAMES[index]} moved "
                        f"{math.degrees(moved):.3f} deg during "
                        f"{row['mode']} at cycle {row['cycle']} "
                        f"(captured {math.degrees(capture[index]):.3f}, "
                        f"now {math.degrees(actual[index]):.3f})")
            previous = row

    def _check_target_steps(self):
        """The write-path target must never jump more than one motor step."""
        previous = None
        for row in self.rows:
            if previous is not None \
                    and row["target"] is not None \
                    and row["mode"] == previous["mode"]:
                for index in range(len(ARM_JOINT_NAMES)):
                    step = abs(
                        row["command"][index] - previous["command"][index])
                    assert step <= TARGET_STEP_TOL_RAD, (
                        f"joint {ARM_JOINT_NAMES[index]} target jumped "
                        f"{math.degrees(step):.3f} deg at cycle "
                        f"{row['cycle']}")
            previous = row

    def _check_ramp_direction(self):
        """No reversal or overshoot while a joint's target is unchanged."""
        tracker = {}
        previous = None
        for row in self.rows:
            target = row["target"]
            if previous is None or target is None:
                tracker = {}
                previous = row
                continue
            previous_target = previous["target"]
            for index in range(len(ARM_JOINT_NAMES)):
                if row["locked"][index]:
                    tracker.pop(index, None)
                    continue
                if previous_target is None \
                        or row["mode"] != previous["mode"] \
                        or abs(target[index] - previous_target[index]) > 1e-9:
                    tracker.pop(index, None)
                    continue
                state = tracker.get(index)
                if state is None:
                    remaining = target[index] - row["command"][index]
                    if abs(remaining) <= ARRIVE_TOL_RAD:
                        continue
                    state = {
                        "sign": math.copysign(1.0, remaining),
                        "last_delta": None,
                    }
                    tracker[index] = state
                delta = row["command"][index] - previous["command"][index]
                if abs(delta) <= 1e-12:
                    continue
                remaining = target[index] - row["command"][index]
                assert remaining * state["sign"] >= -1e-9, (
                    f"joint {ARM_JOINT_NAMES[index]} overshot its target "
                    f"at cycle {row['cycle']}")
                if state["last_delta"] is not None:
                    assert delta * state["last_delta"] >= -1e-12, (
                        f"joint {ARM_JOINT_NAMES[index]} reversed direction "
                        f"at cycle {row['cycle']} while its target was "
                        f"unchanged")
                state["last_delta"] = delta
            previous = row


class Rig:
    """Drive one operation sequence through the real policy and enforcer."""

    def __init__(self, angles, feedback_lag=0):
        self.plant = JointPlant(angles, feedback_lag=feedback_lag)
        self.driver = _make_driver(angles)
        self.policy = PolicyRig(angles)
        self.enforcer = LimitEnforcer()
        self.monitor = MotionMonitor(feedback_lag=feedback_lag)
        self.last_mode = None
        self.last_command = list(angles)
        self.cycle_index = 0
        self._poses_seen = 0
        self._active_seen = 0

    def _latest_pose(self):
        messages = self.driver._pose_publisher.messages
        if len(messages) == self._poses_seen:
            return None
        self._poses_seen = len(messages)
        return messages[-1]

    def _latest_active(self):
        messages = self.driver._active_publisher.messages
        if len(messages) == self._active_seen:
            return None
        self._active_seen = len(messages)
        return int(messages[-1].data)

    def _mode_handover(self):
        """Mirror the safety node's limit-mode handover.

        The real node keeps the in-flight command reference across a mode
        change and clamps only unlocked joints that fall outside the new
        envelope; locked joints are never touched.
        """
        command = self.enforcer.ramp.command
        if command is None:
            return
        limits = limit_mode_limits(self.policy.mode)
        self.enforcer.ramp.command = [
            value if self.policy.locks[index]
            else max(lo, min(hi, float(value)))
            for index, (value, (lo, hi)) in enumerate(zip(command, limits))
        ]

    def cycle(self, command=None):
        """Run one control-rate cycle; returns the plant pose after the step."""
        measured = self.plant.feedback()
        self.driver.measured = list(measured)
        self.driver.measured_at = [time.monotonic()] * len(measured)
        self.driver.ready = True
        self.driver.enabled = True
        self.driver.estop = False
        self.driver.planar = self.policy.policy.planar
        self.driver.limit_mode = self.policy.mode
        self.driver.locked = list(self.policy.locks)
        if self.driver.active != ACTION_ACTIVE_IDLE:
            self.driver.admitted = self.driver.active
        if command is not None:
            self.driver._on_command(String(data=command))
        self.driver._update()

        pose = self._latest_pose()
        active = self._latest_active()
        if active is None:
            active = self.driver.active
        self.policy.update(active, measured)

        target = None
        if pose is not None:
            target = [
                float(getattr(pose, joint)) for joint in ARM_JOINT_NAMES
            ]
            if self.policy.mode != self.last_mode:
                self.last_mode = self.policy.mode
                self._mode_handover()
            command = self.enforcer.enforce(
                target, measured,
                limit_mode_limits(self.policy.mode), self.policy.locks,
                float(pose.max_joint_speed))
            if command is not None:
                self.last_command = list(command)
        else:
            command = list(self.last_command)

        self.monitor.record(
            self.cycle_index, command, measured, list(self.plant.angles),
            self.policy.locks, target, self.policy.mode)
        self.plant.step(command)
        self.cycle_index += 1
        return list(self.plant.angles)

    def run(self, cycles, command=None):
        """Run several cycles with an optional command applied every cycle."""
        for _ in range(cycles):
            self.cycle(command)
        self.monitor.check()


def _home_pose():
    return list(HOMING_TARGET)


def _flipped_pose():
    return [
        0.0,
        math.pi - HOMING_TARGET[1],
        -HOMING_TARGET[2],
        0.0,
        0.0,
    ]


# ---------------------------------------------------------------------------
# Locked joints
# ---------------------------------------------------------------------------


def test_homing_never_moves_a_locked_joint():
    rig = Rig([0.0, 0.35, -0.35, 0.0, 0.0])
    rig.policy.policy.locked[3] = True
    rig.policy.policy.locked[4] = True
    rig.policy.locks = list(
        rig.policy.policy.effective_locks(ACTION_ACTIVE_IDLE))

    rig.run(300, command="homing")

    bend = [row["actual"][3] for row in rig.monitor.rows]
    twist = [row["actual"][4] for row in rig.monitor.rows]
    assert max(bend) - min(bend) == pytest.approx(0.0, abs=1e-9)
    assert max(twist) - min(twist) == pytest.approx(0.0, abs=1e-9)


def test_flip_never_moves_a_locked_wrist():
    rig = Rig([0.0, HOMING_TARGET[1], HOMING_TARGET[2], 0.22, -0.18])
    rig.policy.policy.planar = True
    rig.policy.policy.locked[3] = True
    rig.policy.policy.locked[4] = True
    rig.policy.locks = list(
        rig.policy.policy.effective_locks(ACTION_ACTIVE_IDLE))

    rig.run(500, command="flip")

    bend = [row["actual"][3] for row in rig.monitor.rows]
    twist = [row["actual"][4] for row in rig.monitor.rows]
    assert max(bend) - min(bend) == pytest.approx(0.0, abs=1e-9)
    assert max(twist) - min(twist) == pytest.approx(0.0, abs=1e-9)


def test_flip_completes_on_the_other_side_without_reversing():
    rig = Rig(_home_pose())
    rig.policy.policy.planar = True

    rig.run(600, command="flip")

    final = rig.plant.angles
    flipped = _flipped_pose()
    for index, expected in enumerate(flipped):
        assert final[index] == pytest.approx(expected, abs=ARRIVE_TOL_RAD)
    assert rig.policy.policy.flipped is True
    # A flip from the front octant runs in planar mode, so it settles into
    # the planar-flipped mode rather than plain flipped.
    assert rig.policy.mode == ArmLimitMode.PLANAR_FLIPPED


# ---------------------------------------------------------------------------
# Ramping and releases
# ---------------------------------------------------------------------------


def test_lock_mid_ramp_freezes_and_release_does_not_jump():
    rig = Rig([0.0, 0.0, 0.0, 0.0, 0.0])
    rig.policy.policy.locked[1] = True
    rig.policy.locks = list(
        rig.policy.policy.effective_locks(ACTION_ACTIVE_IDLE))

    target = [0.0, 1.0, 0.0, 0.0, 0.0]
    for cycle in range(120):
        if cycle == 20:
            rig.policy.policy.locked[1] = False
            rig.policy.locks = list(
                rig.policy.policy.effective_locks(ACTION_ACTIVE_IDLE))
        if cycle == 40:
            rig.policy.policy.locked[1] = True
            rig.policy.locks = list(
                rig.policy.policy.effective_locks(ACTION_ACTIVE_IDLE))
        if cycle == 60:
            rig.policy.policy.locked[1] = False
            rig.policy.locks = list(
                rig.policy.policy.effective_locks(ACTION_ACTIVE_IDLE))
        if rig.policy.mode != rig.last_mode:
            rig.last_mode = rig.policy.mode
            rig.enforcer.reset()
        command = rig.enforcer.enforce(
            target, rig.plant.feedback(),
            limit_mode_limits(rig.policy.mode), rig.policy.locks,
            requested_speed=0.0)
        rig.monitor.record(
            cycle, command, rig.plant.feedback(), list(rig.plant.angles),
            rig.policy.locks, target, rig.policy.mode)
        rig.plant.step(command)

    rig.monitor.check()
    assert rig.plant.angles[1] > 0.5


def test_homing_release_stops_without_reversing():
    rig = Rig([0.0, 0.35, -0.35, 0.0, 0.0])

    rig.driver._on_command(String(data="homing"))
    for _ in range(30):
        rig.cycle()
    released_pose = list(rig.plant.angles)
    rig.driver._on_command(String(data="home_release"))
    for _ in range(80):
        rig.cycle()

    rig.monitor.check()
    for index in range(5):
        assert rig.plant.angles[index] == pytest.approx(
            released_pose[index], abs=ARRIVE_TOL_RAD)


def test_release_after_completion_holds_still():
    rig = Rig(_home_pose())

    rig.run(400, command="homing")
    settled = list(rig.plant.angles)
    rig.driver._on_command(String(data="home_release"))
    for _ in range(120):
        rig.cycle()

    rig.monitor.check()
    for index in range(5):
        assert rig.plant.angles[index] == pytest.approx(
            settled[index], abs=1e-9)


# ---------------------------------------------------------------------------
# Feedback latency still must not bounce
# ---------------------------------------------------------------------------


def test_locked_joint_does_not_bounce_with_one_cycle_feedback_lag():
    rig = Rig([0.0, 0.35, -0.35, 0.20, -0.15], feedback_lag=1)
    rig.policy.policy.locked[3] = True
    rig.policy.policy.locked[4] = True
    rig.policy.locks = list(
        rig.policy.policy.effective_locks(ACTION_ACTIVE_IDLE))

    rig.run(300, command="homing")

    for index in (3, 4):
        trace = [row["actual"][index] for row in rig.monitor.rows]
        # A one-cycle lag can move the hold by at most one motor step, then
        # the angle must remain fixed for the rest of the operation.
        settle = trace[1:]
        assert max(settle) - min(settle) == pytest.approx(0.0, abs=1e-9)
