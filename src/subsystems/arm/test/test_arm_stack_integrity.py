"""Full arm-stack motion-integrity tests with a simulated joint plant.

Unlike the pure motion tests, this file runs the real ROS nodes:

* ``arm_master_node`` (state, ownership, and pose authorization),
* ``arm_action_driver_node`` (action targets and holds),
* ``arm_safety_limits_node`` (limits, locks, and the write-path ramp),
* a test-only fake arm hardware node that follows the targets at the motor
  speed cap and publishes the normal feedback topics.

The fake hardware is the plant.  It is deliberately not backdriven: every
joint moves toward the commanded target at no more than its motor speed and
holds there.  Any joint motion while locked, target jump, direction reversal,
or target overshoot therefore comes from the control stack, not physics.
"""

import math
import os
import time

# Run on a private DDS domain so a live rover/sim on the default domain
# cannot inject joint feedback or consume this test's commands.
os.environ["ROS_DOMAIN_ID"] = "173"
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import (  # noqa: E402
    Bool,
    Float32,
    Int8,
    String,
    UInt8,
    UInt8MultiArray,
)

from arm_action_driver.arm_action_driver_node import (  # noqa: E402
    ArmActionDriverNode,
)
from arm_master.arm_master_node import ArmMasterNode  # noqa: E402
from arm_safety_limits.arm_safety_limits_node import (  # noqa: E402
    ArmSafetyLimitsNode,
)
from custom_interfaces.msg import ArmJointsRequest  # noqa: E402
from helpers.arm_constants import (  # noqa: E402
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_IDLE,
    ARM_ENABLED_TOPIC,
    ARM_HARDWARE_ARMED_TOPIC,
    ARM_JOINT_NAMES,
    ARM_JOINTS_BOUNDED_POSE_TOPIC,
    ARM_LIMIT_MODE_TOPIC,
    ARM_LOCKED_JOINTS_TOPIC,
    ARM_MOTOR_MAX_ANG_VEL,
    ARM_TORQUE_ENABLED_TOPIC,
    ARM_TORQUE_STATE_TOPIC,
    DT,
    ESTOP_TOPIC,
    HOMING_TARGET,
    JOINT_CURRENT_TOPICS,
    JOINT_TARGET_TOPICS,
    MECHANICAL_LIMITS,
    ArmLimitMode,
)

SPIN_STEP_SEC = 0.01
FEEDBACK_PERIOD_SEC = DT
# One control cycle of travel is allowed when a hold arrives one sample late.
HOLD_STEP_TOL_RAD = max(ARM_MOTOR_MAX_ANG_VEL) * DT + 1e-6


class FakeArmHardware(Node):
    """Rate-limited position plant publishing the normal arm feedback."""

    def __init__(self, angles, feedback_lag=0):
        super().__init__("fake_arm_hardware")
        self.angles = [float(angle) for angle in angles]
        self.command = [float(angle) for angle in angles]
        self.caps = list(ARM_MOTOR_MAX_ANG_VEL)
        self.feedback_lag = int(feedback_lag)
        self.history = [list(self.angles)]
        self.enabled = True
        self.estop = False
        self.torque_enabled = True

        self._current_publishers = {
            joint: self.create_publisher(
                Float32, JOINT_CURRENT_TOPICS[joint], 10)
            for joint in ARM_JOINT_NAMES
        }
        self._torque_state_publisher = self.create_publisher(
            Bool, ARM_TORQUE_STATE_TOPIC, 10)
        self._armed_publisher = self.create_publisher(
            Bool, ARM_HARDWARE_ARMED_TOPIC, 10)

        for index, joint in enumerate(ARM_JOINT_NAMES):
            self.create_subscription(
                Float32,
                JOINT_TARGET_TOPICS[joint],
                self._target_callback(index),
                10,
            )
        self.create_subscription(
            Bool, ARM_ENABLED_TOPIC, self._on_enabled, 10)
        self.create_subscription(Bool, ESTOP_TOPIC, self._on_estop, 10)
        self.create_subscription(
            Bool, ARM_TORQUE_ENABLED_TOPIC, self._on_torque, 10)

        self.create_timer(FEEDBACK_PERIOD_SEC, self._tick)

    def _target_callback(self, index):
        def callback(msg: Float32):
            """Latch one target while the simulated arm may move."""
            if self.estop or not self.enabled:
                return
            if ARM_JOINT_NAMES[index] in ("base", "shoulder", "elbow") \
                    and not self.torque_enabled:
                return
            self.command[index] = float(msg.data)
        return callback

    def _on_enabled(self, msg: Bool):
        self.enabled = bool(msg.data)

    def _on_estop(self, msg: Bool):
        self.estop = bool(msg.data)

    def _on_torque(self, msg: Bool):
        self.torque_enabled = bool(msg.data)

    def _tick(self):
        """Move the plant toward the command and publish feedback."""
        for index, angle in enumerate(self.angles):
            lo, hi = MECHANICAL_LIMITS[index]
            target = max(lo, min(hi, self.command[index]))
            max_step = self.caps[index] * FEEDBACK_PERIOD_SEC
            delta = target - angle
            self.angles[index] = angle + max(
                -max_step, min(max_step, delta))
        self.history.append(list(self.angles))

        for joint, publisher in self._current_publishers.items():
            index = ARM_JOINT_NAMES.index(joint)
            sample = self.history[
                max(0, len(self.history) - 1 - self.feedback_lag)][index]
            publisher.publish(Float32(data=float(sample)))
        self._torque_state_publisher.publish(
            Bool(data=bool(self.torque_enabled)))
        self._armed_publisher.publish(
            Bool(data=bool(self.enabled and not self.estop)))


class StackRig(Node):
    """Publish the enable/E-stop levels and record the write path."""

    def __init__(self):
        super().__init__("arm_stack_test_rig")
        self.estop_publisher = self.create_publisher(
            Bool, ESTOP_TOPIC, 10)
        self.enable_publisher = self.create_publisher(
            Bool, ARM_ENABLED_TOPIC, 10)
        self.command_publisher = self.create_publisher(
            String, "/ARM/COMMAND", 10)

        self.current = [float("nan")] * len(ARM_JOINT_NAMES)
        self.bounded = [float("nan")] * len(ARM_JOINT_NAMES)
        self.locked = []
        self.mode = None
        self.active = ACTION_ACTIVE_IDLE
        self.samples = []

        for joint in ARM_JOINT_NAMES:
            self.create_subscription(
                Float32,
                JOINT_CURRENT_TOPICS[joint],
                self._current_callback(joint),
                10,
            )
        self.create_subscription(
            ArmJointsRequest, ARM_JOINTS_BOUNDED_POSE_TOPIC,
            self._bounded_callback, 10)
        self.create_subscription(
            UInt8MultiArray,
            ARM_LOCKED_JOINTS_TOPIC,
            self._locked_callback,
            10,
        )
        self.create_subscription(
            UInt8, ARM_LIMIT_MODE_TOPIC, self._mode_callback, 10)
        self.create_subscription(
            Int8, "/ARM/ACTION/ACTIVE", self._active_callback, 10)

        self.create_timer(0.1, self._publish_levels)

    def _current_callback(self, joint):
        index = ARM_JOINT_NAMES.index(joint)

        def callback(msg: Float32):
            """Latch one measured joint angle."""
            self.current[index] = float(msg.data)
        return callback

    def _bounded_callback(self, msg: ArmJointsRequest):
        for index, joint in enumerate(ARM_JOINT_NAMES):
            self.bounded[index] = float(getattr(msg.pose, joint))
        # The bounded pose is published once per control cycle.  Record on
        # that callback instead of a second 20 Hz timer so a sampling phase
        # drift cannot look like a two-cycle target jump.
        self._record()

    def _locked_callback(self, msg: UInt8MultiArray):
        self.locked = [int(index) for index in msg.data]

    def _mode_callback(self, msg: UInt8):
        try:
            self.mode = ArmLimitMode(int(msg.data))
        except ValueError:
            self.mode = None

    def _active_callback(self, msg: Int8):
        self.active = int(msg.data)

    def _publish_levels(self):
        self.estop_publisher.publish(Bool(data=False))
        self.enable_publisher.publish(Bool(data=True))

    def _record(self):
        if any(math.isnan(value) for value in self.current):
            return
        self.samples.append({
            "time": time.monotonic(),
            "current": list(self.current),
            "bounded": list(self.bounded),
            "locked": self.locked,
            "mode": self.mode,
            "active": self.active,
        })

    def command(self, text):
        self.command_publisher.publish(String(data=text))

    def spin_for(self, executor, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=SPIN_STEP_SEC)

    def spin_until_idle(self, executor, timeout):
        end = time.monotonic() + timeout
        seen_active = False
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=SPIN_STEP_SEC)
            if self.active != ACTION_ACTIVE_IDLE:
                seen_active = True
            elif seen_active:
                # Require one more half second of idle so the hold and mode
                # handover are included in the trace.
                self.spin_for(executor, 0.5)
                return True
        return False

    def check_integrity(self):
        """Fail on lock drift, target jumps, reversals, or overshoot."""
        self._check_locked()
        self._check_target_steps()
        self._check_ramp()

    def _check_locked(self):
        capture = [None] * len(ARM_JOINT_NAMES)
        for sample in self.samples:
            for index in range(len(ARM_JOINT_NAMES)):
                if index not in sample["locked"]:
                    capture[index] = None
                    continue
                if capture[index] is None:
                    capture[index] = sample["current"][index]
                    continue
                moved = abs(sample["current"][index] - capture[index])
                assert moved <= HOLD_STEP_TOL_RAD, (
                    f"locked joint {ARM_JOINT_NAMES[index]} moved "
                    f"{math.degrees(moved):.3f} deg at "
                    f"{sample['time']:.3f}s")

    def _check_target_steps(self):
        previous = None
        for sample in self.samples:
            if previous is not None \
                    and sample["mode"] == previous["mode"]:
                for index in range(len(ARM_JOINT_NAMES)):
                    a = sample["bounded"][index]
                    b = previous["bounded"][index]
                    if math.isnan(a) or math.isnan(b):
                        continue
                    step = abs(a - b)
                    assert step <= HOLD_STEP_TOL_RAD, (
                        f"joint {ARM_JOINT_NAMES[index]} target jumped "
                        f"{math.degrees(step):.3f} deg at "
                        f"{sample['time']:.3f}s")
            previous = sample

    def _check_ramp(self):
        """No direction reversal while a joint approaches a fixed target."""
        tracker = {}
        previous = None
        for sample in self.samples:
            if previous is None or sample["mode"] != previous["mode"]:
                tracker = {}
                previous = sample
                continue
            for index in range(len(ARM_JOINT_NAMES)):
                if index in sample["locked"]:
                    tracker.pop(index, None)
                    continue
                command = sample["bounded"][index]
                old = previous["bounded"][index]
                if math.isnan(command) or math.isnan(old):
                    continue
                delta = command - old
                state = tracker.setdefault(index, {"last": None})
                if abs(delta) > 1e-12 and state["last"] is not None:
                    assert delta * state["last"] >= -1e-12, (
                        f"joint {ARM_JOINT_NAMES[index]} reversed direction "
                        f"at {sample['time']:.3f}s")
                if abs(delta) > 1e-12:
                    state["last"] = delta
            previous = sample


def _build_stack(initial_angles, feedback_lag=0):
    """Create the real arm nodes plus the fake hardware and test rig."""
    hardware = FakeArmHardware(initial_angles, feedback_lag=feedback_lag)
    action_driver = ArmActionDriverNode()
    master = ArmMasterNode()
    limits = ArmSafetyLimitsNode()
    rig = StackRig()
    executor = SingleThreadedExecutor()
    for node in (hardware, action_driver, master, limits, rig):
        executor.add_node(node)
    return executor, hardware, action_driver, master, limits, rig


def _destroy(executor, nodes):
    for node in nodes:
        executor.remove_node(node)
    executor.shutdown()
    for node in nodes:
        node.destroy_node()


def test_flip_with_locked_wrists_never_moves_them_and_never_overshoots():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.20, -0.15]
        executor, hardware, action_driver, master, limits, rig = (
            _build_stack(start))
        nodes = [hardware, action_driver, master, limits, rig]

        rig.spin_for(executor, 1.0)
        rig.command("toggle_planar")
        rig.spin_for(executor, 0.5)
        rig.command("toggle_joint_lock:3")
        rig.command("toggle_joint_lock:4")
        rig.spin_for(executor, 1.0)
        assert rig.locked == [3, 4]

        rig.command("flip")
        assert rig.spin_until_idle(executor, timeout=10.0)
        rig.check_integrity()

        expected = [
            0.0,
            math.pi - start[1],
            -start[2],
            start[3],
            start[4],
        ]
        for index, target in enumerate(expected):
            assert hardware.angles[index] == pytest.approx(
                target, abs=math.radians(1.5))
        assert rig.mode == ArmLimitMode.PLANAR_FLIPPED
        bend = [sample["current"][3] for sample in rig.samples]
        twist = [sample["current"][4] for sample in rig.samples]
        assert max(bend) - min(bend) <= HOLD_STEP_TOL_RAD
        assert max(twist) - min(twist) <= HOLD_STEP_TOL_RAD
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_planar_flip_keeps_the_base_locked_and_planar_mode_active():
    rclpy.init()
    executor = None
    nodes = []
    try:
        # Forward home: base on the planar center line, shoulder forward,
        # elbow down.
        start = [0.0, math.radians(45.0), math.radians(-45.0), 0.0, 0.0]
        executor, hardware, action_driver, master, limits, rig = (
            _build_stack(start))
        nodes = [hardware, action_driver, master, limits, rig]

        rig.spin_for(executor, 1.0)
        rig.command("toggle_planar")
        rig.spin_for(executor, 0.5)
        assert rig.mode == ArmLimitMode.PLANAR

        rig.command("flip")
        assert rig.spin_until_idle(executor, timeout=15.0)

        # Planar is an operator mode, not an action-owned override: it stays
        # selected for the entire flip.
        flip_modes = {
            sample["mode"] for sample in rig.samples
            if sample["active"] == ACTION_ACTIVE_FLIPPING
        }
        assert flip_modes == {ArmLimitMode.PLANAR}

        base = [sample["bounded"][0] for sample in rig.samples]
        assert max(abs(angle) for angle in base) <= math.radians(1.0) + 1e-6
        assert hardware.angles[1] == pytest.approx(
            math.pi - start[1], abs=math.radians(1.5))
        assert hardware.angles[2] == pytest.approx(
            -start[2], abs=math.radians(1.5))
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_lock_pressed_during_an_action_stops_the_joint_immediately():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.20, -0.15]
        executor, hardware, action_driver, master, limits, rig = (
            _build_stack(start))
        nodes = [hardware, action_driver, master, limits, rig]

        rig.spin_for(executor, 1.0)
        # Homing is hold-to-run.  Keep the key held while the locks are
        # pressed so the test really is a mid-action lock.
        end = time.monotonic() + 0.6
        while time.monotonic() < end:
            rig.command("home")
            rig.spin_for(executor, FEEDBACK_PERIOD_SEC)
        rig.command("toggle_joint_lock:3")
        rig.command("toggle_joint_lock:4")
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rig.command("home")
            rig.spin_for(executor, FEEDBACK_PERIOD_SEC)

        assert rig.locked == [3, 4]
        rig.check_integrity()

        bend = [sample["current"][3] for sample in rig.samples]
        twist = [sample["current"][4] for sample in rig.samples]
        assert max(bend[-20:]) - min(bend[-20:]) <= HOLD_STEP_TOL_RAD
        assert max(twist[-20:]) - min(twist[-20:]) <= HOLD_STEP_TOL_RAD
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_safety_limits_is_the_only_arm_joint_target_publisher():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.20, -0.15]
        executor, hardware, action_driver, master, limits, rig = (
            _build_stack(start))
        nodes = [hardware, action_driver, master, limits, rig]

        rig.spin_for(executor, 1.0)
        for joint in ARM_JOINT_NAMES:
            endpoints = limits.get_publishers_info_by_topic(
                JOINT_TARGET_TOPICS[joint])
            publishers = {endpoint.node_name for endpoint in endpoints}
            assert publishers == {"arm_safety_limits"}, (
                f"{JOINT_TARGET_TOPICS[joint]} has publishers "
                f"{sorted(publishers)}")
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_locked_joint_gets_no_new_hardware_target_after_the_lock_edge():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.20, -0.15]
        executor, hardware, action_driver, master, limits, rig = (
            _build_stack(start))
        nodes = [hardware, action_driver, master, limits, rig]

        rig.spin_for(executor, 1.0)
        rig.command("home")
        rig.spin_for(executor, 0.6)
        rig.command("toggle_joint_lock:3")
        rig.spin_for(executor, 0.5)

        held_target = hardware.command[3]
        rig.spin_for(executor, 0.5)
        # The safety node sent the captured hold once on the lock edge and
        # then stopped writing this joint's target.
        assert hardware.command[3] == pytest.approx(held_target)
        assert hardware.command[3] == pytest.approx(
            hardware.angles[3], abs=HOLD_STEP_TOL_RAD)

        rig.command("home_release")
        rig.spin_for(executor, 0.5)
        rig.check_integrity()
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_home_joint_moves_only_the_selected_joint():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.20, -0.15]
        executor, hardware, action_driver, master, limits, rig = (
            _build_stack(start))
        nodes = [hardware, action_driver, master, limits, rig]

        rig.spin_for(executor, 1.0)
        # Home-joint is hold-to-run: keep the command arriving like a held
        # Shift+number key so the deadman timer stays refreshed.
        for _ in range(80):
            rig.command("home_joint:1")
            rig.spin_for(executor, 0.05)
        rig.command("home_release")
        rig.spin_for(executor, 0.5)

        rig.check_integrity()
        assert hardware.angles[1] == pytest.approx(
            HOMING_TARGET[1], abs=math.radians(1.5))
        for index in (0, 2, 3, 4):
            assert hardware.angles[index] == pytest.approx(
                start[index], abs=math.radians(1.5))
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_release_stops_at_the_hold_without_reversing():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.0, 0.0]
        executor, hardware, action_driver, master, limits, rig = (
            _build_stack(start))
        nodes = [hardware, action_driver, master, limits, rig]

        rig.spin_for(executor, 1.0)
        rig.command("home")
        rig.spin_for(executor, 1.0)
        released = list(hardware.angles)
        rig.command("home_release")
        rig.spin_for(executor, 2.0)

        rig.check_integrity()
        for index in range(len(ARM_JOINT_NAMES)):
            assert hardware.angles[index] == pytest.approx(
                released[index], abs=HOLD_STEP_TOL_RAD)
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()
