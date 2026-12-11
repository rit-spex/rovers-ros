"""Full-pipeline integrity tests driven by fake basestation commands.

These tests run the real action driver, master, and safety limits nodes
against a fake arm hardware plant.  Every input enters through the same
translation the real basestation bridge uses (``arm_command_for``) and is
published on ``/ARM/COMMAND``, so a signal press here travels the identical
path an operator key press does on the rover.

Hard failures:

* a locked joint moves at all (the drive is stiff and not backdriven, so
  the only allowance is one control cycle of travel when feedback arrives
  one sample late),
* any unlocked joint's bounded target reverses direction (bounceback),
* a joint's per-cycle ramp step changes because another joint locks or
  unlocks (ramping is strictly per-joint),
* the plant can ring around the command and the command still never
  retreats.
"""

import math
import os
import statistics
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
from basestation.basestation_node import (  # noqa: E402
    ARM_STATE_HELD,
    ARM_STATE_JUST_PRESSED,
    ARM_STATE_JUST_RELEASED,
    arm_command_for,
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
    ArmJoint,
    ArmLimitMode,
)

SPIN_STEP_SEC = 0.01
FEEDBACK_PERIOD_SEC = DT
# One control cycle of travel is allowed when a lock hold arrives one
# sample late.  A stiff, non-backdriven drive cannot move a locked joint
# more than this.
HOLD_STEP_TOL_RAD = max(ARM_MOTOR_MAX_ANG_VEL) * DT + 1e-6
# A bounded target that changes by less than this is numerical/measurement
# noise, not a direction reversal.  Without it a sub-microradian wiggle can
# flip the tracked direction and make the next real step look like a bounce.
REVERSAL_EPS_RAD = 1e-6
ELBOW = int(ArmJoint.ELBOW)


class FakeArmHardware(Node):
    """Arm plant: rate-limited, instant (stiff drive), or ringing."""

    def __init__(self, angles, feedback_lag=0, mode="rate"):
        super().__init__("fake_arm_hardware")
        self.angles = [float(angle) for angle in angles]
        self.command = [float(angle) for angle in angles]
        self.caps = list(ARM_MOTOR_MAX_ANG_VEL)
        self.feedback_lag = int(feedback_lag)
        self.mode = mode
        self.history = [list(self.angles)]
        self.enabled = True
        self.estop = False
        self.torque_enabled = True
        self.velocities = [0.0] * len(ARM_JOINT_NAMES)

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
        self._elapsed = 0.0

    def _target_callback(self, index):
        def callback(msg: Float32):
            """Latch one target while the simulated arm may move."""
            if self.estop or not self.enabled:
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
        dt = FEEDBACK_PERIOD_SEC
        self._elapsed += dt
        for index in range(len(ARM_JOINT_NAMES)):
            lo, hi = MECHANICAL_LIMITS[index]
            target = max(lo, min(hi, self.command[index]))
            if self.mode == "instant":
                self.angles[index] = target
            elif self.mode == "ringing":
                # Underdamped second-order plant: it rings around the
                # command, which is what a weakly-tuned position
                # controller looks like.  The command stream itself must
                # stay monotonic anyway.
                omega = 6.0
                zeta = 0.05
                acceleration = (
                    omega * omega * (target - self.angles[index])
                    - 2.0 * zeta * omega * self.velocities[index])
                self.velocities[index] = max(
                    -2.0, min(2.0,
                              self.velocities[index] + acceleration * dt))
                self.angles[index] += self.velocities[index] * dt
            else:
                max_step = self.caps[index] * dt
                delta = target - self.angles[index]
                self.angles[index] += max(-max_step, min(max_step, delta))
        self.history.append(list(self.angles))

        for joint, publisher in self._current_publishers.items():
            index = ARM_JOINT_NAMES.index(joint)
            sample = self.history[
                max(0, len(self.history) - 1 - self.feedback_lag)][index]
            if self.mode == "noisy":
                # Noisy measurement oscillating around the true angle.
                # The published command must never chase this noise.
                sample += 0.14 * math.sin(2.0 * math.pi * self._elapsed)
            publisher.publish(Float32(data=float(sample)))
        self._torque_state_publisher.publish(
            Bool(data=bool(self.torque_enabled)))
        self._armed_publisher.publish(
            Bool(data=bool(self.enabled and not self.estop)))


class FakeBasestation(Node):
    """Publish translated operator key presses on /ARM/COMMAND."""

    def __init__(self):
        super().__init__("fake_basestation")
        self._command_publisher = self.create_publisher(
            String, "/ARM/COMMAND", 10)

    def press(self, signal):
        """Send one just-pressed signal edge through the real mapping."""
        command = arm_command_for(signal, ARM_STATE_JUST_PRESSED)
        assert command is not None, f"unmapped signal {signal}"
        self._command_publisher.publish(String(data=command))

    def held_once(self, signal):
        """Publish one held-signal repeat through the real mapping."""
        command = arm_command_for(signal, ARM_STATE_HELD)
        assert command is not None, f"unmapped held signal {signal}"
        self._command_publisher.publish(String(data=command))

    def hold(self, signal, executor, seconds):
        """Hold one signal like a held key, refreshing the deadman timer."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.held_once(signal)
            _spin_for(executor, FEEDBACK_PERIOD_SEC)

    def release(self, signal):
        """Send one just-released signal edge through the real mapping."""
        command = arm_command_for(signal, ARM_STATE_JUST_RELEASED)
        assert command is not None, f"unmapped release signal {signal}"
        self._command_publisher.publish(String(data=command))


class PipelineRig(Node):
    """Publish the enable/E-stop levels and record the write path."""

    def __init__(self):
        super().__init__("pipeline_test_rig")
        self.estop_publisher = self.create_publisher(Bool, ESTOP_TOPIC, 10)
        self.enable_publisher = self.create_publisher(
            Bool, ARM_ENABLED_TOPIC, 10)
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
            UInt8MultiArray, ARM_LOCKED_JOINTS_TOPIC,
            self._locked_callback, 10)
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
            "locked": list(self.locked),
            "mode": self.mode,
            "active": self.active,
        })


def _spin_for(executor, seconds):
    """Spin one executor in small steps for ``seconds``."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=SPIN_STEP_SEC)


def _spin_until_idle(executor, rig, timeout):
    """Spin until the action reports idle, then one extra half second."""
    end = time.monotonic() + timeout
    seen_active = False
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=SPIN_STEP_SEC)
        if rig.active != ACTION_ACTIVE_IDLE:
            seen_active = True
        elif seen_active:
            _spin_for(executor, 0.5)
            return True
    return False


def _check_locked_never_moved(rig, label):
    """A locked joint may move at most one late-hold step."""
    capture = [None] * len(ARM_JOINT_NAMES)
    for sample in rig.samples:
        for index in range(len(ARM_JOINT_NAMES)):
            if index not in sample["locked"]:
                capture[index] = None
                continue
            if capture[index] is None:
                capture[index] = sample["current"][index]
                continue
            moved = abs(sample["current"][index] - capture[index])
            assert moved <= HOLD_STEP_TOL_RAD, (
                f"[{label}] locked joint {ARM_JOINT_NAMES[index]} moved "
                f"{math.degrees(moved):.3f} deg (captured "
                f"{math.degrees(capture[index]):.3f})")


def _check_no_reversals(rig, label):
    """No unlocked joint's bounded target may reverse direction.

    The sample where a joint's lock state changes is exempt: engaging a
    lock legitimately pins the target to the captured angle.
    """
    tracker = {}
    previous = None
    for sample in rig.samples:
        for index in range(len(ARM_JOINT_NAMES)):
            locked = index in sample["locked"]
            if previous is not None:
                was_locked = index in previous["locked"]
            else:
                was_locked = locked
            if locked:
                tracker.pop(index, None)
                continue
            if previous is not None and locked != was_locked:
                # Lock/unlock transition: restart the tracker for this
                # joint so the pin-to-hold jump is not a reversal.
                tracker.pop(index, None)
            value = sample["bounded"][index]
            state = tracker.get(index)
            if state is None:
                state = {"last": None, "dir": None}
                tracker[index] = state
            if state["last"] is not None:
                delta = value - state["last"]
                if abs(delta) > REVERSAL_EPS_RAD:
                    if (state["dir"] is not None
                            and delta * state["dir"] < -REVERSAL_EPS_RAD):
                        assert False, (
                            f"[{label}] joint {ARM_JOINT_NAMES[index]} "
                            f"bounced {math.degrees(state['last']):.3f} -> "
                            f"{math.degrees(value):.3f} at "
                            f"{sample['time']:.3f}")
                    state["dir"] = delta
            state["last"] = value
        previous = sample


def _check_elbow_step_constant(rig, label):
    """The elbow's per-cycle step must not change when the shoulder locks.

    Ramping is strictly per-joint: locking or unlocking one joint must not
    rescale another joint's velocity.  Compare the elbow's step in the
    window before the shoulder lock with the window during the lock, while
    the elbow is still mid-travel.
    """
    def window_rate(rows):
        if len(rows) < 2:
            return 0.0
        steps = [
            abs(rows[index]["bounded"][ELBOW]
                - rows[index - 1]["bounded"][ELBOW])
            for index in range(1, len(rows))
        ]
        steps = [step for step in steps if step > 1e-9]
        return statistics.median(steps) if steps else 0.0

    before = []
    during = []
    phase = "before"
    for sample in rig.samples:
        shoulder_locked = ArmJoint.SHOULDER in sample["locked"]
        if sample["active"] == ACTION_ACTIVE_IDLE:
            phase = "after"
            continue
        if phase == "before" and shoulder_locked:
            phase = "during"
            continue
        if phase == "during" and not shoulder_locked:
            phase = "after"
            continue
        target = before if phase == "before" else (
            during if phase == "during" else None)
        if target is not None:
            target.append(sample)
    assert len(before) >= 3, (
        f"[{label}] not enough samples before the shoulder lock")
    assert len(during) >= 3, (
        f"[{label}] not enough samples during the shoulder lock")
    # Compare net travel per sample over each window.  The driver publishes
    # at 50 Hz while the master and safety gates run at 20 Hz, so a boundary
    # sample can be a duplicate; endpoint rates absorb that while still
    # exposing a real rescale (the lock bug moved every elbow step to the
    # full cruise speed, about 1.6x here).
    before_rate = window_rate(before)
    during_rate = window_rate(during)
    assert before_rate > 0.0
    assert during_rate == pytest.approx(before_rate, rel=0.5), (
        f"[{label}] elbow rate changed when the shoulder locked: "
        f"before {before_rate:.6f}, during {during_rate:.6f}")


def _build_stack(initial_angles, feedback_lag=0, hardware_mode="rate"):
    """Create the real arm nodes plus the fake hardware, basestation, rig."""
    hardware = FakeArmHardware(
        initial_angles, feedback_lag=feedback_lag, mode=hardware_mode)
    basestation = FakeBasestation()
    action_driver = ArmActionDriverNode()
    master = ArmMasterNode()
    limits = ArmSafetyLimitsNode()
    rig = PipelineRig()
    executor = SingleThreadedExecutor()
    for node in (hardware, basestation, action_driver, master, limits, rig):
        executor.add_node(node)
    return (executor, hardware, basestation, action_driver, master,
            limits, rig)


def _destroy(executor, nodes):
    for node in nodes:
        executor.remove_node(node)
    executor.shutdown()
    for node in nodes:
        node.destroy_node()


# ---------------------------------------------------------------------------
# Scenarios
# ---------------------------------------------------------------------------


def test_basestation_wrist_lock_holds_through_a_flip_without_bounce():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.20, -0.15]
        (executor, hardware, basestation, action_driver, master,
         limits, rig) = _build_stack(start)
        nodes = [hardware, basestation, action_driver, master, limits, rig]

        _spin_for(executor, 1.0)
        basestation.press("toggle_joint_lock_3")
        basestation.press("toggle_joint_lock_4")
        _spin_for(executor, 1.0)
        assert rig.locked == [
            ArmJoint.WRIST_BEND, ArmJoint.WRIST_TWIST]

        basestation.press("toggle_planar")
        _spin_for(executor, 0.5)
        basestation.press("flip")
        assert _spin_until_idle(executor, rig, timeout=10.0)

        _check_locked_never_moved(rig, "flip locked wrists")
        _check_no_reversals(rig, "flip locked wrists")

        # The flip completed on the other side.
        expected = [
            0.0,
            math.pi - start[ArmJoint.SHOULDER],
            -start[ArmJoint.ELBOW],
            start[ArmJoint.WRIST_BEND],
            start[ArmJoint.WRIST_TWIST],
        ]
        for index, target in enumerate(expected):
            assert hardware.angles[index] == pytest.approx(
                target, abs=math.radians(1.5))
        bend = [sample["current"][ArmJoint.WRIST_BEND]
                for sample in rig.samples]
        twist = [sample["current"][ArmJoint.WRIST_TWIST]
                 for sample in rig.samples]
        assert max(bend) - min(bend) <= HOLD_STEP_TOL_RAD
        assert max(twist) - min(twist) <= HOLD_STEP_TOL_RAD
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_basestation_homing_on_a_stiff_plant_never_moves_locked_wrists():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.20, -0.15]
        (executor, hardware, basestation, action_driver, master,
         limits, rig) = _build_stack(start, hardware_mode="instant")
        nodes = [hardware, basestation, action_driver, master, limits, rig]

        _spin_for(executor, 1.0)
        basestation.press("toggle_joint_lock_3")
        basestation.press("toggle_joint_lock_4")
        _spin_for(executor, 1.0)

        basestation.hold("home", executor, 4.5)
        basestation.release("home")
        _spin_for(executor, 0.5)

        _check_locked_never_moved(rig, "stiff home locked wrists")
        _check_no_reversals(rig, "stiff home locked wrists")
        # A stiff drive holds the captured lock angle exactly.
        bend = [sample["current"][ArmJoint.WRIST_BEND]
                for sample in rig.samples]
        twist = [sample["current"][ArmJoint.WRIST_TWIST]
                 for sample in rig.samples]
        assert max(bend) - min(bend) == pytest.approx(0.0, abs=1e-9)
        assert max(twist) - min(twist) == pytest.approx(0.0, abs=1e-9)
        assert hardware.angles[ArmJoint.SHOULDER] == pytest.approx(
            HOMING_TARGET[ArmJoint.SHOULDER], abs=math.radians(0.2))
        assert hardware.angles[ArmJoint.ELBOW] == pytest.approx(
            HOMING_TARGET[ArmJoint.ELBOW], abs=math.radians(0.2))
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_locking_the_shoulder_mid_home_does_not_rescale_the_elbow():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.0, 0.0]
        (executor, hardware, basestation, action_driver, master,
         limits, rig) = _build_stack(start)
        nodes = [hardware, basestation, action_driver, master, limits, rig]

        _spin_for(executor, 1.0)
        basestation.press("home")
        # Keep the key held while the shoulder lock is toggled, exactly like
        # a held operator key with other fingers hitting the lock key.
        end = time.monotonic() + 1.2
        while time.monotonic() < end:
            basestation.held_once("home")
            _spin_for(executor, FEEDBACK_PERIOD_SEC)
        assert action_driver.move.state.speeds is not None
        elbow_speed_before = action_driver.move.state.speeds[ELBOW]
        basestation.press("toggle_joint_lock_1")
        end = time.monotonic() + 0.6
        while time.monotonic() < end:
            basestation.held_once("home")
            _spin_for(executor, FEEDBACK_PERIOD_SEC)
        # The live plan must not be rebuilt when the shoulder locks: the
        # elbow keeps exactly the speed it was given at move start.
        assert action_driver.move.state.speeds is not None
        assert action_driver.move.state.speeds[ELBOW] == pytest.approx(
            elbow_speed_before, abs=1e-12)
        basestation.press("toggle_joint_lock_1")
        end = time.monotonic() + 0.6
        while time.monotonic() < end:
            basestation.held_once("home")
            _spin_for(executor, FEEDBACK_PERIOD_SEC)
        basestation.release("home")
        _spin_for(executor, 0.5)

        _check_locked_never_moved(rig, "shoulder lock mid-home")
        _check_no_reversals(rig, "shoulder lock mid-home")
        _check_elbow_step_constant(rig, "shoulder lock mid-home")
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_lock_and_unlock_mid_flip_with_feedback_lag_never_bounces():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.20, -0.15]
        (executor, hardware, basestation, action_driver, master,
         limits, rig) = _build_stack(start, feedback_lag=1)
        nodes = [hardware, basestation, action_driver, master, limits, rig]

        _spin_for(executor, 1.0)
        basestation.press("toggle_planar")
        _spin_for(executor, 0.5)
        basestation.press("flip")
        _spin_for(executor, 0.6)
        basestation.press("toggle_joint_lock_2")
        _spin_for(executor, 0.8)
        basestation.press("toggle_joint_lock_2")
        _spin_for(executor, 0.8)
        basestation.release("flip")
        _spin_for(executor, 0.5)

        _check_locked_never_moved(rig, "lag flip lock elbow")
        _check_no_reversals(rig, "lag flip lock elbow")
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_a_ringing_plant_never_bounces_the_command():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(80.0), math.radians(-10.0), 0.0, 0.0]
        (executor, hardware, basestation, action_driver, master,
         limits, rig) = _build_stack(start, hardware_mode="ringing")
        nodes = [hardware, basestation, action_driver, master, limits, rig]

        _spin_for(executor, 1.0)
        basestation.press("toggle_planar")
        _spin_for(executor, 0.5)
        basestation.press("flip")
        _spin_for(executor, 6.0)
        basestation.release("flip")
        _spin_for(executor, 1.0)

        _check_no_reversals(rig, "ringing flip")
        # The plant was driven across the middle of the flip: the shoulder
        # target must have advanced meaningfully, so the run exercised a
        # real move and not an instant arrival.
        shoulder = [sample["bounded"][ArmJoint.SHOULDER]
                    for sample in rig.samples]
        assert max(shoulder) - min(shoulder) > math.radians(5.0)
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_flip_pause_and_resume_never_steps_back():
    rclpy.init()
    executor = None
    nodes = []
    try:
        start = [0.0, math.radians(30.0), math.radians(-30.0), 0.0, 0.0]
        (executor, hardware, basestation, action_driver, master,
         limits, rig) = _build_stack(start, feedback_lag=2)
        nodes = [hardware, basestation, action_driver, master, limits, rig]

        _spin_for(executor, 1.0)
        basestation.press("toggle_planar")
        _spin_for(executor, 0.5)
        basestation.press("flip")
        _spin_for(executor, 2.0)
        basestation.release("flip")
        # Pause long enough for measured feedback to lag well behind the
        # frozen command; resume must continue from the command, not measured.
        _spin_for(executor, 1.0)
        basestation.press("toggle_planar")
        _spin_for(executor, 0.5)
        basestation.press("flip")
        assert _spin_until_idle(executor, rig, timeout=15.0)

        _check_no_reversals(rig, "flip pause/resume")
        shoulder = [sample["bounded"][ArmJoint.SHOULDER]
                    for sample in rig.samples]
        assert max(shoulder) - min(shoulder) > math.radians(5.0)
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_flip_scales_joint_speed_to_finish_together():
    rclpy.init()
    executor = None
    nodes = []
    try:
        # Shoulder travel 60 deg, elbow travel 30 deg.  The shoulder's motor
        # cap sets the shared duration, so the elbow must move at half speed.
        start = [0.0, math.radians(60.0), math.radians(-15.0), 0.0, 0.0]
        (executor, hardware, basestation, action_driver, master,
         limits, rig) = _build_stack(start)
        nodes = [hardware, basestation, action_driver, master, limits, rig]

        _spin_for(executor, 1.0)
        basestation.press("toggle_planar")
        _spin_for(executor, 0.5)
        basestation.press("flip")
        assert _spin_until_idle(executor, rig, timeout=15.0)

        shoulder = []
        elbow = []
        previous = None
        for sample in rig.samples:
            if sample["active"] != ACTION_ACTIVE_FLIPPING:
                previous = None
                continue
            if previous is not None:
                for values, index in (
                        (shoulder, ArmJoint.SHOULDER),
                        (elbow, ArmJoint.ELBOW)):
                    step = abs(
                        sample["bounded"][index]
                        - previous["bounded"][index])
                    if step > 1e-6:
                        values.append(step)
            previous = sample

        assert len(shoulder) >= 3
        assert len(elbow) >= 3
        shoulder_step = statistics.median(shoulder)
        elbow_step = statistics.median(elbow)
        assert elbow_step == pytest.approx(shoulder_step / 2.0, rel=0.25)
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()


def test_noisy_feedback_never_bounces_the_command():
    rclpy.init()
    executor = None
    nodes = []
    try:
        # Side octant: the noisy measurement cannot satisfy the planar
        # base band, so use a direct flip instead.
        start = [
            math.radians(90.0), math.radians(30.0), math.radians(-30.0),
            0.0, 0.0,
        ]
        (executor, hardware, basestation, action_driver, master,
         limits, rig) = _build_stack(start, hardware_mode="noisy")
        nodes = [hardware, basestation, action_driver, master, limits, rig]

        _spin_for(executor, 1.0)
        basestation.press("flip")
        _spin_for(executor, 10.0)
        basestation.release("flip")
        _spin_for(executor, 1.0)

        _check_no_reversals(rig, "noisy flip")
        shoulder = [sample["bounded"][ArmJoint.SHOULDER]
                    for sample in rig.samples]
        assert max(shoulder) - min(shoulder) > math.radians(5.0)
    finally:
        if executor is not None:
            _destroy(executor, nodes)
        if rclpy.ok():
            rclpy.shutdown()
