"""Simulated arm hardware node for Gazebo.

This node occupies the same role as ``arm_hardware_node`` on the real rover.
It subscribes to the normal arm target, enable, and E-stop topics, and
publishes the normal ``/ARM/JOINT/CURRENT_*`` feedback topics.  The solenoid
is a send-only command with no state or feedback, so the simulator has no
solenoid handler.  The only difference is the backend: commands go to the
Gazebo ``arm_cont`` position controller on ``/GAZEBO/ARM/JOINT/TARGET``.

The simulated arm is kinematic.  The first shared ``/GAZEBO/JOINT/CURRENT``
sample only seeds the boot pose; after that the commanded target is also the
published current angle, so ``current == target`` with no arm PID, slew, or
settling interval.  The node republishes the arm-only view on
``/GAZEBO/ARM/JOINT/CURRENT``.

It is a hardware replacement, not a second command path.  The planner, master,
teleop, and typing nodes are identical between simulation and the rover.
"""

import math
import os
import random

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float64MultiArray

from helpers.arm_constants import (
    ARM_ENABLED_TOPIC,
    ARM_HARDWARE_ARMED_TOPIC,
    ARM_JOINTS,
    ARM_MOTOR_PARAMS,
    ARM_TORQUE_ENABLED_TOPIC,
    ARM_TORQUE_STATE_TOPIC,
    ArmJoint,
    CURRENT_ANGLE_TOPICS,
    CURRENT_VELOCITY_TOPICS,
    DT,
    ESTOP_TOPIC,
    HOMING_TARGET,
    PRIMARY_JOINT_NAMES,
    TARGET_ANGLE_TOPICS,
    JOINT_TORQUE_TOPICS,
    TORQUE_STATE_REFRESH_SEC,
    hardware_angle_limits,
)
from helpers.gravity import GravityModel

# The simulated arm is kinematic.  Commands are forwarded directly and the
# published current angle is the commanded target; there is no arm PID.
LIMIT_TOLERANCE_RAD = 1e-4
TICK_PERIOD_SEC = DT

# Joint order is the same as rover_simulation/config/my_controllers.yaml.
GAZEBO_JOINTS = [
    "arm_base_joint",
    "arm_shoulder_joint",
    "arm_elbow_joint",
    "arm_wrist_bend_joint",
    "arm_wrist_twist_joint",
    "arm_gripper_joint",
]


def angle_to_ticks(index: int, angle: float) -> float:
    """Convert a joint angle [rad] to encoder ticks."""
    params = ARM_MOTOR_PARAMS[index]
    return float(angle) * params.ticks_per_rad + params.tick_offset


def ticks_to_angle(index: int, ticks: float) -> float:
    """Convert encoder ticks to a joint angle [rad]."""
    params = ARM_MOTOR_PARAMS[index]
    return (float(ticks) - params.tick_offset) / params.ticks_per_rad


def _tick_limits(index: int) -> tuple[float, float]:
    """Return the hardware safety envelope for one joint, in ticks."""
    lower, upper = hardware_angle_limits(ArmJoint(index))
    ticks = (angle_to_ticks(index, lower), angle_to_ticks(index, upper))
    return (min(ticks), max(ticks))


# The gate owns the active limit mode.  The simulated hardware accepts the
# same union of normal and resting windows as arm_hardware_node.
TICK_LIMITS = [_tick_limits(index) for index in range(len(GAZEBO_JOINTS))]

# Torque is an OpenCAN-only level; the wrist and gripper are Teensy-side.
OPEN_CAN_JOINTS = (
    ArmJoint.BASE, ArmJoint.SHOULDER, ArmJoint.ELBOW)


LIMIT_TOLERANCE_TICKS = [
    LIMIT_TOLERANCE_RAD * abs(ARM_MOTOR_PARAMS[index].ticks_per_rad)
    for index in range(len(GAZEBO_JOINTS))
]

# Simulation-only randomized start: base/shoulder/elbow at home +/- 10 deg.
# Wrist bend, wrist twist, and gripper always start at zero.
# Keep randomized starts close to the main home pose so the arm always boots
# in an easy, predictable configuration.
START_JITTER_RAD = math.radians(10.0)
_HOME = list(HOMING_TARGET) + [0.0]
# Random start poses use the same calibration-derived windows as target
# validation, which is what arm_hardware_node enforces.
_LIMITS = [
    tuple(sorted((
        ticks_to_angle(index, TICK_LIMITS[index][0]),
        ticks_to_angle(index, TICK_LIMITS[index][1]),
    )))
    for index in range(len(GAZEBO_JOINTS))
]


def random_initial_angles(jitter=START_JITTER_RAD):
    """Return randomized, hardware-valid 5-DOF start angles.

    Every arm joint jitters around its home pose and is clamped to the same
    calibration-derived limits that target validation enforces.
    """
    angles = []
    for home, (low, high) in zip(_HOME[:5], _LIMITS[:5]):
        angle = home + random.uniform(-jitter, jitter)
        angles.append(max(low, min(high, angle)))
    return angles


def random_home_pose():
    """Return a randomized, hardware-valid start pose.

    Only the three main joints jitter around home.  The wrists and gripper
    always start at zero.
    """
    angles = random_initial_angles()
    angles[3] = 0.0
    angles[4] = 0.0
    return angles + [0.0]


def startup_target_angles(randomize_start):
    """Return the pose the simulated arm targets on its first enabled tick.

    The URDF spawns the arm at home, but the Gazebo position controller is
    spawned after the model and can take a while to activate.  Until then
    the arm joint motors only loosely hold it, so it sags.  Latching the
    measured (sagging) pose as the startup target would leave the arm
    parked below home for the whole session.  Commanding home instead
    makes the arm return to its intended pose as soon as the controller
    comes up, matching the hardware's boot recovery.
    """
    return random_home_pose() if randomize_start else list(_HOME)


class ArmSimNode(Node):
    """Run the arm's normal ROS interface on top of Gazebo joints."""

    def __init__(self):
        """Create the hardware topics and the Gazebo command/feedback path."""
        super().__init__("arm_sim_node")

        self.declare_parameter(
            "command_topic", "/GAZEBO/ARM/JOINT/TARGET")
        self.declare_parameter(
            "joint_state_topic", "/GAZEBO/JOINT/CURRENT")
        self.declare_parameter(
            "arm_joint_state_topic", "/GAZEBO/ARM/JOINT/CURRENT")
        self.declare_parameter("randomize_start", False)
        self.declare_parameter("publish_torque", True)
        self.declare_parameter("torque_noise_nm", 0.0)
        self.declare_parameter(
            "model_path",
            os.path.join(
                get_package_share_directory("arm"),
                "config/gravity_model.yaml"))
        self.declare_parameter(
            "external_torque_topic",
            "/GAZEBO/ARM/EXTERNAL_TORQUE_NM")

        command_topic = self.get_parameter(
            "command_topic").get_parameter_value().string_value
        joint_state_topic = self.get_parameter(
            "joint_state_topic").get_parameter_value().string_value
        arm_joint_state_topic = self.get_parameter(
            "arm_joint_state_topic").get_parameter_value().string_value
        self.__randomize_start = self.get_parameter(
            "randomize_start").get_parameter_value().bool_value
        self.__sim_torque_enabled = self.get_parameter(
            "publish_torque").get_parameter_value().bool_value
        self.__torque_noise_nm = max(
            0.0, float(self.get_parameter("torque_noise_nm").value))
        model_path = self.get_parameter(
            "model_path").get_parameter_value().string_value
        self.__model = GravityModel.load(model_path)
        external_topic = self.get_parameter(
            "external_torque_topic").get_parameter_value().string_value

        self.__arm_enabled = False
        self.__estop = False
        self.__enable_ignored_logged = False
        self.__started = False
        self.__torque_enabled = True
        self.__velocities = [float("nan")] * len(GAZEBO_JOINTS)
        self.__external_torque = [0.0] * len(PRIMARY_JOINT_NAMES)

        # The xacro sets each arm joint's Gazebo initial_value to
        # HOMING_TARGET, so the feedback stream can be published from the
        # first joint-state sample.  No warm-up motion or feedback blackout
        # is needed.

        self.__targets_ticks = [float("nan")] * len(GAZEBO_JOINTS)
        self.__commands_ticks = [float("nan")] * len(GAZEBO_JOINTS)
        self.__current_ticks = [float("nan")] * len(GAZEBO_JOINTS)

        self.__command_publisher = self.create_publisher(
            Float64MultiArray, command_topic, 10)
        self.__current_publishers = {
            index: self.create_publisher(
                Float32, CURRENT_ANGLE_TOPICS[index], 10)
            for index in ArmJoint
        }
        self.__velocity_publishers = {
            index: self.create_publisher(
                Float32, CURRENT_VELOCITY_TOPICS[index], 10)
            for index in CURRENT_VELOCITY_TOPICS
        }
        self.__torque_state_publisher = self.create_publisher(
            Bool, ARM_TORQUE_STATE_TOPIC, 10)
        self.__armed_publisher = self.create_publisher(
            Bool, ARM_HARDWARE_ARMED_TOPIC, 10)
        # The shared Gazebo joint-state bus carries wheels and arm joints.
        # Republish the arm-only view so simulation tooling can consume the
        # arm plant state without filtering the shared bus itself.
        self.__arm_joint_state_publisher = self.create_publisher(
            JointState, arm_joint_state_topic, 10)
        self.__torque_publishers = {
            name: self.create_publisher(
                Float32, JOINT_TORQUE_TOPICS[name], 10)
            for name in PRIMARY_JOINT_NAMES
        }
        self.create_subscription(
            Float64MultiArray,
            external_topic,
            self.__on_external_torque,
            10,
        )

        self.create_subscription(
            JointState, joint_state_topic, self.__on_joint_state, 10)
        self.create_subscription(
            Bool, ARM_ENABLED_TOPIC, self.__on_arm_enable_received, 10)
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop_received, 10)
        self.create_subscription(
            Bool, ARM_TORQUE_ENABLED_TOPIC,
            self.__on_torque_enabled_received, 10)
        for index in ArmJoint:
            self.create_subscription(
                Float32,
                TARGET_ANGLE_TOPICS[index],
                self.__target_callback(index),
                10,
            )

        self.create_timer(TICK_PERIOD_SEC, self.__tick)
        # Match the real hardware: republish the levels for late subscribers.
        self.create_timer(
            TORQUE_STATE_REFRESH_SEC, self.__publish_hardware_state)
        self.__publish_hardware_state()

    # ------------------------------------------------------------------
    # Input callbacks
    # ------------------------------------------------------------------

    def __target_callback(self, index: ArmJoint):
        """Build a callback that validates and latches one joint target."""
        def callback(msg: Float32):
            """Latch one target unless the sim is stopped."""
            if self.__estop or not self.__arm_enabled:
                return
            if index in OPEN_CAN_JOINTS and not self.__torque_enabled:
                return
            self.__set_target(index, float(msg.data))
        return callback

    def __set_target(self, index: ArmJoint, angle: float):
        """Validate one target against the hardware tick limits."""
        if not math.isfinite(angle):
            self.get_logger().error(
                f"Target for {ARM_JOINTS[index]} is not finite")
            return
        # Validate the angle as published, exactly like arm_hardware_node.
        # The planner is responsible for wrapping a joint it owns; silently
        # wrapping here would accept a target the real hardware rejects.
        ticks = angle_to_ticks(index, angle)
        low, high = TICK_LIMITS[index]
        tolerance = LIMIT_TOLERANCE_TICKS[index]
        if ticks < low - tolerance or ticks > high + tolerance:
            low_rad = ticks_to_angle(index, low)
            high_rad = ticks_to_angle(index, high)
            self.get_logger().error(
                f"Target {angle:.4f} rad ({ticks:.0f} ticks) for "
                f"{ARM_JOINTS[index]} is out of limits "
                f"[{low_rad:.4f}, {high_rad:.4f}] rad "
                f"([{low:.0f}, {high:.0f}] ticks)")
            return
        self.__targets_ticks[index] = max(low, min(high, ticks))

    def __on_arm_enable_received(self, msg: Bool):
        """Enable or disable simulated motion, honouring the E-stop latch."""
        if self.__estop and msg.data:
            if not self.__enable_ignored_logged:
                self.__enable_ignored_logged = True
                self.get_logger().warning(
                    "Ignoring arm enable while E-STOP is latched")
            return

        if not msg.data:
            if not self.__arm_enabled:
                return
            self.__arm_enabled = False
            if self.__started:
                self.__hold_current()
            self.__publish_armed_state()
            self.get_logger().info("Arm disabled")
            return

        # The master republishes this level continuously.  Only reset the
        # targets on the false -> true edge; resetting on every repeat would
        # cancel an in-progress move once per second.
        if not self.__arm_enabled:
            self.__arm_enabled = True
            self.__hold_current()
            self.__publish_armed_state()
            self.get_logger().info("Arm enabled")

    def __on_estop_received(self, msg: Bool):
        """Latch or clear the E-stop and disable simulated motion."""
        if not msg.data:
            if not self.__estop:
                return
            self.__estop = False
            self.__enable_ignored_logged = False
            self.get_logger().info("E-STOP cleared: arm can be re-enabled")
            return

        if self.__estop:
            return
        self.__estop = True
        self.__arm_enabled = False
        self.__publish_armed_state()
        # Before the first enabled tick there is no running pose to hold;
        # keep the boot target so the arm can still recover to home once the
        # controller is active instead of latching the startup sag.
        if self.__started:
            self.__hold_current()
            self.get_logger().info(
                "E-STOP latched: holding simulated arm pose")
        else:
            self.get_logger().info(
                "E-STOP latched: keeping the boot target")

    def __on_torque_enabled_received(self, msg: Bool):
        """Follow the master's OpenCAN torque level.

        Gazebo has no torque interface to switch off, so the simulated
        equivalent is to freeze the OpenCAN commands.  The hardware does not
        own the latch or restore policy; `true` while E-stopped is refused as
        a local safety interlock.
        """
        enabled = bool(msg.data)
        if enabled == self.__torque_enabled:
            return

        if enabled and self.__estop:
            self.get_logger().warning(
                "Ignoring torque enable while E-STOP is latched")
            return

        self.__torque_enabled = enabled
        if enabled:
            self.get_logger().info("Simulated torque enabled")
        else:
            self.get_logger().info("Simulated torque disabled")
            if all(math.isfinite(value) for value in self.__commands_ticks):
                for index in OPEN_CAN_JOINTS:
                    self.__targets_ticks[index] = self.__commands_ticks[index]
        self.__publish_torque_state()
        self.__publish_armed_state()

    def __publish_torque_state(self):
        """Report the torque level for diagnostics."""
        self.__torque_state_publisher.publish(
            Bool(data=self.__torque_enabled))

    def __publish_armed_state(self):
        """Report simulated hardware-armed state for readiness."""
        self.__armed_publisher.publish(
            Bool(data=bool(
                self.__arm_enabled and not self.__estop
                and self.__torque_enabled)))

    def __publish_hardware_state(self):
        """Republish the hardware levels consumed by the arm master."""
        self.__publish_torque_state()
        self.__publish_armed_state()

    def __on_external_torque(self, msg: Float64MultiArray):
        """Latch a synthetic external joint torque for co-bot tests."""
        if len(msg.data) != len(PRIMARY_JOINT_NAMES):
            self.get_logger().warning(
                "External torque needs "
                f"{len(PRIMARY_JOINT_NAMES)} values")
            return
        self.__external_torque = [float(value) for value in msg.data]

    def __publish_torque(self):
        """Publish synthetic gravity plus external torque in raw units."""
        if not self.__sim_torque_enabled:
            return
        if any(not math.isfinite(ticks) for ticks in self.__current_ticks[:5]):
            return
        angles = [
            ticks_to_angle(index, self.__current_ticks[index])
            for index in range(5)
        ]
        expected = self.__model.raw_torque(angles)
        for index, name in enumerate(PRIMARY_JOINT_NAMES):
            value = expected[index] + (
                self.__external_torque[index] * self.__model.raw_per_nm)
            if self.__torque_noise_nm > 0.0:
                value += random.uniform(
                    -self.__torque_noise_nm, self.__torque_noise_nm
                ) * self.__model.raw_per_nm
            self.__torque_publishers[name].publish(Float32(data=value))

    def __on_joint_state(self, msg: JointState):
        """Publish the arm-only view of the current simulated angles.

        Before the first tick the Gazebo sample seeds the initial pose.  Once
        the kinematic simulator is running, the current angle is the command
        target; it is not filtered through a plant or PID.
        """
        if not self.__started:
            positions = dict(zip(msg.name, msg.position))
            for index, name in enumerate(GAZEBO_JOINTS):
                if name not in positions:
                    continue
                self.__current_ticks[index] = angle_to_ticks(
                    index, float(positions[name]))

        names = []
        arm_positions = []
        arm_velocities = []
        for index, name in enumerate(GAZEBO_JOINTS):
            ticks = self.__current_ticks[index]
            if not math.isfinite(ticks):
                continue
            names.append(name)
            arm_positions.append(ticks_to_angle(index, ticks))
            arm_velocities.append(0.0)

        if names:
            self.__arm_joint_state_publisher.publish(JointState(
                header=msg.header,
                name=names,
                position=arm_positions,
                velocity=arm_velocities,
            ))

    # ------------------------------------------------------------------
    # Gazebo outputs
    # ------------------------------------------------------------------

    def __hold_current(self):
        """Use the measured pose as the new target."""
        if all(math.isfinite(value) for value in self.__current_ticks):
            self.__targets_ticks = list(self.__current_ticks)

    def __publish_targets(self):
        """Publish the target angles directly and make them current."""
        if any(math.isnan(value) for value in self.__targets_ticks):
            return
        commands = list(self.__targets_ticks)
        for index in OPEN_CAN_JOINTS:
            if not self.__torque_enabled:
                # Torque-off freezes the OpenCAN joints where they are.
                if math.isfinite(self.__commands_ticks[index]):
                    commands[index] = self.__commands_ticks[index]
        self.__commands_ticks = commands
        # The simulation is kinematic: current is the target.  Do not wait
        # for a plant or PID to converge.
        self.__current_ticks = list(commands)
        self.__velocities = [0.0] * len(commands)
        self.__command_publisher.publish(Float64MultiArray(
            data=[
                ticks_to_angle(index, ticks)
                for index, ticks in enumerate(commands)
            ]))
        self.__publish_current()
        self.__publish_torque()

    def __publish_current(self):
        """Publish the Gazebo joint positions and velocities as feedback."""
        for index, ticks in enumerate(self.__current_ticks):
            if math.isfinite(ticks):
                self.__current_publishers[ArmJoint(index)].publish(
                    Float32(data=ticks_to_angle(index, ticks)))
                if index in self.__velocity_publishers and math.isfinite(
                        self.__velocities[index]):
                    self.__velocity_publishers[index].publish(
                        Float32(data=self.__velocities[index]))

    # ------------------------------------------------------------------
    # Control cycle
    # ------------------------------------------------------------------

    def __tick(self):
        """Publish the current target as feedback and send it to Gazebo."""
        if any(math.isnan(value) for value in self.__current_ticks):
            return

        if not self.__started:
            target_angles = startup_target_angles(self.__randomize_start)
            self.__targets_ticks = [
                angle_to_ticks(index, angle)
                for index, angle in enumerate(target_angles)
            ]
            self.__commands_ticks = list(self.__current_ticks)
            self.__started = True
            if self.__randomize_start:
                self.get_logger().info(
                    "Simulated arm starting from randomized angles "
                    f"{[round(math.degrees(a), 1) for a in target_angles]}")
            else:
                self.get_logger().info(
                    "Simulated arm returning to its home pose")

        # The simulation is kinematic.  The same target is commanded to
        # Gazebo, published as current, and held on E-stop/disable; no PID or
        # plant convergence is involved.
        self.__publish_targets()

    def run(self):
        """Spin the node until shutdown."""
        self.get_logger().info("Simulated arm hardware started")
        rclpy.spin(self)
        self.get_logger().info("Simulated arm hardware stopped")


def main():
    """Create and run the simulated arm hardware node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmSimNode()
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
