"""Step the arm through static poses for gravity-model calibration.

This is a development tool, not part of the normal arm launch.  It requests
the CALIBRATION control source, publishes safe joint poses through the normal
master/safety path, and waits at each pose long enough for the sniffer to log
steady-state torque and angles.

Run the sniffer with a CSV path at the same time:

    ros2 run arm arm_sniffer_node \
        --ros-args -p joint_log_path:=/tmp/arm_calibration.csv

    ros2 run arm arm_calibration_node

At startup the node asks whether the end effector gripper is installed.
Pass ``-p end_effector:=on`` or ``-p end_effector:=off`` to skip the prompt,
or ``-p end_effector:=ask`` to force it.  The choice is written to
``CALIBRATION_MODE_FILE`` so the offline gravity fit can select the wrist-only
tool mass group when the gripper is removed.

The default pose grid stays inside the normal pick-and-place envelope:
base 0, shoulder 0..90 deg, elbow -60..0 deg, wrists fixed.  Wrist bend is
varied because the gravity fit needs that motion to separate the forearm and
tool mass groups.

State machine:

    WAIT_FOR_SOURCE -> MOVING -> DWELL -> MOVING -> ... -> DONE
                         |
                         +-- E-stop, readiness loss, or source change
                             -> ABORTED

The node is deliberately conservative:

* it never writes joint targets; it only publishes an ``ArmJointsPose`` with
  ``source="calibration"``;
* it requests CALIBRATION once per second until the master grants it;
* it waits for all five measured angles before moving;
* it publishes no motion while the arm is not ready;
* on completion or abort it releases ownership back to TELEOP.
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float32, String, UInt8

from custom_interfaces.msg import ArmJointsPose
from helpers.arm_constants import (
    ARM_COMMAND_TOPIC,
    ARM_CONTROL_REQUEST_TOPIC,
    ARM_CONTROL_SOURCE_TOPIC,
    ARM_JOINTS_REQUEST_TOPIC,
    ARM_POSE_SOURCE_CALIBRATION,
    ARM_READY_TOPIC,
    CALIBRATION_ANGLE_TOL_RAD,
    CALIBRATION_DWELL_SEC,
    CALIBRATION_MAX_JOINT_SPEED_RAD_S,
    CALIBRATION_MODE_FILE,
    CALIBRATION_TOGGLE_COMMAND,
    DT,
    ESTOP_TOPIC,
    JOINT_CURRENT_TOPICS,
    ArmControlSource,
)
from helpers.calibration import (
    resolve_end_effector,
    wrist_calibration_angles,
    write_calibration_mode,
)

WAIT_FOR_SOURCE = "wait"
MOVING = "moving"
DWELL = "dwell"
DONE = "done"
ABORTED = "aborted"


class ArmCalibrationNode(Node):
    """Drive a fixed pose grid through the master and safety limits."""

    def __init__(self, end_effector=None, mode_file=None):
        """
        Create the calibration interfaces and control timer.

        ``end_effector`` is ``True`` for an installed gripper, ``False`` for
        a wrist-only tool, or ``None`` to resolve the ``end_effector``
        parameter (prompting when it is ``ask``).  ``mode_file`` overrides
        the marker path written with the selected hardware mode.
        """
        super().__init__("arm_calibration")

        # The grid is a full Cartesian product of the angle parameters.  The
        # defaults cover shoulder/elbow gravity variation without leaving the
        # normal Pick-and-Place envelope.
        self.declare_parameter("dwell_sec", CALIBRATION_DWELL_SEC)
        self.declare_parameter(
            "max_joint_speed", CALIBRATION_MAX_JOINT_SPEED_RAD_S)
        self.declare_parameter(
            "shoulder_angles_deg", [0.0, 30.0, 60.0, 90.0])
        self.declare_parameter("elbow_angles_deg", [-60.0, -30.0, 0.0])
        self.declare_parameter("base_angles_deg", [0.0])
        # Wrist bend variation is needed to separate the wrist and gripper
        # mass groups in the gravity fit.
        self.declare_parameter("wrist_bend_deg", [-30.0, 0.0, 30.0])
        self.declare_parameter("wrist_twist_deg", [0.0])
        # "ask" prompts on the terminal at startup.  Pass "on" or "off" for
        # non-interactive launch files and scripts.
        self.declare_parameter("end_effector", "ask")
        self.declare_parameter("mode_file", CALIBRATION_MODE_FILE)

        configured_mode = self.get_parameter("end_effector").value
        if end_effector is None:
            end_effector = resolve_end_effector(configured_mode)
        self.__end_effector = bool(end_effector)
        marker = self.get_parameter("mode_file").value
        self.__mode_file = str(mode_file or marker)
        write_calibration_mode(self.__mode_file, self.__end_effector)
        self.get_logger().info(
            f"Calibration mode: {self.__mode_description()} "
            f"(recorded in {self.__mode_file})")
        if not self.__end_effector:
            self.get_logger().info(
                "Wrist calibration skipped: end effector is off; holding "
                "wrist_bend at 0.00 deg. Rerun with end_effector:=on for "
                "the wrist/tool calibration.")

        self.__dwell = max(
            0.0, float(self.get_parameter("dwell_sec").value))
        self.__speed = max(
            0.0, float(self.get_parameter("max_joint_speed").value))
        self.__poses = self.__build_poses()
        self.__pose_index = 0
        # State-machine bookkeeping.  state_since is used for dwell timing;
        # last_control_request throttles the CALIBRATION ownership request.
        self.__state = WAIT_FOR_SOURCE
        self.__state_since = time.monotonic()
        self.__last_control_request = 0.0
        self.__source = None
        self.__ready = False
        self.__estop = False
        self.__measured = [float("nan")] * 5

        self.__control_request_publisher = self.create_publisher(
            UInt8, ARM_CONTROL_REQUEST_TOPIC, 10)
        self.__pose_publisher = self.create_publisher(
            ArmJointsPose, ARM_JOINTS_REQUEST_TOPIC, 10)

        for index, name in enumerate(
                ("base", "shoulder", "elbow", "wrist_bend", "wrist_twist")):
            self.create_subscription(
                Float32,
                JOINT_CURRENT_TOPICS[name],
                self.__make_angle_callback(index),
                10,
            )
        self.create_subscription(
            UInt8, ARM_CONTROL_SOURCE_TOPIC,
            self.__on_control_source, 10)
        self.create_subscription(
            Bool, ARM_READY_TOPIC, self.__on_ready, 10)
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop, 10)
        self.create_subscription(
            String, ARM_COMMAND_TOPIC, self.__on_command, 10)

        self.create_timer(DT, self.__update)
        self.get_logger().info(
            f"Calibration ready with {len(self.__poses)} poses")

    def __build_poses(self):
        """Expand the parameter grid into five-joint pose tuples."""
        def values(name):
            """Return one angle parameter converted from degrees to radians."""
            return [
                math.radians(float(value))
                for value in self.get_parameter(name).value
            ]

        wrist_bends = wrist_calibration_angles(
            values("wrist_bend_deg"), self.__end_effector)
        wrist_twists = wrist_calibration_angles(
            values("wrist_twist_deg"), self.__end_effector)
        # Pose tuple order matches ArmJoint / ArmJointsPose:
        # base, shoulder, elbow, wrist_bend, wrist_twist.
        return [
            (base, shoulder, elbow, wrist_bend, wrist_twist)
            for base in values("base_angles_deg")
            for shoulder in values("shoulder_angles_deg")
            for elbow in values("elbow_angles_deg")
            for wrist_bend in wrist_bends
            for wrist_twist in wrist_twists
        ]

    def __mode_description(self):
        """Return a human-readable description of the selected hardware."""
        if self.__end_effector:
            return "end effector installed (gripper attached)"
        return "end effector off (wrist calibration skipped)"

    def __make_angle_callback(self, index):
        """Build a callback that stores one measured joint angle."""
        def callback(msg: Float32):
            """Store one measured joint angle."""
            self.__measured[index] = float(msg.data)
        return callback

    def __on_control_source(self, msg: UInt8):
        """Track the effective control source."""
        try:
            self.__source = ArmControlSource(int(msg.data))
        except ValueError:
            self.__source = None

    def __on_command(self, msg: String):
        """Start, stop, or restart the calibration sequence."""
        if msg.data.strip() != CALIBRATION_TOGGLE_COMMAND:
            return
        if self.__state in (MOVING, DWELL):
            self.__abort("operator stopped calibration")
            return
        self.__pose_index = 0
        self.__state = WAIT_FOR_SOURCE
        self.__state_since = time.monotonic()
        self.__last_control_request = 0.0
        self.__request_source(ArmControlSource.CALIBRATION)
        self.get_logger().info("Calibration start requested")

    def __on_ready(self, msg: Bool):
        """Track readiness."""
        # The update loop simply pauses while this is false.  It does not
        # abort on a brief readiness flicker.
        self.__ready = bool(msg.data)

    def __on_estop(self, msg: Bool):
        """Abort the sequence if E-stop asserts."""
        self.__estop = bool(msg.data)
        if self.__estop and self.__state not in (DONE, ABORTED):
            self.__abort("E-stop")

    def __abort(self, reason):
        """Stop publishing and release calibration ownership."""
        if self.__state in (DONE, ABORTED):
            return
        self.__state = ABORTED
        self.get_logger().warning(f"Calibration aborted: {reason}")
        self.__request_source(ArmControlSource.TELEOP)

    def __request_source(self, source):
        """Send one control ownership request."""
        self.__control_request_publisher.publish(UInt8(data=int(source)))
        self.__last_control_request = time.monotonic()

    def __measured_ready(self):
        """Return True when all five measured angles are finite."""
        return all(math.isfinite(value) for value in self.__measured)

    def __publish_pose(self, pose):
        """Publish one calibration pose through the normal producer topic."""
        # The tuple order matches the ArmJointsPose fields; the master accepts
        # this only while the CALIBRATION control source is active.
        self.__pose_publisher.publish(ArmJointsPose(
            base=float(pose[0]),
            shoulder=float(pose[1]),
            elbow=float(pose[2]),
            wrist_bend=float(pose[3]),
            wrist_twist=float(pose[4]),
            source=ARM_POSE_SOURCE_CALIBRATION,
            max_joint_speed=float(self.__speed),
        ))

    def __at_pose(self, pose):
        """Return True when every measured joint is near the target pose."""
        return all(
            abs(measured - target) <= CALIBRATION_ANGLE_TOL_RAD
            for measured, target in zip(self.__measured, pose))

    def __update(self):
        """Advance the calibration state machine."""
        if self.__state in (DONE, ABORTED):
            return
        if self.__estop:
            self.__abort("E-stop")
            return
        if not self.__ready:
            # Hold the current pose.  The next cycle retries automatically if
            # readiness returns; there is no motion while the gate is false.
            return

        if self.__state == WAIT_FOR_SOURCE:
            # Ask once per second so a master that starts late still sees the
            # request.  Do not move until both ownership and feedback exist.
            now = time.monotonic()
            if now - self.__last_control_request >= 1.0:
                self.__request_source(ArmControlSource.CALIBRATION)
            if (self.__source == ArmControlSource.CALIBRATION
                    and self.__measured_ready()):
                self.__state = MOVING
                self.__state_since = time.monotonic()
                self.get_logger().info("Calibration control granted")
            return

        if self.__source != ArmControlSource.CALIBRATION:
            self.__abort("control source changed")
            return

        pose = self.__poses[self.__pose_index]
        if self.__state == MOVING:
            # The safety path owns the ramp; this node keeps republishing the
            # target until the measured pose arrives.
            self.__publish_pose(pose)
            if self.__at_pose(pose):
                self.__state = DWELL
                self.__state_since = time.monotonic()
                self.get_logger().info(
                    f"Calibration pose {self.__pose_index + 1}/"
                    f"{len(self.__poses)} reached")
            return

        if self.__state == DWELL:
            # Continue publishing during the dwell so a late subscriber and
            # the master's pose timeout both keep seeing a fresh target.
            self.__publish_pose(pose)
            if time.monotonic() - self.__state_since >= self.__dwell:
                self.__pose_index += 1
                if self.__pose_index >= len(self.__poses):
                    self.__state = DONE
                    self.get_logger().info("Calibration complete")
                    self.__request_source(ArmControlSource.TELEOP)
                else:
                    self.__state = MOVING
                    self.__state_since = time.monotonic()

    def run(self):
        """Spin until shutdown."""
        rclpy.spin(self)

    def destroy_node(self):
        """Release calibration ownership on shutdown."""
        if self.__state not in (DONE, ABORTED):
            self.__request_source(ArmControlSource.TELEOP)
        return super().destroy_node()


def main():
    """Run the calibration pose sequencer."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmCalibrationNode()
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
