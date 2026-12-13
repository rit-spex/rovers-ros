"""
Debug sniffer for the implemented arm joint and state topics.

This node is intentionally not part of the launch files: it is noisy,
read-only, and only useful while debugging.  Run it explicitly with::

    ros2 run arm arm_sniffer_node

Every second it prints one compact snapshot: a state block and a joint table.
The state block includes the hardware readiness levels (enabled, armed,
torque), the drive fault list, the authorized-pose source/age, the target
stream age, and the last refused-command reason.  The joint table adds the
age of each measured angle so a silent drive is visible even when its last
sample is still non-zero.

Pass ``-p joint_log_path:=/path/to/joints.csv`` to also stream every control
cycle's measured and commanded joint angles to a CSV file.
"""

import math
import time

import rclpy
from custom_interfaces.msg import ArmJointsRequest
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import (
    Bool,
    Float32,
    Int8,
    String,
    UInt8,
    UInt8MultiArray,
    UInt32,
)

from helpers.arm_constants import (
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_GUIDE,
    ACTION_ACTIVE_HOMING,
    ACTION_ACTIVE_IDLE,
    ACTION_ACTIVE_RESTING,
    ACTION_ACTIVE_TOPIC,
    ACTION_ACTIVE_ZENITH,
    ARM_CONTROL_SOURCE_TOPIC,
    ARM_DRIVE_FAULT_TOPIC,
    ARM_ENABLED_TOPIC,
    ARM_ERROR_REASON_TOPIC,
    ARM_ERROR_TOPIC,
    ARM_FLIPPED_TOPIC,
    ARM_HARDWARE_ARMED_TOPIC,
    ARM_JOINT_NAMES,
    ARM_JOINTS,
    ARM_JOINTS_POSE_TOPIC,
    ARM_LIMIT_MODE_TOPIC,
    ARM_LOCKED_JOINTS_TOPIC,
    ARM_PLANAR_TOPIC,
    ARM_READY_TOPIC,
    ARM_TORQUE_STATE_TOPIC,
    ARM_ZENITH_TOPIC,
    DT,
    ESTOP_TOPIC,
    FEEDBACK_TIMEOUT_SEC,
    JOINT_CURRENT_TOPICS,
    JOINT_MOTOR_CURRENT_TOPICS,
    JOINT_TARGET_TOPICS,
    JOINT_TORQUE_TOPICS,
    PRIMARY_JOINT_NAMES,
    SNIFFER_PERIOD_SEC,
    ArmControlSource,
    ArmLimitMode,
)

JOINT_LOG_FIELDS = (
    "elapsed_s", "wall_time", "ready", "limit_mode", "locked", "active",
    *(f"cur_{name}" for name in ARM_JOINTS),
    *(f"tgt_{name}" for name in ARM_JOINTS),
    *(f"tau_{name}" for name in PRIMARY_JOINT_NAMES),
    *(f"motor_i_{name}" for name in PRIMARY_JOINT_NAMES),
)

ACTION_NAMES = {
    ACTION_ACTIVE_IDLE: "idle",
    ACTION_ACTIVE_HOMING: "homing",
    ACTION_ACTIVE_FLIPPING: "flipping",
    ACTION_ACTIVE_ZENITH: "zenith",
    ACTION_ACTIVE_RESTING: "resting",
    ACTION_ACTIVE_GUIDE: "guide",
}


def format_angle(value):
    """Format one angle [rad] in degrees, or a waiting marker."""
    if value is None:
        return "waiting"
    if math.isnan(value):
        return "nan"
    return f"{math.degrees(value):8.2f}"


def format_age(age):
    """Format an age in seconds, or a waiting marker."""
    if age is None:
        return "waiting"
    return f"{age:5.2f}s"


def format_joint_age(age):
    """Format one feedback age, marking samples older than the timeout."""
    if age is None:
        return "waiting"
    suffix = "*" if age > FEEDBACK_TIMEOUT_SEC else ""
    return f"{age:.2f}{suffix}"


def format_locked_joints(indices, names):
    """Expand a list of joint indices into a comma-separated list of names."""
    if indices is None:
        return "waiting"
    selected = [
        names[index] for index in indices if 0 <= index < len(names)]
    return ", ".join(selected) if selected else "none"


class ArmSnifferNode(Node):
    """Read-only node that prints arm angles and controller state."""

    def __init__(self, **kwargs):
        """Subscribe to every arm debug topic and start the print timer."""
        super().__init__("arm_sniffer_node", **kwargs)

        self.__current = [None] * len(ARM_JOINTS)
        self.__target = [None] * len(ARM_JOINTS)
        self.__current_at = [None] * len(ARM_JOINTS)
        self.__target_at = [None] * len(ARM_JOINTS)
        self.__torque = dict.fromkeys(PRIMARY_JOINT_NAMES)
        self.__motor_current = dict.fromkeys(PRIMARY_JOINT_NAMES)
        self.__arm_enabled = None
        self.__estop = None
        self.__ready = None
        self.__control_source = None
        self.__limit_mode = None
        self.__locked_joints = None
        self.__planar = None
        self.__flipped = None
        self.__zenith = None
        self.__active = None
        self.__armed = None
        self.__torque_enabled = None
        self.__drive_faults = None
        self.__pose_at = None
        self.__pose_source = ""
        self.__error_reason = ""
        self.__error_reason_at = None

        # Optional per-cycle joint log.  Empty path keeps file logging off.
        self.declare_parameter("joint_log_path", "")
        self.__log_path = self.get_parameter(
            "joint_log_path").get_parameter_value().string_value
        self.__log = None
        self.__log_started = time.monotonic()
        if self.__log_path:
            self.__log = open(self.__log_path, "w", buffering=1)
            self.__log.write(",".join(JOINT_LOG_FIELDS) + "\n")
            self.get_logger().info(
                f"Logging joint data to {self.__log_path}")

        for index, joint in enumerate(ARM_JOINTS):
            self.create_subscription(
                Float32,
                JOINT_CURRENT_TOPICS[joint],
                self.__make_angle_callback(
                    self.__current, index, self.__current_at),
                10,
            )
            self.create_subscription(
                Float32,
                JOINT_TARGET_TOPICS[joint],
                self.__make_angle_callback(
                    self.__target, index, self.__target_at),
                10,
            )

        for joint in PRIMARY_JOINT_NAMES:
            self.create_subscription(
                Float32,
                JOINT_TORQUE_TOPICS[joint],
                self.__make_value_callback(self.__torque, joint),
                10,
            )
            self.create_subscription(
                Float32,
                JOINT_MOTOR_CURRENT_TOPICS[joint],
                self.__make_value_callback(self.__motor_current, joint),
                10,
            )

        self.create_subscription(
            Bool, ARM_ENABLED_TOPIC, self.__on_enabled_received, 10)
        self.create_subscription(
            Bool, ESTOP_TOPIC, self.__on_estop_received, 10)
        self.create_subscription(
            Bool, ARM_READY_TOPIC, self.__on_ready_received, 10)
        self.create_subscription(
            Bool, ARM_HARDWARE_ARMED_TOPIC, self.__on_armed_received, 10)
        self.create_subscription(
            Bool, ARM_TORQUE_STATE_TOPIC,
            self.__on_torque_enabled_received, 10)
        self.create_subscription(
            UInt8MultiArray, ARM_DRIVE_FAULT_TOPIC,
            self.__on_drive_fault_received, 10)
        self.create_subscription(
            ArmJointsRequest, ARM_JOINTS_POSE_TOPIC,
            self.__on_pose_received, 10)
        self.create_subscription(
            UInt32, ARM_ERROR_TOPIC, self.__on_error_received, 10)
        self.create_subscription(
            String, ARM_ERROR_REASON_TOPIC,
            self.__on_error_reason_received, 10)
        self.create_subscription(
            UInt8,
            ARM_CONTROL_SOURCE_TOPIC,
            self.__on_control_source_received,
            10,
        )
        self.create_subscription(
            UInt8, ARM_LIMIT_MODE_TOPIC, self.__on_limit_mode_received, 10)
        self.create_subscription(
            UInt8MultiArray,
            ARM_LOCKED_JOINTS_TOPIC,
            self.__on_locked_received,
            10,
        )
        self.create_subscription(
            Bool, ARM_PLANAR_TOPIC, self.__on_planar_received, 10)
        self.create_subscription(
            Bool, ARM_FLIPPED_TOPIC, self.__on_flipped_received, 10)
        self.create_subscription(
            Bool, ARM_ZENITH_TOPIC, self.__on_zenith_received, 10)
        self.create_subscription(
            Int8, ACTION_ACTIVE_TOPIC, self.__on_active_received, 10)

        self.create_timer(SNIFFER_PERIOD_SEC, self.__print_report)
        if self.__log is not None:
            self.create_timer(DT, self.__log_joints)

    # ------------------------------------------------------------------
    # Subscription callbacks
    # ------------------------------------------------------------------

    def __make_angle_callback(self, store, index, times):
        """Build a callback that stores one joint angle [rad] and its age."""
        def callback(msg: Float32):
            """Store one measured or commanded joint angle."""
            store[index] = float(msg.data)
            times[index] = time.monotonic()
        return callback

    def __make_value_callback(self, store, key):
        """Build a callback that stores one named scalar value."""
        def callback(msg: Float32):
            """Store one torque or motor-current sample."""
            store[key] = float(msg.data)
        return callback

    def __on_enabled_received(self, msg: Bool):
        """Track the global master's arm enable level."""
        self.__arm_enabled = bool(msg.data)

    def __on_estop_received(self, msg: Bool):
        """Track the E-stop level."""
        self.__estop = bool(msg.data)

    def __on_ready_received(self, msg: Bool):
        """Track the master's arm-wide readiness level."""
        self.__ready = bool(msg.data)

    def __on_armed_received(self, msg: Bool):
        """Track whether the hardware completed its IP enable sequence."""
        self.__armed = bool(msg.data)

    def __on_torque_enabled_received(self, msg: Bool):
        """Track the hardware-applied OpenCAN torque level."""
        self.__torque_enabled = bool(msg.data)

    def __on_drive_fault_received(self, msg: UInt8MultiArray):
        """Track the faulted / not-operation-enabled joint indices."""
        self.__drive_faults = [int(index) for index in msg.data]

    def __on_pose_received(self, msg: ArmJointsRequest):
        """Track the authorized pose source and its freshness."""
        self.__pose_at = time.monotonic()
        self.__pose_source = str(msg.pose.source)

    def __on_error_received(self, msg: UInt32):
        """Track the last refused-command event sequence."""
        self.__error_reason_at = time.monotonic()

    def __on_error_reason_received(self, msg: String):
        """Track the last refused-command reason text."""
        self.__error_reason = str(msg.data)
        self.__error_reason_at = time.monotonic()

    def __on_control_source_received(self, msg: UInt8):
        """Track the current arm control source."""
        try:
            self.__control_source = ArmControlSource(int(msg.data))
        except ValueError:
            self.__control_source = None

    def __on_limit_mode_received(self, msg: UInt8):
        """Track the active limit mode."""
        try:
            self.__limit_mode = ArmLimitMode(int(msg.data))
        except ValueError:
            self.__limit_mode = None

    def __on_locked_received(self, msg: UInt8MultiArray):
        """Track the list of locked joint indices."""
        self.__locked_joints = [int(index) for index in msg.data]

    def __on_planar_received(self, msg: Bool):
        """Track the planar modifier state."""
        self.__planar = bool(msg.data)

    def __on_flipped_received(self, msg: Bool):
        """Track the authoritative flipped side."""
        self.__flipped = bool(msg.data)

    def __on_zenith_received(self, msg: Bool):
        """Track the observed zenith-region flag."""
        self.__zenith = bool(msg.data)

    def __on_active_received(self, msg: Int8):
        """Track the action driver's active action value."""
        self.__active = int(msg.data)

    # ------------------------------------------------------------------
    # Joint log
    # ------------------------------------------------------------------

    def __log_joints(self):
        """Write one CSV line of measured and commanded joint data."""
        if self.__log is None:
            return

        def angle(value):
            if value is None or math.isnan(value):
                return ""
            return f"{math.degrees(value):.4f}"

        def number(value):
            if value is None or math.isnan(value):
                return ""
            return f"{value:.4f}"

        locked = "|".join(
            str(index) for index in (self.__locked_joints or []))
        fields = [
            f"{time.monotonic() - self.__log_started:.3f}",
            f"{time.time():.3f}",
            "" if self.__ready is None else str(int(self.__ready)),
            "" if self.__limit_mode is None else str(int(self.__limit_mode)),
            locked,
            "" if self.__active is None else str(int(self.__active)),
        ]
        fields += [angle(value) for value in self.__current]
        fields += [angle(value) for value in self.__target]
        fields += [number(self.__torque[name])
                   for name in PRIMARY_JOINT_NAMES]
        fields += [number(self.__motor_current[name])
                   for name in PRIMARY_JOINT_NAMES]
        self.__log.write(",".join(fields) + "\n")

    # ------------------------------------------------------------------
    # Reporting
    # ------------------------------------------------------------------

    def __print_report(self):
        """Print one column-aligned snapshot of the arm debug state."""
        left_rows = [
            ("enabled", self.__format_bool(self.__arm_enabled)),
            ("e-stop", self.__format_bool(self.__estop)),
            ("ready", self.__format_bool(self.__ready)),
            ("control", self.__format_control_source()),
            ("armed", self.__format_bool(self.__armed)),
            ("torque", self.__format_bool(self.__torque_enabled)),
            ("pose", self.__format_pose()),
            ("targets", self.__format_targets()),
        ]
        right_rows = [
            ("limit", self.__format_limit_mode()),
            ("locked", format_locked_joints(
                self.__locked_joints, ARM_JOINT_NAMES)),
            ("planar", self.__format_bool(self.__planar)),
            ("flipped", self.__format_bool(self.__flipped)),
            ("zenith", self.__format_bool(self.__zenith)),
            ("action", self.__format_action()),
            ("faults", format_locked_joints(
                self.__drive_faults, ARM_JOINT_NAMES)),
            ("error", self.__format_error()),
        ]

        left_cells = [
            f"{label:<8}: {value}" for label, value in left_rows]
        left_width = max(len(cell) for cell in left_cells) + 2

        lines = []
        for index, (left_cell, (right_label, right_value)) in enumerate(
                zip(left_cells, right_rows)):
            prefix = "ARM   " if index == 0 else "      "
            lines.append(
                f"{prefix}{left_cell:<{left_width}}"
                f"{right_label:<8}: {right_value}")

        lines.append(
            f"      {'joint':<12} {'cur(deg)':>8} "
            f"{'tgt(deg)':>8} {'dlt(deg)':>8} {'age(s)':>7}")

        stale_seen = False
        for index, joint in enumerate(ARM_JOINTS):
            current = self.__current[index]
            target = self.__target[index]
            current_at = self.__current_at[index]
            age = (
                None if current_at is None
                else time.monotonic() - current_at
            )
            if age is not None and age > FEEDBACK_TIMEOUT_SEC:
                stale_seen = True
            delta = (
                target - current
                if current is not None and target is not None
                else None
            )
            lines.append(
                f"      {joint:<12} {format_angle(current):>8} "
                f"{format_angle(target):>8} {format_angle(delta):>8} "
                f"{format_joint_age(age):>7}"
            )

        if stale_seen:
            lines.append(
                f"      * measured angle older than "
                f"{FEEDBACK_TIMEOUT_SEC:.2f} s")

        self.get_logger().info("\n".join(lines))

    def __format_bool(self, value):
        """Format a tri-state Bool as text."""
        if value is None:
            return "waiting"
        return "True" if value else "False"

    def __format_control_source(self):
        """Format the current control source name."""
        if self.__control_source is None:
            return "waiting"
        return self.__control_source.name

    def __format_limit_mode(self):
        """Format the active limit mode name."""
        if self.__limit_mode is None:
            return "waiting"
        return self.__limit_mode.name

    def __format_action(self):
        """Format the action driver's active substate."""
        if self.__active is None:
            return "waiting"
        return ACTION_NAMES.get(self.__active, f"unknown({self.__active})")

    def __format_pose(self):
        """Format the authorized-pose age and producer source."""
        if self.__pose_at is None:
            return "waiting"
        age = time.monotonic() - self.__pose_at
        return f"{format_age(age)} {self.__pose_source or '?'}"

    def __format_targets(self):
        """Format the age of the most recent joint-target sample."""
        latest = max(
            (stamp for stamp in self.__target_at if stamp is not None),
            default=None)
        if latest is None:
            return "waiting"
        return format_age(time.monotonic() - latest)

    def __format_error(self):
        """Format the last refused-command reason and its age."""
        reason = self.__error_reason.strip()
        if not reason:
            return "none"
        if len(reason) > 48:
            reason = reason[:45] + "..."
        if self.__error_reason_at is None:
            return reason
        age = time.monotonic() - self.__error_reason_at
        return f"{reason} ({age:.0f}s)"

    def destroy_node(self):
        """Close the optional joint log before shutting the node down."""
        if self.__log is not None:
            try:
                self.__log.flush()
                self.__log.close()
            except Exception:
                pass
            self.__log = None
        return super().destroy_node()

    def run(self):
        """Spin the node until it is shut down."""
        self.get_logger().info("Arm sniffer started")
        rclpy.spin(self)
        self.get_logger().info("Arm sniffer stopped")


def main():
    """Run the arm sniffer node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = ArmSnifferNode()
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
