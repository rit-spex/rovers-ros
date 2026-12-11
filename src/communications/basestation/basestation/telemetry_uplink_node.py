#!/usr/bin/env python3

from __future__ import annotations

import sys
import os
import time
import math
from pathlib import Path
from typing import Callable, Dict

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from custom_interfaces.msg import Pose
from std_msgs.msg import (
    Bool,
    Float32,
    Int8,
    String,
    UInt8,
    UInt16,
    UInt32,
    UInt8MultiArray,
)


def _ensure_local_package_path() -> None:
    package_dir = Path(__file__).resolve().parent
    package_dir_str = str(package_dir)
    if package_dir_str not in sys.path:
        sys.path.insert(0, package_dir_str)


_ensure_local_package_path()

from command_codes import CONSTANTS  # noqa: E402
from encoding import MessageEncoder  # noqa: E402

# Unchanged telemetry is re-sent at this period so the basestation sees the
# link as live (its freshness timeout is 2.5 s).
TELEMETRY_REFRESH_SEC = 1.0

# Pose carries metres; the compact protocol uses centi-inches.
METERS_PER_INCH = 0.0254

# Action driver state values mirrored into the arm flags bitmask.
ACTION_HOMING = 1
ACTION_FLIPPING = 2
ACTION_ZENITH = 3
ACTION_RESTING = 4

# Control-source values that get their own display flag.
CONTROL_TYPING = 3
CONTROL_COBOT = 5
CONTROL_CALIBRATION = 6

# Order matches the protocol's arm_encoders fields.
ARM_JOINT_FEEDBACK = (
    ("/ARM/JOINT/CURRENT_BASE", "arm_base_position"),
    ("/ARM/JOINT/CURRENT_SHOULDER", "shoulder_position"),
    ("/ARM/JOINT/CURRENT_ELBOW", "elbow_position"),
    ("/ARM/JOINT/CURRENT_WRIST_BEND", "wrist_bend_position"),
    ("/ARM/JOINT/CURRENT_WRIST_TWIST", "wrist_twist_position"),
    ("/ARM/JOINT/CURRENT_GRIPPER", "gripper_position"),
)


class TelemetryUplink(Node):
    """Collect rover telemetry and publish encoded packets for the XBee link.

    Packets go out on ``/XBEE/MESSAGES/TX``.  ``xbee_node`` (real rover) and
    ``xbee_udp_node`` (simulation) own the actual radio/socket transport, so
    the telemetry path stays the same in both deployments.
    """

    def __init__(self):
        super().__init__("telemetry_uplink")

        # Default to enabled — the basestation-ROS link exists specifically to
        # verify end-to-end communication, so tracing should be on unless
        # explicitly disabled.
        self._protocol_trace = (
            os.environ.get("ROVER_PROTOCOL_TRACE", "0").strip().lower()
            not in {"0", "false", "no", "off"}
        )

        self._encoder = MessageEncoder()
        self.__publisher = self.create_publisher(
            UInt8MultiArray, "/XBEE/MESSAGES/TX", 10)

        # Latest value snapshots for each protocol packet.  The ID field is
        # kept beside the snapshot so a subscription can send that packet
        # immediately when one of its values changes.
        self._life_detection = {
            "ID": CONSTANTS.COMPACT_MESSAGES.LIFE_DETECTION_ID,
            "color_sensor": 0,
            "limit_switch_1": False,
            "limit_switch_2": False,
            "auger_depth": 0,
            "pump_output_level": 0,
            "slide_position": 0,
            "selected_tube": 0,
            "spec_slide_position": 0,
            "spec_color_sensor": 0,
        }
        self._drive_imu = {
            "ID": CONSTANTS.COMPACT_MESSAGES.DRIVE_IMU_ID,
            "drive_speed_left": 0.0,
            "drive_speed_right": 0.0,
            "yaw": 0,
            "pitch": 0,
            "roll": 0,
        }
        self._rover_estop = {
            "ID": CONSTANTS.COMPACT_MESSAGES.ROVER_ESTOP_ID,
            "rover_estop": False,
        }
        self._subsystem_enabled = {
            "ID": CONSTANTS.COMPACT_MESSAGES.SUBSYSTEM_ENABLED_ID,
            "arm_enabled": False,
            "auto_enabled": False,
            "life_enabled": False,
        }
        self._control_mode = {
            "ID": CONSTANTS.COMPACT_MESSAGES.CONTROL_MODE_ID,
            "control_mode": 0,
        }
        self._arm_encoders = {
            "ID": CONSTANTS.COMPACT_MESSAGES.ARM_ENCODERS_ID,
            "arm_base_position": 0,
            "shoulder_position": 0,
            "elbow_position": 0,
            "wrist_bend_position": 0,
            "wrist_twist_position": 0,
            "gripper_position": 0,
            "arm_solenoid_toggle": False,
            "arm_operation_mode": 0,
            "locked_joints": 0,
            "homing_joints": 0,
            "arm_flags": 0,
        }
        self._arm_status = {
            "ID": CONSTANTS.COMPACT_MESSAGES.ARM_STATUS_ID,
            "arm_error_code": 0,
            "arm_error_arg": 0,
            "arm_error_seq": 0,
            "arm_operation_mode": 0,
            "locked_joints": 0,
            "homing_joints": 0,
            "arm_flags": 0,
            "arm_error_message": "",
        }
        # Do not send arm_encoders until every main joint has reported.
        # Otherwise the basestation draws a zero pose before real feedback.
        self._arm_angles_seen = {
            key: False for key in (
                "arm_base_position",
                "shoulder_position",
                "elbow_position",
                "wrist_bend_position",
                "wrist_twist_position",
            )
        }
        # Measured end-effector pose (centi-units on the wire).  Nothing is
        # sent until the arm controller has produced a real pose.
        self._arm_pose = {
            "ID": CONSTANTS.COMPACT_MESSAGES.ARM_POSE_ID,
            "pose_x": 0,
            "pose_y": 0,
            "pose_z": 0,
            "pose_roll": 0,
            "pose_pitch": 0,
            "pose_yaw": 0,
        }
        self._arm_pose_seen = False

        # Mirrored arm state used to build the flags bitmask.
        self._arm_action = 0
        self._arm_limit_mode = 0
        self._arm_locked = 0
        self._arm_planar = False
        self._arm_zenith = False
        self._arm_control_source = 0

        # message id -> (last encoded payload, monotonic time it was sent)
        self._last_sent = {}

        self._register_subscriptions()
        self.create_timer(0.1, self._publish_uplink_packets)

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def _register_subscriptions(self) -> None:

        # Generic subscriptions
        self._sub_bool("/ESTOP", self._rover_estop, "rover_estop")
        self._sub_bool(
            "/ROVER/TELEMETRY/SUBSYSTEM/AUTO_ENABLED",
            self._subsystem_enabled, "auto_enabled")
        self._sub_bool(
            "/ROVER/TELEMETRY/SUBSYSTEM/LIFE_ENABLED",
            self._subsystem_enabled, "life_enabled")
        self._sub_u8(
            "/ROVER/TELEMETRY/CONTROL_MODE",
            self._control_mode, "control_mode")
        self._sub_bool(
            "/ARM/STATE/ENABLED",
            self._subsystem_enabled, "arm_enabled")

        # Arm subscriptions
        for topic, key in ARM_JOINT_FEEDBACK:
            self._sub_angle(topic, self._arm_encoders, key)
        self._sub_bool(
            "/ARM/HARDWARE/FIRE_SOLENOID",
            self._arm_encoders, "arm_solenoid_toggle")
        self.create_subscription(
            Int8, "/ARM/ACTION/ACTIVE", self._on_arm_action, 10)
        self.create_subscription(
            UInt8, "/ARM/STATE/LIMIT_MODE",
            self._on_arm_limit_mode, 10)
        self.create_subscription(
            UInt8MultiArray, "/ARM/STATE/LOCKED_JOINTS",
            self._on_arm_locked, 10)
        self.create_subscription(
            Bool, "/ARM/STATE/PLANAR", self._on_arm_planar, 10)
        self.create_subscription(
            Bool, "/ARM/STATE/ZENITH", self._on_arm_zenith, 10)
        self.create_subscription(
            UInt8, "/ARM/STATE/CONTROL_SOURCE",
            self._on_arm_control_source, 10)
        # These are present in the full arm stack.  When they are absent the
        # corresponding telemetry fields keep their zero defaults.
        self.create_subscription(
            UInt32,
            "/ARM/STATE/ERROR",
            self._error_setter(self._arm_status),
            10,
        )
        self.create_subscription(
            String,
            "/ARM/STATE/ERROR_REASON",
            self._setter(self._arm_status, "arm_error_message"),
            10,
        )
        self.create_subscription(
            Pose,
            "/ARM/STATE/POSE",
            self._pose_setter(self._arm_pose),
            10,
        )
        self._sub_u8(
            "/ARM/STATE/HOMING_JOINTS",
            self._arm_encoders, "homing_joints")

        # Chassis subscriptions
        self._sub_f32(
            "/ROVER/TELEMETRY/DRIVE/SPEED_LEFT",
            self._drive_imu, "drive_speed_left")
        self._sub_f32(
            "/ROVER/TELEMETRY/DRIVE/SPEED_RIGHT",
            self._drive_imu, "drive_speed_right")
        self._sub_u16("/ROVER/TELEMETRY/IMU/YAW", self._drive_imu, "yaw")
        self._sub_u16("/ROVER/TELEMETRY/IMU/PITCH", self._drive_imu, "pitch")
        self._sub_u16("/ROVER/TELEMETRY/IMU/ROLL", self._drive_imu, "roll")

        # Life detection subscriptions
        self._sub_bool(
            "/LIFE/LIMIT_SWITCH_1", self._life_detection, "limit_switch_1")
        self._sub_bool(
            "/LIFE/LIMIT_SWITCH_2", self._life_detection, "limit_switch_2")
        self._sub_u8(
            "/LIFE/COLOR_SENSOR", self._life_detection, "color_sensor")
        self._sub_u8(
            "/LIFE/AUGER_DEPTH", self._life_detection, "auger_depth")
        self._sub_u8(
            "/LIFE/PUMP_OUTPUT_LEVEL",
            self._life_detection, "pump_output_level")
        self._sub_u8(
            "/LIFE/SLIDE_POSITION", self._life_detection, "slide_position")
        self._sub_u8(
            "/LIFE/SELECTED_TUBE", self._life_detection, "selected_tube")
        self._sub_u8(
            "/LIFE/SPEC_SLIDE_POSITION",
            self._life_detection, "spec_slide_position")
        self._sub_u8(
            "/LIFE/SPEC_COLOR_SENSOR",
            self._life_detection, "spec_color_sensor")

    def _sub_u8(self, topic: str, target: Dict, key: str) -> None:
        self.create_subscription(UInt8, topic, self._setter(target, key), 10)

    def _sub_u16(self, topic: str, target: Dict, key: str) -> None:
        self.create_subscription(UInt16, topic, self._setter(target, key), 10)

    def _sub_f32(self, topic: str, target: Dict, key: str) -> None:
        self.create_subscription(Float32, topic, self._setter(target, key), 10)

    def _sub_bool(self, topic: str, target: Dict, key: str) -> None:
        self.create_subscription(Bool, topic, self._setter(target, key), 10)

    def _sub_angle(self, topic: str, target: Dict, key: str) -> None:
        self.create_subscription(
            Float32, topic, self._angle_setter(target, key), 10)

    def _setter(self, target: Dict, key: str) -> Callable:
        """Return a callback that stores one field and sends its packet."""
        def _callback(msg):
            if target[key] != msg.data:
                target[key] = msg.data
                self._send(target)

        return _callback

    def _angle_setter(self, target: Dict, key: str) -> Callable:
        """Return a callback that stores radians as protocol centi-degrees."""
        def _callback(msg):
            value = int(round(math.degrees(float(msg.data)) * 100.0))
            if key in self._arm_angles_seen:
                self._arm_angles_seen[key] = True
            if target[key] != value:
                target[key] = value
                if all(self._arm_angles_seen.values()):
                    self._send(target)

        return _callback

    def _error_setter(self, target: Dict) -> Callable:
        """Return a callback that unpacks the arm error stream."""
        def _callback(msg):
            value = int(msg.data)
            target["arm_error_code"] = (value >> 8) & 0xFF
            target["arm_error_arg"] = value & 0xFF
            target["arm_error_seq"] = (value >> 16) & 0xFF

        return _callback

    def _pose_setter(self, target: Dict) -> Callable:
        """Return a callback that converts a Pose to centi-units."""
        def _callback(msg):
            # Pose is metres/radians; the protocol wants centi-inches and
            # centi-degrees.
            target["pose_x"] = int(round(msg.x / METERS_PER_INCH * 100.0))
            target["pose_y"] = int(round(msg.y / METERS_PER_INCH * 100.0))
            target["pose_z"] = int(round(msg.z / METERS_PER_INCH * 100.0))
            target["pose_roll"] = int(round(math.degrees(msg.roll) * 100.0))
            target["pose_pitch"] = int(
                round(math.degrees(msg.pitch) * 100.0))
            target["pose_yaw"] = int(round(math.degrees(msg.yaw) * 100.0))
            self._arm_pose_seen = True

        return _callback

    def _on_arm_action(self, msg: Int8) -> None:
        """Mirror the action driver's active action."""
        self._arm_action = int(msg.data)
        self._refresh_arm_state()

    def _on_arm_limit_mode(self, msg: UInt8) -> None:
        """Mirror the master's current limit mode."""
        self._arm_limit_mode = int(msg.data)
        self._refresh_arm_state()

    def _on_arm_locked(self, msg: UInt8MultiArray) -> None:
        """Mirror the master's locked joints as the protocol bitmask."""
        # The ROS topic is a list of joint indices; the compact protocol
        # still encodes a bitmask.
        locked = 0
        for index in msg.data:
            index = int(index)
            if 0 <= index < 8:
                locked |= 1 << index
        self._arm_locked = locked
        self._refresh_arm_state()

    def _on_arm_planar(self, msg: Bool) -> None:
        """Mirror the master's planar flag."""
        self._arm_planar = bool(msg.data)
        self._refresh_arm_state()

    def _on_arm_zenith(self, msg: Bool) -> None:
        """Mirror the master's observed zenith-region flag."""
        self._arm_zenith = bool(msg.data)
        self._refresh_arm_state()

    def _on_arm_control_source(self, msg: UInt8) -> None:
        """Mirror the master's current motion owner."""
        self._arm_control_source = int(msg.data)
        self._refresh_arm_state()

    def _refresh_arm_state(self) -> None:
        """Rebuild the flags bitmask and publish both arm packets."""
        flags = 0
        if self._arm_action == ACTION_HOMING:
            flags |= 1 << 0
        if self._arm_action == ACTION_FLIPPING:
            flags |= 1 << 1
        if self._arm_limit_mode in (1, 3):
            flags |= 1 << 2
        if self._arm_planar:
            flags |= 1 << 3
        if self._arm_action == ACTION_ZENITH or self._arm_zenith:
            flags |= 1 << 7
        if self._arm_action == ACTION_RESTING:
            flags |= 1 << 8
        if self._arm_control_source == CONTROL_COBOT:
            flags |= 1 << 9
        if self._arm_control_source == CONTROL_TYPING:
            flags |= 1 << 10
        if self._arm_control_source == CONTROL_CALIBRATION:
            flags |= 1 << 11
        packets = [self._arm_status]
        if all(self._arm_angles_seen.values()):
            packets.append(self._arm_encoders)
        for packet in packets:
            packet["arm_operation_mode"] = self._arm_limit_mode
            packet["locked_joints"] = self._arm_locked
            packet["arm_flags"] = flags
            self._send(packet)

    # ------------------------------------------------------------------
    # Uplink
    # ------------------------------------------------------------------

    def _publish_uplink_packets(self) -> None:
        try:
            payloads = [
                self._life_detection,
                self._arm_status,
                self._drive_imu,
                self._rover_estop,
                self._subsystem_enabled,
                self._control_mode,
            ]
            if all(self._arm_angles_seen.values()):
                payloads.insert(1, self._arm_encoders)
            if self._arm_pose_seen:
                payloads.append(self._arm_pose)
            for payload in payloads:
                self._send(payload)
        except Exception as exc:
            if rclpy.ok():
                self.get_logger().error(
                    f"Failed to publish telemetry uplink packets: {exc}")

    def _send(self, payload: Dict) -> None:
        message_id = payload["ID"]
        encoded = self._encoder.encode_data(payload, message_id)
        # The radio is shared with the basestation's commands, so an unchanged
        # packet is only refreshed every TELEMETRY_REFRESH_SEC instead of at
        # the 10 Hz snapshot rate.  A changed value always goes out at once.
        now = time.monotonic()
        last = self._last_sent.get(message_id)
        if (last is not None and last[0] == encoded
                and now - last[1] < TELEMETRY_REFRESH_SEC):
            return
        self._last_sent[message_id] = (encoded, now)
        if self._protocol_trace:
            message_name = self._encoder.get_message_name(message_id)
            self.get_logger().info(
                "[protocol tx] id=0x%02X name=%s payload=%s bytes=%s"
                % (message_id, message_name, payload, encoded.hex(" "))
            )
        self.__publisher.publish(UInt8MultiArray(data=list(encoded)))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = TelemetryUplink()
        node.get_logger().info(
            f"protocol trace "
            f"{'enabled' if node._protocol_trace else 'disabled'}"
        )
        rclpy.spin(node)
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
