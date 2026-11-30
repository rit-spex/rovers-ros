#!/usr/bin/env python3

from __future__ import annotations

import sys
import os
import time
from pathlib import Path
from typing import Callable, Dict

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import (
    Bool,
    Float32,
    UInt8,
    UInt16,
    UInt8MultiArray,
)


def _ensure_local_package_path() -> None:
    package_dir = Path(__file__).resolve().parent
    package_dir_str = str(package_dir)
    if package_dir_str not in sys.path:
        sys.path.insert(0, package_dir_str)


_ensure_local_package_path()

from command_codes import CONSTANTS
from encoding import MessageEncoder

# Unchanged telemetry is re-sent at this period so the basestation sees the
# link as live (its freshness timeout is 2.5 s).
TELEMETRY_REFRESH_SEC = 1.0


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

        # Latest value snapshots for each protocol packet
        self._life_detection = {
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
        # message id -> (last encoded payload, monotonic time it was sent)
        self._last_sent = {}

        self._register_subscriptions()
        self.create_timer(0.1, self._publish_uplink_packets)

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def _register_subscriptions(self) -> None:

        # Generic Subscriptions
        self._sub_bool("/ESTOP", self._rover_estop, "rover_estop")
        self._sub_bool("/ROVER/TELEMETRY/SUBSYSTEM/AUTO_ENABLED", self._subsystem_enabled, "auto_enabled")
        self._sub_bool("/ROVER/TELEMETRY/SUBSYSTEM/LIFE_ENABLED", self._subsystem_enabled, "life_enabled")
        self._sub_u8("/ROVER/TELEMETRY/CONTROL_MODE", self._control_mode, "control_mode")

        # Chassis Subscriptions
        self._sub_f32("/ROVER/TELEMETRY/DRIVE/SPEED_LEFT", self._drive_imu, "drive_speed_left")
        self._sub_f32("/ROVER/TELEMETRY/DRIVE/SPEED_RIGHT", self._drive_imu, "drive_speed_right")
        self._sub_u16("/ROVER/TELEMETRY/IMU/YAW", self._drive_imu, "yaw")
        self._sub_u16("/ROVER/TELEMETRY/IMU/PITCH", self._drive_imu, "pitch")
        self._sub_u16("/ROVER/TELEMETRY/IMU/ROLL", self._drive_imu, "roll")

        # Life Detection Subscriptions
        self._sub_bool("/LIFE/LIMIT_SWITCH_1", self._life_detection, "limit_switch_1")
        self._sub_bool("/LIFE/LIMIT_SWITCH_2", self._life_detection, "limit_switch_2")
        self._sub_u8("/LIFE/COLOR_SENSOR", self._life_detection, "color_sensor")
        self._sub_u8("/LIFE/AUGER_DEPTH", self._life_detection, "auger_depth")
        self._sub_u8("/LIFE/PUMP_OUTPUT_LEVEL", self._life_detection, "pump_output_level")
        self._sub_u8("/LIFE/SLIDE_POSITION", self._life_detection, "slide_position")
        self._sub_u8("/LIFE/SELECTED_TUBE", self._life_detection, "selected_tube")
        self._sub_u8("/LIFE/SPEC_SLIDE_POSITION", self._life_detection, "spec_slide_position")
        self._sub_u8("/LIFE/SPEC_COLOR_SENSOR", self._life_detection, "spec_color_sensor")

    def _sub_u8(self, topic: str, target: Dict, key: str) -> None:
        self.create_subscription(UInt8, topic, self._setter(target, key), 10)

    # ------------------------------------------------------------------
    # Uplink
    # ------------------------------------------------------------------

    def _publish_uplink_packets(self) -> None:
        try:
            self._send(self._life_detection, CONSTANTS.COMPACT_MESSAGES.LIFE_DETECTION_ID)
            self._send(self._drive_imu, CONSTANTS.COMPACT_MESSAGES.DRIVE_IMU_ID)
            self._send(self._rover_estop, CONSTANTS.COMPACT_MESSAGES.ROVER_ESTOP_ID)
            self._send(self._subsystem_enabled, CONSTANTS.COMPACT_MESSAGES.SUBSYSTEM_ENABLED_ID)
            self._send(self._control_mode, CONSTANTS.COMPACT_MESSAGES.CONTROL_MODE_ID)
        except Exception as exc:
            if rclpy.ok():
                self.get_logger().error(f"Failed to publish telemetry uplink packets: {exc}")

    def _send(self, payload: Dict, message_id: int) -> None:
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
