"""Read-only SDO sweep of each OpenCAN drive's CiA 402 and PDO setup.

Run it next to ``can_comms`` (``pdo_sweep_launch.xml`` does both). Every
request is an SDO upload; the node never writes a target, controlword, or
configuration, so it cannot move the arm or change the drives.

The sweep reports identity, scaling (encoder resolution, gear ratio, feed
constant), supported modes, Profile Position/IP objects, state, and the PDO
communication/mapping configuration. PDO mapping entries are decoded into
object names, which makes the default RPDO/TPDO layout readable.
"""

import json
import time
from collections import namedtuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from custom_interfaces.msg import Can

from constants.CAN_constants import (
    Subsystems_Names,
    TEENSY_CAN_MESSAGES,
)
from constants.can_encoding import TeensyCommunication
from constants.status_codes import describe_statusword
from helpers.arm_constants import (
    ArmJoint,
    ARM_ENABLED_TOPIC,
    JOINT_MESSAGE_IDS,
)

from .open_can_handler import OPEN_CAN, OpenCanHandler

# One request per step keeps the SDO server from being flooded and gives each
# response time to arrive before the timeout is declared.
SDO_STEP_SEC = 0.03
SDO_TIMEOUT_SEC = 0.25

# CiA 402 object names used when decoding a PDO mapping entry.
PDO_OBJECT_NAMES = {
    0x6040: "controlword",
    0x6041: "statusword",
    0x6060: "mode",
    0x6061: "mode display",
    0x6064: "position actual",
    0x606C: "velocity actual",
    0x6077: "torque actual",
    0x6078: "current actual",
    0x607A: "target position",
    0x60C1: "interpolated position",
    0x60FF: "target velocity",
    0x6081: "profile velocity",
}

MODE_NAMES = {
    0: "no mode",
    1: "profile position",
    2: "velocity",
    3: "profile velocity",
    4: "torque",
    6: "homing",
    7: "interpolated position",
    8: "cyclic sync position",
}

# Default COB-IDs follow the CANopen node ID.  The OpenCAN SDO IDs already
# use nodes 1/2/3 (0x601/2/3 and 0x581/2/3), so these are the expected
# defaults until a drive reports otherwise.
MAPPING_PREFIXES = {
    0x1600: "RPDO1",
    0x1601: "RPDO2",
    0x1602: "RPDO3",
    0x1A00: "TPDO1",
    0x1A01: "TPDO2",
    0x1A02: "TPDO3",
}

_Request = namedtuple(
    "_Request", "section joint index subindex label signed")


def expected_cob_ids(joint: ArmJoint) -> dict:
    """Return the default COB-IDs for one OpenCAN node."""
    node_id = int(joint) + 1
    return {
        "node": node_id,
        "rpdo1": 0x200 + node_id,
        "tpdo1": 0x180 + node_id,
        "emcy": 0x080 + node_id,
        "heartbeat": 0x700 + node_id,
    }


def format_mapping_entry(value: int) -> str:
    """Decode a 32-bit PDO mapping entry into ``index:sub name (bits)``."""
    index = (int(value) >> 16) & 0xFFFF
    subindex = (int(value) >> 8) & 0xFF
    bits = int(value) & 0xFF
    name = PDO_OBJECT_NAMES.get(index, "unknown object")
    return f"0x{index:04X}:{subindex:02X} {name} ({bits} bit)"


def sweep_plan(joint: ArmJoint) -> list:
    """Return the ordered SDO reads for one OpenCAN joint."""
    def request(section, index, subindex, label, signed=False):
        return _Request(section, joint, index, subindex, label, signed)

    return [
        request("identity", 0x1000, 0, "device type"),
        request("identity", 0x1018, 1, "vendor id"),
        request("identity", 0x1018, 2, "product code"),
        request("identity", 0x1018, 3, "revision"),
        request("identity", 0x1018, 4, "serial"),
        request("modes", 0x6060, 0, "mode", True),
        request("modes", 0x6061, 0, "mode display", True),
        request("modes", 0x6502, 0, "supported modes"),
        request("scaling", 0x608F, 1, "position encoder increments"),
        request("scaling", 0x608F, 2, "position encoder revolutions"),
        request("scaling", 0x6090, 1, "velocity encoder increments"),
        request("scaling", 0x6090, 2, "velocity encoder revolutions"),
        request("scaling", 0x6091, 1, "gear ratio motor"),
        request("scaling", 0x6091, 2, "gear ratio shaft"),
        request("scaling", 0x6092, 1, "feed constant feed"),
        request("scaling", 0x6092, 2, "feed constant shaft"),
        request("profile", 0x6081, 0, "profile velocity"),
        request("profile", 0x6083, 0, "profile acceleration"),
        request("profile", 0x6084, 0, "profile deceleration"),
        request("profile", 0x6086, 0, "motion profile type", True),
        request("profile", 0x60C5, 0, "max acceleration"),
        request("profile", 0x60C6, 0, "max deceleration"),
        request("ip", 0x60C1, 1, "interpolated data record", True),
        request("ip", 0x60C2, 1, "interpolation time value"),
        request("ip", 0x60C2, 2, "interpolation time exponent", True),
        request("state", 0x6041, 0, "statusword"),
        request("state", 0x603F, 0, "error code"),
        request("state", 0x6064, 0, "position actual", True),
        request("pdo", 0x1400, 1, "RPDO1 cob-id"),
        request("pdo", 0x1400, 2, "RPDO1 transmission type"),
        request("pdo", 0x1401, 1, "RPDO2 cob-id"),
        request("pdo", 0x1401, 2, "RPDO2 transmission type"),
        request("pdo", 0x1402, 1, "RPDO3 cob-id"),
        request("pdo", 0x1402, 2, "RPDO3 transmission type"),
        request("pdo", 0x1800, 1, "TPDO1 cob-id"),
        request("pdo", 0x1800, 2, "TPDO1 transmission type"),
        request("pdo", 0x1801, 1, "TPDO2 cob-id"),
        request("pdo", 0x1801, 2, "TPDO2 transmission type"),
        request("pdo", 0x1802, 1, "TPDO3 cob-id"),
        request("pdo", 0x1802, 2, "TPDO3 transmission type"),
        request("sync", 0x1005, 0, "SYNC cob-id"),
        request("sync", 0x1006, 0, "communication cycle"),
        request("sync", 0x1007, 0, "synchronous window"),
        request("sync", 0x1017, 0, "heartbeat producer ms"),
        request("sync", 0x1014, 0, "EMCY cob-id"),
        request("map", 0x1600, 0, "RPDO1 entries"),
        request("map", 0x1601, 0, "RPDO2 entries"),
        request("map", 0x1602, 0, "RPDO3 entries"),
        request("map", 0x1A00, 0, "TPDO1 entries"),
        request("map", 0x1A01, 0, "TPDO2 entries"),
        request("map", 0x1A02, 0, "TPDO3 entries"),
    ]


def _format_value(section, label, value, note):
    """Format one report row."""
    if note is not None:
        return note
    if value is None:
        return "no value"
    if section == "map" and "entry" in label:
        return format_mapping_entry(value)
    if label == "supported modes":
        return (
            f"0x{value:04X} "
            f"({OPEN_CAN.describe_supported_modes(value)})")
    if label == "statusword":
        return f"0x{value:04X} ({describe_statusword(value)})"
    if label == "error code":
        return f"0x{value:04X}"
    if label == "mode display" or label == "mode":
        return f"{value} ({MODE_NAMES.get(value, 'unknown')})"
    if "cob-id" in label:
        return f"0x{value:03X}"
    return str(value)


class PdoSweepNode(Node):
    """Run a read-only SDO sweep of the OpenCAN drives' PDO setup."""

    def __init__(self):
        """Create the CAN topics, sweep timer, and trigger service."""
        super().__init__("pdo_sweep")
        self.declare_parameter("auto_sweep", True)
        self.declare_parameter("startup_delay_sec", 2.0)
        self.declare_parameter("allow_while_enabled", False)
        self.declare_parameter("output_path", "")

        self.__arm_enabled = False
        self.__results = {}
        self.__queue = []
        self.__pending = None
        self.__active = False
        self.__auto_timer = None

        self.__handler = OpenCanHandler(self)
        self.__can_publishers = {}
        for message_id, message in TEENSY_CAN_MESSAGES.items():
            if (message.subsystem == Subsystems_Names.ARM
                    and not message.isforJetson):
                self.__can_publishers[message_id] = self.create_publisher(
                    msg_type=Can,
                    topic=message.topic_name,
                    qos_profile=10,
                )
            if (message.subsystem == Subsystems_Names.ARM
                    and message.isforJetson):
                self.create_subscription(
                    msg_type=Can,
                    topic=message.topic_name,
                    callback=self.__on_can_received,
                    qos_profile=10,
                )

        self.create_subscription(
            msg_type=Bool,
            topic=ARM_ENABLED_TOPIC,
            callback=self.__on_enabled_received,
            qos_profile=10,
        )
        self.create_service(Trigger, "~/sweep", self.__on_sweep)
        self.create_timer(SDO_STEP_SEC, self.__step)

        delay = max(0.1, float(
            self.get_parameter("startup_delay_sec").value))
        self.__auto_timer = self.create_timer(delay, self.__auto_start)
        self.get_logger().info(
            "PDO sweep ready; call ~/sweep or wait for the automatic sweep")

    # ------------------------------------------------------------------
    # CAN plumbing used by OpenCanHandler
    # ------------------------------------------------------------------

    def publish_can(self, can_message) -> bool:
        """Encode and publish one arm CAN frame."""
        packet = TeensyCommunication.encode_can_message(can_message)
        if packet is None:
            return False
        publisher = self.__can_publishers.get(can_message.id)
        if publisher is None:
            return False
        publisher.publish(packet)
        return True

    def decode_can_packet(self, msg: Can):
        """Decode an incoming CAN frame, or return None."""
        try:
            return TeensyCommunication.decode_can_packet(msg)
        except Exception:
            return None

    def __on_enabled_received(self, msg: Bool):
        """Track whether the arm is enabled before starting a sweep."""
        self.__arm_enabled = bool(msg.data)

    # ------------------------------------------------------------------
    # Sweep control
    # ------------------------------------------------------------------

    def __auto_start(self):
        """Fire the automatic sweep once, then stop the delay timer."""
        if self.__auto_timer is not None:
            self.destroy_timer(self.__auto_timer)
            self.__auto_timer = None
        if bool(self.get_parameter("auto_sweep").value):
            started, message = self.__start_sweep()
            if not started:
                self.get_logger().warning(f"Auto sweep skipped: {message}")

    def __on_sweep(self, request, response):
        """Start a sweep on a service call."""
        started, message = self.__start_sweep()
        response.success = started
        response.message = message
        return response

    def __start_sweep(self):
        """Reset the result table and queue one sweep per joint."""
        if self.__active:
            return False, "a sweep is already running"
        if (self.__arm_enabled
                and not bool(self.get_parameter(
                    "allow_while_enabled").value)):
            return False, (
                "arm is enabled; disable it or set "
                "allow_while_enabled:=true")
        self.__results = {joint: [] for joint in JOINT_MESSAGE_IDS}
        self.__queue = []
        for joint in JOINT_MESSAGE_IDS:
            self.__queue.extend(sweep_plan(joint))
        self.__pending = None
        self.__active = True
        self.get_logger().info(
            f"Starting read-only SDO sweep of {len(self.__queue)} objects")
        return True, "sweep started"

    def __step(self):
        """Send the next request or time out the pending one."""
        if not self.__active:
            return
        now = time.monotonic()
        if self.__pending is not None:
            current, sent_at = self.__pending
            if now - sent_at < SDO_TIMEOUT_SEC:
                return
            self.__record(current, None, "timeout")
            self.__pending = None
        if not self.__queue:
            self.__finish()
            return
        current = self.__queue.pop(0)
        if not self.__handler.request_object(
                current.joint, current.index, current.subindex):
            self.__record(current, None, "send failed")
            return
        self.__pending = (current, now)

    def __on_can_received(self, msg: Can):
        """Decode the response to the pending request."""
        if self.__pending is None:
            return
        current, _sent_at = self.__pending
        resolved = self.__handler.resolve_message(msg.id)
        if resolved is None or resolved[0] != current.joint:
            return
        can_message = self.decode_can_packet(msg)
        if can_message is None:
            return
        try:
            index = (
                can_message.signals["OPCODE_LSB"].value
                | (can_message.signals["OPCODE_MSB"].value << 8))
            subindex = can_message.signals["EMPTY"].value
            message_type = can_message.signals["MESSAGE_TYPE"].value
        except KeyError:
            return
        if index != current.index or subindex != current.subindex:
            return
        if message_type == OPEN_CAN.MESSAGE_TYPE.ABORT:
            code = sum(
                can_message.signals[f"DATA{byte + 1}"].value
                << (8 * byte) for byte in range(4))
            self.__record(current, None, f"SDO abort 0x{code:08X}")
        else:
            value = self.__handler.decode_raw(
                can_message, current.index,
                signed=current.signed, subindex=current.subindex)
            self.__record(
                current, value, None if value is not None else "decode")
        self.__pending = None

    def __record(self, request, value, note):
        """Store one row and queue mapping entries when a count is read."""
        self.__results[request.joint].append(
            (request.section, request.label, value, note))
        if (request.section == "map"
                and request.index in MAPPING_PREFIXES
                and request.subindex == 0
                and isinstance(value, int)):
            prefix = MAPPING_PREFIXES[request.index]
            entries = value & 0xFF
            for number in range(1, min(entries, 8) + 1):
                self.__queue.append(_Request(
                    "map", request.joint, request.index, number,
                    f"{prefix} entry {number}", False))

    # ------------------------------------------------------------------
    # Report
    # ------------------------------------------------------------------

    def __finish(self):
        """Print the collected report and optionally write it as JSON."""
        self.__active = False
        lines = []
        for joint in JOINT_MESSAGE_IDS:
            lines.extend(self.__format_joint(joint))
        self.get_logger().info("\n" + "\n".join(lines))
        path = str(self.get_parameter("output_path").value).strip()
        if path:
            self.__write_json(path)

    def __format_joint(self, joint):
        """Format every row collected for one joint."""
        rows = self.__results.get(joint, [])
        ids = expected_cob_ids(joint)
        lines = [
            f"=== {joint.name} (node {ids['node']}) === "
            f"expected RPDO1=0x{ids['rpdo1']:03X} "
            f"TPDO1=0x{ids['tpdo1']:03X} "
            f"EMCY=0x{ids['emcy']:03X} "
            f"HB=0x{ids['heartbeat']:03X}"]
        if not rows:
            lines.append(
                "  no responses (is can_comms running and the drive "
                "powered?)")
            return lines
        section = None
        for row_section, label, value, note in rows:
            if row_section != section:
                section = row_section
                lines.append(f"  [{section}]")
            formatted = _format_value(row_section, label, value, note)
            lines.append(f"    {label:<32} {formatted}")
        return lines

    def __write_json(self, path):
        """Write the report to *path* as JSON."""
        data = {}
        for joint, rows in self.__results.items():
            data[joint.name] = [
                {
                    "section": section,
                    "label": label,
                    "value": value,
                    "note": note,
                }
                for section, label, value, note in rows
            ]
        try:
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(data, handle, indent=2, default=str)
            self.get_logger().info(f"PDO sweep written to {path}")
        except OSError as error:
            self.get_logger().error(
                f"Could not write PDO sweep to {path}: {error}")

    def run(self):
        """Spin the node until it is shut down."""
        self.get_logger().info("PDO sweep node started")
        rclpy.spin(self)
        self.get_logger().info("PDO sweep node stopped")


def main():
    """Create and run the PDO sweep node."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = None
    try:
        node = PdoSweepNode()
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
