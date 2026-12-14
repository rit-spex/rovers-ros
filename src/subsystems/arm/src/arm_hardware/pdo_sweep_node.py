"""Read-only SDO sweep of each OpenCAN drive's CiA 402 and PDO setup.

Run it next to ``can_comms`` (``pdo_sweep_launch.xml`` does both). Every
request is an SDO upload; the node never writes a target, controlword, or
configuration, so it cannot move the arm or change the drives.

Before the sweep it reads each drive's statusword and refuses to continue if
a drive reports Operation Enabled, unless ``allow_while_enabled`` is set.
Each request is retried on timeout, segmented uploads are reported instead
of being mistaken for missing objects, and every row carries its response
time. The final report includes a timeout/abort/segmented summary.
"""

import json
import time
from collections import Counter, namedtuple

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

# The timer runs faster than the default request spacing so a parameter change
# takes effect on the next object without recreating the timer.
SDO_TICK_SEC = 0.02
DEFAULT_STEP_SEC = 0.05
DEFAULT_TIMEOUT_SEC = 0.5
DEFAULT_RETRIES = 2

# CiA 301 initiate-upload response: the object is larger than four bytes and
# would need a segmented transfer, which this read-only sweep does not do.
INITIATE_UPLOAD_RESPONSE = 0x41
OPERATION_ENABLED_BIT = 0x0004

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


def classify_note(note) -> str:
    """Bucket one sweep row for the summary line."""
    if note is None:
        return "answered"
    if note == "timeout":
        return "timeout"
    if note.startswith("SDO abort"):
        return "abort"
    if note.startswith("segmented"):
        return "segmented"
    if note == "send failed":
        return "send failed"
    return "decode failed"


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
        self.declare_parameter("step_sec", DEFAULT_STEP_SEC)
        self.declare_parameter("timeout_sec", DEFAULT_TIMEOUT_SEC)
        self.declare_parameter("retries", DEFAULT_RETRIES)
        self.declare_parameter("once", False)

        self.__arm_enabled = False
        self.__results = {}
        self.__queue = []
        self.__pending = None
        self.__active = False
        self.__phase = "idle"
        self.__preflight = {}
        self.__stats = Counter()
        self.__auto_timer = None
        self.__last_send_at = 0.0
        self.__step_sec = DEFAULT_STEP_SEC
        self.__timeout_sec = DEFAULT_TIMEOUT_SEC
        self.__retries = DEFAULT_RETRIES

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
        self.create_timer(SDO_TICK_SEC, self.__step)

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
        """Start with a preflight statusword read unless it is waived."""
        if self.__active:
            return False, "a sweep is already running"
        self.__step_sec = max(
            0.0, float(self.get_parameter("step_sec").value))
        self.__timeout_sec = max(
            0.01, float(self.get_parameter("timeout_sec").value))
        self.__retries = max(0, int(self.get_parameter("retries").value))
        self.__last_send_at = 0.0
        self.__stats = Counter()
        self.__pending = None

        if bool(self.get_parameter("allow_while_enabled").value):
            self.__begin_sweep()
            return True, "sweep started"

        self.__phase = "preflight"
        self.__active = True
        self.__preflight = {}
        self.__queue = [
            _Request("preflight", joint, 0x6041, 0, "statusword", False)
            for joint in JOINT_MESSAGE_IDS
        ]
        self.get_logger().info(
            "Checking drive state before the sweep (0x6041)")
        return True, "preflight started"

    def __begin_sweep(self):
        """Queue the main object sweep."""
        self.__phase = "sweep"
        self.__active = True
        self.__results = {joint: [] for joint in JOINT_MESSAGE_IDS}
        self.__queue = []
        for joint in JOINT_MESSAGE_IDS:
            self.__queue.extend(sweep_plan(joint))
        self.__pending = None
        self.get_logger().info(
            f"Starting read-only SDO sweep of {len(self.__queue)} objects")

    def __step(self):
        """Send the next request, retry a timeout, or finish the phase."""
        if not self.__active:
            return
        now = time.monotonic()
        if self.__pending is not None:
            current, sent_at, attempt, first_sent_at = self.__pending
            if now - sent_at < self.__timeout_sec:
                return
            if attempt <= self.__retries:
                if self.__handler.request_object(
                        current.joint, current.index, current.subindex):
                    self.__last_send_at = now
                    self.__pending = (
                        current, now, attempt + 1, first_sent_at)
                    return
                self.__record(
                    current, None, "send failed", now - first_sent_at)
            else:
                self.__record(
                    current, None, "timeout", now - first_sent_at)
            self.__pending = None
        if not self.__queue:
            self.__finish()
            return
        if now - self.__last_send_at < self.__step_sec:
            return
        current = self.__queue.pop(0)
        if not self.__handler.request_object(
                current.joint, current.index, current.subindex):
            self.__record(current, None, "send failed", 0.0)
            return
        self.__last_send_at = now
        self.__pending = (current, now, 1, now)

    def __on_can_received(self, msg: Can):
        """Decode the response to the pending request."""
        if self.__pending is None:
            return
        current, _sent_at, _attempt, first_sent_at = self.__pending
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
        elapsed = time.monotonic() - first_sent_at
        if message_type == OPEN_CAN.MESSAGE_TYPE.ABORT:
            code = sum(
                can_message.signals[f"DATA{byte + 1}"].value
                << (8 * byte) for byte in range(4))
            self.__record(current, None, f"SDO abort 0x{code:08X}", elapsed)
        elif message_type == INITIATE_UPLOAD_RESPONSE:
            self.__record(
                current, None, "segmented upload (unsupported)", elapsed)
        else:
            value = self.__handler.decode_raw(
                can_message, current.index,
                signed=current.signed, subindex=current.subindex)
            self.__record(
                current, value,
                None if value is not None else "decode failed", elapsed)
        self.__pending = None

    def __record(self, request, value, note, elapsed):
        """Store one row and queue mapping entries when a count is read."""
        if request.section == "preflight":
            self.__preflight[request.joint] = value
            return
        self.__results[request.joint].append(
            (request.section, request.label, value, note, elapsed))
        self.__stats[classify_note(note)] += 1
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
        """Evaluate the preflight, or print and optionally exit."""
        if self.__phase == "preflight":
            self.__finish_preflight()
            return
        self.__active = False
        self.__phase = "idle"
        lines = []
        for joint in JOINT_MESSAGE_IDS:
            lines.extend(self.__format_joint(joint))
        summary = ", ".join(
            f"{name}={count}"
            for name, count in sorted(self.__stats.items()))
        lines.append(f"summary: {summary or 'no replies'}")
        self.get_logger().info("\n" + "\n".join(lines))
        path = str(self.get_parameter("output_path").value).strip()
        if path:
            self.__write_json(path)
        if bool(self.get_parameter("once").value):
            self.get_logger().info("Exiting after the sweep (once:=true)")
            rclpy.shutdown()

    def __finish_preflight(self):
        """Refuse the sweep when a drive is already operation enabled."""
        self.__active = False
        self.__phase = "idle"
        enabled = [
            joint.name for joint, status in self.__preflight.items()
            if isinstance(status, int) and status & OPERATION_ENABLED_BIT]
        missing = [
            joint.name for joint, status in self.__preflight.items()
            if status is None]
        if enabled:
            self.get_logger().error(
                f"Refusing to sweep: Operation Enabled on "
                f"{', '.join(enabled)}. Disable the arm or set "
                f"allow_while_enabled:=true")
            if bool(self.get_parameter("once").value):
                self.get_logger().info("Exiting after the preflight")
                rclpy.shutdown()
            return
        if missing:
            self.get_logger().warning(
                f"No statusword from {', '.join(missing)}; continuing")
        self.__begin_sweep()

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
        for row_section, label, value, note, elapsed in rows:
            if row_section != section:
                section = row_section
                lines.append(f"  [{section}]")
            formatted = _format_value(row_section, label, value, note)
            lines.append(
                f"    {label:<32} {formatted}  "
                f"[{elapsed * 1000:5.0f} ms]")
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
                    "elapsed_ms": round(elapsed * 1000.0),
                }
                for section, label, value, note, elapsed in rows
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
