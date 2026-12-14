"""
Shared CAN bus and CiA 402 status/error code definitions.

SocketCAN reports bus errors as CAN frames whose arbitration ID carries
error-class bits (``linux/can/error.h``).  For example, ``0x088`` is not a
device message ID: it is ``CAN_ERR_BUSERROR | CAN_ERR_PROT``.  The CiA 402
statusword from the OpenCAN drives uses the same bit-field style, including
the fault bit at ``0x0008``.

Keeping both tables here lets the CAN transport and the arm hardware describe
the same codes consistently instead of each module defining its own copy.
"""

from __future__ import annotations

# SocketCAN error classes.  python-can masks off CAN_ERR_FLAG, so these are
# the low bits left in an error frame's arbitration ID.
CAN_ERROR_CLASSES = (
    (0x0001, "tx timeout"),
    (0x0002, "lost arbitration"),
    (0x0004, "controller"),
    (0x0008, "protocol"),
    (0x0010, "transceiver"),
    (0x0020, "no ack"),
    (0x0040, "bus off"),
    (0x0080, "bus error"),
    (0x0100, "controller restarted"),
    (0x0200, "error counter"),
)

# Protocol-error detail, CAN_ERR_PROT -> data[2].
PROTOCOL_ERRORS = {
    0x00: "unspecified",
    0x01: "single bit error",
    0x02: "frame format error",
    0x04: "bit stuffing error",
    0x08: "unable to send dominant bit",
    0x10: "unable to send recessive bit",
    0x20: "bus overload",
    0x40: "active error announcement",
    0x80: "error on transmission",
}

# Protocol-error location, CAN_ERR_PROT -> data[3].
PROTOCOL_LOCATIONS = {
    0x00: "unspecified",
    0x03: "start of frame",
    0x02: "identifier",
    0x04: "RTR",
    0x05: "identifier extension",
    0x07: "identifier",
    0x0F: "identifier",
    0x0E: "identifier",
    0x0C: "RTR",
    0x0D: "reserved bit 1",
    0x09: "reserved bit 0",
    0x0B: "DLC",
    0x0A: "data",
    0x08: "CRC sequence",
    0x18: "CRC delimiter",
    0x19: "ACK slot",
    0x1B: "ACK delimiter",
    0x1A: "end of frame",
    0x12: "intermission",
}

# Controller-error detail, CAN_ERR_CRTL -> data[1].
CONTROLLER_STATES = {
    0x00: "unspecified",
    0x01: "rx overflow",
    0x02: "tx overflow",
    0x04: "rx warning",
    0x08: "tx warning",
    0x10: "rx passive",
    0x20: "tx passive",
    0x40: "error active",
}

# Transceiver-error detail, CAN_ERR_TRX -> data[4].
TRANSCEIVER_STATES = {
    0x00: "unspecified",
    0x04: "CANH no wire",
    0x05: "CANH short to battery",
    0x06: "CANH short to VCC",
    0x07: "CANH short to ground",
    0x40: "CANL no wire",
    0x50: "CANL short to battery",
    0x60: "CANL short to VCC",
    0x70: "CANL short to ground",
    0x80: "CANH/CANL short",
}

# CiA 402 statusword bits (0x6041).  Bit 3 is deliberately absent: these
# YZ-AIM drives report 0x043F at power-on and stay operational, so the fault
# bit is ignored rather than treated as a lock-up.
STATUSWORD_BITS = (
    (1 << 0, "ready to switch on"),
    (1 << 1, "switched on"),
    (1 << 2, "operation enabled"),
    (1 << 4, "voltage enabled"),
    (1 << 5, "quick stop"),
    (1 << 6, "switch on disabled"),
    (1 << 7, "warning"),
    (1 << 9, "remote"),
    (1 << 10, "target reached"),
    (1 << 11, "internal limit active"),
    (1 << 12, "setpoint acknowledge"),
    (1 << 13, "following error"),
)

# One of these drives asserting 0x043F at boot is not a stop condition.
IGNORED_STATUSWORD_BITS = 1 << 3


def can_error_classes(error_id):
    """Return the readable class names set in a SocketCAN error ID."""
    return [name for bit, name in CAN_ERROR_CLASSES if int(error_id) & bit]


# Classes that justify resetting the interface.  Protocol/bus/ack/transceiver
# errors are reported and aggregated but do not trigger a reset: bouncing
# can0 while the bus is live tends to create more errors, and the controller
# already auto-restarts from bus-off with restart-ms.
FATAL_CAN_ERROR_CLASSES = frozenset({0x0004, 0x0040})

CAN_ERROR_HINTS = {
    0x0001: "host transmit timed out; check bus-off state and interface load",
    0x0002: "another node won arbitration; informational",
    0x0004: "controller warning/overflow; check bus load and RX backlog",
    0x0008: "verify bitrate/clock on every node, termination, and ground",
    0x0010: "transceiver wiring fault; check CAN_H/CAN_L and node power",
    0x0020: "no node acknowledged; check wiring, termination, and power",
    0x0040: "bus off; check termination, wiring, node power, and bitrate",
    0x0080: "physical-layer fault; check CAN_H/CAN_L, termination, ground",
    0x0100: "controller auto-restarted after bus-off; verify wiring",
    0x0200: "TX/RX error counters are valid in this frame",
}


def can_error_is_fatal(error_id):
    """Return True when an error class warrants an interface reset."""
    return any(
        int(error_id) & bit for bit in FATAL_CAN_ERROR_CLASSES)


# Error-frame IDs the stack deliberately ignores.  0x088 is a non-blocking
# protocol/bus error (commonly a bit-stuffing error) that does not stop the
# bus; it stays visible in the kernel's ip -statistics counters.
IGNORED_CAN_ERROR_IDS = frozenset({0x088})


def is_ignored_can_error(error_id):
    """Return True when *error_id* is on the ignored-error list."""
    return (int(error_id) & 0x1FFFFFFF) in IGNORED_CAN_ERROR_IDS


def can_error_hint(error_id):
    """Return operator hints for the error classes in *error_id*."""
    hints = []
    for bit, _name in CAN_ERROR_CLASSES:
        if int(error_id) & bit:
            hint = CAN_ERROR_HINTS.get(bit)
            if hint and hint not in hints:
                hints.append(hint)
    return "; ".join(hints) if hints else "no specific hint"


def describe_can_error(error_id, data):
    """
    Return a fully expanded description of one SocketCAN error frame.

    ``error_id`` is the arbitration ID python-can reports for the error
    frame (CAN_ERR_FLAG already masked off).  ``data`` is the eight-byte
    error payload, whose fields are defined by the error classes set in the
    ID.  The result includes the raw ID and payload as well as the decoded
    class, controller, protocol, transceiver, and error-counter fields, so a
    log line or sniffer row carries everything the frame contained.
    """
    buffer = [int(value) & 0xFF for value in data]
    buffer.extend([0] * (8 - len(buffer)))

    classes = can_error_classes(error_id)
    details = []
    if int(error_id) & 0x0002:
        details.append(f"lost_arbitration_bit={buffer[0]}")
    if int(error_id) & 0x0004:
        details.append(
            f"controller={CONTROLLER_STATES.get(buffer[1], hex(buffer[1]))}")
    if int(error_id) & 0x0008:
        details.append(
            f"protocol={PROTOCOL_ERRORS.get(buffer[2], hex(buffer[2]))}")
        details.append(
            f"location={PROTOCOL_LOCATIONS.get(buffer[3], hex(buffer[3]))}")
    if int(error_id) & 0x0010:
        details.append(
            f"transceiver={TRANSCEIVER_STATES.get(buffer[4], hex(buffer[4]))}")
    details.append(f"tx_err={buffer[6]}")
    details.append(f"rx_err={buffer[7]}")

    label = ", ".join(classes) if classes else "unknown"
    return (
        f"id=0x{int(error_id):03X} ({label}); "
        f"{', '.join(details)}; "
        f"data=[{', '.join(str(byte) for byte in buffer[:8])}]")


def describe_statusword(value):
    """
    Return the set CiA 402 statusword bits as readable names.

    This is a bit-level description, not a state-machine decoder.  The fault
    bit (bit 3) is reported as ignored rather than as a fault: these drives
    assert it at power-on (``0x043F``) and remain operational.
    """
    names = [
        name for bit, name in STATUSWORD_BITS if int(value) & bit
    ]
    if int(value) & IGNORED_STATUSWORD_BITS:
        names.append("fault bit ignored")
    return ", ".join(names) or "none"
