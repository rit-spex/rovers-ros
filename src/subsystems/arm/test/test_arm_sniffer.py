"""Tests for the arm sniffer's CAN error readout helpers."""

from arm_sniffer.arm_sniffer_node import (
    CAN_ERROR_TOPIC,
    format_can_error_line,
)
from constants.status_codes import describe_can_error


def test_can_error_topic_matches_the_transport():
    """The sniffer must listen on the topic can_comms publishes."""
    assert CAN_ERROR_TOPIC == "can_err"


def test_can_error_line_carries_the_age_and_full_description():
    text = describe_can_error(0x088, [0, 0, 0x08, 0x0A, 0, 0, 16, 32])

    line = format_can_error_line(0.4, text)

    assert line.startswith("  0.40s  ")
    assert "id=0x088" in line
    assert "bus error" in line
    assert "rx_err=32" in line
