"""Tests for the shared CAN error and CiA 402 status code tables."""

from constants.status_codes import (
    can_error_hint,
    can_error_is_fatal,
    describe_can_error,
    describe_statusword,
    is_ignored_can_error,
)


def test_can_error_decodes_bus_and_protocol_classes():
    text = describe_can_error(
        0x088, [0, 0, 0x08, 0x0A, 0, 0, 16, 32])

    assert "id=0x088" in text
    assert "bus error" in text
    assert "protocol" in text
    assert "unable to send dominant bit" in text
    assert "location=data" in text
    assert "tx_err=16" in text
    assert "rx_err=32" in text
    assert "data=[0, 0, 8, 10, 0, 0, 16, 32]" in text


def test_can_error_decodes_bus_off():
    text = describe_can_error(0x040, [0] * 8)

    assert "bus off" in text
    assert "tx_err=0" in text
    assert "rx_err=0" in text
    assert "data=[0, 0, 0, 0, 0, 0, 0, 0]" in text


def test_can_error_decodes_lost_arbitration_and_counter_class():
    text = describe_can_error(0x202, [7, 0, 0, 0, 0, 0, 3, 4])

    assert "lost arbitration" in text
    assert "error counter" in text
    assert "lost_arbitration_bit=7" in text
    assert "tx_err=3" in text
    assert "rx_err=4" in text


def test_only_bus_off_and_controller_errors_are_fatal():
    assert can_error_is_fatal(0x040)  # bus off
    assert can_error_is_fatal(0x004)  # controller
    assert not can_error_is_fatal(0x088)  # protocol + bus error
    assert not can_error_is_fatal(0x020)  # no ack


def test_0x088_is_the_only_ignored_error_frame():
    assert is_ignored_can_error(0x088)
    assert is_ignored_can_error(0x20000088)  # CAN_ERR_FLAG still set
    assert not is_ignored_can_error(0x084)
    assert not is_ignored_can_error(0x040)


def test_can_error_hint_matches_the_classes():
    assert "bitrate" in can_error_hint(0x088)
    assert "termination" in can_error_hint(0x040)
    assert "informational" in can_error_hint(0x002)
    assert can_error_hint(0x800) == "no specific hint"


def test_statusword_ignores_the_fault_bit():
    text = describe_statusword(0x043F)

    assert "fault bit ignored" in text
    assert "fault," not in text
    assert "operation enabled" in text
    assert "target reached" in text


def test_statusword_without_the_ignored_bit():
    assert "fault" not in describe_statusword(0x0027)
