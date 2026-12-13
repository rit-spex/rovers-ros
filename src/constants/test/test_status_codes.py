"""Tests for the shared CAN error and CiA 402 status code tables."""

from constants.status_codes import (
    describe_can_error,
    describe_statusword,
    statusword_has_fault,
)


def test_can_error_decodes_bus_and_protocol_classes():
    text = describe_can_error(
        0x088, [0, 0, 0x08, 0x0A, 0, 0, 16, 32])

    assert "bus error" in text
    assert "protocol" in text
    assert "unable to send dominant bit" in text
    assert "location=data" in text
    assert "tx_err=16" in text
    assert "rx_err=32" in text


def test_can_error_decodes_bus_off():
    text = describe_can_error(0x040, [0] * 8)

    assert "bus off" in text
    assert "tx_err=0" in text
    assert "rx_err=0" in text


def test_statusword_describes_fault_and_active_bits():
    text = describe_statusword(0x043F)

    assert "fault" in text
    assert "operation enabled" in text
    assert "target reached" in text
    assert statusword_has_fault(0x043F)


def test_statusword_without_fault_bit():
    assert not statusword_has_fault(0x0027)
