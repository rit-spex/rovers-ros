"""Tests for the read-only PDO sweep helpers."""

from arm_hardware.pdo_sweep_node import (
    classify_note,
    expected_cob_ids,
    format_mapping_entry,
    sweep_plan,
)
from helpers.arm_constants import ArmJoint


def test_expected_cob_ids_follow_the_node_number():
    base = expected_cob_ids(ArmJoint.BASE)
    assert base == {
        "node": 1,
        "rpdo1": 0x201,
        "tpdo1": 0x181,
        "emcy": 0x081,
        "heartbeat": 0x701,
    }
    shoulder = expected_cob_ids(ArmJoint.SHOULDER)
    assert shoulder["rpdo1"] == 0x202
    assert shoulder["tpdo1"] == 0x182
    elbow = expected_cob_ids(ArmJoint.ELBOW)
    assert elbow["node"] == 3
    assert elbow["rpdo1"] == 0x203


def test_format_mapping_entry_decodes_object_and_size():
    assert format_mapping_entry(0x607A0020) == (
        "0x607A:00 target position (32 bit)")
    assert format_mapping_entry(0x60400010) == (
        "0x6040:00 controlword (16 bit)")
    assert "unknown object" in format_mapping_entry(0x12340008)


def test_sweep_plan_covers_the_pdo_and_ip_objects():
    plan = sweep_plan(ArmJoint.ELBOW)

    objects = {(item.index, item.subindex) for item in plan}
    for expected in (
            (0x1400, 1), (0x1800, 1), (0x1A00, 0), (0x1600, 0),
            (0x608F, 1), (0x6091, 2), (0x60C2, 1), (0x6086, 0)):
        assert expected in objects
    assert all(item.joint == ArmJoint.ELBOW for item in plan)


def test_classify_note_buckets_rows_for_the_summary():
    assert classify_note(None) == "answered"
    assert classify_note("timeout") == "timeout"
    assert classify_note("SDO abort 0x06020000") == "abort"
    assert classify_note("segmented upload (unsupported)") == "segmented"
    assert classify_note("send failed") == "send failed"
    assert classify_note("decode failed") == "decode failed"
