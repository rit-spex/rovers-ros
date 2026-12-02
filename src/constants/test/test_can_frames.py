"""Tests for building per-send CAN frame copies."""

import pytest

from constants.CAN_constants import CAN_MESSAGE_IDS, TEENSY_CAN_MESSAGES
from constants.can_frames import build_can_frame


def _wrist_template():
    template = TEENSY_CAN_MESSAGES[CAN_MESSAGE_IDS.MOVE_WRIST]
    template.signals["Position_Bend"].set_value(0.0)
    template.signals["Position_Twist"].set_value(0.0)
    return template


def test_build_copies_the_template_and_sets_values():
    template = _wrist_template()

    frame = build_can_frame(template, {"Position_Bend": 0.25})

    assert frame is not template
    assert frame.id == template.id
    assert frame.name == template.name
    assert frame.subsystem == template.subsystem
    assert frame.isforJetson == template.isforJetson
    assert frame.topic_name == template.topic_name
    assert list(frame.signals) == list(template.signals)
    assert frame.signals["Position_Bend"].value == 0.25
    assert frame.signals["Position_Twist"].value == 0.0
    # The shared template is left untouched.
    assert template.signals["Position_Bend"].value == 0.0


def test_build_frames_are_independent():
    template = _wrist_template()

    bend = build_can_frame(template, {"Position_Bend": 0.5})
    twist = build_can_frame(template, {"Position_Twist": -0.5})

    assert bend is not twist
    assert bend.signals["Position_Bend"].value == 0.5
    assert bend.signals["Position_Twist"].value == 0.0
    assert twist.signals["Position_Bend"].value == 0.0
    assert twist.signals["Position_Twist"].value == -0.5


def test_build_rejects_an_unknown_signal():
    template = _wrist_template()

    with pytest.raises(KeyError):
        build_can_frame(template, {"No_Such_Signal": 1})
