"""Helpers for building per-send CAN frames.

``TEENSY_CAN_MESSAGES`` is a shared mutable template table.  Every sender
copies the template it needs and encodes the copy, so two callbacks can never
overwrite each other's frame between a signal write and the encode.
"""

from constants.CAN_structs import Message, Signal


def build_can_frame(template: Message, values: dict[str, object]) -> Message:
    """Return a copy of *template* with the named signal values set."""
    signals = {
        name: Signal(signal.type, signal.default_value)
        for name, signal in template.signals.items()
    }
    frame = Message(
        id=template.id,
        name=template.name,
        subsystem=template.subsystem,
        signals=signals,
        isforJetson=template.isforJetson,
    )
    for name, value in values.items():
        frame.signals[name].set_value(value)
    return frame
