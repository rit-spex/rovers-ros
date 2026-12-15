"""
Calibration end-effector mode selection and persistence.

The calibration tool can be run with the gripper installed or with the end
effector removed and only the wrist remaining.  This module owns the shared
mode vocabulary, the interactive prompt, and the small marker file the offline
gravity fit reads later.
"""

from pathlib import Path

from helpers.arm_constants import CALIBRATION_MODE_FILE

PROMPT = "End effector installed? [Y/n]: "

_ON_VALUES = frozenset({"on", "true", "yes", "y", "1", "installed"})
_OFF_VALUES = frozenset({"off", "false", "no", "n", "0", "removed"})
_ASK_VALUES = frozenset({"", "ask", "prompt"})


def parse_end_effector(value):
    """
    Return ``True``/``False`` for an explicit mode, or None for "ask".

    A value outside the accepted mode words raises ``ValueError``.
    """
    text = str(value).strip().lower()
    if text in _ON_VALUES:
        return True
    if text in _OFF_VALUES:
        return False
    if text in _ASK_VALUES:
        return None
    raise ValueError(f"unknown end-effector mode {value!r}")


def resolve_end_effector(mode, input_fn=input):
    """
    Resolve a configured mode, prompting when it is ``ask``.

    A blank answer means the end effector is installed, matching the usual
    hardware configuration.  An end-of-file (for example, a launch file with
    no terminal stdin) also defaults to installed instead of blocking.
    """
    resolved = parse_end_effector(mode)
    while resolved is None:
        try:
            answer = input_fn(PROMPT)
        except EOFError:
            return True
        if not str(answer).strip():
            return True
        try:
            resolved = parse_end_effector(answer)
        except ValueError:
            continue
    return resolved


def write_calibration_mode(path, end_effector_installed):
    """Write the selected mode as a small ``key=value`` marker file."""
    if not str(path):
        return
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    value = "on" if end_effector_installed else "off"
    path.write_text(f"end_effector={value}\n")


def read_calibration_mode(path=CALIBRATION_MODE_FILE):
    """Return the recorded mode, or None when the marker is missing/invalid."""
    try:
        text = Path(path).read_text().strip().lower()
    except OSError:
        return None
    if "=" in text:
        text = text.split("=", 1)[1].strip()
    try:
        return parse_end_effector(text)
    except ValueError:
        return None


def wrist_calibration_angles(angles_deg, end_effector_installed):
    """Return wrist-bend calibration angles for the selected mode.

    With the end effector off, skip wrist calibration and hold the wrist at
    0 deg.  The wrist/tool mass group is fitted in a later run with the
    wrist installed.
    """
    if not end_effector_installed:
        return [0.0]
    return [float(angle) for angle in angles_deg]
