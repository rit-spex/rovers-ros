"""Tests for calibration end-effector mode selection."""

import pytest

from helpers.calibration import (
    parse_end_effector,
    read_calibration_mode,
    resolve_end_effector,
    wrist_calibration_angles,
    write_calibration_mode,
)


@pytest.mark.parametrize("value", ("on", "true", "yes", "y", "1", "installed"))
def test_explicit_installed_modes(value):
    """All accepted installed spellings resolve to True."""
    assert parse_end_effector(value) is True


@pytest.mark.parametrize("value", ("off", "false", "no", "n", "0", "removed"))
def test_explicit_removed_modes(value):
    """All accepted removed spellings resolve to False."""
    assert parse_end_effector(value) is False


@pytest.mark.parametrize("value", ("", "ask", "prompt"))
def test_ask_modes_defer_the_choice(value):
    """Ask spellings return None so the caller can prompt."""
    assert parse_end_effector(value) is None


def test_unknown_mode_is_rejected():
    """A typo must not silently select a hardware configuration."""
    with pytest.raises(ValueError):
        parse_end_effector("maybe")


def test_prompt_blank_defaults_to_installed():
    """Pressing Enter selects the normal gripper-installed configuration."""
    assert resolve_end_effector("ask", input_fn=lambda _prompt: "") is True


def test_prompt_reprompts_until_a_valid_answer():
    """Invalid input is retried instead of guessing."""
    answers = iter(["maybe", "off"])

    assert resolve_end_effector(
        "ask", input_fn=lambda _prompt: next(answers)) is False


def test_prompt_eof_defaults_to_installed():
    """A launch without terminal stdin must not block or crash."""
    def no_stdin(_prompt):
        raise EOFError

    assert resolve_end_effector("ask", input_fn=no_stdin) is True


def test_mode_marker_round_trip(tmp_path):
    """The marker file survives a write/read cycle in both modes."""
    path = tmp_path / "calibration_mode"

    write_calibration_mode(path, False)
    assert path.read_text() == "end_effector=off\n"
    assert read_calibration_mode(path) is False

    write_calibration_mode(path, True)
    assert read_calibration_mode(path) is True


def test_missing_or_invalid_marker_reads_as_unknown(tmp_path):
    """A missing or corrupt marker lets the caller choose a safe default."""
    path = tmp_path / "missing"
    assert read_calibration_mode(path) is None

    path.write_text("end_effector=maybe\n")
    assert read_calibration_mode(path) is None


def test_end_effector_off_skips_wrist_calibration_angles():
    """With the gripper off the wrist stays fixed at zero."""
    assert wrist_calibration_angles([-30.0, 0.0, 30.0], False) == [0.0]
    assert wrist_calibration_angles([-30.0, 0.0, 30.0], True) == [
        -30.0, 0.0, 30.0]
