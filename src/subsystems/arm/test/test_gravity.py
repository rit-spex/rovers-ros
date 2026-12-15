"""Tests for the rigid-body gravity model."""

import math

import pytest

from helpers.gravity import GravityModel, fit_model, tool_group


HOME = [0.0, math.pi / 4, -math.pi / 4, 0.0, 0.0]


def test_home_gravity_torque_matches_the_cad_estimate():
    """The seed model reproduces the expected home hold torque."""
    model = GravityModel()
    base, shoulder, elbow = model.torque_nm(HOME)

    assert base == pytest.approx(0.0)
    # Magnitudes from the new_arm mass/COM estimate.  The sign depends on
    # the hardware torque convention and is absorbed by the raw fit.
    assert abs(shoulder) == pytest.approx(31.0, abs=0.2)
    assert abs(elbow) == pytest.approx(12.8, abs=0.2)


def test_zero_external_torque_when_measurement_matches_the_model():
    """A perfect model match produces zero external torque."""
    model = GravityModel()
    measured = model.raw_torque(HOME)

    assert model.external_nm(measured, HOME) == pytest.approx([0.0] * 3)


def test_a_group_scale_changes_only_its_contribution():
    """Scaling one mass group leaves the other joint torques unchanged."""
    model = GravityModel()
    baseline = model.torque_nm(HOME)
    model.shoulder_scales["tool"] = 0.0
    reduced = model.torque_nm(HOME)

    assert reduced[0] == pytest.approx(0.0)
    assert abs(reduced[1]) < abs(baseline[1])
    assert reduced[2] == pytest.approx(baseline[2])


def test_model_yaml_round_trip(tmp_path):
    """The fitted model survives a YAML save/load round trip."""
    model = GravityModel()
    model.shoulder_scales["upper"] = 0.9
    model.bias_raw["elbow"] = -12.5
    path = tmp_path / "gravity.yaml"
    model.save(path)

    loaded = GravityModel.load(path)

    assert loaded.shoulder_scales["upper"] == pytest.approx(0.9)
    assert loaded.bias_raw["elbow"] == pytest.approx(-12.5)
    assert loaded.raw_per_nm == pytest.approx(model.raw_per_nm)


def test_wrist_only_tool_group_drops_the_gripper_mass():
    """Removing the end effector leaves the wrist mass at the wrist bend."""
    installed = tool_group(True)
    removed = tool_group(False)

    assert removed.name == installed.name == "tool"
    assert removed.mass_kg == pytest.approx(0.55)
    assert removed.tool_distance_m == pytest.approx(0.015)
    assert removed.mass_kg < installed.mass_kg
    assert removed.tool_distance_m < installed.tool_distance_m


def test_missing_model_file_falls_back_to_the_cad_seed(tmp_path):
    """A missing config file loads the seeded CAD model."""
    loaded = GravityModel.load(tmp_path / "missing.yaml")

    assert loaded.source == "seed"
    assert loaded.shoulder_scales["tool"] == pytest.approx(1.0)


def test_linear_fit_recovers_synthetic_scales_and_bias():
    """The least-squares fit recovers known synthetic scales and bias."""
    truth = GravityModel()
    truth.shoulder_scales = {
        name: 1.0 + 0.05 * index
        for index, name in enumerate(truth.shoulder_scales)
    }
    truth.elbow_scales = {
        name: 1.0 + 0.04 * index
        for index, name in enumerate(truth.elbow_scales)
    }
    truth.bias_raw = {"base": 12.0, "shoulder": -8.0, "elbow": 5.0}

    samples = []
    for shoulder in (0.0, math.radians(30), math.radians(60),
                     math.radians(90)):
        for elbow in (math.radians(-60), math.radians(-30), 0.0):
            for wrist in (math.radians(-30), 0.0, math.radians(30)):
                angles = [0.0, shoulder, elbow, wrist, 0.0]
                samples.append((angles, truth.raw_torque(angles)))

    fitted, report = fit_model(samples, seed=GravityModel())

    for name, value in truth.shoulder_scales.items():
        assert fitted.shoulder_scales[name] == pytest.approx(value, abs=1e-6)
    for name, value in truth.elbow_scales.items():
        assert fitted.elbow_scales[name] == pytest.approx(value, abs=1e-6)
    assert fitted.bias_raw == pytest.approx(truth.bias_raw, abs=1e-6)
    assert report["shoulder_rmse_raw"] == pytest.approx(0.0, abs=1e-6)
    assert report["elbow_rmse_raw"] == pytest.approx(0.0, abs=1e-6)


def test_fit_without_wrist_variation_holds_tool_scale_fixed():
    """End-effector-off calibration fits upper/forearm with the tool fixed."""
    truth = GravityModel()
    samples = []
    for shoulder in (0.0, math.radians(30), math.radians(60),
                     math.radians(90)):
        for elbow in (math.radians(-60), math.radians(-30), 0.0):
            angles = [0.0, shoulder, elbow, 0.0, 0.0]
            samples.append((angles, truth.raw_torque(angles)))

    fitted, report = fit_model(
        samples, seed=GravityModel(), fit_tool=False)

    assert fitted.source == "tune_gravity_no_wrist"
    assert fitted.shoulder_scales["tool"] == pytest.approx(1.0)
    assert fitted.elbow_scales["tool"] == pytest.approx(1.0)
    assert report["shoulder_rmse_raw"] == pytest.approx(0.0, abs=1e-6)
    assert report["elbow_rmse_raw"] == pytest.approx(0.0, abs=1e-6)
    for angles, torque in samples:
        assert fitted.raw_torque(angles) == pytest.approx(
            torque, abs=1e-6)
