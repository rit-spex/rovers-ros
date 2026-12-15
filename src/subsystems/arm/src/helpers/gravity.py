"""Rigid-body gravity torque model for the OpenCAN arm joints.

The physical arm uses the hardware/FK zero convention: at shoulder = 0 and
elbow = 0 the upper arm points horizontally forward and the forearm
continues in the same direction.  The link geometry and masses are seeded
from the ``new_arm`` CAD model, and the calibration script fits a scale per
mass group plus a raw-torque bias.

Only the base, shoulder, and elbow are modelled.  The base yaw axis is
vertical, so its gravity torque is zero; its fitted bias captures bearing
and gearbox drag.  The wrist bend angle is included because the wrist and
gripper masses act beyond it.  The wrist twist angle is ignored: the
combined gripper mass is treated on the tool axis.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path

import numpy as np
import yaml

from constants import motors
from helpers.arm_constants import ArmJoint, PRIMARY_JOINT_NAMES

GRAVITY_M_S2 = 9.81

# Effective link lengths from the new_arm CAD model.  The upper-arm length is
# measured to the elbow axis, not the end of the carbon shaft.
UPPER_LENGTH_M = 0.5588 - 0.035
FOREARM_LENGTH_M = 0.5207
WRIST_ROLL_OFFSET_M = 0.050
WRIST_BEND_COM_M = 0.015
GRIPPER_COM_M = 0.1359
# Component masses behind the combined tool group.  The wrist remains when
# the gripper is removed, so the tool COM moves back to the wrist bend.
# Assumed gripper mass for the current build is ~1 kg until a wrist+tools
# calibration run measures it.
WRIST_MASS_KG = 0.55
GRIPPER_MASS_KG = 1.0

# Default raw CiA 402 scale if 0x6077 is 1000 per rated output torque.
DEFAULT_RAW_PER_NM = 1000.0 / motors.ARM_TINSMITH_TORQUE_NM

# The OpenCAN joints the model covers, in torque-list order.
MODEL_JOINTS = (ArmJoint.BASE, ArmJoint.SHOULDER, ArmJoint.ELBOW)
MODEL_JOINT_NAMES = PRIMARY_JOINT_NAMES


@dataclass(frozen=True)
class MassGroup:
    """One lumped mass used by the gravity model.

    Distances are measured from the joint that precedes the group.  A group
    may sit on the upper arm, the forearm, or the tool after the wrist bend.
    """

    name: str
    mass_kg: float
    upper_distance_m: float = 0.0
    forearm_distance_m: float = 0.0
    tool_distance_m: float = 0.0

    @property
    def distal_to_elbow(self) -> bool:
        """Return True when the group contributes to the elbow torque."""
        return self.forearm_distance_m > 0.0 or self.tool_distance_m > 0.0


# Seed masses from the new_arm URDF.  Only identifiable first moments are
# kept as separate groups: masses at the same distance along the chain have
# the same gravity regressor and cannot be separated from static torque.
# The upper arm and elbow motor share the upper-arm direction; the wrist and
# gripper share the tool direction.
_UPPER_MASS_KG = 0.65 + 1.65
_UPPER_COM_M = (
    0.65 * 0.2794 + 1.65 * UPPER_LENGTH_M
) / _UPPER_MASS_KG
_TOOL_MASS_KG = WRIST_MASS_KG + GRIPPER_MASS_KG
_TOOL_COM_M = (
    WRIST_MASS_KG * WRIST_BEND_COM_M
    + GRIPPER_MASS_KG * GRIPPER_COM_M
) / _TOOL_MASS_KG


def tool_group(end_effector_installed=True):
    """Return the tool mass group for one end-effector configuration."""
    if end_effector_installed:
        return MassGroup(
            name="tool",
            mass_kg=_TOOL_MASS_KG,
            tool_distance_m=_TOOL_COM_M,
        )
    # The wrist stays on the arm when the gripper is removed.
    return MassGroup(
        name="tool",
        mass_kg=WRIST_MASS_KG,
        tool_distance_m=WRIST_BEND_COM_M,
    )


DEFAULT_GROUPS = {
    "upper": MassGroup(
        name="upper",
        mass_kg=_UPPER_MASS_KG,
        upper_distance_m=_UPPER_COM_M,
    ),
    "forearm": MassGroup(
        name="forearm",
        mass_kg=1.45,
        forearm_distance_m=0.2447,
    ),
    "tool": tool_group(True),
}


def default_groups(end_effector_installed=True):
    """Return a fresh default mass-group set for the selected hardware."""
    groups = dict(DEFAULT_GROUPS)
    groups["tool"] = tool_group(end_effector_installed)
    return groups


SHOULDER_GROUPS = tuple(DEFAULT_GROUPS)
ELBOW_GROUPS = tuple(
    name for name, group in DEFAULT_GROUPS.items() if group.distal_to_elbow)


@dataclass
class GravityModel:
    """Calibrated gravity model in raw CiA 402 torque units."""

    shoulder_scales: dict = field(
        default_factory=lambda: {name: 1.0 for name in SHOULDER_GROUPS})
    elbow_scales: dict = field(
        default_factory=lambda: {name: 1.0 for name in ELBOW_GROUPS})
    bias_raw: dict = field(
        default_factory=lambda: {name: 0.0 for name in MODEL_JOINT_NAMES})
    raw_per_nm: float = DEFAULT_RAW_PER_NM
    groups: dict = field(default_factory=lambda: dict(DEFAULT_GROUPS))
    source: str = "seed"

    # ------------------------------------------------------------------
    # Kinematics
    # ------------------------------------------------------------------

    @staticmethod
    def _forward_y(angles, group: MassGroup) -> float:
        """Return the group's forward coordinate in the shoulder frame."""
        q1, q2, q3 = (float(angle) for angle in angles[1:4])
        u1 = math.cos(q1)
        u12 = math.cos(q1 + q2)
        u123 = math.cos(q1 + q2 + q3)
        if group.upper_distance_m > 0.0:
            return group.upper_distance_m * u1
        if group.forearm_distance_m > 0.0:
            return (
                UPPER_LENGTH_M * u1
                + group.forearm_distance_m * u12
            )
        return (
            UPPER_LENGTH_M * u1
            + FOREARM_LENGTH_M * u12
            + group.tool_distance_m * u123
        )

    def torque_regressors(self, angles) -> dict:
        """Return ``N m per unit scale`` regressors for each model joint.

        The result is ``{"base": {}, "shoulder": {...}, "elbow": {...}}``.
        The calibration script multiplies these by the raw scale and solves
        a linear least-squares problem for the scale factors and bias.
        """
        shoulder = {}
        elbow = {}
        elbow_y = UPPER_LENGTH_M * math.cos(float(angles[1]))
        for name, group in self.groups.items():
            y = self._forward_y(angles, group)
            shoulder[name] = -GRAVITY_M_S2 * group.mass_kg * y
            if group.distal_to_elbow:
                elbow[name] = -GRAVITY_M_S2 * group.mass_kg * (
                    y - elbow_y)
        return {"base": {}, "shoulder": shoulder, "elbow": elbow}

    def torque_nm(self, angles) -> list:
        """Return gravity torque [N m] for base, shoulder, and elbow."""
        regressors = self.torque_regressors(angles)
        shoulder = sum(
            self.shoulder_scales.get(name, 1.0) * value
            for name, value in regressors["shoulder"].items())
        elbow = sum(
            self.elbow_scales.get(name, 1.0) * value
            for name, value in regressors["elbow"].items())
        return [0.0, shoulder, elbow]

    # ------------------------------------------------------------------
    # Raw-torque interface
    # ------------------------------------------------------------------

    def raw_torque(self, angles) -> list:
        """Return expected raw torque for base, shoulder, and elbow."""
        torques = self.torque_nm(angles)
        return [
            torques[index] * self.raw_per_nm
            + self.bias_raw.get(name, 0.0)
            for index, name in enumerate(MODEL_JOINT_NAMES)
        ]

    def external_raw(self, measured_raw, angles) -> list:
        """Return measured minus expected raw torque for the model joints."""
        expected = self.raw_torque(angles)
        return [
            float(measured) - expected[index]
            for index, measured in enumerate(measured_raw)
        ]

    def external_nm(self, measured_raw, angles) -> list:
        """Return external torque [N m] for the model joints."""
        return [
            value / self.raw_per_nm
            for value in self.external_raw(measured_raw, angles)
        ]

    # ------------------------------------------------------------------
    # Persistence
    # ------------------------------------------------------------------

    def to_dict(self) -> dict:
        """Return a YAML-serialisable representation."""
        return {
            "version": 1,
            "source": self.source,
            "raw_per_nm": float(self.raw_per_nm),
            "shoulder_scales": {
                name: float(self.shoulder_scales.get(name, 1.0))
                for name in SHOULDER_GROUPS
            },
            "elbow_scales": {
                name: float(self.elbow_scales.get(name, 1.0))
                for name in ELBOW_GROUPS
            },
            "bias_raw": {
                name: float(self.bias_raw.get(name, 0.0))
                for name in MODEL_JOINT_NAMES
            },
            "groups": {
                name: {
                    "mass_kg": float(group.mass_kg),
                    "upper_distance_m": float(group.upper_distance_m),
                    "forearm_distance_m": float(group.forearm_distance_m),
                    "tool_distance_m": float(group.tool_distance_m),
                }
                for name, group in self.groups.items()
            },
        }

    @classmethod
    def from_dict(cls, data: dict) -> "GravityModel":
        """Build a model from parsed YAML data."""
        groups = {}
        for name, values in (data.get("groups") or {}).items():
            groups[name] = MassGroup(
                name=name,
                mass_kg=float(values["mass_kg"]),
                upper_distance_m=float(
                    values.get("upper_distance_m", 0.0)),
                forearm_distance_m=float(
                    values.get("forearm_distance_m", 0.0)),
                tool_distance_m=float(values.get("tool_distance_m", 0.0)),
            )
        if not groups:
            groups = dict(DEFAULT_GROUPS)
        return cls(
            shoulder_scales={
                name: float(value)
                for name, value in (
                    data.get("shoulder_scales") or {}).items()
            } or {name: 1.0 for name in SHOULDER_GROUPS},
            elbow_scales={
                name: float(value)
                for name, value in (data.get("elbow_scales") or {}).items()
            } or {name: 1.0 for name in ELBOW_GROUPS},
            bias_raw={
                name: float(value)
                for name, value in (data.get("bias_raw") or {}).items()
            } or {name: 0.0 for name in MODEL_JOINT_NAMES},
            raw_per_nm=float(data.get("raw_per_nm", DEFAULT_RAW_PER_NM)),
            groups=groups,
            source=str(data.get("source", "calibrated")),
        )

    @classmethod
    def load(cls, path) -> "GravityModel":
        """Load a model file, or return the CAD seed when it is missing."""
        path = Path(path)
        if not path.exists():
            return cls()
        with path.open() as stream:
            data = yaml.safe_load(stream) or {}
        return cls.from_dict(data)

    def save(self, path) -> None:
        """Write the model to YAML."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w") as stream:
            yaml.safe_dump(self.to_dict(), stream, sort_keys=False)


def fit_joint(model, samples, joint, free_groups=None):
    """Fit one joint's group scales and raw bias.

    ``samples`` is a list of ``(angles_rad, raw_torque_list)`` pairs.  The
    design matrix uses the model's geometric regressors times the raw-per-N m
    scale, so the solved coefficients are directly the mass-scale factors.
    ``free_groups`` restricts which groups are fitted; any remaining groups
    keep their seed scale and their known contribution is subtracted from
    the target.  This lets a wrist-skipped calibration fit only the upper
    arm and forearm while holding the assumed tool group fixed.
    """
    all_groups = SHOULDER_GROUPS if joint == "shoulder" else ELBOW_GROUPS
    groups = tuple(all_groups if free_groups is None else free_groups)
    fixed_groups = tuple(name for name in all_groups if name not in groups)
    current_scales = (
        model.shoulder_scales if joint == "shoulder"
        else model.elbow_scales)
    rows = []
    targets = []
    torque_index = {"shoulder": 1, "elbow": 2}[joint]
    for angles, torque in samples:
        regressors = model.torque_regressors(angles)[joint]
        rows.append([
            model.raw_per_nm * regressors[name]
            for name in groups
        ] + [1.0])
        fixed_torque = sum(
            model.raw_per_nm * regressors[name]
            * float(current_scales.get(name, 1.0))
            for name in fixed_groups)
        targets.append(torque[torque_index] - fixed_torque)
    if len(rows) < len(groups) + 1:
        raise ValueError(
            f"not enough steady samples for {joint}: "
            f"{len(rows)} < {len(groups) + 1}")
    design = np.asarray(rows, dtype=float)
    values = np.asarray(targets, dtype=float)
    solution, _, rank, _ = np.linalg.lstsq(design, values, rcond=None)
    if rank < design.shape[1]:
        raise ValueError(
            f"{joint} fit is rank-deficient ({rank}/{design.shape[1]}); "
            "collect more varied poses")
    scales = {
        name: float(current_scales.get(name, 1.0))
        for name in all_groups
    }
    for index, name in enumerate(groups):
        scales[name] = float(solution[index])
    bias = float(solution[-1])
    residual = design @ solution - values
    rmse = float(np.sqrt(np.mean(residual * residual)))
    return scales, bias, rmse


def fit_model(samples, seed=None, raw_per_nm=DEFAULT_RAW_PER_NM,
              fit_tool=True):
    """Return a fitted GravityModel and a per-joint RMSE report.

    With ``fit_tool=False`` (the end-effector-off calibration run) the tool
    group is held at the seed/assumed mass and only the upper-arm and
    forearm groups are fitted, because a fixed wrist angle makes the tool
    and forearm regressors collinear.
    """
    model = GravityModel() if seed is None else seed
    model = GravityModel.from_dict(model.to_dict())
    model.raw_per_nm = float(raw_per_nm)

    shoulder_groups = (
        SHOULDER_GROUPS if fit_tool else
        tuple(name for name in SHOULDER_GROUPS if name != "tool"))
    elbow_groups = (
        ELBOW_GROUPS if fit_tool else
        tuple(name for name in ELBOW_GROUPS if name != "tool"))
    shoulder_scales, shoulder_bias, shoulder_rmse = fit_joint(
        model, samples, "shoulder", shoulder_groups)
    elbow_scales, elbow_bias, elbow_rmse = fit_joint(
        model, samples, "elbow", elbow_groups)
    base_values = [torque[0] for _, torque in samples]
    base_bias = float(np.mean(base_values)) if base_values else 0.0
    base_rmse = (
        float(np.sqrt(np.mean(
            (np.asarray(base_values) - base_bias) ** 2)))
        if base_values else 0.0
    )

    model.shoulder_scales = shoulder_scales
    model.elbow_scales = elbow_scales
    model.bias_raw = {
        "base": base_bias,
        "shoulder": shoulder_bias,
        "elbow": elbow_bias,
    }
    model.source = "tune_gravity" if fit_tool else "tune_gravity_no_wrist"
    report = {
        "samples": len(samples),
        "shoulder_rmse_raw": shoulder_rmse,
        "elbow_rmse_raw": elbow_rmse,
        "base_rmse_raw": base_rmse,
        "shoulder_rmse_nm": shoulder_rmse / model.raw_per_nm,
        "elbow_rmse_nm": elbow_rmse / model.raw_per_nm,
        "base_rmse_nm": base_rmse / model.raw_per_nm,
    }
    return model, report
