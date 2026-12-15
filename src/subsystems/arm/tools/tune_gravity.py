#!/usr/bin/env python3
"""Fit the arm gravity model to a sniffer calibration CSV.

Run the sniffer with a CSV path, move the arm through static poses, then:

    python3 src/subsystems/arm/tools/tune_gravity.py \
        /tmp/arm_calibration.csv \
        --output src/subsystems/arm/config/gravity_model.yaml

By default the selected calibration mode is read from
``CALIBRATION_MODE_FILE``.  Pass ``--end-effector on`` or
``--end-effector off`` to override it and use the matching tool mass group.

The fit is linear in the per-group mass scale factors and the raw-torque
bias, so plain least squares is enough.  The CSV angles are in degrees
(the sniffer's format); the model works in radians.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import sys

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "src"))

from helpers.arm_constants import CALIBRATION_MODE_FILE  # noqa: E402
from helpers.calibration import read_calibration_mode  # noqa: E402
from helpers.gravity import (  # noqa: E402
    DEFAULT_RAW_PER_NM,
    MODEL_JOINT_NAMES,
    GravityModel,
    default_groups,
    fit_model,
    tool_group,
)


def _float(value):
    """Return a finite float, or None for an empty/invalid CSV field."""
    if value is None or value == "":
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def load_samples(path, max_angle_error_deg):
    """Return steady-state (angles_rad, raw_torque) samples from the CSV."""
    samples = []
    with Path(path).open(newline="") as stream:
        for row in csv.DictReader(stream):
            if row.get("ready") != "1":
                continue
            angles = []
            valid = True
            for name in ("base", "shoulder", "elbow",
                         "wrist_bend", "wrist_twist"):
                angle = _float(row.get(f"cur_{name}"))
                target = _float(row.get(f"tgt_{name}"))
                if angle is None or target is None:
                    valid = False
                    break
                if abs(angle - target) > max_angle_error_deg:
                    valid = False
                    break
                angles.append(math.radians(angle))
            if not valid:
                continue
            torque = [
                _float(row.get(f"tau_{name}"))
                for name in MODEL_JOINT_NAMES
            ]
            if any(value is None for value in torque):
                continue
            samples.append((angles, torque))
    return samples


def main():
    """Run the offline fit."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="sniffer calibration CSV")
    parser.add_argument(
        "--output", type=Path,
        default=PACKAGE / "config" / "gravity_model.yaml",
        help="where to write the fitted model")
    parser.add_argument(
        "--seed", type=Path, default=None,
        help="optional existing model to use as the group/scale seed")
    parser.add_argument(
        "--raw-per-nm", type=float, default=DEFAULT_RAW_PER_NM,
        help="raw CiA 402 units per N m")
    parser.add_argument(
        "--max-angle-error-deg", type=float, default=1.0,
        help="largest measured-target difference counted as steady")
    parser.add_argument(
        "--end-effector", choices=("auto", "on", "off"), default="auto",
        help="hardware configuration; auto reads the calibration mode file")
    parser.add_argument(
        "--mode-file", type=Path, default=Path(CALIBRATION_MODE_FILE),
        help="calibration mode marker written by arm_calibration_node")
    args = parser.parse_args()

    if args.end_effector == "auto":
        installed = read_calibration_mode(args.mode_file)
        if installed is None:
            installed = True
            print(
                f"warning: no calibration mode at {args.mode_file}; "
                "assuming the end effector is installed")
    else:
        installed = args.end_effector == "on"
    print(f"end effector: {'on' if installed else 'off'}")
    if not installed:
        print(
            "wrist calibration skipped: holding wrist_bend fixed and tool "
            "mass scale at its seed value")

    samples = load_samples(args.csv, args.max_angle_error_deg)
    if not samples:
        raise SystemExit(
            "no steady samples found; check ready/cur/tgt/tau columns")
    if args.seed:
        seed = GravityModel.load(args.seed)
        if not installed:
            # A seed may still carry the gripper geometry; the physical
            # tool is wrist-only in this run.
            seed.groups["tool"] = tool_group(False)
    else:
        seed = GravityModel(groups=default_groups(installed))
    model, report = fit_model(
        samples, seed=seed, raw_per_nm=args.raw_per_nm,
        fit_tool=installed)
    model.save(args.output)

    print(f"samples: {report['samples']}")
    for joint in ("base", "shoulder", "elbow"):
        print(
            f"{joint:8s} rmse: "
            f"{report[f'{joint}_rmse_raw']:.1f} raw "
            f"({report[f'{joint}_rmse_nm']:.3f} N m)")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
