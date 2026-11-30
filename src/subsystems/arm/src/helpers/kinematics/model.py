"""Forward/inverse kinematics model for the five-joint rover arm."""

import sympy as sp

from helpers.arm_constants import (
    A0,
    A1,
    A2,
    A3,
    ELBOW_DEADBAND,
    PICK_AND_PLACE_LIMITS,
)
from helpers.kinematics.linkage_models import (
    InverseKinematicsSolver,
    RobotOrientationModel,
)


def arm_constraints(angles):
    """Keep the elbow out of its straight-leg singularity band."""
    result = list(angles)
    if len(result) > 2:
        if 0.0 < result[2] < ELBOW_DEADBAND:
            result[2] = ELBOW_DEADBAND
        elif -ELBOW_DEADBAND < result[2] <= 0.0:
            result[2] = -ELBOW_DEADBAND
    return result


def build_arm_fk_model():
    """Build the compiled five-joint forward-kinematics model."""
    t0, t1, t2, t3, t4 = sp.symbols("t0 t1 t2 t3 t4", real=True)
    model = RobotOrientationModel([t0, t1, t2, t3, t4])

    model.add_revolute(t0, "z")
    model.add_linkage(A0, "z")
    model.add_revolute(t1, "x")
    model.add_linkage(A1, "y")
    model.add_revolute(t2, "x")
    model.add_linkage(A2, "y")
    model.add_revolute(t3, "x")
    model.add_revolute(t4, "y")
    model.add_linkage(A3, "y")
    model.compile_model()
    return model


def build_arm_solver_object():
    """Build the five-joint FK model and its numerical IK solver."""
    model = build_arm_fk_model()

    solver = InverseKinematicsSolver(
        model,
        max_iters=10,
        joint_limits=[tuple(pair) for pair in PICK_AND_PLACE_LIMITS],
        wrap_angles=True,
        geometry_limiter=arm_constraints,
    )
    return model, solver
