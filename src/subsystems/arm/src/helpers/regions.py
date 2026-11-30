"""Observed arm pose regions used by the action driver.

These are properties of the measured pose, not commanded modes.  The action
driver uses them for startup adoption and resting entry; the master uses the
zenith region for its published flag and automatic base lock.
"""

import math

from helpers.angles import wrap2pi
from helpers.arm_constants import (
    BACK_HIGH,
    BACK_LOW,
    ELBOW_DEADBAND,
    FRONT_HIGH,
    FRONT_LOW,
    LEFT_HIGH,
    LEFT_LOW,
    MECHANICAL_LIMITS,
    RESTING_INFERENCE_TOL,
    RIGHT_HIGH,
    RIGHT_LOW,
    ZENITH_ANGLE_TOL,
)

ZENITH_SHOULDER = math.pi / 2
REGION_HYSTERESIS_RAD = math.radians(1.0)


def _valid(angles):
    """Return True when ``angles`` is a complete, non-None pose."""
    return (angles is not None and len(angles) >= 5
            and all(angle is not None for angle in angles))


def octant_from_position(position):
    """Return the octant number 1-8 for a world-space end-effector position.

    +Y is front, +X is right, and ``z >= 0`` is the high half.  The z = 0
    boundary belongs to the high octants, matching the new-arm-4 convention.
    """
    if position is None or len(position) < 3:
        return None
    if any(not math.isfinite(float(value)) for value in position[:3]):
        return None
    px, py, pz = (float(value) for value in position[:3])
    high = pz >= 0

    if py >= px and py >= -px:          # front (+Y)
        return FRONT_HIGH if high else FRONT_LOW
    if px >= py and px >= -py:          # right (+X)
        return RIGHT_HIGH if high else RIGHT_LOW
    if py <= px and py <= -px:          # back (-Y)
        return BACK_HIGH if high else BACK_LOW
    return LEFT_HIGH if high else LEFT_LOW  # left (-X)


# Boundary rays of each horizontal octant wedge.  The two rays are the
# dividing lines y = +/-x or x = +/-y; the octant region is the cone between
# them.  High and low share the same rays and differ only by z sign.
_OCTANT_RAYS = {
    FRONT_HIGH: ((-1.0, 1.0), (1.0, 1.0)),
    RIGHT_HIGH: ((1.0, -1.0), (1.0, 1.0)),
    BACK_HIGH: ((-1.0, -1.0), (1.0, -1.0)),
    LEFT_HIGH: ((-1.0, 1.0), (-1.0, -1.0)),
    FRONT_LOW: ((-1.0, 1.0), (1.0, 1.0)),
    RIGHT_LOW: ((1.0, -1.0), (1.0, 1.0)),
    BACK_LOW: ((-1.0, -1.0), (1.0, -1.0)),
    LEFT_LOW: ((-1.0, 1.0), (-1.0, -1.0)),
}


def _ray_distance(x, y, ray):
    """Return the distance from ``(x, y)`` to a ray from the origin."""
    rx, ry = ray
    denominator = rx * rx + ry * ry
    projection = (x * rx + y * ry) / denominator
    if projection <= 0.0:
        return math.hypot(x, y)
    return math.hypot(x - projection * rx, y - projection * ry)


def _cone_distance_xy(x, y, rays):
    """Return the distance from ``(x, y)`` to a two-ray cone."""
    r1, r2 = rays
    determinant = r1[0] * r2[1] - r1[1] * r2[0]
    if abs(determinant) > 1e-12:
        a = (x * r2[1] - y * r2[0]) / determinant
        b = (r1[0] * y - r1[1] * x) / determinant
        if a >= -1e-12 and b >= -1e-12:
            return 0.0
    return min(
        _ray_distance(x, y, r1),
        _ray_distance(x, y, r2),
    )


def octant_region_distance(position, octants):
    """Return the distance from ``position`` to the nearest listed octant.

    This is used to tell recovery motion from motion deeper into an invalid
    region.  The distance is zero inside any listed octant and grows with the
    straight-line distance to the nearest one, in the same units as
    ``position`` (inches).
    """
    if position is None or len(position) < 3:
        return math.inf
    if any(not math.isfinite(float(value)) for value in position[:3]):
        return math.inf
    px, py, pz = (float(value) for value in position[:3])
    best = math.inf
    for octant in octants:
        rays = _OCTANT_RAYS.get(octant)
        if rays is None:
            continue
        xy_distance = _cone_distance_xy(px, py, rays)
        if octant in (FRONT_LOW, RIGHT_LOW, BACK_LOW, LEFT_LOW):
            z_distance = max(0.0, pz)
        else:
            z_distance = max(0.0, -pz)
        best = min(best, math.hypot(xy_distance, z_distance))
    return best


def is_zenith_pose(angles, tol=ZENITH_ANGLE_TOL):
    """Return True when the measured pose is the straight-up zenith pose."""
    if not _valid(angles):
        return False
    return (
        abs(wrap2pi(angles[1] - ZENITH_SHOULDER)) <= tol
        and abs(wrap2pi(angles[2])) <= max(tol, ELBOW_DEADBAND)
        and abs(wrap2pi(angles[3])) <= tol
    )


def is_resting_pose(angles, tol=RESTING_INFERENCE_TOL):
    """Return True when the pose is in the collapsed resting region."""
    if not _valid(angles):
        return False
    shoulder_below = angles[1] < 0.0 - tol
    elbow_above = angles[2] > MECHANICAL_LIMITS[2][1] + tol
    return shoulder_below or elbow_above


def is_side_octant(angles):
    """Return True when the base yaws the arm into a side octant.

    The end effector's horizontal direction is the base yaw, so the
    front/back versus right/left octant split depends only on the base
    angle.  At the 45 degree boundaries the front/back branch wins, which
    matches the octant convention used by the workspace limiter.  Flip is
    direct only in the side octants; a front or back octant requires planar
    mode.
    """
    if not _valid(angles):
        return False
    base = float(angles[0])
    return abs(math.cos(base)) < abs(math.sin(base))
