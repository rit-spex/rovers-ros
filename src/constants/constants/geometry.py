"""Physical geometry of the SPEX rover.

Most mechanical drawings specify inches, so those ``_IN`` values are the
source constants.  The chassis height and wheel width are metric hardware
measurements, kept in ``_MM`` form.  Every ``_M`` constant converts its source
value to metres for ROS consumers; keep the pair in sync by changing only the
source value.
"""

METERS_PER_INCH = 0.0254
INCHES_PER_METER = 1.0 / METERS_PER_INCH


# ---------------------------------------------------------------------------
# Arm linkage
# ---------------------------------------------------------------------------
# Chain: base yaw -> base height -> upper arm -> forearm -> gripper.
ARM_BASE_HEIGHT_IN = 6.32          # Shoulder joint above the base
ARM_UPPER_ARM_IN = 18.25           # Shoulder to elbow
ARM_FOREARM_IN = 19.5              # Elbow to wrist
ARM_GRIPPER_IN = 12.0              # Wrist to gripper tip

# Linkage lengths keyed by chain segment [in].
ARM_LINKAGE_LENGTHS = {
    "base_height": ARM_BASE_HEIGHT_IN,
    "upper_arm": ARM_UPPER_ARM_IN,
    "forearm": ARM_FOREARM_IN,
    "gripper": ARM_GRIPPER_IN,
}
# The same lengths in metres, also exposed individually for URDF/sim code.
ARM_BASE_HEIGHT_M = ARM_BASE_HEIGHT_IN * METERS_PER_INCH
ARM_UPPER_ARM_M = ARM_UPPER_ARM_IN * METERS_PER_INCH
ARM_FOREARM_M = ARM_FOREARM_IN * METERS_PER_INCH
ARM_GRIPPER_M = ARM_GRIPPER_IN * METERS_PER_INCH
ARM_LINKAGE_LENGTHS_M = {
    "base_height": ARM_BASE_HEIGHT_M,
    "upper_arm": ARM_UPPER_ARM_M,
    "forearm": ARM_FOREARM_M,
    "gripper": ARM_GRIPPER_M,
}

# Short chain symbols used by the arm's forward-kinematics model.
A0 = ARM_BASE_HEIGHT_IN
A1 = ARM_UPPER_ARM_IN
A2 = ARM_FOREARM_IN
A3 = ARM_GRIPPER_IN


# ---------------------------------------------------------------------------
# Wheels
# ---------------------------------------------------------------------------
WHEEL_DIAMETER_IN = 12.3
WHEEL_RADIUS_IN = WHEEL_DIAMETER_IN / 2.0
WHEEL_WIDTH_MM = 100.0

# Vertical drop from the wheel axle centreline to the chassis bottom.  The
# CAD chassis sits high enough that the bottom face clears the ground by
# roughly half a wheel diameter (WHEEL_RADIUS_M minus this drop).
WHEEL_AXLE_TO_CHASSIS_BOTTOM_IN = 0.25

# Spacing between the left and right wheel rotation axes (track width).
WHEEL_PARALLEL_AXIS_DISTANCE_IN = 30.744

# Spacing between the front and rear wheel centres (wheelbase).
WHEEL_PERPENDICULAR_CENTER_DISTANCE_IN = 23.619

WHEEL_DIAMETER_M = WHEEL_DIAMETER_IN * METERS_PER_INCH
WHEEL_RADIUS_M = WHEEL_RADIUS_IN * METERS_PER_INCH
WHEEL_WIDTH_M = WHEEL_WIDTH_MM / 1000.0
WHEEL_WIDTH_IN = WHEEL_WIDTH_M / METERS_PER_INCH

WHEEL_AXLE_TO_CHASSIS_BOTTOM_M = (
    WHEEL_AXLE_TO_CHASSIS_BOTTOM_IN * METERS_PER_INCH
)
WHEEL_PARALLEL_AXIS_DISTANCE_M = (
    WHEEL_PARALLEL_AXIS_DISTANCE_IN * METERS_PER_INCH
)
WHEEL_PERPENDICULAR_CENTER_DISTANCE_M = (
    WHEEL_PERPENDICULAR_CENTER_DISTANCE_IN * METERS_PER_INCH
)


# ---------------------------------------------------------------------------
# Chassis box
# ---------------------------------------------------------------------------
# Length and width are drawing inches; the height is the measured 170 mm box.
# The box bottom sits WHEEL_AXLE_TO_CHASSIS_BOTTOM_M BELOW the wheel-axle
# plane (that constant is the measured vertical drop from the axle
# centreline down to the chassis bottom), so CHASSIS_CENTER_Z_M is measured
# from that plane.
CHASSIS_LENGTH_IN = 19.685
CHASSIS_WIDTH_IN = 11.811
CHASSIS_HEIGHT_MM = 170.0

CHASSIS_LENGTH_M = CHASSIS_LENGTH_IN * METERS_PER_INCH
CHASSIS_WIDTH_M = CHASSIS_WIDTH_IN * METERS_PER_INCH
CHASSIS_HEIGHT_M = CHASSIS_HEIGHT_MM / 1000.0
CHASSIS_HEIGHT_IN = CHASSIS_HEIGHT_M / METERS_PER_INCH

# Box dimensions in URDF ``size`` order (x, y, z) [m].
CHASSIS_SIZE_M = (CHASSIS_LENGTH_M, CHASSIS_WIDTH_M, CHASSIS_HEIGHT_M)

# Height of the chassis bottom above the ground plane [m].
CHASSIS_GROUND_CLEARANCE_M = (
    WHEEL_RADIUS_M - WHEEL_AXLE_TO_CHASSIS_BOTTOM_M
)

# Chassis centre height above the wheel-axle plane [m].
CHASSIS_CENTER_Z_M = (
    CHASSIS_HEIGHT_M / 2.0 - WHEEL_AXLE_TO_CHASSIS_BOTTOM_M
)


# ---------------------------------------------------------------------------
# Suspension
# ---------------------------------------------------------------------------
# The left and right wheel assemblies share a differential pivot, so the
# chassis height follows the average of the two sides.
SUSPENSION_TYPE = "differential"
