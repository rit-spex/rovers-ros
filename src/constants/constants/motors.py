"""Motor constants for the SPEX rover.

Each wheel is driven by a REV NEO brushless motor through a 48:1 gearbox,
run by a SPARK MAX-style velocity controller.  The simulation models the
drive as a torque-limited velocity source:

- torque ceiling = the geared stall torque (the NEO's linear torque-speed
  curve, :func:`drive_torque`, saturating at stall);
- speed ceiling = the geared free speed.

The arm uses Tinsmith M4230E17B80 harmonic servos on the base, shoulder,
and elbow, and Robotis Dynamixel 218XL037G servos on the wrist and gripper.
The Gazebo wheel and arm joint limits are sized from these values (see
rover_simulation/description/ros2_control.xacro and test_geometry_sync.py),
so keep the numbers and their consumers in sync.
"""

import math

# REV NEO (REV-21-1650) nameplate values.
NEO_STALL_TORQUE_NM = 2.6
NEO_STALL_CURRENT_A = 105.0
NEO_FREE_SPEED_RPM = 5676.0
NEO_FREE_CURRENT_A = 1.8

# Gearbox between the motor and the wheel.
DRIVE_GEARBOX_RATIO = 48.0
DRIVE_GEARBOX_EFFICIENCY = 0.8

# Output-side (wheel) values.
DRIVE_FREE_SPEED_RAD_S = (
    NEO_FREE_SPEED_RPM * (2.0 * math.pi / 60.0) / DRIVE_GEARBOX_RATIO
)
DRIVE_STALL_TORQUE_NM = (
    NEO_STALL_TORQUE_NM * DRIVE_GEARBOX_RATIO * DRIVE_GEARBOX_EFFICIENCY
)


def drive_torque(omega_rad_s: float) -> float:
    """Geared NEO torque [N m] for a wheel speed of ``omega_rad_s``.

    The NEO torque-speed curve is the straight line from stall torque at
    zero speed to zero torque at free speed.  Beyond free speed the curve
    is clamped to zero torque, and the curve is symmetric for reverse.
    """
    magnitude = abs(omega_rad_s)
    if magnitude >= DRIVE_FREE_SPEED_RAD_S:
        return 0.0
    torque = DRIVE_STALL_TORQUE_NM * (
        1.0 - magnitude / DRIVE_FREE_SPEED_RAD_S)
    return math.copysign(torque, omega_rad_s)


# ---------------------------------------------------------------------------
# Arm joint motors
# ---------------------------------------------------------------------------
# Base, shoulder, and elbow use the same harmonic servo.
ARM_TINSMITH_PART_NUMBER = "M4230E17B80"
ARM_TINSMITH_TORQUE_NM = 51.0

# The two wrist axes and the gripper use Robotis Dynamixel servos.
ARM_DYNAMIXEL_PART_NUMBER = "218XL037G"
ARM_DYNAMIXEL_TORQUE_NM = 1.7
ARM_DYNAMIXEL_AXIAL_LOAD_N = 100.0
ARM_DYNAMIXEL_RADIAL_LOAD_N = 280.0

# Joint-space effort ceilings used by the URDF and Gazebo.
ARM_BASE_EFFORT_NM = ARM_TINSMITH_TORQUE_NM
ARM_SHOULDER_EFFORT_NM = ARM_TINSMITH_TORQUE_NM
ARM_ELBOW_EFFORT_NM = ARM_TINSMITH_TORQUE_NM
ARM_WRIST_EFFORT_NM = ARM_DYNAMIXEL_TORQUE_NM
ARM_GRIPPER_EFFORT_NM = ARM_DYNAMIXEL_TORQUE_NM

# Project-level limits.
ARM_MASS_BUDGET_KG = 17.0
ARM_POWER_BUDGET_WH = 200.0
