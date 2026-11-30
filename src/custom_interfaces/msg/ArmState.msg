# Arm state snapshot supplied by arm_master_node with every authorized pose.
# limit_mode uses the ArmLimitMode values from helpers.arm_constants.
# locked_joints is one flag per joint in ARM_JOINT_NAMES order, already
# adjusted for the active action/resting overrides.
uint8 limit_mode
bool[5] locked_joints
bool planar
bool flipped
