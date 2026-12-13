"""Joint-index and topic-map validation for helpers.arm_constants.

``ArmJoint`` is the single source of truth for every joint index.  These
tests pin the enum values to ``ARM_JOINTS`` order and pin every index-driven
table to the enum, so a reordering or an accidental hardcoded index fails
here instead of silently swapping two joints on the hardware path.
"""

import pytest

from helpers.arm_constants import (
    ACTION_OUTPUT_RATE_HZ,
    ARM_JOINTS,
    ARM_JOINT_NAMES,
    ARM_MOTOR_MAX_ANG_VEL,
    ARM_MOTOR_PARAMS,
    ArmJoint,
    CONTROL_RATE_HZ,
    CURRENT_ANGLE_TOPICS,
    DT,
    JOINT_CURRENT_TOPICS,
    JOINT_TARGET_TOPICS,
    MECHANICAL_LIMITS,
    MOTOR_INTERPOLATION_TIME_EXPONENT,
    MOTOR_INTERPOLATION_TIME_VALUE,
    MOTOR_JOINT_NAMES,
    MOTOR_PROFILE_MODE,
    TARGET_ANGLE_TOPICS,
    TELEOP_PUBLISH_RATE_HZ,
    TELEOP_WATCHDOG_RATE_HZ,
)

# The five 5-DOF joints, in ARM_JOINT_NAMES order.
MODEL_JOINTS = list(ArmJoint)[:-1]


def test_enum_values_match_the_joint_order():
    """ArmJoint members are the indexes into every joint-ordered table."""
    for joint in ArmJoint:
        assert int(joint) == list(ArmJoint).index(joint)
    assert ARM_JOINTS == tuple(joint.name.lower() for joint in ArmJoint)
    assert ARM_JOINT_NAMES == ARM_JOINTS[:-1]
    assert tuple(
        joint.name.lower() for joint in MODEL_JOINTS) == ARM_JOINT_NAMES


def test_enum_members_have_the_expected_values():
    """Pin the wire-visible values so a rename cannot shift a joint."""
    assert int(ArmJoint.BASE) == 0
    assert int(ArmJoint.SHOULDER) == 1
    assert int(ArmJoint.ELBOW) == 2
    assert int(ArmJoint.WRIST_BEND) == 3
    assert int(ArmJoint.WRIST_TWIST) == 4
    assert int(ArmJoint.GRIPPER) == 5


def test_topic_maps_are_keyed_by_the_same_indexes():
    """Hardware and model topic maps must agree on every joint index."""
    for joint in ArmJoint:
        name = joint.name.lower()
        assert CURRENT_ANGLE_TOPICS[joint] == JOINT_CURRENT_TOPICS[name]
        assert TARGET_ANGLE_TOPICS[joint] == JOINT_TARGET_TOPICS[name]
        assert MOTOR_JOINT_NAMES[joint] == name


def test_per_joint_tables_follow_the_enum_order():
    """Motor params, speed caps, and 5-DOF limits line up with the enum."""
    assert len(ARM_MOTOR_PARAMS) == len(list(ArmJoint))
    assert len(ARM_MOTOR_MAX_ANG_VEL) == len(list(ArmJoint))
    assert len(MECHANICAL_LIMITS) == len(ARM_JOINT_NAMES)
    for joint in ArmJoint:
        assert ARM_MOTOR_PARAMS[joint].ticks_per_rad != 0.0
        assert ARM_MOTOR_MAX_ANG_VEL[joint] > 0.0


def test_model_limits_line_up_with_model_joint_names():
    """MECHANICAL_LIMITS[ArmJoint.X] is the limit of joint named X."""
    for joint in MODEL_JOINTS:
        low, high = MECHANICAL_LIMITS[joint]
        assert low < high


def test_gripper_is_not_part_of_the_five_dof_model():
    """The gripper has no 5-DOF limits or locks; it is hardware-only."""
    assert ArmJoint.GRIPPER not in MODEL_JOINTS
    with pytest.raises(IndexError):
        MECHANICAL_LIMITS[ArmJoint.GRIPPER]


def test_aliases_refer_to_the_enum():
    """The legacy index aliases are the enum members themselves."""
    from helpers.arm_constants import (  # noqa: F401
        BASE,
        ELBOW,
        SHOULDER,
        WRIST_BEND,
        WRIST_TWIST,
    )
    assert BASE is ArmJoint.BASE
    assert SHOULDER is ArmJoint.SHOULDER
    assert ELBOW is ArmJoint.ELBOW
    assert WRIST_BEND is ArmJoint.WRIST_BEND
    assert WRIST_TWIST is ArmJoint.WRIST_TWIST


def test_control_rates_come_from_one_source():
    """Every producer and the write path share the same control period."""
    assert DT == pytest.approx(1.0 / CONTROL_RATE_HZ)
    assert TELEOP_PUBLISH_RATE_HZ == CONTROL_RATE_HZ
    assert ACTION_OUTPUT_RATE_HZ == CONTROL_RATE_HZ
    # The teleop watchdog is a liveness check, not a second control clock.
    assert TELEOP_WATCHDOG_RATE_HZ < CONTROL_RATE_HZ


def test_open_can_joints_use_ip_mode_at_the_control_rate():
    """The OpenCAN drives interpolate over slightly more than one period."""
    assert MOTOR_PROFILE_MODE == 7  # CiA 402 Interpolated Position
    period = (MOTOR_INTERPOLATION_TIME_VALUE
              * 10.0 ** MOTOR_INTERPOLATION_TIME_EXPONENT)
    # The stream runs every DT, but the drive's period must be larger so a
    # jittery or dropped frame cannot empty the interpolation buffer.
    assert period == pytest.approx(1.25 * DT)
    assert period > DT
