"""Static contract checks for the arm stack.

These tests do not exercise motion.  They guard the single-writer and topic
ownership rules that are easy to break by adding one publisher in the wrong
node.
"""

from pathlib import Path

from helpers import arm_constants


ROOT = Path(__file__).resolve().parents[1] / "src"


def _source(package, module):
    return (ROOT / package / f"{module}.py").read_text()


def test_action_driver_does_not_publish_hardware_or_authorized_topics():
    source = _source("arm_action_driver", "arm_action_driver_node")

    assert "ARM_TORQUE_ENABLED_TOPIC" not in source
    assert "ARM_RESTING_TOPIC" not in source
    assert "JOINT_TARGET_TOPICS" not in source
    assert "ARM_JOINTS_POSE_TOPIC" not in source


def test_route_planner_is_only_a_producer():
    source = _source("arm_route_planner", "arm_route_planner_node")

    assert "ARM_JOINTS_REQUEST_TOPIC" in source
    assert "ARM_JOINTS_POSE_TOPIC" not in source
    assert "JOINT_TARGET_TOPICS" not in source
    assert "ARM_STATE/LIMIT_MODE" not in source
    assert "ARM_STATE/LOCKED_JOINTS" not in source
    assert "ARM_TORQUE_ENABLED_TOPIC" not in source


def test_safety_limits_does_not_publish_authorized_pose_or_gripper():
    source = _source("arm_safety_limits", "arm_safety_limits_node")

    assert "__pose_publisher" not in source
    assert 'JOINT_TARGET_TOPICS["gripper"]' not in source


def test_master_owns_policy_pose_and_hardware_level_publishers():
    source = _source("arm_master", "arm_master_node")

    assert "ARM_JOINTS_POSE_TOPIC" in source
    assert "ARM_TORQUE_ENABLED_TOPIC" in source
    assert "ARM_RESTING_TOPIC" in source
    assert "ARM_FLIPPED_TOPIC" in source
    assert "ACTION_ADMIT_TOPIC" in source


def test_action_admission_and_side_topics_are_defined():
    assert arm_constants.ACTION_ADMIT_TOPIC == "/ARM/ACTION/ADMIT"
    assert arm_constants.ARM_FLIPPED_TOPIC == "/ARM/STATE/FLIPPED"
    assert arm_constants.ARM_ACTION_TORQUE_REQUEST_TOPIC == (
        "/ARM/ACTION/TORQUE_REQUEST")


def test_safety_acceleration_ceiling_is_per_joint():
    assert len(arm_constants.SAFETY_MAX_ACCEL_RAD_S2) == len(
        arm_constants.ARM_JOINT_NAMES)
    assert all(value > 0.0
               for value in arm_constants.SAFETY_MAX_ACCEL_RAD_S2)
