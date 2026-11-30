"""Guide action configuration.

``guide_orientation`` is a one-shot discrete action: it snaps the measured
end-effector orientation to the nearest exact axis-aligned pose while keeping
the measured position.  It is not a planner mode, so it still works when the
operator is not touching the SpaceMouse and it never leaves a stale target
behind for the route planner.
"""

from helpers.angles import wrap2pi
from helpers.arm_constants import (
    ACTION_ACTIVE_FLIPPING,
    ACTION_ACTIVE_GUIDE,
    ACTION_ACTIVE_HOMING,
    ACTION_ACTIVE_RESTING,
    ACTION_ACTIVE_ZENITH,
    ORIENTATION_SNAP_OFF_AXIS,
    ORIENTATION_SNAP_THRESHOLD,
    TRACK_ORI_TOL,
    TRACK_POS_TOL,
    ArmLimitMode,
)
from helpers.kinematics.linkage_models import nearest_axis_aligned_rotation
from helpers.kinematics.model import build_arm_solver_object

from arm_action_driver.actions.base import ActionConfiguration


class GuideConfiguration(ActionConfiguration):
    """Snap the measured orientation to the nearest axis-aligned pose."""

    name = "Guide"
    active_value = ACTION_ACTIVE_GUIDE
    trigger_commands = ("guide_orientation",)
    blocked_reasons = {
        ACTION_ACTIVE_HOMING: "Guide blocked: homing is active",
        ACTION_ACTIVE_FLIPPING: "Guide blocked: a flip is active",
        ACTION_ACTIVE_ZENITH: "Guide blocked: zenith is active",
        ACTION_ACTIVE_RESTING: "Guide blocked: resting is active",
    }

    def __init__(self):
        """Create the FK model and IK solver used to build the snap pose."""
        self._model, self._solver = build_arm_solver_object()

    def target_or_reason(self, driver):
        """Return the snapped target, or why the pose cannot be guided."""
        if driver.limit_mode == ArmLimitMode.RESTING:
            return None, "Guide blocked: resting mode is active"
        angles = list(driver.measured)
        frame = self._model.solve_forward_kinematics(angles)
        snapped = nearest_axis_aligned_rotation(
            frame.rotation_matrix(),
            ORIENTATION_SNAP_THRESHOLD, ORIENTATION_SNAP_OFF_AXIS)
        if snapped is None:
            return None, "Guide unavailable: orientation is not aligned enough"
        desired = frame.with_rotation(snapped)
        self._solver.joint_limits = driver.action_limits(self)
        target, _, _, _ = self._solver.solve(
            angles, desired,
            start_pos_tol=TRACK_POS_TOL, start_ori_tol=TRACK_ORI_TOL)
        return [wrap2pi(float(angle)) for angle in target], None

    def target(self, driver):
        """Return the snapped target; raise if the pose cannot be guided."""
        target, reason = self.target_or_reason(driver)
        if target is None:
            raise RuntimeError(reason)
        return target
