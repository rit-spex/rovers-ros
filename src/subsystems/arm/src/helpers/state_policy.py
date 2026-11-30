"""Authoritative limit-mode and joint-lock policy for arm_master_node.

The master owns this state.  It decides which limit set is active, keeps the
operator's joint locks, and sends both to the safety limits node with every
pose.
The route planner is only a consumer: it subscribes to the master's published
state and plans its IK against the same bounds, but never applies them.

This port keeps the policy free of forward-kinematics imports: the master
computes the measured end-effector octant from its FK model and passes it
into inference and mode transitions.  The policy owns the octant exit-lock
rules and the resulting mode choice.

Typing is deliberately not part of this class: it is a control source with
no limit set or lock policy of its own.

Pure library: no ROS imports.  The node publishes the state; this class owns
the transitions and the queries.
"""

import math

from helpers.arm_constants import (
    ACTION_ACTIVE_ZENITH,
    BACK_HIGH,
    BACK_LOW,
    FRONT_LOW,
    OCTANT_PLANAR_ALLOWED,
    OCTANT_PLANAR_EXIT_LOCK,
    OCTANT_PLANAR_FLIPPED_ALLOWED,
    ArmJoint,
    ArmLimitMode,
    PICK_AND_PLACE_FLIPPED_LIMITS,
    PICK_AND_PLACE_LIMITS,
    PLANAR_LIMITS,
)
from helpers.limit_policy import limit_mode_limits

# Modes a pose can be inferred into at startup from its joint angles alone.
_INFERENCE_LIMITS = (
    (ArmLimitMode.PNP_NORMAL, PICK_AND_PLACE_LIMITS),
    (ArmLimitMode.PNP_FLIPPED, PICK_AND_PLACE_FLIPPED_LIMITS),
    (ArmLimitMode.PLANAR, PLANAR_LIMITS),
)

# Joint limits are inclusive.  A measured angle can land a few ULPs past a
# limit after the radians <-> ticks conversion (for example a wrist twist
# reported at exactly +45 deg), and a raw <= comparison then refuses a legal
# pose.  Compare with a small angular margin so boundary poses are accepted.
LIMIT_FIT_TOLERANCE_RAD = math.radians(0.05)


class ArmPolicy:
    """Own the active limit mode, the observed side, and the joint locks."""

    def __init__(self):
        """Create the default operator policy."""
        self.planar = False
        self.flipped = False
        # Start with every joint free.  Locks are an explicit operator
        # action; the rover never invents a hidden startup lock policy.
        self.locked = [False, False, False, False, False]
        self._inferred = False

    # ------------------------------------------------------------------
    # Queries
    # ------------------------------------------------------------------

    def mode(self):
        """Return the limit mode the planner and safety limits node use."""
        if self.planar:
            if self.flipped:
                return ArmLimitMode.PLANAR_FLIPPED
            return ArmLimitMode.PLANAR
        if self.flipped:
            return ArmLimitMode.PNP_FLIPPED
        return ArmLimitMode.PNP_NORMAL

    def limits(self):
        """Return the per-joint planner limits for the active mode."""
        return limit_mode_limits(self.mode())

    def operator_lock_mask(self):
        """Return the operator's lock bitmask, ignoring action overrides."""
        mask = 0
        for index, locked in enumerate(self.locked):
            if locked:
                mask |= 1 << index
        return mask

    @property
    def inferred(self):
        """Return True once startup mode inference has run."""
        return self._inferred

    def effective_locks(self, active, zenith_region=False):
        """Return the lock flags the safety limits node must enforce now.

        Operator locks are absolute and are never released by an action.
        Zenith additionally locks the wrist twist so the straight-up pose
        cannot swivel, and the observed zenith region locks the base so
        rotating the arm around the z-axis cannot drag it out of the
        cylinder.  Resting does not remove any operator lock; a resting
        command that needs a locked shoulder or elbow is rejected by the
        admission path instead.
        """
        locks = list(self.locked)
        if active == ACTION_ACTIVE_ZENITH:
            locks[ArmJoint.WRIST_TWIST] = True
        if active == ACTION_ACTIVE_ZENITH or zenith_region:
            locks[ArmJoint.BASE] = True
        return locks

    # ------------------------------------------------------------------
    # Startup inference and side settling
    # ------------------------------------------------------------------

    def sync(self, angles, octant=None):
        """Infer the initial mode once all measured angles are available."""
        if self._inferred or not self._valid(angles):
            return False
        self._inferred = True
        self._infer_mode(angles, octant)
        return True

    def settle_side(self, angles):
        """Update the side from the achieved pose after an action ends."""
        if not self._valid(angles):
            return
        if self._fits(PICK_AND_PLACE_FLIPPED_LIMITS, angles):
            self.flipped = True
        elif self._fits(PICK_AND_PLACE_LIMITS, angles):
            self.flipped = False

    @staticmethod
    def _valid(angles):
        """Return True when a complete, finite five-joint pose is available."""
        return (angles is not None and len(angles) == 5
                and all(math.isfinite(float(a)) for a in angles))

    def _infer_mode(self, angles, octant=None):
        """Pick the limit mode that best fits the measured pose.

        With an octant, the new-arm-4 rules take precedence: a pose in a
        restricted octant starts planar when possible, and the other octants
        prefer the matching Pick-and-Place side.
        """
        if octant is not None:
            normal_fits = self._fits(PICK_AND_PLACE_LIMITS, angles)
            flipped_fits = self._fits(
                PICK_AND_PLACE_FLIPPED_LIMITS, angles)
            planar_possible = self._fits(PLANAR_LIMITS, angles)

            if planar_possible and octant in OCTANT_PLANAR_EXIT_LOCK:
                self.planar = True
                self.flipped = octant in OCTANT_PLANAR_FLIPPED_ALLOWED
                return
            if octant == FRONT_LOW and normal_fits:
                self.planar = False
                self.flipped = False
                return
            if octant in (BACK_HIGH, BACK_LOW) and flipped_fits:
                self.planar = False
                self.flipped = True
                return
            if normal_fits:
                self.planar = False
                self.flipped = False
                return
            if flipped_fits:
                self.planar = False
                self.flipped = True
                return
            if planar_possible and (
                    octant in OCTANT_PLANAR_ALLOWED
                    or octant in OCTANT_PLANAR_FLIPPED_ALLOWED):
                self.planar = True
                self.flipped = octant in OCTANT_PLANAR_FLIPPED_ALLOWED
                return

        for mode, limits in _INFERENCE_LIMITS:
            if self._fits(limits, angles):
                self.planar = mode in (
                    ArmLimitMode.PLANAR, ArmLimitMode.PLANAR_FLIPPED)
                self.flipped = mode == ArmLimitMode.PNP_FLIPPED
                return

        errors = [
            (self._limit_excursion(angles, limits), mode)
            for mode, limits in _INFERENCE_LIMITS
        ]
        _, mode = min(errors, key=lambda item: item[0])
        self.planar = mode in (
            ArmLimitMode.PLANAR, ArmLimitMode.PLANAR_FLIPPED)
        self.flipped = mode == ArmLimitMode.PNP_FLIPPED

    @staticmethod
    def _fits(limits, angles):
        """Return True when every angle is inside ``limits``.

        The limits are inclusive; allow a small margin so an encoder value
        that rounds just past a hard stop is still treated as legal.
        """
        return all(
            lo - LIMIT_FIT_TOLERANCE_RAD
            <= angle
            <= hi + LIMIT_FIT_TOLERANCE_RAD
            for angle, (lo, hi) in zip(angles, limits)
        )

    @staticmethod
    def _limit_excursion(angles, limits):
        """Return the squared distance from ``angles`` to ``limits``."""
        return sum(
            max(lo - angle, 0.0, angle - hi) ** 2
            for angle, (lo, hi) in zip(angles, limits)
        )

    # ------------------------------------------------------------------
    # Mode transitions
    # ------------------------------------------------------------------

    @staticmethod
    def _planar_exit_allowed(octant):
        """Return True when the measured octant may leave planar mode."""
        return octant is None or octant not in OCTANT_PLANAR_EXIT_LOCK

    def set_pnp_normal(self, angles, octant=None):
        """Select normal Pick-and-Place limits when the arm fits them."""
        if self.planar and not self._planar_exit_allowed(octant):
            return False, (
                "Normal unavailable: restricted octant requires planar")
        if not self._can_set(PICK_AND_PLACE_LIMITS, angles):
            return False, "Normal unavailable: pose is outside normal limits"
        self.planar = False
        self.flipped = False
        return True, ""

    def toggle_flipped(self, angles, octant=None):
        """Toggle the Pick-and-Place side without moving the arm."""
        if self.planar and not self._planar_exit_allowed(octant):
            return False, (
                "Flipped unavailable: restricted octant requires planar")
        if self.flipped:
            if not self._can_set(PICK_AND_PLACE_LIMITS, angles):
                return False, (
                    "Normal unavailable: pose is outside normal limits")
            self.planar = False
            self.flipped = False
            return True, ""
        if not self._can_set(PICK_AND_PLACE_FLIPPED_LIMITS, angles):
            return False, "Flipped unavailable: pose is outside flipped limits"
        self.planar = False
        self.flipped = True
        return True, ""

    def toggle_planar(self, angles, octant=None):
        """Toggle the base-locked planar modifier."""
        if self.planar:
            if not self._planar_exit_allowed(octant):
                return False, (
                    "Planar locked: restricted octant requires planar")
            if self._can_set(PICK_AND_PLACE_FLIPPED_LIMITS, angles):
                self.planar = False
                self.flipped = True
                return True, ""
            if self._can_set(PICK_AND_PLACE_LIMITS, angles):
                self.planar = False
                self.flipped = False
                return True, ""
            return False, "Planar cannot be exited at this pose"

        if not self._can_set(PLANAR_LIMITS, angles):
            if not self._valid(angles):
                return False, "Planar needs a complete arm pose"
            base_lo, base_hi = PLANAR_LIMITS[0]
            base = angles[0]
            if not (base_lo - LIMIT_FIT_TOLERANCE_RAD
                    <= base <= base_hi + LIMIT_FIT_TOLERANCE_RAD):
                return False, "Planar needs base within +/-1 deg"
            return False, (
                "Planar needs shoulder, elbow and wrists inside the planar "
                "limits")
        self.planar = True
        return True, ""

    def toggle_joint_lock(self, index, active):
        """Toggle one operator joint lock; returns ``(ok, reason)``."""
        if not 0 <= index < len(self.locked):
            return False, "Unknown joint"
        if active == ACTION_ACTIVE_ZENITH and index in (
                ArmJoint.BASE, ArmJoint.WRIST_TWIST):
            return False, "Joint lock blocked: base/twist are locked in zenith"
        self.locked[index] = not self.locked[index]
        return True, ""

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    @classmethod
    def _can_set(cls, limits, angles):
        """Return True when the arm pose is inside the target limits."""
        return cls._valid(angles) and cls._fits(limits, angles)
