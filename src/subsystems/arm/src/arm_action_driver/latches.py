"""Resting and torque hardware latch publishing.

``RestingLatches`` owns the driver's two hardware latch levels and their
refresh cadence.  It is not part of the resting action state machine: the
driver updates it every cycle, including while idle, and it classifies the
startup pose once so an already-resting arm does not re-energize its motors.
"""

from helpers.arm_constants import (
    ACTION_ACTIVE_IDLE,
    RESTING_LATCH_REFRESH_SEC,
)
from helpers.regions import is_resting_pose


class RestingLatches:
    """Own the resting/torque latch state and periodic publishing."""

    def __init__(self, host):
        """Bind the latches to their host node."""
        self.host = host
        self.torque_intent = True
        self.startup_pose_checked = False
        self.latch_at = 0.0

    def set_torque(self, enabled):
        """Set the torque intent and publish it immediately."""
        self.torque_intent = bool(enabled)
        self.host.publish_torque(self.torque_intent)

    def update(self, now):
        """Classify the startup pose once, then refresh the latches."""
        host = self.host
        fresh = getattr(host, "feedback_fresh", lambda: True)()
        if not self.startup_pose_checked and host.initialized() and fresh:
            self.startup_pose_checked = True
            if host.active == ACTION_ACTIVE_IDLE \
                    and is_resting_pose(host.measured):
                self.torque_intent = False
        if now - self.latch_at >= RESTING_LATCH_REFRESH_SEC:
            self.latch_at = now
            self.publish()

    def publish(self):
        """Publish the torque request level."""
        host = self.host
        if self.startup_pose_checked:
            host.publish_torque(self.torque_intent)
