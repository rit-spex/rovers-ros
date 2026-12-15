"""Resting collapse/restore engine for the arm action driver.

``RestingEngine`` wraps the pure ``RestingController`` state machine and
owns the driver-side orchestration: admission checks, torque events, the
restore handoff, and the target/pose glue.
"""

import time

from helpers.arm_constants import (
    ACTION_ACTIVE_IDLE,
    ACTION_ACTIVE_RESTING,
    ACTION_MOVE_SPEED_RAD_S,
    DT,
    ELBOW,
    RESTING_FEEDBACK_TIMEOUT_SEC,
    RESTING_PUSH_RATE,
    SHOULDER,
)

from arm_action_driver.resting_controller import (
    format_deg,
    inferred_resting_entry,
    joint_label,
)


class RestingEngine:
    """Drive the resting collapse, de-torque, and restore sequence."""

    def __init__(self, host, config):
        """Bind the engine to its host and create the resting controller."""
        self.host = host
        self.controller = config.controller_class(
            crouch=config.crouch_target,
            move_speed=ACTION_MOVE_SPEED_RAD_S,
            push_speed=RESTING_PUSH_RATE)
        self._last_phase = self.controller.phase

    def begin(self, config, command=None, adopted=False):
        """Start the resting collapse/restore engine."""
        host = self.host
        inferred = inferred_resting_entry(
            adopted, host.measured, host.latches.torque_intent)
        if config.requires_planar and not host.planar:
            if not (config.planar_except_inferred and inferred):
                host.reject(
                    f"{config.name} blocked: planar mode is required")
                return
        if host.locked[SHOULDER] or host.locked[ELBOW]:
            host.reject(
                f"{config.name} blocked: shoulder or elbow is locked")
            return
        if not inferred and not host.enabled:
            host.reject(f"{config.name} blocked: the arm is disabled")
            return

        if not self.controller.begin_collapse():
            host.reject(f"{config.name} blocked: sequence already running")
            return
        # Resting is a new action; do not let a paused move's remembered
        # target resume after the restore.
        host.move.state.reset()
        host.move.completed_hold = None

        if inferred:
            self.controller.abort(
                "Resting mode inferred from startup pose")
            host.latches.set_torque(False)
            host.get_logger().info(
                "Resting inferred from startup pose; torque stays off")
        else:
            host.latches.set_torque(True)
            host.get_logger().info("Resting collapse started")

        host.active = ACTION_ACTIVE_RESTING
        host.publish_active()
        host.publish_latches()

    def repeat(self, config, command=None):
        """Abort a collapse or start a restore on a repeat press."""
        controller = self.controller
        if controller.phase in (controller.PHASE_COLLAPSED,
                                controller.PHASE_HOLD):
            if not self.host.enabled:
                self.host.reject(
                    "Resting restore blocked: the arm is disabled")
                return
            if controller.request_restore():
                self.host.latches.set_torque(True)
                self.host.get_logger().info("Resting restore started")
        elif controller.active:
            controller.abort("Resting sequence aborted by operator")
            self.host.get_logger().warning("Resting sequence aborted")

    def release(self, config):
        """Resting has no release command; a repeat toggles it instead."""

    def stop(self, config):
        """Abort the resting sequence and release target ownership."""
        self.controller.stop()
        self.host.publish_hold()
        # Leaving torque off after an E-stop/cancel would make an idle arm
        # limp.  The master gates the hardware level; request torque back on.
        self.host.latches.set_torque(True)
        self.host.active = ACTION_ACTIVE_IDLE
        self.host.publish_active()

    def step(self, config):
        """Advance the resting state machine by one control cycle."""
        host = self.host
        controller = self.controller
        now = time.monotonic()
        fresh = [
            now - received_at <= RESTING_FEEDBACK_TIMEOUT_SEC
            for received_at in host.measured_at
        ]
        previous_phase = controller.phase
        target, max_step, events = controller.update(
            host.measured, DT, feedback_fresh=fresh, enabled=host.enabled)
        if controller.phase != previous_phase:
            self._log_phase(previous_phase, controller)
        for event in events:
            self.handle_event(config, event)

        if controller.phase == controller.PHASE_TORQUE_ON \
                and host.torque_state and all(fresh):
            controller.torque_confirmed()

        if target is None:
            host.publish_hold()
        else:
            speed = ACTION_MOVE_SPEED_RAD_S
            if max_step is not None:
                steps = (max_step if isinstance(max_step, (list, tuple))
                         else [max_step])
                speed = min(speed, max(float(step) for step in steps) / DT)
            host.publish_pose(target, speed)

        if controller.phase == controller.PHASE_DONE:
            self.finish_restore()

    def _log_phase(self, previous_phase, controller):
        """Log a resting phase transition with the active joint details."""
        phase = controller.phase
        detail = ""
        joint = controller._push_joint
        if (joint is not None and phase in (
                controller.PHASE_PUSH_SHOULDER,
                controller.PHASE_PUSH_ELBOW,
                controller.PHASE_BACKOFF_SHOULDER,
                controller.PHASE_BACKOFF_ELBOW)):
            low, high = controller.limits[joint]
            target = (
                controller._push_target
                if phase in controller._PUSH_PHASES
                else controller._backoff_target)
            measured = controller._reference[joint] \
                if controller._reference is not None else float("nan")
            detail = (
                f" [{joint_label(joint)}] reference="
                f"{format_deg(measured)}, target="
                f"{format_deg(target) if target is not None else 'none'}, "
                f"resting_limits=[{format_deg(low)}, {format_deg(high)}]")
        self.host.get_logger().info(
            f"Resting phase: {previous_phase} -> {phase}{detail}")

    def handle_event(self, config, event):
        """Apply one transition event from the resting controller."""
        host = self.host
        if event == "torque_off":
            host.latches.set_torque(False)
            host.get_logger().info("Resting: collapsed, torque removed")
        elif event == "torque_on":
            host.latches.set_torque(True)
            host.get_logger().info("Resting: restoring torque")
        elif event.startswith("abort:"):
            host.reject(event[len("abort:"):])

    def finish_restore(self):
        """Return ownership after the restore completes."""
        self.host.active = ACTION_ACTIVE_IDLE
        self.host.latches.torque_intent = True
        self.host.publish_active()
        self.host.publish_latches()
        self.host.get_logger().info("Resting restore complete")
