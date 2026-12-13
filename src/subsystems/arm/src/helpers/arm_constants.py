"""Shared arm constants.

This module is being grown incrementally.  It currently contains the joint
naming, topic names, motor calibration, limits, gripper constants,
safety-limits policy, and SpaceMouse input shaping needed by the implemented
arm nodes.  Future arm features should extend this file rather than defining
duplicate constants in their own modules.
"""

from __future__ import annotations

import math
from enum import IntEnum
from typing import NamedTuple

from constants import geometry
from constants.CAN_constants import CAN_MESSAGE_IDS


# =============================================================================
# Joints and ROS topics
# =============================================================================

ARM_JOINTS = (
    "base",
    "shoulder",
    "elbow",
    "wrist_bend",
    "wrist_twist",
    "gripper",
)
# Joints in the 5-DOF model; the gripper is tracked separately.
ARM_JOINT_NAMES = ARM_JOINTS[:-1]


class ArmJoint(IntEnum):
    """Canonical joint indexes, matching ``ARM_JOINTS`` order.

    This is the single source of truth for every joint index in the arm
    stack: the 5-DOF model, the hardware motor tables, the target/feedback
    topic maps, and the per-joint policies all index with these members.
    ``int(ArmJoint.SHOULDER)`` is 1, the shoulder's position in
    ``ARM_JOINTS``/``ARM_JOINT_NAMES``.

    Members:
        BASE: Turntable.
        SHOULDER: Shoulder pitch.
        ELBOW: Elbow pitch.
        WRIST_BEND: Wrist bend.
        WRIST_TWIST: Wrist twist.
        GRIPPER: End-effector gripper (hardware only, not in the 5-DOF
            model or the lock list).
    """

    BASE = 0
    SHOULDER = 1
    ELBOW = 2
    WRIST_BEND = 3
    WRIST_TWIST = 4
    GRIPPER = 5


# Aliases so 5-DOF code can index joint lists without spelling the enum
# class each time.  ``ArmJoint`` is the single source of truth.
BASE = ArmJoint.BASE
SHOULDER = ArmJoint.SHOULDER
ELBOW = ArmJoint.ELBOW
WRIST_BEND = ArmJoint.WRIST_BEND
WRIST_TWIST = ArmJoint.WRIST_TWIST

JOINT_TARGET_TOPICS = {
    name: f"/ARM/JOINT/TARGET_{name.upper()}" for name in ARM_JOINTS
}
JOINT_CURRENT_TOPICS = {
    name: f"/ARM/JOINT/CURRENT_{name.upper()}" for name in ARM_JOINTS
}

# Live telemetry is only available for the three OpenCAN joints.  The units
# are raw CiA 402 per-mille values; the gravity model converts them with the
# calibrated raw-per-N m scale.  ``CURRENT_*`` above is the measured joint
# angle, so the motor-current topics use a distinct MOTOR_CURRENT name.
PRIMARY_ARM_JOINTS = (ArmJoint.BASE, ArmJoint.SHOULDER, ArmJoint.ELBOW)
PRIMARY_JOINT_NAMES = tuple(
    ARM_JOINTS[int(joint)] for joint in PRIMARY_ARM_JOINTS)
JOINT_TORQUE_TOPICS = {
    name: f"/ARM/JOINT/TORQUE_{name.upper()}"
    for name in PRIMARY_JOINT_NAMES
}
JOINT_MOTOR_CURRENT_TOPICS = {
    name: f"/ARM/JOINT/MOTOR_CURRENT_{name.upper()}"
    for name in PRIMARY_JOINT_NAMES
}

ESTOP_TOPIC = "/ESTOP"
# The global rover master (main/master_node.py) owns the arm enable level.
# arm_master_node consumes it for readiness but never publishes it.
ARM_ENABLED_TOPIC = "/ARM/STATE/ENABLED"

# Arm-wide motion readiness.  True only when the arm is enabled, OpenCAN
# torque is on, every measured joint has fresh feedback, and there is no
# E-stop.  The safety limits node writes nothing while this is false.
ARM_READY_TOPIC = "/ARM/READY"

# Safety limits input.  arm_master_node is the only publisher: it selects the
# authorized producer pose and forwards it as an ArmJointsRequest (pose plus
# the authoritative ArmState that selects the node's limit and lock policy).
# The source string is provenance only.
ARM_JOINTS_POSE_TOPIC = "/ARM/JOINTS/POSE"
# Safety limits response: the request actually written after limits,
# locks, and slew.
# The source is copied from the active request so consumers can tell which
# producer it belongs to.
ARM_JOINTS_BOUNDED_POSE_TOPIC = "/ARM/JOINTS/BOUNDED_POSE"
ARM_POSE_SOURCE_ROUTE_PLANNER = "route_planner"
ARM_POSE_SOURCE_ACTION_DRIVER = "action_driver"
ARM_POSE_SOURCE_COBOT = "cobot"
ARM_POSE_SOURCE_CALIBRATION = "calibration"


# Producer pose input to arm_master_node.  Every producer publishes an
# ArmJointsPose and stamps source with its identity on this single topic; the
# master is the sole arbiter and adds the authoritative ArmState on
# ARM_JOINTS_POSE_TOPIC.
ARM_JOINTS_REQUEST_TOPIC = "/ARM/JOINTS/REQUEST"

# Basestation/operator commands.  The master routes each semantic command to
# the node that owns it.
ARM_COMMAND_TOPIC = "/ARM/COMMAND"
# Basestation toggle for compliant manual guidance.  The master owns the
# TELEOP <-> COBOT transition.
COBOT_TOGGLE_COMMAND = "cobot"
# Basestation toggles for automatic typing and gravity calibration.
TYPING_TOGGLE_COMMAND = "typing"
CALIBRATION_TOGGLE_COMMAND = "calibration"
END_EFFECTOR_COMMANDS = {
    "gripper_up",
    "gripper_down",
    "fire_solenoid",
}

# Control ownership.  The master is the sole writer of the state topic and
# the only consumer of requests.
ARM_CONTROL_REQUEST_TOPIC = "/ARM/CONTROL/REQUEST"
ARM_CONTROL_SOURCE_TOPIC = "/ARM/STATE/CONTROL_SOURCE"


class ArmControlSource(IntEnum):
    """Which source currently owns arm motion.

    ``AUTO`` is the autonomous auto-pick source.  ``TELEOP`` keeps wire
    value 1 and ``AUTO`` keeps wire value 2.  ``ACTION_DRIVER`` is reported
    while an action owns the arm; it cannot be requested through
    ``/ARM/CONTROL/REQUEST`` because actions claim motion on
    ``/ARM/ACTION/ACTIVE``.  ``COBOT`` is the compliant-guidance owner and
    ``CALIBRATION`` is the offline gravity-model pose sequencer.
    """

    NONE = 0
    TELEOP = 1
    AUTO = 2
    TYPING = 3
    ACTION_DRIVER = 4
    COBOT = 5
    CALIBRATION = 6


# The master owns the limit mode and joint locks.  It handles these commands
# and sends the resulting state to the safety limits node with every pose.
GATE_COMMANDS = {
    "pnp_normal",
    "normal",
    "planar",
    "toggle_planar",
    "toggle_flipped",
    "flipped",
}
GATE_LOCK_COMMAND_PREFIX = "toggle_joint_lock:"


def is_gate_command(command):
    """Return True when the safety-limits policy owns ``command``."""
    return (command in GATE_COMMANDS
            or command.startswith(GATE_LOCK_COMMAND_PREFIX))


# Policy state published by the master.  The planner and action driver only
# consume these values so they can plan against the same bounds the safety
# limits node enforces.
ARM_LIMIT_MODE_TOPIC = "/ARM/STATE/LIMIT_MODE"
# std_msgs/UInt8MultiArray: locked joint indices in ARM_JOINT_NAMES order.
ARM_LOCKED_JOINTS_TOPIC = "/ARM/STATE/LOCKED_JOINTS"
ARM_PLANAR_TOPIC = "/ARM/STATE/PLANAR"
# Authoritative side.  The action driver must consume this instead of
# inferring the side from measured angles.
ARM_FLIPPED_TOPIC = "/ARM/STATE/FLIPPED"
# Observed zenith-region flag.  True whenever the measured pose is in the
# straight-up cylinder around the base z-axis, not only while the zenith
# action is active.  The master also locks the base while this is true.
ARM_ZENITH_TOPIC = "/ARM/STATE/ZENITH"

# Master admission for the currently active action.  The action driver may
# enter its active state on a direct command but must not publish a moving
# pose until the master admits it (Int8 action state, 0 = not admitted).
ACTION_ADMIT_TOPIC = "/ARM/ACTION/ADMIT"

# Basestation error stream shared by the master, planner, and action driver.
# UInt32 packs (sequence << 16) | (code << 8) | arg; the reason travels on a
# separate String topic so the GUI can show the original rejection text.
# The master publishes gate rejections; the planner publishes teleop stalls;
# the action driver publishes invalid action commands.
ARM_ERROR_TOPIC = "/ARM/STATE/ERROR"
ARM_ERROR_REASON_TOPIC = "/ARM/STATE/ERROR_REASON"
ARM_ERROR_UNKNOWN_COMMAND = 22
ARM_ERROR_REJECTED = 23


# Teleop input and the arbitrated output are separate topics.  The teleop
# node publishes TELEOP_VELOCITY_TOPIC; the master forwards it to
# VELOCITY_TOPIC only while teleop owns the arm, so the planner never needs
# to know which source produced the command.
TELEOP_VELOCITY_TOPIC = "/ARM/TELEOP/CMD_VELOCITY"
VELOCITY_TOPIC = "/ARM/CMD_VELOCITY"

# A fired solenoid is an event, not a target state: one message sends one
# strike, and the Teensy retracts the solenoid on its own.
FIRE_SOLENOID_TOPIC = "/ARM/HARDWARE/FIRE_SOLENOID"
# Explicit CiA 402 fault-reset request.  `true` starts one reset sequence;
# `false` only re-arms the edge latch.
ARM_FAULT_RESET_TOPIC = "/ARM/HARDWARE/FAULT_RESET"

# The master owns this topic and forwards only the gripper/solenoid
# commands the end effector executes.
END_EFFECTOR_COMMAND_TOPIC = "/ARM/END_EFFECTOR/COMMAND"
# Internal command sent on a control handover so a held jog stops at once.
END_EFFECTOR_STOP_COMMAND = "stop_jog"


class ArmLimitMode(IntEnum):
    """Limit set the master selects, the safety limits node enforces, and
    the planner uses."""

    PNP_NORMAL = 0
    PNP_FLIPPED = 1
    PLANAR = 2
    PLANAR_FLIPPED = 3
    RESTING = 4
    # Action-driver travel mode: homing, flips, and zenith all use the
    # mechanical/full-range envelope.  The action identity stays in the
    # driver; only this limit mode reaches the safety limits node.
    FULL_RANGE = 5


# Action source values carried by the action driver's internal state.  A
# paused flip is IDLE with a remembered goal inside the action driver, so
# there is no PAUSED value.
ACTION_ACTIVE_IDLE = 0
ACTION_ACTIVE_HOMING = 1
ACTION_ACTIVE_FLIPPING = 2
ACTION_ACTIVE_ZENITH = 3
ACTION_ACTIVE_RESTING = 4
ACTION_ACTIVE_GUIDE = 5

# Action driver state stream consumed by the master.
ACTION_ACTIVE_TOPIC = "/ARM/ACTION/ACTIVE"

# Control-flow cancel signal for the action driver.  A manual control
# takeover publishes this instead of reusing the velocity input topic as an
# implicit cancellation channel.
ARM_ACTION_CANCEL_TOPIC = "/ARM/ACTION/CANCEL"
ARM_ACTION_CANCEL_COMMAND = "cancel"

# Action commands consumed directly by the action driver.  Release commands
# are the key-up events for the hold-to-run actions; home_joint:<n> is a
# prefix.
ACTION_COMMANDS = {
    "flip",
    "flip_release",
    "guide_orientation",
    "hold",
    "home",
    "home_release",
    "homing",
    "stop",
    "zenith",
    "zenith_mode",
    "toggle_zenith",
    "zenith_release",
    "rest",
    "resting",
    "toggle_resting",
}
ACTION_HOME_JOINT_PREFIX = "home_joint:"


def is_action_command(command):
    """Return True when ``command`` belongs to the action driver."""
    return (command in ACTION_COMMANDS
            or command.startswith(ACTION_HOME_JOINT_PREFIX))


# Planner-owned motion controls.  These select IK/teleop behavior; they never
# change the master-owned limit mode, locks, or control ownership.
PLANNER_COMMANDS = {
    "hold",
    "joint_drive",
    "position_drive",
    "stop",
    "sync",
    "sync_target",
    "toggle_orientation_lock",
    "toggle_position_lock",
}


def is_planner_command(command):
    """Return True when the route planner owns ``command``."""
    return command in PLANNER_COMMANDS


# =============================================================================
# Control timing
# =============================================================================

# One control rate for every arm node and the simulation bridge.  Nodes
# publish and advance their ramps at DT; nothing in the arm stack should
# hard-code its own period.
CONTROL_RATE_HZ = 25.0
DT = 1.0 / CONTROL_RATE_HZ  # Arm control period [s], shared by all nodes

# On a cold write path (first pose after construction or reset) a target
# this close to the measured pose is adopted as the ramp reference instead
# of commanding a small move in the opposite direction on the first frame.
# This is a startup alignment only: once the reference is seeded, the
# limiter never follows measured feedback again.
WRITE_PATH_STARTUP_TOL_DEG = 5.0

# Ease the velocity cap as a joint approaches its position limit.  At the
# start of this band the cap is unchanged; at the limit it is halved.  The
# scale only applies while moving toward the limit, so pulling away from a
# limit still gets full speed.
JOINT_LIMIT_SPEED_MARGIN_DEG = 5.0
JOINT_LIMIT_SPEED_MIN_SCALE = 0.5

# Final write-path acceleration ceiling [rad/s^2], per joint in
# ARM_JOINT_NAMES order.  These sit below the drive profile acceleration
# (MOTOR_PROFILE_ACCEL_RAD_S2) so the safety layer, not the drive, owns the
# soft ramp.
SAFETY_MAX_ACCEL_RAD_S2 = [
    math.radians(45.0),  # base
    math.radians(20.0),  # shoulder
    math.radians(45.0),  # elbow
    math.radians(15.0),  # wrist bend
    math.radians(15.0),  # wrist twist
]

# Zero every teleop axis when the consolidated SpaceMouse sample has not
# refreshed for this long.  The basestation republishes axes every cycle so
# a dead link can be told apart from a held stick.
TELEOP_INPUT_TIMEOUT_SEC = 0.5

# Teleop republish rate.  Kept equal to the control rate so the planner does
# not sample a stream at a different cadence than it integrates.
TELEOP_PUBLISH_RATE_HZ = CONTROL_RATE_HZ

# Liveness check only.  The node publishes a zero once when the axes go
# stale; this timer is not a control clock.
TELEOP_WATCHDOG_RATE_HZ = 5.0

# One liveness window for every pose-like stream in the arm path: producer
# poses, the action driver's state heartbeat, and the master's authorized
# pose to the safety limits node.  All are published at the control rate.
POSE_TIMEOUT_SEC = 0.5

# Joint feedback must be this fresh for /ARM/READY.
FEEDBACK_TIMEOUT_SEC = 0.25

# Republish the hardware torque level so a late-starting master still sees it.
TORQUE_STATE_REFRESH_SEC = 1.0

# Backoff before retrying a failed enabled sequence.  The global master also
# republishes the enable level every second, so this mainly shortens recovery
# after a transient SDO loss and lets a successful fault reset re-arm at once.
ENABLE_RETRY_SEC = 0.5

# ---------------------------------------------------------------------------
# Co-bot compliant guidance
# ---------------------------------------------------------------------------
# The co-bot is an admittance layer over the existing position interface.  It
# watches the measured torque, subtracts the calibrated gravity model, and
# moves the commanded joint reference in the direction of the external torque.
COBOT_MAX_JOINT_SPEED_RAD_S = math.radians(10.0)
# Each compliant joint may move this far either side of the pose where the
# mode was entered.  Toggling co-bot off and on re-centres the window on the
# new measured pose.
COBOT_DEFLECTION_LIMIT_RAD = math.radians(30.0)
COBOT_TORQUE_DEADBAND_NM = 1.5
COBOT_TORQUE_FILTER_HZ = 5.0
COBOT_ADMITTANCE_GAIN_RAD_S_PER_NM = math.radians(2.0)
COBOT_TORQUE_TIMEOUT_SEC = 0.5
# A brief readiness/feedback gap should hold the pose, not latch co-bot off.
COBOT_READY_GRACE_SEC = 0.5
COBOT_MAX_EXTERNAL_TORQUE_NM = 20.0
COBOT_MODEL_FILE = "config/gravity_model.yaml"

# Scripted calibration poses run through the normal master/safety path too.
CALIBRATION_MAX_JOINT_SPEED_RAD_S = math.radians(10.0)
CALIBRATION_DWELL_SEC = 2.0
CALIBRATION_ANGLE_TOL_RAD = math.radians(0.5)
# The calibration tool records which end-effector configuration the operator
# selected so the offline gravity fit can use the matching tool mass group.
CALIBRATION_MODE_FILE = "/tmp/arm_calibration_mode"

# Print period for the read-only debug sniffer.
SNIFFER_PERIOD_SEC = 1.0

# Keep the elbow away from its straight-leg singularity.
ELBOW_DEADBAND = 0.2


# =============================================================================
# Route planner kinematics
# =============================================================================

# Link lengths for the FK chain, in the order used by the arm model.
A0 = geometry.ARM_BASE_HEIGHT_IN
A1 = geometry.ARM_UPPER_ARM_IN
A2 = geometry.ARM_FOREARM_IN
A3 = geometry.ARM_GRIPPER_IN

# Numerical IK solver tuning.
POS_TOL = 0.01                   # Position convergence tolerance [in]
ORI_TOL = 0.1                    # Orientation tolerance [rad]
MAX_STEP = math.pi / 6           # Maximum angle change per Newton step [rad]
FD_EPS = 1e-6                    # Jacobian finite-difference step [rad]
DAMPING_LAMBDA_SQ = 1e-3         # Damped-least-squares lambda^2
LIMIT_TOL = 1e-9                 # Bound-proximity tolerance [rad]
MAX_BACKTRACK = 6                # Step halvings before rejecting a step
BACKTRACK_TOL = 1e-5             # Improvement threshold for stagnation
MAX_ACTIVE_SET_PASSES = 5        # Extra active-set re-solves

# Tracking tolerances for position-drive IK.
TRACK_POS_TOL = 1e-4             # [in]
TRACK_ORI_TOL = 1e-4             # [rad]

# Joint reference slew and teleop shaping.
MAX_TRANSLATION_DELTA = 1.0      # [in] per control frame
END_EFFECTOR_MIN_Z = -20.0       # [in]
ORIENTATION_SNAP_THRESHOLD = 0.95
ORIENTATION_SNAP_OFF_AXIS = 0.25

TELEOP_ACCEL_IN_S2 = 10.0
# Stop is deliberately quicker than the start so releasing the stick does not
# add unnecessary travel.  The safety acceleration ceiling still owns the
# final joint-space deceleration.
TELEOP_DECEL_IN_S2 = 20.0
TELEOP_ANG_ACCEL_RAD_S2 = 3.5
# Teleop stall guard.  A stall means the reference is asking for motion while
# the measured joints are not moving.  A constant lagging offset is normal
# feedback latency, not a stall, so the lead check alone must not latch it.
TELEOP_LEAD_LIMIT_DEG = 8.0
TELEOP_LEAD_STALL_CYCLES = 20
TELEOP_STALL_MOVE_DEG = 0.05
# A hard runaway bound catches an arm that is moving, but far too slowly.
TELEOP_RUNAWAY_LIMIT_DEG = 20.0
TELEOP_RUNAWAY_CYCLES = 40
TELEOP_STOP_EPSILON = 1e-3
# Basestation reason published for a teleop tracking stall.
TELEOP_STALL_MESSAGE = "Teleop tracking stall: arm cannot follow"

# The planner's authorized pose stream must refresh inside this window.
VELOCITY_TIMEOUT_SEC = 0.5
# Measured end-effector pose telemetry for the basestation.
ARM_STATE_POSE_TOPIC = "/ARM/STATE/POSE"
# The measured-pose display does not need the full control rate.
POSE_PUBLISH_DIVIDER = 5


# =============================================================================
# Home pose and gripper travel
# =============================================================================

# Home pose: straight ahead.
HOMING_TARGET = [0, math.pi / 4, -math.pi / 4, 0, 0]
HOMING_ARRIVE_TOL = math.radians(0.1)
HOMING_HOLD_TIMEOUT_SEC = 0.25

# Waypoint/arrival tolerance for action moves.
WAYPOINT_TOL = math.radians(1.0)

# Cruise speed shared by every action move.  The safety limits node still
# caps it at the per-joint motor limit.
ACTION_MOVE_SPEED_RAD_S = math.radians(25.0) * 0.8

# The action driver republishes its current setpoint at this rate between
# control ticks.  The control ramp itself advances at DT, so keep the output
# at the same rate as the rest of the arm stack.
ACTION_OUTPUT_RATE_HZ = CONTROL_RATE_HZ

# Pose-region tolerances used by the action driver.
ZENITH_ANGLE_TOL = math.radians(5.0)
RESTING_INFERENCE_TOL = math.radians(1.0)

# Physical gripper travel: 0 = open, 90 deg = closed.
GRIPPER_MIN_ANGLE = 0.0
GRIPPER_MAX_ANGLE = math.pi / 2

# A held arrow extends the jog deadline by this much each cycle.  Keep the
# gripper deliberately slow: the leadscrew has no fine position feedback and
# the simulated fingers animate directly from this target.
GRIPPER_JOG_RATE = math.radians(10)  # [rad/s]
GRIPPER_JOG_TIMEOUT_SEC = 0.25

# The SpaceMouse sensitivity is expressed in physical units per second, so
# changing CONTROL_RATE_HZ does not change how fast the arm moves.  The teleop
# node converts inches to metres; the planner integrates with its measured dt.
METERS_PER_INCH = geometry.METERS_PER_INCH


# =============================================================================
# SpaceMouse input
# =============================================================================

# Every axis the SpaceMouse reports, in linear/angular pairs.  The basestation
# publishes all six as one atomic sample on SPACEMOUSE_AXES_TOPIC; the device
# vocabulary lives here so the teleop node and its tests cannot drift apart.
SPACEMOUSE_AXIS_NAMES = ("x", "y", "z", "rx", "ry", "rz")
SPACEMOUSE_AXES_TOPIC = "/BASESTATION/spacemouse/axes"

# The basestation owns the physical device orientation and applies the axis
# signs before publishing, so the rover consumes every axis as-is.

# Full-stick speeds.  These were 0.24 in and 0.016 rad at the legacy control
# period; expressed per second they preserve the same physical feel at any rate.
TRANSLATION_SENS = 4.8        # SpaceMouse translation scale [in/s]
ROTATION_SENS = 0.32          # SpaceMouse rotation scale [rad/s]

# The SpaceMouse reports raw HID values up to about +/-350 (some models a
# little higher).  Normalizing against 350 uses the full stick throw; values
# above it clamp to full scale in ``normalize()``.
RAW_MAX = 350
# A zero sample shorter than this is a sensor dropout, not the operator
# releasing the stick.  The teleop node republishes the last nonzero value
# until the zero has lasted this long [s].
SPACEMOUSE_DROPOUT_HOLD_SEC = 0.1
DEADZONE = 0.05  # Normalized deadzone - kills resting-hand drift
INPUT_EXPONENT = 1.5       # Power curve - mild fine-control bias, not mushy
# Extra travel needed to leave rest once the deadzone has zeroed an axis.
# Prevents a stick resting on the boundary from flickering on and off.
ZERO_HYSTERESIS = 0.02


# =============================================================================
# Mechanical limits and resting latches
# =============================================================================

# Mechanical per-joint limits [min, max] in radians - hardware bounds.
MECHANICAL_LIMITS = [
    (-math.pi * 3 / 4, math.pi * 3 / 4),   # base
    (math.radians(2), math.radians(178)),   # shoulder
    (-math.pi * 3 / 4, math.pi * 3 / 4),   # elbow
    (-math.pi / 6, math.pi / 6),            # wrist bend
    (-math.pi / 4, math.pi / 4),            # wrist twist
]

# While resting, the shoulder and elbow may travel past their normal
# mechanical limits by this much.
RESTING_LIMIT_PADDING = math.radians(30.0)
RESTING_LIMITS = [
    MECHANICAL_LIMITS[0],
    (MECHANICAL_LIMITS[1][0] - RESTING_LIMIT_PADDING,
     MECHANICAL_LIMITS[1][1]),
    (MECHANICAL_LIMITS[2][0],
     MECHANICAL_LIMITS[2][1] + RESTING_LIMIT_PADDING),
    MECHANICAL_LIMITS[3],
    MECHANICAL_LIMITS[4],
]

# Resting collapse: crouch, push each joint into its stop, back off, then
# remove torque.  The action driver's shared cruise speed is used for the
# crouch/restore; only the pushes and backoffs run at the slow rate.
RESTING_CROUCH_TARGET = [0.0, 0.0, math.radians(135.0), 0.0, 0.0]
RESTING_MOVE_ANG_VEL = math.radians(2.0)
RESTING_PUSH_RATE = math.radians(1.0)
RESTING_MOVE_TIMEOUT_SEC = 240.0

RESTING_PUSH_MARGIN = math.radians(5.0)
RESTING_EXPECTED_SHOULDER_STALL = math.radians(-10.0)
RESTING_EXPECTED_ELBOW_STALL = math.radians(160.0)
RESTING_SHOULDER_PUSH = (
    RESTING_EXPECTED_SHOULDER_STALL - RESTING_PUSH_MARGIN)
RESTING_ELBOW_PUSH = RESTING_EXPECTED_ELBOW_STALL + RESTING_PUSH_MARGIN

RESTING_START_GRACE_SEC = 1.0
RESTING_STALL_WINDOW_SEC = 0.5
RESTING_STALL_MOVE_EPS = math.radians(0.05)
RESTING_PUSH_TIMEOUT_SEC = 60.0
RESTING_PUSH_ARRIVE_TOL = math.radians(0.1)
RESTING_BACKOFF_ANGLE = math.radians(0.5)

RESTING_LATCH_REFRESH_SEC = 1.0
RESTING_FEEDBACK_TIMEOUT_SEC = 0.25

# Per-mode joint limits [min, max] in radians.  The master owns the policy;
# the safety limits node enforces it and the planner plans against it.
FULL_RANGE_LIMITS = list(MECHANICAL_LIMITS)
HOMING_LIMITS = list(MECHANICAL_LIMITS)

# Planar: base locked near zero, shoulder 0-180 degrees.
PLANAR_LIMITS = [
    (-math.radians(1), math.radians(1)),
    (0, math.pi),
    MECHANICAL_LIMITS[2],
    MECHANICAL_LIMITS[3],
    MECHANICAL_LIMITS[4],
]

# Pick and Place: reach-down workspace.
PICK_AND_PLACE_LIMITS = [
    MECHANICAL_LIMITS[0],
    (0, math.radians(90)),
    (-math.pi * 3 / 4, 0),
    MECHANICAL_LIMITS[3],
    MECHANICAL_LIMITS[4],
]

# Pick and Place Flipped: mirror of the reach-down workspace.
PICK_AND_PLACE_FLIPPED_LIMITS = [
    MECHANICAL_LIMITS[0],
    (math.radians(90), math.pi),
    (0, math.pi * 3 / 4),
    MECHANICAL_LIMITS[3],
    MECHANICAL_LIMITS[4],
]

# Octant conventions and mode gates.
#
# World axes: +Y = front, -Y = back, +X = right, -X = left,
#             +Z = up/high, -Z = down/low.
#
# Numbering:
#   High (z >= 0): 1 Front, 2 Right, 3 Back, 4 Left
#   Low  (z <  0): 5 Front, 6 Right, 7 Back, 8 Left
FRONT_HIGH = 1
RIGHT_HIGH = 2
BACK_HIGH = 3
LEFT_HIGH = 4
FRONT_LOW = 5
RIGHT_LOW = 6
BACK_LOW = 7
LEFT_LOW = 8

# A high-to-low transition is only allowed inside a side sector with this
# much angular clearance from the front/back boundary.  Without the margin a
# pose exactly on the boundary can jitter between the two classifications
# and drop through the z = 0 plane.
OCTANT_SIDE_MARGIN_DEG = 5.0

# A recovery step must measurably reduce the distance to the allowed octant
# set.  This is far smaller than a teleop step, but large enough to ignore
# floating-point noise on an octant boundary.
OCTANT_RECOVERY_EPS_IN = 1e-6

# These octants are only safe while planar mode keeps the base in its band.
OCTANT_PLANAR_EXIT_LOCK = (BACK_HIGH, FRONT_LOW, BACK_LOW)
OCTANT_PLANAR_ALLOWED = (FRONT_HIGH, FRONT_LOW)
OCTANT_PLANAR_FLIPPED_ALLOWED = (BACK_HIGH, BACK_LOW)
OCTANT_NORMAL_ALLOWED = (
    FRONT_HIGH, RIGHT_HIGH, LEFT_HIGH, RIGHT_LOW, LEFT_LOW,
)

# Resting latch published by arm_master_node for the hardware torque path.
# The action driver only requests torque/resting intent; the master is the
# sole publisher of the hardware levels.
ARM_RESTING_TOPIC = "/ARM/HARDWARE/RESTING"
ARM_TORQUE_ENABLED_TOPIC = "/ARM/HARDWARE/TORQUE_ENABLED"
# Action driver -> master torque request.  The master gates it on E-stop and
# enable before publishing the hardware level.
ARM_ACTION_TORQUE_REQUEST_TOPIC = "/ARM/ACTION/TORQUE_REQUEST"
# Hardware-reported torque level.  arm_master_node consumes it for readiness.
ARM_TORQUE_STATE_TOPIC = "/ARM/STATE/TORQUE_ENABLED"

# Hardware-reported armed state.  Unlike ARM_ENABLED_TOPIC (the commanded
# enable level), this is true only after the hardware has confirmed IP mode
# and Operation Enabled and is actually streaming targets.  arm_master_node
# consumes it so /ARM/READY cannot be true during the enable sequence.
ARM_HARDWARE_ARMED_TOPIC = "/ARM/STATE/HARDWARE_ARMED"

# Hardware-reported drive fault / not-operation-enabled state.
# std_msgs/UInt8MultiArray of joint indices in ARM_JOINT_NAMES order;
# an empty array means every OpenCAN drive is healthy.
ARM_DRIVE_FAULT_TOPIC = "/ARM/STATE/DRIVE_FAULT"


# =============================================================================
# Motor identity and calibration
# =============================================================================

class ArmMotorParams(NamedTuple):
    """Per-motor encoder calibration, limits, and speed."""

    ticks_per_rad: float
    tick_offset: int
    tick_lower_limit: float
    tick_upper_limit: float
    max_speed: int  # drive profile velocity on the motor shaft [RPM]

    @property
    def max_output_rad_s(self) -> float:
        """Joint speed at the profile-velocity limit [rad/s]."""
        return motor_rpm_to_joint_rad_s(self.max_speed)

    @property
    def max_ticks_per_s(self) -> float:
        """Absolute encoder ticks per second at that joint speed."""
        return abs(self.max_output_rad_s * self.ticks_per_rad)


# Every arm drive's profile velocity is a motor-shaft RPM.  The output joint
# turns at 1/80 of that because of the gearbox.
ARM_MOTOR_GEAR_RATIO = 80


def motor_rpm_to_joint_rad_s(rpm: float) -> float:
    """Convert motor-shaft RPM to output-joint angular speed [rad/s]."""
    return float(rpm) * 2.0 * math.pi / 60.0 / ARM_MOTOR_GEAR_RATIO


# The base and elbow joints use Tinsmith M4230-series integrated robotic
# joint actuators.  Each has a 32768-count encoder per motor revolution and
# an 80:1 gearbox.
TINSMITH_M4230_COUNTS_PER_REV = 32768
TINSMITH_M4230_GEAR_RATIO = ARM_MOTOR_GEAR_RATIO
TINSMITH_M4230_TICKS_PER_RAD = (
    TINSMITH_M4230_COUNTS_PER_REV * TINSMITH_M4230_GEAR_RATIO
    / (2 * math.pi)
)

# Per-joint offsets, tick limits, and the shoulder calibration are measured
# values that still need hardware verification.
ARM_MOTOR_PARAMS = [
    ArmMotorParams(
        ticks_per_rad=-TINSMITH_M4230_TICKS_PER_RAD,
        tick_offset=-308000,
        tick_lower_limit=-1040833,
        tick_upper_limit=954000,
        max_speed=500,
    ),  # base
    ArmMotorParams(
        ticks_per_rad=262144,
        tick_offset=-202000,
        tick_lower_limit=-202000,
        tick_upper_limit=622000,
        max_speed=200,
    ),  # shoulder
    ArmMotorParams(
        ticks_per_rad=-TINSMITH_M4230_TICKS_PER_RAD,
        tick_offset=860000,
        tick_lower_limit=-238000,
        tick_upper_limit=1959000,
        max_speed=500,
    ),  # elbow
    # The wrist and gripper parameters are in radians on the Teensy side.
    ArmMotorParams(
        ticks_per_rad=1,
        tick_offset=0,
        tick_lower_limit=-10,
        tick_upper_limit=10,
        max_speed=100,
    ),  # bend wrist
    ArmMotorParams(
        ticks_per_rad=1,
        tick_offset=0,
        tick_lower_limit=-20,
        tick_upper_limit=20,
        max_speed=100,
    ),  # twist wrist
    ArmMotorParams(
        ticks_per_rad=1,
        tick_offset=0,
        tick_lower_limit=GRIPPER_MIN_ANGLE,
        tick_upper_limit=GRIPPER_MAX_ANGLE,
        max_speed=100,
    ),  # gripper
]

# Per-joint speed cap implied by the drive profile velocities.
ARM_MOTOR_MAX_ANG_VEL = [
    params.max_output_rad_s for params in ARM_MOTOR_PARAMS
]

# Joint reference slew.
MAX_ANG_VEL = min(ARM_MOTOR_MAX_ANG_VEL)
ANGULAR_SPEED_RAMP_TIME = 1.0

# CiA 402 drive-profile configuration written to every OpenCAN motor on the
# enable edge.  The OpenCAN joints run Interpolated Position (IP) mode: the
# host streams target positions at the arm control rate and the drive
# interpolates between them over 0x60C2.  This keeps the motion continuous
# at 25 Hz without the drive snapping to each individual target step.
MOTOR_PROFILE_MODE = 7  # 0x6060: 7 = Interpolated Position (IP)
# 0x60C2 interpolation time period = value * 10**exponent seconds.
# 5 * 10^-2 = 50 ms, one 40 ms control period plus margin.  The stream still
# writes 0x60C1 every control cycle, so the drive keeps one point buffered
# ahead instead of running dry on timer jitter or a dropped frame.
MOTOR_INTERPOLATION_TIME_VALUE = 5
MOTOR_INTERPOLATION_TIME_EXPONENT = -2
# Profile acceleration/deceleration and the hard ceilings are retained for
# drives that still apply them, but IP mode's interpolation time owns the
# trajectory ramp.  Values are joint-space [rad/s^2] and the handler
# converts them to encoder pulses/s^2 with each motor's ticks_per_rad.
MOTOR_PROFILE_ACCEL_RAD_S2 = 1.5
MOTOR_PROFILE_DECEL_RAD_S2 = 2.0
MOTOR_MAX_ACCEL_RAD_S2 = MOTOR_PROFILE_ACCEL_RAD_S2
MOTOR_MAX_DECEL_RAD_S2 = MOTOR_PROFILE_DECEL_RAD_S2

# Temporary per-joint mode override.  The base drive latches a fault after it
# is switched to Interpolated Position, so it runs CiA 402 Profile Position
# (mode 1, controlword 0x2F) exactly as feature/stable-arm-2 did.  Every
# other OpenCAN joint stays on IP mode.  Remove the entry here once the base
# drive accepts IP mode.
MOTOR_PP_JOINTS = (ArmJoint.BASE,)
MOTOR_PP_PROFILE_MODE = 1  # 0x6060: 1 = Profile Position
# Profile Position enable controlword: enable voltage + quick stop + enable
# operation + new set-point + change set immediately.
MOTOR_PP_CONTROLWORD = 0x2F


def angle_limits(motor_idx: ArmJoint) -> tuple[float, float]:
    """Return the (lower, upper) joint angle limits [rad] for a motor.

    Tick limits and the offset are converted through the same calibration
    used to talk to the motor, then ordered because a negative
    ``ticks_per_rad`` flips the tick direction.
    """
    params = ARM_MOTOR_PARAMS[motor_idx]
    lower = (
        (params.tick_lower_limit - params.tick_offset)
        / params.ticks_per_rad
    )
    upper = (
        (params.tick_upper_limit - params.tick_offset)
        / params.ticks_per_rad
    )
    return (min(lower, upper), max(lower, upper))


def hardware_angle_limits(
        motor_idx: ArmJoint) -> tuple[float, float]:
    """Return the widest target window the hardware safety check accepts.

    The safety limits node clamps targets to the active limit mode.  This
    envelope must therefore contain every mode envelope, otherwise a target
    that is legal at the safety node (for example the mechanical joint limit
    or the resting pad) would be silently dropped here and that one drive
    would keep its previous target while the others moved.  The window is
    the union of the calibration window, the mechanical limits, and the
    resting pad.
    """
    lower, upper = angle_limits(motor_idx)
    if motor_idx == ArmJoint.GRIPPER:
        return (
            min(lower, GRIPPER_MIN_ANGLE),
            max(upper, GRIPPER_MAX_ANGLE),
        )
    mechanical_lower, mechanical_upper = MECHANICAL_LIMITS[motor_idx]
    resting_lower, resting_upper = RESTING_LIMITS[motor_idx]
    return (
        min(lower, mechanical_lower, resting_lower),
        max(upper, mechanical_upper, resting_upper),
    )


# =============================================================================
# CAN mappings
# =============================================================================

# Command message ID for each OpenCAN motor.
JOINT_MESSAGE_IDS = {
    ArmJoint.BASE: CAN_MESSAGE_IDS.SEND_BASE,
    ArmJoint.SHOULDER: CAN_MESSAGE_IDS.SEND_SHOULDER,
    ArmJoint.ELBOW: CAN_MESSAGE_IDS.SEND_ELBOW,
}

# Position response message IDs mapped back to their motor.
MOTOR_FOR_MESSAGE = {
    CAN_MESSAGE_IDS.READ_BASE: ArmJoint.BASE,
    CAN_MESSAGE_IDS.READ_SHOULDER: ArmJoint.SHOULDER,
    CAN_MESSAGE_IDS.READ_ELBOW: ArmJoint.ELBOW,
}

# Standard (non-OpenCAN) single-angle joints: command frame and signal.
# Wrist bend and wrist twist are deliberately separate: hardware sends them
# explicitly, never through this generic mapping.  The wire-level MOVE_WRIST
# CAN frame itself remains combined because that is the Teensy protocol.
STANDARD_CAN_ANGLE_SIGNALS = {
    ArmJoint.GRIPPER: (CAN_MESSAGE_IDS.MOVE_CLAW, "Position"),
}

# Standard-CAN position responses mapped back to the motor they report.
STANDARD_CAN_READ_MOTORS = {
    CAN_MESSAGE_IDS.READ_WRIST_BEND: ArmJoint.WRIST_BEND,
    CAN_MESSAGE_IDS.READ_WRIST_TWIST: ArmJoint.WRIST_TWIST,
    CAN_MESSAGE_IDS.READ_CLAW: ArmJoint.GRIPPER,
}

# Motor order must match ARM_JOINTS.  The topic maps below depend on it.
MOTOR_JOINT_NAMES = dict(zip(ArmJoint, ARM_JOINTS))
CURRENT_ANGLE_TOPICS = {
    idx: JOINT_CURRENT_TOPICS[name] for idx, name in MOTOR_JOINT_NAMES.items()
}
TARGET_ANGLE_TOPICS = {
    idx: JOINT_TARGET_TOPICS[name] for idx, name in MOTOR_JOINT_NAMES.items()
}
# Drive velocity feedback (0x606C) published in joint space [rad/s] for the
# OpenCAN joints, matching the simulated arm.
CURRENT_VELOCITY_TOPICS = {
    idx: f"/ARM/JOINT/CURRENT_VELOCITY_{MOTOR_JOINT_NAMES[idx].upper()}"
    for idx in JOINT_MESSAGE_IDS
}

# Torque and motor-current feedback for the three OpenCAN joints.
TORQUE_TOPICS = {
    idx: JOINT_TORQUE_TOPICS[MOTOR_JOINT_NAMES[idx]]
    for idx in PRIMARY_ARM_JOINTS
}
MOTOR_CURRENT_TOPICS = {
    idx: JOINT_MOTOR_CURRENT_TOPICS[MOTOR_JOINT_NAMES[idx]]
    for idx in PRIMARY_ARM_JOINTS
}
