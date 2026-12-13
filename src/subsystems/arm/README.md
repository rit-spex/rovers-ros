# Arm

ROS 2 package for the SPEX rover's 5-DOF arm, gripper, and solenoid.

The arm model is a five-joint chain — base yaw, shoulder pitch, elbow pitch,
wrist bend, wrist twist — plus a separate gripper and solenoid.

This branch is an incremental rebuild of the arm stack. The hardware
boundary, end effector, safety limits, master ownership/readiness core, teleop
input, action driver, IK route planner, and simulated-hardware helpers are
implemented. Typing is still a node shell.

`CONTRACTS.md` in this package is the normative interface and ownership
contract. The descriptions below are descriptive; where they conflict, the
contract wins.

## Package layout

```text
src/subsystems/arm/
├── launch/arm_launch.xml
├── resource/arm
├── setup.py / setup.cfg
├── src/
│   ├── helpers/
│   │   ├── arm_constants.py          # shared joints, topics, limits, CAN maps
│   │   └── kinematics/               # FK/IK model and numerical solver
│   ├── arm_camera/                   # shell
│   ├── arm_teleop/                   # SpaceMouse normalization
│   ├── arm_typing/                   # shell
│   ├── arm_master/                   # ownership, readiness, pose arbitration
│   ├── arm_route_planner/            # IK teleop producer
│   ├── arm_safety_limits/            # state enforcement and target writer
│   ├── arm_action_driver/            # homing, flips, zenith, resting, guide
│   ├── arm_end_effector/             # gripper target and solenoid
│   ├── arm_hardware/
│   │   ├── arm_hardware_node.py      # ROS <-> CAN boundary
│   │   ├── open_can_handler.py       # CiA 402 SDO handling
│   │   └── arm_simulated_teensy_node.py  # opt-in wrist/gripper stand-in
│   └── arm_sniffer/                  # read-only diagnostics
└── test/
```

## Node status

| Executable | Status | Responsibility |
| --- | --- | --- |
| `arm_hardware_node` | implemented | CAN link for all six joints plus the solenoid |
| `arm_end_effector_node` | implemented | Gripper target, gripper jog, solenoid strikes |
| `arm_simulated_teensy_node` | implemented | Opt-in wrist/gripper Teensy stand-in |
| `arm_camera_node` | shell | Placeholder |
| `arm_teleop_node` | implemented | SpaceMouse normalization into teleop velocity |
| `arm_typing_node` | shell | Automatic keyboard typing |
| `arm_route_planner_node` | implemented | Cartesian teleop/IK pose producer; mirrors the master's limit mode and locks |
| `arm_safety_limits_node` | implemented | Validates master state and is the sole writer of the five arm targets |
| `arm_action_driver_node` | implemented | Homing, flips, zenith, guide, and the resting collapse/restore sequence |
| `arm_master_node` | implemented | Control ownership, readiness, arm state, and authorized pose stream |
| `arm_cobot_node` | implemented | Compliant manual guidance (position admittance) |
| `arm_calibration_node` | implemented (tool) | Scripted static poses for gravity-model calibration |
| `arm_sniffer_node` | implemented (debug) | Read-only joint, torque, hardware-state, and readiness logger |

## `arm_sniffer_node`

Run it directly; it is deliberately not part of a launch file:

```bash
ros2 run arm arm_sniffer_node
```

Every second it prints a two-column state block and a per-joint table. The
state block includes the commanded enable level, E-stop, `/ARM/READY`, the
control source, `/ARM/STATE/HARDWARE_ARMED`, the applied OpenCAN torque level,
the authorized-pose age/source, the target-stream age, the active action,
the locked and drive-fault joint lists, planar/flipped/zenith flags, and the
last refused-command reason.

The joint table shows measured angle, target, delta, and the age of the last
measured sample. An age suffixed with `*` means that joint's feedback is
older than `FEEDBACK_TIMEOUT_SEC`, which is enough to keep the arm from
becoming ready. A `waiting` target column means the safety limits node has
not written any target for that joint.

## Limit modes and joint locks

`arm_master_node` owns the arm limit mode, joint-lock state, and
planar/flipped flags. It publishes the state topics and embeds the same
snapshot in every authorized `ArmJointsRequest`.

- The master handles limit-mode and lock commands (`pnp_normal`, `planar`,
  `toggle_flipped`, `toggle_joint_lock:<n>`, and so on) itself. Typing is
  not one of these commands; it is a control source.
- The safety limits node validates the state snapshot and enforces the matching
  limits, locks, and the write-path acceleration ceiling. It selects limits
  from
  `limit_mode` only; `source`
  is provenance and never changes enforcement. It does not change or publish
  policy state.
- The route planner subscribes to the master's state topics only so it can
  plan IK against the same bounds the safety limits node will enforce.
- The action driver publishes `ArmJointsPose` with `source =
  "action_driver"` on the master's pose input. While an action is active the
  master normally exposes `FULL_RANGE` limits, but an operator-selected
  planar mode stays active for the whole move. Resting is the one
  action-owned override and exposes `RESTING` limits. Operator locks are
  never released by an action; a resting command that needs a locked
  shoulder or elbow is rejected. Action names stay inside the action driver.
- Resting has one state authority: the action driver's
  `/ARM/ACTION/ACTIVE` substate. The master publishes the hardware
  `/ARM/HARDWARE/RESTING` and `/ARM/HARDWARE/TORQUE_ENABLED` levels after
  gating the action driver's torque request.
- Typing is a control source, not stored policy state. It has no limit set
  or lock policy of its own, so it leaves the active limit mode, the
  operator's lock list, and planar/flipped untouched.

## `arm_route_planner_node`

The route planner is deliberately only a pose producer. `RoverArmController`
lives in the same module and owns the pure IK/teleop target state. The node
turns arbitrated Cartesian teleop into joint intent with the FK/IK solver and
publishes
`ArmJointsPose(source="route_planner")` on `/ARM/JOINTS/REQUEST`. It mirrors
`/ARM/STATE/LIMIT_MODE` for its IK bounds and holds locked joints at their
measured angle in the intent; it never applies the lock itself. Teleop keeps
an explicitly rate-limited reference, driven by the same acceleration-limited
follower used by the safety write path so it cannot outrun safety and latch a
false stall. The only write-path slew is still the safety limits node's
acceleration/velocity ceiling.

Planar linear teleop is interpreted relative to the measured base heading:
forward and left follow the arm, not the rover. On the flipped side the base
heading is negated. Vertical translation stays world-vertical and angular
teleop stays in the existing frame.

The `rx` and `ry` axes are orientation input about the current TCP. A pure
rotation step holds the commanded Cartesian position; after the joint-space
ramp the planner re-solves the same orientation at the desired position, so
interpolation cannot slide the arm up or down while it rotates.

Planned motion is also checked against the end-effector octant. In non-planar
Pick-and-Place modes, octants 3 (back-high), 5 (front-low), and 7 (back-low)
are rejected with a “requires Planar” failure. Planar allows octants 1 and 5;
planar flipped allows 3 and 7. `FULL_RANGE` and `RESTING` action travel skip
this gate.

If the measured pose is already outside the allowed set, the gate allows a
candidate that measurably moves closer to the nearest allowed octant. Motion
deeper into the invalid region stays blocked. This is the escape path for
teleop or joint drive to nudge the arm back out.

A front-high or back-high pose cannot drop straight through `z = 0` into a
low side octant. The arm must first move into a side-high octant, then
descend, and the side pose must be clear of the front/back boundary. This
closes the boundary case where a straight-down command was reclassified from
front-low into an allowed side-low octant.

Joint speed is also eased near a position limit. Inside the last 5 degrees
before a limit the velocity cap ramps linearly to half speed at the limit.
The scale only applies when moving toward that limit, so backing away gets
full speed. The planner reference and safety write path share the same
`SlewLimiter` behavior.

The planner publishes only while an operator input is actively driving it.
It streams poses while the SpaceMouse is nonzero, publishes the final
zero-velocity pose once when the input returns to zero, then goes quiet.
An idle planner intentionally does not republish a hold pose: keeping a stale
planner latch fresh would make it override the action driver or any future
producer.

A teleop stall is only reported when the reference still wants motion and the
measured joints have stopped moving. A constant lagging offset while the arm
is moving is feedback latency, not a stall. Locked joints are held in the
planner's internal reference and excluded from the stall check, because safety
intentionally holds them. On a real stall the planner publishes one
`ARM_ERROR_REJECTED` event with the readable reason so the basestation banner
shows it.

Position and orientation locks are planner-local target filters. Position
lock suppresses translation input and orientation lock captures the current
target orientation. They apply to Cartesian teleop and position drive; direct
joint drive bypasses the Cartesian target and therefore bypasses both locks.

Inputs: `/ARM/CMD_VELOCITY`, measured joint angles, `/ESTOP`,
`/ARM/STATE/LIMIT_MODE`, `/ARM/STATE/LOCKED_JOINTS`,
`/ARM/STATE/FLIPPED`, and its planner-mode commands from `/ARM/COMMAND`.

Outputs: the producer pose plus measured FK on `/ARM/STATE/POSE` for the
basestation. It does not publish ownership, flags, operation mode, hardware
levels, `/ARM/JOINTS/POSE`, or any joint target. A teleop stall is the one
error it publishes: one packed `ARM_ERROR_REJECTED` event on
`/ARM/STATE/ERROR` plus the human-readable reason on
`/ARM/STATE/ERROR_REASON`, so the basestation banner shows the actual cause.

## `arm_hardware_node`

The real-hardware CAN boundary. It receives joint targets and routes each one
to the backend that owns that motor:

- **OpenCAN** (base, shoulder, elbow) through `open_can_handler.py`, which
  handles CiA 402 SDO frames, tick conversion, Interpolated Position (IP)
  configuration (`0x60C1` target stream and `0x60C2` interpolation period),
  Profile Position (`0x607A`) for the temporary base exception, enable/speed
  frames, and position reads.
- **Standard CAN** (wrist bend, wrist twist, gripper, solenoid) directly in
  the node using `MOVE_WRIST`, `MOVE_CLAW`, and `MOVE_SOLENOID`.

Inputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/JOINT/TARGET_*` | `std_msgs/Float32` | Joint targets [rad]; ignored unless the arm is enabled |
| `/ARM/HARDWARE/FIRE_SOLENOID` | `std_msgs/Bool` | `true` fires one strike; `false` is ignored |
| `/ARM/HARDWARE/FAULT_RESET` | `std_msgs/Bool` | `true` starts one explicit CiA 402 fault reset; `false` re-arms the edge |
| `/ARM/STATE/ENABLED` | `std_msgs/Bool` | Arm enable level from the global rover master |
| `/ESTOP` | `std_msgs/Bool` | Level-triggered stop latch |
| `/ARM/HARDWARE/TORQUE_ENABLED` | `std_msgs/Bool` | OpenCAN torque level published by the arm master; the hardware follows it |
| `CAN/RX/ARM/READ_*` | `custom_interfaces/Can` | Position feedback from the motors |

Outputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/JOINT/CURRENT_*` | `std_msgs/Float32` | Measured joint angles [rad] |
| `/ARM/JOINT/CURRENT_VELOCITY_*` | `std_msgs/Float32` | OpenCAN joint velocity feedback [rad/s] |
| `/ARM/STATE/TORQUE_ENABLED` | `std_msgs/Bool` | Applied torque level; republished periodically for late subscribers |
| `/ARM/STATE/HARDWARE_ARMED` | `std_msgs/Bool` | True only after IP mode and Operation Enabled are confirmed; gates `/ARM/READY` |
| `/ARM/STATE/DRIVE_FAULT` | `std_msgs/UInt8MultiArray` | Faulted / not-operation-enabled OpenCAN joint indices; empty = healthy |
| `CAN/TX/ARM/*` | `custom_interfaces/Can` | Motor commands and OpenCAN requests |

The shoulder and elbow run IP mode at the 25 Hz arm control rate. The base
drive is temporarily run in CiA 402 Profile Position (mode 1, `0x607A`
targets, controlword `0x2F`) exactly as `feature/stable-arm-2` did, because it
latches a fault when switched to IP mode. The exception is the single entry in
`MOTOR_PP_JOINTS` (`helpers/arm_constants.py`); delete it to return the base
to IP mode. The separation is enforced in the handler, not just the enable
sequence: a Profile Position joint is never sent mode 7, an `0x60C2`
interpolation period, or an `0x60C1` target, even by a hold. Its target is
always `0x607A` and its controlword `0x2F`, and its statusword is never
interpreted for the IP-active bit. On an
enable edge the node does not write `0x1F` blind. It paces the sequence over
control cycles: `0x0F` (operation enabled, interpolation disabled), then each
drive's configured mode (6 mode/limit objects for a Profile Position joint,
mode 7 plus the 50 ms `0x60C2` period for an IP joint), then it requests
`0x6061`. Only when every drive reports the mode it is configured for does it
preload the measured pose and write the mode's enable controlword (`0x1F`
Enable Operation + Enable Interpolation, or `0x2F` for Profile Position). It
then requests
`0x6041` and only arms the node when every drive reports Operation Enabled
(bit 2). If a drive is still in the wrong mode, controlword bit 4 there is a
new set-point and the zero target would move the arm, so any missing
confirmation leaves the drives on `0x0F` and schedules another attempt after
`ENABLE_RETRY_SEC` (0.5 s). The global master also republishes the enable level
at 1 Hz, so a failed sequence recovers without a new operator edge. The node
publishes `/ARM/STATE/HARDWARE_ARMED` only after the sequence succeeds, and the
arm master includes that level in `/ARM/READY`.
It then streams IP target positions through `0x60C1:01` every control cycle,
even
when the target is unchanged, so a drive's interpolation buffer never starves;
the drive interpolates continuously between control ticks instead of snapping
to each position step. If no target has been cached yet (immediately after the
enable seed), the stream writes the fresh measured tick instead, keeping a
zero-motion point in the buffer without reintroducing a stale target. Profile
Position joints are not streamed: each new `0x607A` target is written as the
target message arrives.

The `0x6502` read-back is diagnostic and is requested once after enabling.
`0x6061`, `0x60C2`, and `0x6041` gate the enable sequence, so the first `0x1F`
is never asserted while a drive is in another mode, the interpolation period
is not silently wrong, and the node is never marked enabled while a drive is
not in Operation Enabled. The cached `0x6061` values are cleared at the start
of every enable/torque-on edge and re-read.
The measured `0x6064` tick is written to `0x60C1:01` twice, one interpolation
period apart, so a multi-point FIFO/spline buffer has a valid previous point;
the raw tick is used directly, with no single-turn radian round-trip. The same
raw tick is also written to `0x607A`: IP mode ignores that object, but if a
drive reset to Profile Position mid-run, bit 4 then means "hold here" instead
of "move to the power-on zero target".

The statusword (`0x6041`) and error code (`0x603F`) are polled every 0.4 s.
`0x6041` bit 3 is the drive fault bit; a transition into fault is logged with
the error code so a tripped drive cannot silently ignore `0x60C1`. A latched
fault, or a drive that drops out of Operation Enabled, clears local motion
readiness and is published on `/ARM/STATE/DRIVE_FAULT` (joint indices; empty
= healthy). The arm master includes that topic in `/ARM/READY`, so the
planner and safety nodes stop publishing motion while a drive is faulted. A
faulted drive is held with `0x0F` and the enable sequence refuses `0x1F`
until it clears. An explicit `/ARM/HARDWARE/FAULT_RESET` edge runs the CiA 402
Shutdown → fault-reset (`0x0086`) → Shutdown sequence on the faulted drives
only, then re-reads the status; it is refused while the arm is enabled,
torque is off, or E-stop is latched. The reset momentarily drops torque on the
faulted drive, which is not holding anyway.

The 200 ms hold heartbeat writes the measured pose first and
never asserts a controlword for a joint whose `0x6064` sample is stale. It
uses `0x60C1:01` for IP joints and `0x607A` for Profile Position ones. A
cached tick is only used while it is younger than `FEEDBACK_TIMEOUT_SEC`, so
a drive power-cycle cannot make the node preload the pre-reset position.
Controlword writes are per motor: one silent drive does not stop the other
two from being held. The hold uses `0x0F` (operation enabled, interpolation
disabled) until IP has been confirmed, then `0x1F`; a Profile Position joint
gets `0x2F` throughout. Controlword `0` is written
only for explicit torque-off.

The 0.4 s health poll also reads `0x6061`. While a Profile Position joint
reports any other mode, the node re-applies mode 1 and its profile limits once
a second. That runs even while the arm is disabled or a fault is latched: the
enable sequence refuses to start while a drive is faulted, so without it a
base that boots in IP mode could never be reconfigured and its fault could
never be cleared.

Torque is removed only on an explicit torque-off request (for example the
resting action); E-stop, disable, and shutdown all keep the drives holding
the measured pose. A torque re-enable and every enable edge re-run the paced
mode-confirmation sequence before writing `0x1F`, so a drive reset cannot
resume a stale target.

Safety behaviour:

- Targets are validated against the hardware safety envelope: the union of
  the normal calibration and the resting pad. The master owns the active
  limit mode; the hardware only rejects anything outside the physical
  envelope. The OpenCAN handler also checks the converted tick value against
  that motor's calibrated tick window, which is what makes a past-180-degree
  or multi-turn measured pose consistent instead of applying an unrelated
  +/-360-degree limit.
- Targets are dropped when the arm is disabled or when an OpenCAN joint is
  torque-disabled. The Teensy-side wrist and gripper stay independent of the
  OpenCAN torque level.
- `/ESTOP` latches the arm off and blocks enable requests until it clears. It
  keeps OpenCAN torque on by writing each measured position as the target, so
  the arm holds its pose instead of falling.
- A normal disable (for example a Teensy heartbeat timeout) also holds the
  measured pose. The hardware follows the master-published torque level; it
  does not own the resting latch, timeout, or restore policy.
- A failed IP confirmation holds on `0x0F` and retries every 0.5 s while the
  enable level is still requested and no drive is faulted. A successful fault
  reset re-arms immediately instead of leaving the drive in Shutdown.
- While the arm is E-stopped or disabled with torque on, the hold target and
  the drive enable controlword are re-asserted every 200 ms. One dropped SDO
  frame, or a drive that times out a quiet controlword, cannot let the arm
  sag under gravity.
- Measured angles keep flowing while the arm is disabled so a planner can
  initialize. There is no periodic cached-angle republish: the `CURRENT_*`
  topic age stays a true feedback-liveness signal, so a silent drive cannot
  be masked by a stale value.
- `destroy_node()` makes a best-effort attempt to hold the measured pose
  instead of disabling the motors. `main()` keeps the rclpy context alive
  through the SIGINT path so that hold can still be published; a shutdown
  from another thread remains best-effort.

## `arm_end_effector_node`

Owns the gripper and solenoid only. It has no kinematic model and does not
subscribe to the control source; the master is responsible for ownership and
preconditions.

Inputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ESTOP` | `std_msgs/Bool` | Freezes the gripper target while asserted |
| `/ARM/END_EFFECTOR/COMMAND` | `std_msgs/String` | `gripper_up`, `gripper_down`, `fire_solenoid`, or internal `stop_jog` |
| `/ARM/JOINT/CURRENT_GRIPPER` | `std_msgs/Float32` | Measured gripper angle [rad] |

Outputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/JOINT/TARGET_GRIPPER` | `std_msgs/Float32` | Gripper target [rad] |
| `/ARM/HARDWARE/FIRE_SOLENOID` | `std_msgs/Bool` | One `true` fire command per `fire_solenoid` command |

The command input is `std_msgs/String` for now. When the real arm command
message is ported, the field becomes `command`.

Each `gripper_up` / `gripper_down` command extends a jog deadline. The target
moves at `GRIPPER_JOG_RATE` (30 deg/s) and stops after
`GRIPPER_JOG_TIMEOUT_SEC` (0.25 s) without a new command, so a dead input
stream cannot leave the gripper creeping. Up opens toward 0 rad; down closes
toward 90 degrees. The node tracks the measured angle whenever it is not
jogging.

## Co-bot mode

`arm_cobot_node` provides compliant manual guidance on the base, shoulder,
and elbow. It is an admittance layer over the normal position interface:

1. The measured OpenCAN torque is compared with the calibrated gravity model.
2. The residual is filtered with a 5 Hz low-pass and a 1.5 N m deadband.
3. The controller integrates a virtual joint reference in the direction of
   the external torque and publishes it as an `ArmJointsPose` with
   `source="cobot"`.
4. The master authorizes the pose and `arm_safety_limits` enforces limits,
   locks, slew, and the 10 deg/s co-bot cap. Each primary joint is limited
   to +/-30 deg from the pose where co-bot was entered; toggling the mode
   off and on re-centres that window on the new measured pose.

The wrist joints hold their measured angle and the gripper stays under the
end-effector node. The basestation toggles the mode with the `cobot` arm
command (C key). A control-source change, E-stop, readiness loss, stale
torque, or excessive external torque stops and latches the mode off; the
operator must toggle it again.

The gravity model is loaded from `config/gravity_model.yaml`. The installed
file is an uncalibrated CAD seed; co-bot refuses to activate with it unless
`allow_seed_model:=true` is set. Calibrate with:

```bash
ros2 run arm arm_sniffer_node \
    --ros-args -p joint_log_path:=/tmp/arm_calibration.csv

ros2 run arm arm_calibration_node

python3 src/subsystems/arm/tools/tune_gravity.py \
    /tmp/arm_calibration.csv \
    --output src/subsystems/arm/config/gravity_model.yaml
```

At startup `arm_calibration_node` asks whether the end effector gripper is
installed. Pass `-p end_effector:=on` or `-p end_effector:=off` to skip the
prompt. The selected mode is written to `/tmp/arm_calibration_mode`, and
`tune_gravity.py` reads it by default so a wrist-only run fits the wrist mass
without the gripper. Override it with `--end-effector on|off` when fitting a
CSV from a different configuration.

The scripted calibration grid covers shoulder 0..90 deg, elbow -60..0 deg,
and wrist bend -30..30 deg. The wrist variation is required to separate the
forearm and tool mass groups.

## `arm_master_node`

The gate/end-effector command owner, pose arbiter, and arm-state authority.
Action commands go directly to the action driver; the master still consumes
`/ARM/ACTION/ACTIVE` for ownership and limit mode. Motion producers publish
`ArmJointsPose` messages on one topic and stamp the producer identity in
`source`; the master keeps one latched pose per source, selects at most one
authorized pose, attaches the authoritative `ArmState`, and republishes it
as an `ArmJointsRequest` on `/ARM/JOINTS/POSE` for the
safety limits node. The planner is still a shell, so its input is live but
idle.

Inputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ESTOP` | `std_msgs/Bool` | Clears latched poses and stops teleop motion |
| `/ARM/COMMAND` | `std_msgs/String` | Basestation semantic commands; the action driver consumes its subset directly |
| `/ARM/CONTROL/REQUEST` | `std_msgs/UInt8` | Control request: `0` none, `1` teleop, `2` auto (auto-pick), `3` typing, `5` co-bot, `6` calibration |
| `/ARM/TELEOP/CMD_VELOCITY` | `custom_interfaces/Velocity` | Teleop velocity intent |
| `/ARM/JOINTS/REQUEST` | `custom_interfaces/ArmJointsPose` | Producer pose input; `source` is `route_planner`, `action_driver`, `cobot`, or `calibration` |
| `/ARM/ACTION/ACTIVE` | `std_msgs/Int8` | Action driver substate; also the resting authority |
| `/ARM/ACTION/TORQUE_REQUEST` | `std_msgs/Bool` | Torque intent from the action driver |
| `/ARM/STATE/ENABLED` | `std_msgs/Bool` | Arm enable level from the global rover master |
| `/ARM/STATE/TORQUE_ENABLED` | `std_msgs/Bool` | Applied OpenCAN torque level from the hardware |
| `/ARM/STATE/HARDWARE_ARMED` | `std_msgs/Bool` | Hardware completed IP enable; required for `/ARM/READY` |
| `/ARM/STATE/DRIVE_FAULT` | `std_msgs/UInt8MultiArray` | Hardware drive fault/not-ready joint indices; blocks `/ARM/READY` |
| `/ARM/JOINT/CURRENT_*` | `std_msgs/Float32` | Five measured joint angles [rad] |
| `/ARM/JOINT/TORQUE_*` | `std_msgs/Float32` | Raw CiA 402 torque for base/shoulder/elbow |
| `/ARM/JOINT/MOTOR_CURRENT_*` | `std_msgs/Float32` | Raw CiA 402 motor current for base/shoulder/elbow |

Outputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/JOINTS/POSE` | `custom_interfaces/ArmJointsRequest` | Sole authorized pose and arm-state snapshot to the safety limits node |
| `/ARM/CMD_VELOCITY` | `custom_interfaces/Velocity` | Teleop velocity forwarded to the planner |
| `/ARM/READY` | `std_msgs/Bool` | True only while enabled, torqued, E-stop clear, and all five joints have fresh feedback |
| `/ARM/STATE/CONTROL_SOURCE` | `std_msgs/UInt8` | Current owner: none/teleop/auto/typing/action-driver |
| `/ARM/STATE/LIMIT_MODE` | `std_msgs/UInt8` | Active `ArmLimitMode` |
| `/ARM/STATE/LOCKED_JOINTS` | `std_msgs/UInt8MultiArray` | Locked joint indices |
| `/ARM/STATE/PLANAR` | `std_msgs/Bool` | Planar modifier state |
| `/ARM/STATE/FLIPPED` | `std_msgs/Bool` | Authoritative side |
| `/ARM/STATE/ZENITH` | `std_msgs/Bool` | Observed straight-up region flag |
| `/ARM/STATE/ERROR` | `std_msgs/UInt32` | Packed refusal event: `(seq << 16) \| (code << 8)` |
| `/ARM/STATE/ERROR_REASON` | `std_msgs/String` | Human-readable refusal reason |
| `/ARM/ACTION/ADMIT` | `std_msgs/UInt8MultiArray` | `[action, limit_mode]` admission |
| `/ARM/HARDWARE/TORQUE_ENABLED` | `std_msgs/Bool` | Gated OpenCAN torque level |
| `/ARM/HARDWARE/RESTING` | `std_msgs/Bool` | Hardware resting latch |
| `/ARM/END_EFFECTOR/COMMAND` | `std_msgs/String` | Gripper and solenoid commands |

Behaviour:

- Every requestable source (teleop, auto, typing) needs a ready arm and no
  active E-stop. Releasing control is always accepted.
- Typing ownership does not change the limit mode, `ArmPolicy`, or the
  operator's lock list; it only changes which source owns motion.
- An active action reports `action_driver` ownership; it cannot be requested
  through `/ARM/CONTROL/REQUEST`.
- `/ARM/READY` requires no E-stop, an enabled arm, the hardware armed level,
  OpenCAN torque on, and fresh feedback from all five measured joints. The
  master never publishes `/ESTOP` or `/ARM/STATE/ENABLED`.
- Any nonzero teleop sample on a ready, non-E-stopped arm claims teleop
  ownership. It cancels an active action and clears the co-bot, calibration,
  typing, and auto latches before the velocity is forwarded. Teleop is the
  manual override, so it does not need a separate control request.
- An action pose is authorized only while the action driver reports an active
  state; an active action blocks planner fallback.
- The master owns joint locks and the effective limit mode, including the
  `FULL_RANGE` mode for action travel, the planar mode retained for action
  travel, and the `RESTING` mode. Operator locks remain enforced in every
  mode; resting is rejected when a required joint is locked.
- The master tracks the observed zenith region from the measured pose. While
  the arm is in the straight-up cylinder, `/ARM/STATE/ZENITH` is true and the
  base joint is added to the effective lock set, even outside the zenith
  action.
- The master also tracks the measured end-effector octant. In octants 3
  (back-high), 5 (front-low), and 7 (back-low), it refuses to leave planar
  mode and uses that octant for startup mode inference.
- A refused gate command is published on the basestation error stream with the
  real policy reason, so a blocked un-planar in octant 5 shows
  `Planar locked: restricted octant requires planar` on screen. Ignored
  commands and malformed commands are published too. A refusal never sends a
  policy-state update.
- The master sends that `ArmState` with every authorized pose.
- The master publishes `/ARM/STATE/FLIPPED` and `/ARM/ACTION/ADMIT` so the
  action driver consumes authoritative side and admission instead of
  inferring them.
- The master publishes the authorized pose at the control rate and stops
  forwarding it on E-stop, stale feedback, or a released control source.
- On ownership change it publishes zero velocity and `stop_jog`.
- Limit/lock commands are applied by the master; `gripper_up`,
  `gripper_down`, `fire_solenoid`, and `stop_jog` route to the end effector.

## `arm_safety_limits_node`

Validates the master-owned arm state, applies the matching limits, locks,
and per-joint acceleration ceiling,
and is the only writer of the five `/ARM/JOINT/TARGET_*` topics. It does not
plan, generate motion, own state, or arbitrate ownership. `arm_master_node`
is the only publisher of the authorized pose stream.

Inputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/JOINTS/POSE` | `custom_interfaces/ArmJointsRequest` | Authorized pose, provenance source, and authoritative `ArmState` |
| `/ARM/READY` | `std_msgs/Bool` | Master-owned motion gate: enabled, torqued, E-stop clear, fresh feedback |
| `/ARM/JOINT/CURRENT_*` | `std_msgs/Float32` | Five measured joint angles [rad] |
| `/ESTOP` | `std_msgs/Bool` | Stops target writes while asserted |

Outputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/JOINT/TARGET_*` | `std_msgs/Float32` | The only arm target writers |
| `/ARM/JOINTS/BOUNDED_POSE` | `custom_interfaces/ArmJointsRequest` | Post-limit, post-lock, post-ramp pose and state snapshot |

The master state selects the enforcement policy; `source` is provenance:

| `state.limit_mode` | Policy |
| --- | --- |
| Any mode | Matching limit set, supplied locks, per-joint acceleration/velocity ceiling |

Behaviour:

- The master is the sole arbiter and state owner; the safety limits node never chooses
  between producers or transitions state.
- The safety limits node selects limits from `limit_mode` only, never from `source`.
- Locks are captured from the measured angle at the lock edge and enforced
  exactly as the master supplies them, including during resting. The safety
  limits node never releases or adds a lock.
- Every mode follows the producer's per-joint increments under a per-joint
  acceleration ceiling. The scalar `max_joint_speed` is an upper cap, not a
  trajectory; safety does not re-time the pose stream.
- Within 5 degrees of a position limit, the velocity cap ramps linearly down
  to half speed at the limit. The easing applies only toward that limit, so
  backing away is not slowed.
- When the authorized pose stream goes quiet, safety decelerates to zero and
  holds instead of dropping to silence.
- The safety limits node republishes the final enforced pose on
  `/ARM/JOINTS/BOUNDED_POSE` with the same source and state.
- Invalid limit modes or lock snapshots are rejected.
- E-stop or `ready=false` stops target writes.

The safety limits node is runnable before the planner exists, but it has
no motion stream until the master publishes an authorized pose. Startup mode
inference uses the measured joint angles against the safety limits node's limit sets; the
finer forward-kinematics octant rules will move here with the shared
kinematics.

## `arm_action_driver_node`

Owns homing, side flips, the zenith pose, the `guide_orientation` snap, and
the resting collapse/restore sequence. It publishes `ArmJointsPose` with
`source = "action_driver"` on `/ARM/JOINTS/REQUEST`; it never writes hardware
targets.

Inputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/COMMAND` | `std_msgs/String` | Action commands; non-action commands are ignored |
| `/ARM/JOINT/CURRENT_*` | `std_msgs/Float32` | Five measured joint angles [rad] |
| `/ARM/STATE/ENABLED` | `std_msgs/Bool` | Enable level for move admission |
| `/ARM/READY` | `std_msgs/Bool` | Arm-wide motion gate; the driver waits for it before stepping |
| `/ARM/STATE/PLANAR` | `std_msgs/Bool` | Planar mode state |
| `/ARM/STATE/FLIPPED` | `std_msgs/Bool` | Authoritative side |
| `/ARM/ACTION/ADMIT` | `std_msgs/UInt8MultiArray` | `[action, limit_mode]` admission |
| `/ARM/STATE/LIMIT_MODE` | `std_msgs/UInt8` | Envelope the driver plans its target within |
| `/ARM/STATE/LOCKED_JOINTS` | `std_msgs/UInt8MultiArray` | Joints the action must leave alone |
| `/ARM/STATE/TORQUE_ENABLED` | `std_msgs/Bool` | Applied torque level for the restore |
| `/ESTOP` | `std_msgs/Bool` | Stops action stepping |

Outputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/JOINTS/REQUEST` | `custom_interfaces/ArmJointsPose` | Action pose and `max_joint_speed` for master arbitration |
| `/ARM/ACTION/ACTIVE` | `std_msgs/Int8` | `IDLE`/`HOMING`/`FLIPPING`/`ZENITH`/`RESTING`/`GUIDE` |
| `/ARM/ACTION/TORQUE_REQUEST` | `std_msgs/Bool` | Torque/resting intent for the master to gate |

Behaviour:

- Commands: `homing`/`home`, `home_joint:<n>`, `flip`, `zenith`,
  `resting`, and `guide_orientation`; the matching `*_release` commands stop
  or pause their action.
- `home_joint:<n>` moves only that joint. Every other joint is held at its
  measured angle for the move, even when the driver's last action setpoint is
  stale.
- `guide_orientation` is a one-shot action. It snaps the measured
  end-effector orientation to the nearest exact axis-aligned pose while
  preserving position. It runs from measured feedback, so it works while the
  SpaceMouse is idle and does not leave a planner target behind.
- The driver consumes action commands directly from `/ARM/COMMAND`. The
  master arbitrates the pose and chooses the limit mode. The driver reports
  which action is active, reads the published limit mode, locked-joint
  list, flipped state, and `/ARM/READY`, and publishes a target pose plus a
  `max_joint_speed` cap. It waits for `/ARM/ACTION/ADMIT` before moving. The
  safety limits node applies the final acceleration ceiling and remains the
  hard gate.
- Every action, including resting, advances its own internal per-joint
  setpoint. Resting does not publish its final goal and rely on safety to
  create the trajectory.
- Homing and flip are side-aware. A flip started from a front or back
  workspace octant requires planar mode; only a side octant flips directly.
  Zenith holds the measured base and wrist twist. A repeated zenith command
  starts the controlled exit.
- Resting requires planar mode for an operator command. It drives the
  crouch/push/collapse sequence, removes torque while collapsed, and
  restores only to the crouch pose `[0, 0, 135, 0, 0]`; homing is a separate
  operator action.

## `arm_teleop_node`

Turns the basestation's atomic SpaceMouse sample into a normalized Cartesian
velocity. It does not command the arm directly: the master arbitrates
`/ARM/TELEOP/CMD_VELOCITY` onto `/ARM/CMD_VELOCITY` while teleop owns the
arm.

Inputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/BASESTATION/spacemouse/axes` | `custom_interfaces/SpaceMouseAxes` | One atomic sample of all six logical axes (device signs already applied) |

Outputs:

| Topic | Type | Notes |
| --- | --- | --- |
| `/ARM/TELEOP/CMD_VELOCITY` | `custom_interfaces/Velocity` | Linear [m/s] and angular [rad/s] intent in the arm base frame |

Shaping is owned by the node and its shared constants:

- Identity per-axis signs (the basestation normalizes device orientation), deadzone with entry hysteresis, and a power curve.
- A release sample is published immediately even if it lands inside the
  normal control-rate window, so the stop cannot be lost when the
  basestation's short zero burst ends.
- A dropout hold bridges brief zero samples; an axis that stops refreshing
  is zeroed after `TELEOP_INPUT_TIMEOUT_SEC`.
- Linear and angular vectors are scaled to unit magnitude before the
  sensitivity conversion, so a diagonal push cannot exceed single-axis
  speed.
- The gripper and solenoid are deliberately absent; they belong to
  `arm_end_effector_node`.

The basestation publishes only `/BASESTATION/spacemouse/axes` for the six
axes and keeps the SpaceMouse buttons on their per-signal topics.

## `arm_simulated_teensy_node`

Opt-in stand-in for the Teensy's wrist and gripper channels when the real
wrist hardware is absent. It does not touch the OpenCAN motors; the hardware
node still owns base, shoulder, and elbow.

- Publishes `TEENSY_HEARTBEAT` at 10 Hz so `master_node` can consider the arm
  alive.
- Publishes `READ_WRIST_BEND` and `READ_WRIST_TWIST` at the arm control rate
  with both wrists pinned at `0 rad`.
- Follows `/ARM/STATE/ENABLED` and the raw `CAN/TX/ARM/ENABLE_ARM` frame.
- Disables while `/ESTOP` is asserted.

It is not part of `arm_launch.xml` or `main_launch.xml`. The autoboot
`--maker-faire` mode starts it explicitly. `simulation_launch.xml` starts it
with `publish_feedback=false`, so Gazebo gets only the heartbeat and enable
path while `arm_sim_node` owns the joint feedback.

## Simulation

`rover_simulation/arm_sim_node` replaces `arm_hardware_node` in Gazebo. It
uses the same `/ARM/JOINT/*`, `/ARM/STATE/ENABLED`, and `/ESTOP` topics, but
sends joint positions directly to the Gazebo `arm_cont` controller on
`/GAZEBO/ARM/JOINT/TARGET`. The arm is kinematic: the simulator publishes the
same commanded angle as `current`, so `current == target` without an arm PID
or a settling interval. It republishes the arm-only view on
`/GAZEBO/ARM/JOINT/CURRENT`. It shares the motor calibration, limits, and
constants from `helpers.arm_constants`. It has no solenoid handler:
`/ARM/HARDWARE/FIRE_SOLENOID` is a send-only command, and Gazebo has no
striker or solenoid feedback model.

The hardware-facing behaviour matches `arm_hardware_node`, not just the
topic names:

- Targets use the same static hardware envelope as `arm_hardware_node`; the
  safety limits node clamps to the active limit mode.
- Targets are dropped while the arm is disabled, E-stopped, or an OpenCAN
  joint is torque-disabled.
- `/ESTOP` holds the measured pose and blocks enables until it clears; it does
  not change the torque level.
- The torque level is followed from the master, not latched by the action
  driver. The action driver publishes a torque request; the master owns the
  hardware level, resting latch, timeout, and restore policy.
- `/ARM/STATE/TORQUE_ENABLED` is published at startup, on every change, and
  once per second for late subscribers.

Simulation-only behaviour is limited to the Gazebo backend, direct kinematic
target reflection, and the boot move to `HOMING_TARGET` (`[0, 45, -45, 0,
0]` degrees). The boot move is necessary because the Gazebo controller can
start after the model, so the arm would otherwise latch a gravity-sagged pose
as home.

See `src/simulation/README.md` for the Gazebo stack and topic namespaces.

## Shared constants

`helpers/arm_constants.py` is the single source for:

- joint order and ROS topic names,
- gripper travel and home pose,
- mechanical, resting, and per-mode limit sets, plus
  `hardware_angle_limits()` for the final hardware safety envelope,
- master-owned limit-mode/lock state topics and action stream enums,
- master ownership, pose-input, authorized-pose, and readiness topics,
- `ArmJoint`, the single joint-index enum, and the per-motor
  `ARM_MOTOR_PARAMS` calibration,
- CiA 402 profile settings,
- CAN command/feedback mappings,
- control timing (`DT`), teleop rate/timeout, and gripper-jog tuning,
- SpaceMouse axis names, sensitivity, and input shaping (device signs are applied by the basestation).

`arm_sim_node` and the arm nodes both import it as
`helpers.arm_constants`, so there is no second copy of the calibration.

`constants/can_frames.py` builds a fresh copy of a CAN template for each send,
so callers never mutate the shared `TEENSY_CAN_MESSAGES` singletons.

## Build and run

```bash
colcon build --symlink-install --packages-select \
    custom_interfaces basestation constants arm rover_simulation
source install/setup.bash

ros2 run arm arm_hardware_node
ros2 run arm arm_end_effector_node
ros2 run arm arm_master_node
ros2 run arm arm_safety_limits_node
ros2 run arm arm_teleop_node
ros2 run arm arm_simulated_teensy_node   # opt-in
ros2 run rover_simulation arm_sim_node   # needs Gazebo
```

Launch the currently implemented stack with:

```bash
ros2 launch arm arm_launch.xml          # all arm executables; unimplemented nodes are shells
ros2 launch main main_launch.xml        # real-rover composition
```

## Not yet ported

The following behaviour is intentionally absent until its node is ported:
planner command routing beyond the safety limits node and end effector, IK,
typing, telemetry error sequencing, and the `ArmCommand`/`ArmError` message
types.
