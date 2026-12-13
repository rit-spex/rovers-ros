# Arm Stack Contracts

This document is the normative contract for the arm control stack. It defines
what each node owns, what it may publish, and which invariants the rest of the
system is allowed to rely on. Where an older README or design note conflicts
with this document, this document wins.

This describes the intended contract, not a claim that the current
implementation already satisfies it. Topic names introduced here as contract
channels may not exist in the current code yet.

The key words MUST, MUST NOT, SHOULD, and MAY are used normatively.

---

## 1. Layers and ownership

There are two distinct "master" roles. They must not be conflated.

| Layer | Node | Owns |
| --- | --- | --- |
| Rover safety | `main/master_node` | Rover `/ESTOP`, arm enable level, subsystem heartbeats |
| Arm arbitration | `arm_master` | Arm control source, limit mode, joint locks, planar/flipped state, readiness, authorized arm pose, end-effector gating, hardware torque/resting levels |
| Action motion | `arm_action_driver` | Action state machine and the internal setpoint ramp for homing, flip, zenith, and resting |
| Safety enforcement | `arm_safety_limits` | Joint locks, limit enforcement, write-path acceleration/velocity ceiling, sole writer of the five joint targets |
| Hardware | `arm_hardware_node` / `arm_sim_node` | CAN/Gazebo transport, feedback, final hardware envelope, E-stop hold |

```text
global rover master
    │  /ESTOP, /ARM/STATE/ENABLED
    ▼
arm_master ── /ARM/JOINTS/POSE ──> arm_safety_limits
    ▲                                  │
    │ /ARM/JOINTS/REQUEST              │ /ARM/JOINT/TARGET_* (five)
    │                                  ▼
planner / action_driver           arm_hardware / arm_sim

arm_action_driver ── action state, torque intent ──> arm_master
arm_action_driver ── /ARM/COMMAND (action commands only) <── basestation
```

The global rover master is never an arm motion authority. The arm master is
never the rover E-stop authority.

---

## 2. Command ingress contract

### 2.1 Command partitions

`/ARM/COMMAND` is a partitioned command topic. No consumer may act on a
command outside its partition.

| Command kind | Owner | Examples |
| --- | --- | --- |
| Gate / policy | `arm_master` | `pnp_normal`, `planar`, `toggle_flipped`, `toggle_joint_lock:<n>` |
| End effector | `arm_master` routes to `arm_end_effector` | `gripper_up`, `gripper_down`, `fire_solenoid`, `stop_jog` |
| Control ownership | `arm_master` | `/ARM/CONTROL/REQUEST` (separate topic) |
| Planner mode | `arm_route_planner` | `position_drive`, `joint_drive`, `toggle_position_lock`, `toggle_orientation_lock`, `sync_target`, `hold` |
| Action | `arm_action_driver` | `flip`, `flip_release`, `home`, `home_release`, `home_joint:<n>`, `zenith`, `resting`, `guide_orientation` |

Action and planner-mode commands are intentional exceptions to "all inputs
go through the arm master." The action driver and route planner consume their
own semantic commands directly; the arm master observes resulting state but
does not act on those commands itself.

A node that receives a command outside its partition MUST ignore it.

### 2.2 Action admission

An action command starts an action request in `arm_action_driver`. It does not
grant permission to move.

The action driver MUST:

1. Enter the requested action state.
2. Publish that state on `/ARM/ACTION/ACTIVE`.
3. Publish no moving pose until the arm master has published the limit mode
   and effective lock set for that action.
4. If admission does not arrive, remain in the action state without moving,
   or wait for `/ARM/ACTION/CANCEL`.

The arm master MUST:

1. Validate arm readiness, E-stop state, and ownership when it sees the action
   state.
2. Publish the action's limit mode, effective lock set, and planar/flipped
   state.
3. Publish `/ARM/ACTION/ADMIT` with the active action state and the limit
   mode it was admitted under once those are public.
4. Publish `/ARM/ACTION/CANCEL` when the action must not run.

Withholding the required limit mode or admission is a denial. The action
driver MUST NOT infer the limit mode from measured angles, from `source`, or
from its own configuration.

### 2.3 Invalid-action visibility

Every `ArmActionDriverNode.reject(...)` invalid-action rejection MUST also
publish `/ARM/STATE/ERROR` as `std_msgs/UInt32`, using the shared protocol's
numeric arm-error codes, and publish the unchanged, human-readable rejection
reason on `/ARM/STATE/ERROR_REASON` as `std_msgs/String`. The arm node needs
no runtime `rover_protocol` package. The packed numeric value is:

```text
(error_sequence << 16) | (arm_error_code << 8)
```

- `arm_error_code` is nonzero for a rejection; ordinary rejections use
  `ARM_ERROR_REJECTED` (23), and unknown actions use
  `ARM_ERROR_UNKNOWN_COMMAND` (22).
- No error argument is emitted; the low byte is zero.
- `error_sequence` wraps at 255 and increments on every rejection, including
  repeated identical invalid commands, so basestation can observe new events.
- ROS log suppression MUST NOT suppress the basestation error event.

`telemetry_uplink_node` forwards `arm_error_code`, `arm_error_arg`, and
`arm_error_seq`, plus the original `arm_error_message`, in the `arm_status`
packet to basestation. Basestation MUST show `arm_error_message` when nonempty
instead of replacing it with generic text for `arm_error_code`. An admission
`action = 0` remains a separate denial signal and does not itself prove that an
invalid-action error occurred.

The arm master uses the same stream for a refused gate command. A rejected
limit-mode or side change publishes `ARM_ERROR_REJECTED` (23) with the
unchanged policy reason, such as
`Planar locked: restricted octant requires planar`. A command that is ignored
because of E-stop, incomplete feedback, or an active action publishes the full
"ignored" reason. An unknown gate command publishes
`ARM_ERROR_UNKNOWN_COMMAND` (22). A refusal MUST NOT publish a policy-state
update. The master MUST publish the reason before the packed sequence changes
so the basestation banner shows the matching text when it refreshes.

The route planner uses the same packed format for a teleop stall: it publishes
`ARM_ERROR_REJECTED` (23) with no argument and the stall reason on
`/ARM/STATE/ERROR_REASON`. Each new stall episode increments its own sequence
counter, so a repeated stall is still a visible new event.

---

## 3. Arm master contract

### 3.1 Owns

`arm_master` is the sole owner of:

- arm control source (`NONE`, `TELEOP`, `AUTO`, `TYPING`, `ACTION_DRIVER`,
  `COBOT`, `CALIBRATION`),
- active `ArmLimitMode`,
- operator joint locks and effective lock set,
- planar, flipped, and observed zenith-region flags,
- `/ARM/READY`,
- the authorized `ArmJointsRequest` on `/ARM/JOINTS/POSE`,
- hardware torque and resting latch levels,
- end-effector command gating.

### 3.2 MUST

- MUST be the only publisher of `/ARM/JOINTS/POSE`.
- MUST be the only publisher of `/ARM/STATE/LIMIT_MODE`,
  `/ARM/STATE/LOCKED_JOINTS`, `/ARM/STATE/PLANAR`,
  `/ARM/STATE/FLIPPED`, and `/ARM/STATE/ZENITH`.
- MUST be the only publisher of `/ARM/ACTION/ADMIT`.
- MUST be the only publisher of `/ARM/HARDWARE/TORQUE_ENABLED` and
  `/ARM/HARDWARE/RESTING`.
- MUST validate that a producer pose comes from the currently authorized
  source before latching or forwarding it.
- MUST ignore producer poses while E-stop is asserted.
- MUST reject any pose containing a non-finite joint angle.
- MUST require fresh, finite feedback from all five joints for `/ARM/READY`.
- MUST require an empty `/ARM/STATE/DRIVE_FAULT` for `/ARM/READY`.
- MUST gate end-effector commands on `/ARM_READY` and E-stop.
- MUST stop authorizing new poses on ownership release. The safety layer
  decelerates and holds the last bounded target; an action driver release also
  publishes its final frozen hold pose.
- MUST clear stale poses and action state on E-stop. It MUST NOT authorize a
  pose that arrived during E-stop after the E-stop clears.
- MUST NOT auto-resume an action after E-stop, disable, or feedback loss.
  A new operator command is required.
- MUST NOT generate joint motion, write joint targets, or choose limits based
  on the producer's `source` string.
- MUST NOT release an operator lock implicitly for any action.
- MUST publish `/ARM/STATE/ZENITH` from the measured pose, not from the
  action state alone. The flag is true whenever the arm is in the straight-up
  cylinder around the base z-axis.
- MUST add the base joint to the effective lock set while the observed zenith
  region is active, and MUST keep the base locked for the whole region even
  when no zenith action is running.
- MUST enforce the octant exit lock: while the measured end effector is in
  octant 3 (back-high), 5 (front-low), or 7 (back-low), the operator MUST NOT
  be able to leave planar mode.
- MUST use the measured end-effector octant for startup mode inference.
- MUST publish every refused or ignored gate command on `/ARM/STATE/ERROR` and
  `/ARM/STATE/ERROR_REASON`, using `ARM_ERROR_REJECTED` (23) for refusals and
  `ARM_ERROR_UNKNOWN_COMMAND` (22) for malformed commands, and MUST NOT
  publish a state update for a command it did not apply.

### 3.3 Readiness contract

`/ARM/READY` is true only when all of the following hold:

- `/ESTOP` is false,
- the arm is enabled,
- the hardware reports `/ARM/STATE/HARDWARE_ARMED` true,
- OpenCAN torque is enabled,
- `/ARM/STATE/DRIVE_FAULT` is empty (no faulted or not-operation-enabled
  drive),
- every one of the five measured joints has a finite sample within the
  feedback timeout.

Missing, stale, `NaN`, or infinite feedback makes readiness false. Readiness
is not a motion command; it is a gate.

---

## 4. Action driver contract

### 4.1 Role

`arm_action_driver` is an input node. It generates action setpoints and
publishes them to the arm master. It never writes hardware targets.

Discrete actions include homing, side flips, zenith, resting, and the
one-shot `guide_orientation` orientation snap. Guide computes the nearest
axis-aligned orientation from measured feedback and moves there; it is not a
route-planner mode and does not depend on the SpaceMouse.

### 4.2 MUST

- MUST consume action commands directly from `/ARM/COMMAND`, and MUST ignore
  non-action commands.
- MUST own the complete internal setpoint ramp for every action, including
  resting. It MUST NOT publish a final goal plus a speed cap and rely on
  `arm_safety_limits` to create the trajectory.
- MUST publish `ArmJointsPose` with `source = "action_driver"` on
  `/ARM/JOINTS/REQUEST` while an action is moving.
- MUST publish moving setpoints at the arm control rate.
- A `home_joint:<n>` command MUST move only joint `n`. Every other joint MUST
  be held at its measured angle for the action, never at a stale action
  setpoint.
- MUST read limit mode, effective locks, planar/flipped state, and readiness
  from `arm_master`. It MUST NOT infer policy state independently.
- MUST NOT publish `/ARM/JOINT/TARGET_*`.
- MUST NOT publish `/ARM/JOINTS/POSE`.
- MUST NOT publish hardware torque or resting topics. It publishes a torque
  *request* to the arm master, and the master publishes the hardware level.
- MUST NOT move before the master publishes the required limit mode and
  effective lock set.
- MUST abort on E-stop or arm disable and remain stopped until a new command.
- MUST hold the last action setpoint on release or cancel and MUST NOT
  continue incrementing toward the final target.
- MUST NOT use measured feedback as a closed-loop position target after the
  action starts. Feedback is for arrival checks, stall detection, and lock
  awareness only.

### 4.3 Synchronization contract

For a multi-joint move:

- The joint with the largest travel time at its per-joint speed cap determines
  the move duration.
- Every other moving joint is slowed so all moving joints arrive together.
- Synchronization MAY change only speeds. It MUST NEVER alter a target angle
  or choose a different path.
- A joint whose start-to-target travel is less than 10 degrees bypasses
  synchronization and moves at its own safe per-joint speed. It MUST NOT be
  implemented as a one-cycle position jump.
- A lock or unlock during a move MUST NOT rescale another joint's planned
  speed.
- The internal output MUST reach the target before the action is considered
  complete. Measured feedback alone is not sufficient proof of arrival.

### 4.4 Release and hold contract

On release, cancel, or preemption:

- The internal ramp MUST freeze at its last output.
- The driver MUST publish that frozen setpoint as the final action pose.
- The driver MUST NOT continue toward the original final target.
- A continuous static publish stream is not required. Once the frozen
  setpoint has been published, the master and safety layer may retain the last
  bounded target.
- A new trigger may resume from the frozen setpoint or start a new move,
  according to the action's semantics.

This intentionally relaxes the older "continue publishing the last setpoint
while static" requirement. The control-rate requirement applies while the
action is moving.

### 4.5 Resting contract

- Resting MUST use the same action-driver motion discipline as homing, flip,
  and zenith: internal per-joint setpoints, limits, locks, and a final hold.
- Resting MUST be rejected if the shoulder or elbow is operator-locked.
- Resting MUST NOT release locks. Wrist locks may remain enforced while the
  shoulder and elbow move.
- Torque removal and restore are requests to the arm master. The action driver
  does not own the hardware torque topic.

---

## 5. Safety limits contract

### 5.1 Role

`arm_safety_limits` is the final enforcement point between the arm master and
the hardware. It is deliberately narrow: it validates, limits, locks, and
slows. It does not plan, generate trajectories, own state, or arbitrate
ownership.

### 5.2 MUST

- MUST be the only publisher of the five `/ARM/JOINT/TARGET_*` topics.
- MUST consume `/ARM/JOINTS/POSE` from the arm master only.
- MUST consume `/ARM/READY` and `/ESTOP` directly. It MUST NOT depend solely
  on a master-produced permission bit.
- MUST reject an entire pose if any joint angle is non-finite.
- MUST reject a pose with an invalid limit mode or malformed lock set.
- MUST treat `source` as provenance only. `source` MUST NEVER select limits,
  locks, or any other policy.
- MUST enforce locks, then limits, then the acceleration/velocity ceiling, in
  that order.
- MUST stop writing or actively hold when required feedback is missing.
- MUST NOT release, add, or infer a lock. It enforces exactly the effective
  lock set supplied by the arm master.
- MUST NOT write the gripper target.
- MUST NOT own or transition arm state.
- MUST NOT use measured feedback to pull the command backward after the
  initial seed. The write path is open-loop with respect to feedback.
- MUST NOT simply stop publishing while the arm is still moving. If the
  authorized pose stream goes quiet, it MUST decelerate to zero and hold.

### 5.3 Lock contract

A lock is absolute and has the highest priority.

- On the first cycle a joint is locked, safety MUST capture the measured joint
  angle as the hold.
- Safety MUST NOT use the in-flight command reference as the hold.
- Safety MUST set the joint's command to the captured hold and zero its
  velocity.
- Safety MUST keep publishing the held target, or an explicit zero-velocity
  command where the hardware supports velocity mode, for the entire lock.
- Safety MUST NOT move a locked joint to satisfy a new limit mode.
- Safety MUST NOT release a lock because an action, resting sequence, or mode
  change wants the joint.
- If no finite measured angle exists at lock time, safety MUST fail closed and
  write no target rather than inventing a hold or passing the requested
  target through.
- When the lock is released, motion resumes from the captured hold, not from
  the pre-lock command lead.
- The observed zenith region is an automatic base lock sourced from the
  master state. Safety enforces it exactly like an operator base lock; it
  does not infer the region itself.

### 5.4 Limit and override contract

- The active limit mode is selected by `arm_master` and carried in `ArmState`.
- Safety MUST map the mode to the per-joint bounds and clamp the requested
  target before applying the velocity/acceleration limit.
- `FULL_RANGE` and `RESTING` are explicit override modes. Safety MUST accept
  them only as master-issued state, and SHOULD log every override transition.
- Safety MUST NOT derive an override from `source` or from an action name.
- If a target is outside the active limit interval, safety MUST clamp it in a
  way that does not send the joint the long way around a hard stop.

### 5.5 Slew and acceleration contract

The write-path limiter is an **acceleration ceiling**, not a blind velocity
scale and not a closed-loop position controller.

For each joint independently:

- Track a command position and a command velocity.
- Limit the change in command velocity to the joint's maximum acceleration.
- Limit the command velocity to the joint's maximum velocity.
- Clamp the target to the active position limits before computing motion.
- Do not overshoot the target. When the remaining travel is less than one
  step, land exactly and set velocity to zero.
- Do not pull back toward measured feedback.
- Do not hold a position by servo action after the target stops changing.
  After the target freezes, decelerate to zero and hold the last command.

The limiter MUST:

- be joint-independent: one joint's lock, limit, or ramp MUST NOT change
  another joint's commanded speed or position,
- pass through a gentler input profile without scaling it down,
- clamp only sudden changes that exceed the acceleration/velocity ceiling,
- use the actual elapsed time between updates, clamped to a safe maximum.

The scalar `max_joint_speed` in `ArmJointsPose` is an upper cap only. Safety
MUST NOT use it to re-time or uniformly resample the pose stream. If the
action driver has already produced per-joint synchronized increments, safety
must follow those increments and apply only per-joint motor and acceleration
limits.

### 5.6 Stale input contract

When the authorized pose stream is stale:

1. Enter a stopping state.
2. Decelerate each joint to zero using the acceleration ceiling.
3. Hold the resulting bounded pose.
4. Do not accept a new pose until it passes the normal validation path.

Safety MUST NOT drop to complete silence while a joint still has nonzero
commanded velocity.

---

## 6. Hardware contract

`arm_hardware_node` and `arm_sim_node` are the hardware boundary. They are the
final defense-in-depth layer, not a policy owner.

### 6.1 MUST

- MUST follow the five target topics produced by safety.
- MUST follow the torque level published by the arm master.
- MUST publish measured joint angles and available velocity feedback.
- MUST publish `/ARM/STATE/DRIVE_FAULT` with the indices of any drive that is
  faulted or has dropped out of Operation Enabled; an empty array means
  healthy.
- MUST publish `/ARM/STATE/HARDWARE_ARMED` true only after every OpenCAN
  drive has confirmed its configured mode (and, for IP drives, the
  interpolation period) and Operation
  Enabled; the arm master MUST include it in `/ARM/READY`.
- MUST retry a failed enable sequence while the enable level is still
  requested and no drive is faulted, without requiring a new operator edge.
- MUST re-arm after a successful explicit fault reset when the enable level
  is still requested.
- MUST NOT arm a drive until every OpenCAN drive reports the mode it is
  configured for (`MOTOR_PP_JOINTS` drives report mode 1, the rest mode 7) and
  Operation Enabled, and MUST NOT preload a cached position tick that is
  older than the feedback timeout.
- MUST confirm the configured `0x60C2` interpolation period on every IP drive
  before arming.
- MUST stream `0x60C1:01` every control cycle while IP mode is active, even
  when the target is unchanged, so the drive's interpolation buffer cannot
  starve. Profile Position drives instead receive one `0x607A` write per new
  target.
- MUST keep the Profile Position drives in mode 1 even while the arm is
  disabled or a fault is latched, so a drive that boots in the wrong mode can
  be reconfigured and fault-reset.
- MUST run the explicit `/ARM/HARDWARE/FAULT_RESET` sequence only while the
  arm is disabled, torque is enabled, and E-stop is clear.
- MUST reject non-finite targets.
- MUST enforce its final hardware envelope. A target outside the envelope is
  dropped or clamped with an error, never silently passed through.
- MUST preserve every signal in a multi-signal CAN frame. In particular,
  `MOVE_WRIST` MUST carry both `Position_Bend` and `Position_Twist`; sending
  one signal with the other defaulted to zero is forbidden.
- MUST hold the measured pose on E-stop and on disable, using the measured
  angles for every joint in the same command.
- MUST NOT auto-resume motion when E-stop clears or enable returns. It waits
  for fresh targets.
- MUST NOT own limit policy, lock policy, ownership, or trajectory
  generation.
- MUST NOT generate motion beyond the explicit E-stop/disable hold.

### 6.2 MAY

- MAY keep an independent envelope and finite-target check as a last-resort
  guard.
- MAY refuse a target while torque is disabled for the OpenCAN joints.
- MAY move the wrist and gripper independently of the OpenCAN torque level,
  as defined by the hardware design.

---

## 7. Teleop and planner contract

### 7.1 Teleop

`arm_teleop` owns device normalization only.

- MUST publish normalized Cartesian velocity on `/ARM/TELEOP/CMD_VELOCITY`.
- MUST NOT publish joint targets or poses.
- MUST zero stale axes.
- MUST NOT know about limit modes, locks, or action state.

Teleop is the manual override. A nonzero teleop sample is an implicit
ownership request: the arm master MUST grant TELEOP, cancel an active action,
and drop any latched co-bot, calibration, typing, or auto pose before
forwarding the velocity. Zero samples are idle input and MUST NOT change
ownership. While teleop owns the arm, the master MUST still forward zero
samples so the planner receives the release immediately; dropping them makes
the planner coast until its velocity timeout.

### 7.2 Planner / typing / future pose producers

A planner or typing node is a pose producer.

- MUST consume only the velocity or input assigned to it.
- MUST plan against the limit mode and locks published by `arm_master`.
- MUST publish `ArmJointsPose` with its own `source` on `/ARM/JOINTS/REQUEST`.
- MUST NOT write `/ARM/JOINTS/POSE` or any `/ARM/JOINT/TARGET_*`.
- MUST NOT transition limit mode, locks, or ownership.
- MUST NOT assume its pose is authorized until `arm_master` forwards it.

`arm_route_planner` is the IK/teleop pose producer:

- MUST consume `/ARM/CMD_VELOCITY`, measured joints, `/ESTOP`,
  `/ARM/STATE/LIMIT_MODE`, `/ARM/STATE/LOCKED_JOINTS`, and
  `/ARM/STATE/FLIPPED`.
- MUST consume only the planner-mode commands in section 2.1 and ignore every
  other `/ARM/COMMAND`.
- MUST mirror the master's limit mode for IK bounds and reset its target on
  E-stop clear instead of resuming a stale trajectory.
- MUST generate a rate-limited teleop reference but MUST NOT run a second
  mechanical/write-path slew. The safety limits node owns the final velocity
  and acceleration ceiling. The teleop reference ramp MUST use the same
  acceleration-limited follower as the safety write path, so normal safety
  tracking lag does not trip the planner's own stall guard.
- A teleop stall means the reference is still asking for motion while the
  measured joints have stopped moving. A constant lagging offset while the
  arm is moving is feedback latency, not a stall. On a stall the planner MUST
  freeze and publish one error event with code `ARM_ERROR_REJECTED` (23) and
  the human-readable reason on `/ARM/STATE/ERROR_REASON`. It MUST clear the
  latch on idle input without publishing motion.
- MUST freeze locked joints at their measured angle in the published intent.
  The lock itself is still enforced only by safety.
- MUST ease a joint's velocity cap over the last 5 degrees before a position
  limit, ramping linearly down to half speed at the limit. The scale applies
  only while moving toward that limit, so pulling away always gets full
  speed. The same `SlewLimiter` helper applies this in the planner reference
  and the safety write path.
- MUST rotate planar linear teleop into the measured base heading before
  applying it to the end-effector frame, so forward/left follow the arm rather
  than the rover. On the flipped side the base heading is negated. Vertical
  translation stays world-vertical; angular teleop stays in the existing
  frame.
- MUST treat `rx` and `ry` as orientation input about the current TCP. A pure
  orientation step MUST hold the commanded Cartesian position; the planner
  MUST correct the rate-limited joint command back onto the desired position
  after the joint-space ramp so interpolation cannot slide the TCP.
- MUST reject a planned pose outside the active mode's octant set:
  non-planar Pick-and-Place excludes octants 3, 5, and 7; planar allows
  octants 1 and 5; planar flipped allows octants 3 and 7. `FULL_RANGE` and
  `RESTING` are action-owned travel modes and skip this gate.
- MUST allow recovery motion when the measured pose is already outside the
  allowed octant set: a candidate is permitted only when it measurably
  reduces the distance to the nearest allowed octant. Motion that stays at
  the same distance or goes deeper remains blocked. This lets teleop or joint
  drive nudge the arm out instead of freezing every direction at the
  boundary. A pose already inside the allowed set never gets this exemption.
- MUST NOT let a front-high or back-high pose cross the `z = 0` plane
  directly into a low side octant. The measured pose must first move into a
  side-high octant, then descend. This prevents a boundary classification
  from turning a straight-down command into an allowed side-low move. The
  side-high pose must also be clear of the front/back boundary by the octant
  side margin, so boundary jitter cannot fake a side transition.
- Position and orientation locks are planner-local target filters, not
  master-owned policy state. Position lock suppresses translation input;
  orientation lock captures the target orientation when enabled. They apply
  to Cartesian teleop and position drive, not to direct joint drive.
- MUST publish measured FK on `/ARM/STATE/POSE` for basestation telemetry.
- MUST publish producer poses only while the operator is actively driving the
  planner. It MUST publish the final zero-velocity pose once when input ends,
  then stop publishing. An idle planner MUST NOT keep a stale planner pose
  fresh or override another producer.
- MUST NOT publish ownership, flags, operation mode, or hardware levels. It
  is not a second master or a target gate. It MAY publish a teleop-stall
  event on `/ARM/STATE/ERROR` and `/ARM/STATE/ERROR_REASON` so the
  basestation shows the actual stall reason.

---

## 8. End effector contract

The gripper and solenoid are an explicit exception to the five-joint safety
path.

- `arm_master` MUST gate end-effector commands on readiness and E-stop.
- `arm_end_effector` MUST own the gripper target and solenoid strike.
- `arm_end_effector` MUST publish `/ARM/JOINT/TARGET_GRIPPER` directly to
  hardware.
- `arm_end_effector` MUST NOT write any of the five arm joint targets.
- `arm_end_effector` MUST stop a jog on E-stop and when readiness is lost.
- `arm_safety_limits` MUST NOT own or publish the gripper target.

If the gripper/solenoid are ever brought under safety enforcement, this
exception must be removed from this document and the message/topic contracts
updated together.

---

## 9. Topic contract summary

| Topic | Sole publisher | Intended consumers | Meaning |
| --- | --- | --- | --- |
| `/ESTOP` | global rover master | all safety-relevant nodes | Level-triggered stop |
| `/ARM/STATE/ENABLED` | global rover master | arm master, hardware | Arm enable level |
| `/ARM/STATE/HARDWARE_ARMED` | hardware | arm master | Hardware completed IP enable |
| `/ARM/COMMAND` | basestation | arm master, action driver | Partitioned semantic commands |
| `/ARM/CONTROL/REQUEST` | operator | arm master | Control ownership request |
| `/ARM/TELEOP/CMD_VELOCITY` | teleop | arm master | Normalized Cartesian intent |
| `/ARM/CMD_VELOCITY` | arm master | planner | Arbitrated teleop velocity |
| `/ARM/JOINTS/REQUEST` | planner, action driver, co-bot, calibration | arm master | Producer pose plus source |
| `/ARM/JOINTS/POSE` | arm master | safety | Authorized pose plus authoritative state |
| `/ARM/JOINTS/BOUNDED_POSE` | safety | diagnostics | Post-limit/lock/slew pose |
| `/ARM/JOINT/CURRENT_*` | hardware | master, action driver, safety | Measured joint angles |
| `/ARM/JOINT/TORQUE_*` | hardware, sim | co-bot, sniffer | Raw CiA 402 torque for base/shoulder/elbow |
| `/ARM/JOINT/MOTOR_CURRENT_*` | hardware, sim | sniffer | Raw CiA 402 motor current for base/shoulder/elbow |
| `/ARM/READY` | arm master | safety, action driver, end effector | Motion gate |
| `/ARM/STATE/LIMIT_MODE` | arm master | action driver, planner | Active limit mode |
| `/ARM/STATE/LOCKED_JOINTS` | arm master | action driver, planner | Effective lock indices |
| `/ARM/STATE/PLANAR` | arm master | action driver, planner | Planar modifier |
| `/ARM/STATE/FLIPPED` | arm master | action driver, planner | Authoritative side |
| `/ARM/STATE/ZENITH` | arm master | telemetry uplink, diagnostics | Observed straight-up region flag |
| `/ARM/STATE/POSE` | route planner | basestation telemetry | Measured end-effector pose |
| `/ARM/STATE/ERROR` | action driver, route planner, arm master | telemetry uplink | Packed arm error event |
| `/ARM/STATE/ERROR_REASON` | action driver, route planner, arm master | telemetry uplink | Human-readable error reason |
| `/ARM/ACTION/ACTIVE` | action driver | arm master | Action state/status |
| `/ARM/ACTION/ADMIT` | arm master | action driver | `std_msgs/UInt8MultiArray`: `[action, limit_mode]` admission |
| `/ARM/ACTION/CANCEL` | arm master | action driver | Cancel current action |
| `/ARM/ACTION/TORQUE_REQUEST` | action driver | arm master | Requested torque/resting intent |
| `/ARM/HARDWARE/TORQUE_ENABLED` | arm master | hardware | Applied OpenCAN torque level |
| `/ARM/HARDWARE/RESTING` | arm master | hardware | Resting hardware latch |
| `/ARM/JOINT/TARGET_*` (five) | safety | hardware | Enforced joint targets |
| `/ARM/JOINT/TARGET_GRIPPER` | end effector | hardware | Gripper target |
| `/ARM/END_EFFECTOR/COMMAND` | arm master | end effector | Gated gripper/solenoid command |
| `/ARM/HARDWARE/FIRE_SOLENOID` | end effector | hardware | One-shot solenoid strike |

`ArmJointsPose.source` is provenance only. It identifies the producer for
diagnostics and authorization. It never selects a limit mode, lock set, or
trajectory policy.

`ArmJointsPose.max_joint_speed` is a scalar upper cap. It is not a trajectory
and must not be used to re-time a pose stream.

`ArmState` is authoritative only when published by `arm_master`. A copy of it
in an `ArmJointsRequest` is the master's state snapshot, not a producer-owned
policy.

---

## 10. Failure contract

| Condition | Required behavior |
| --- | --- |
| E-stop asserted | Action driver aborts and holds; master clears latches and stops authorization; safety stops writes; hardware holds measured pose |
| E-stop cleared | Nothing moves until a new command and fresh feedback; no stale pose may be authorized |
| Arm disabled | Action driver aborts; master ready false; hardware holds measured pose while retaining torque where required |
| Feedback stale or non-finite | `/ARM_READY` false; safety writes no new targets; action driver does not start or continue a move |
| Producer pose stale | Safety decelerates to zero and holds; master publishes no new authorized pose |
| Action release / cancel | Action driver freezes at last output, publishes final hold, does not continue to final target |
| Lock engaged | Safety captures measured angle, holds it, zeros velocity; action driver masks it for planning; safety wins |
| Lock released | Motion resumes from safety's captured hold |
| Limit mode change | Master publishes new mode; safety keeps a reference that fits the new envelope, clamps only what must be clamped, and respects the acceleration ceiling |
| Invalid poses / state / lock list | Reject the whole message and retain the previous safe behavior |
| Action driver dies | Master expires action ownership; safety holds or decelerates; hardware holds last target |
| Arm master dies | Safety still gates on direct `/ESTOP` and `/ARM/READY`; no new poses are authorized |
| Safety dies | Hardware retains its final envelope and E-stop hold; no node may take over target writing |

---

## 11. Hard invariants

1. Only `arm_safety_limits` writes the five arm joint targets.
2. Only `arm_master` writes `/ARM/JOINTS/POSE`.
3. Only `arm_master` writes arm policy state, torque, and resting hardware
   levels.
4. Only `arm_action_driver` writes `/ARM/ACTION/ACTIVE`.
5. `source` is provenance; it never selects policy.
6. Locks are absolute. Safety is the final lock authority. No action releases
   locks implicitly.
7. Safety never generates a trajectory beyond decelerating to a stop and
   holding.
8. The action driver never relies on safety to create its action trajectory.
9. Hardware never owns policy, ownership, or trajectory generation.
10. No node auto-resumes motion after E-stop, disable, or feedback loss.
11. The safety write path never pulls the command back toward measured
    feedback after its initial seed.
12. A limit override is valid only when issued by the arm master.

---

## 12. Allowed exceptions

These are deliberate and must be documented in code comments where they
appear:

- Action commands go directly to `arm_action_driver`, not through
  `arm_master`.
- `arm_end_effector` writes `/ARM/JOINT/TARGET_GRIPPER` directly to hardware.
- Hardware writes measured positions directly to CAN on E-stop/disable.
- A static action hold does not require a continuous publish stream; the
  final hold pose plus master/safety retention is sufficient.
- Safety's stop/deceleration behavior is safety enforcement, not motion
  generation.

Any new exception requires an update to this document before it is
implemented.
