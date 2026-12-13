# TYPING_PLAN

Implementation plan for `arm_camera` and `arm_typing`.

This document is a design/implementation plan, not a claim that the nodes are
already complete. The normative interface and ownership rules remain
`CONTRACTS.md`; where this plan and the contract disagree, the contract wins
and this document must be updated.

---

## 1. Goal

Use a camera-detected keyboard to type a text string with the arm and
solenoid.

The stack has two new producers:

| Node | Role |
| --- | --- |
| `arm_camera` | Publishes four keyboard-corner poses in the arm frame. All CV lives in a replaceable `engine.py`. |
| `arm_typing` | Fits the keyboard plane, maps keys, runs a Cartesian PI + IK controller, fires the solenoid, and releases ownership when done. |

The existing arm master remains the sole owner of control source, limit mode,
locks, and the authorized pose. The safety limits node remains the sole writer
of the five joint targets.

---

## 2. Locked-in decisions

- `arm_camera` imports `arm_camera/engine.py`; the node itself performs no CV.
- Corner poses are already expressed in the arm/IK frame. No TF lookup.
- The four ArUco markers are ordered by ID:
  - `0` = top-left
  - `1` = top-right
  - `2` = bottom-right
  - `3` = bottom-left
- The keyboard layout is US QWERTY, normalized to the measured corner
  rectangle.
- Typing is idle at launch. It starts from `/ARM/TYPING/START`.
- Keys are pressed with `fire_solenoid`, then the node releases ownership to
  `TELEOP`.
- Typing is a direct pose producer:
  `ArmJointsPose(source="typing")` on `/ARM/JOINTS/REQUEST`, using its own
  Cartesian PI + IK loop.
- Uppercase input is lowercased with a warning because the arm has no Shift
  effector. Shifted symbols are rejected.

---

## 3. Data flow

```text
external CV / engine.py
        |  four geometry_msgs/Pose corners, arm frame
        v
   arm_camera_node
        |  /ARM/CAMERA/CORNERS  (geometry_msgs/PoseArray)
        v
   arm_typing_node
        |  plane fit
        |  key localization
        |  Cartesian PI + IK
        |
        +--> /ARM/CONTROL/REQUEST     (TYPING)
        +--> /ARM/JOINTS/REQUEST      (ArmJointsPose, source="typing")
        +--> /ARM/COMMAND             ("fire_solenoid")
        +--> /ARM/STATE/ERROR[_REASON]
        +--> /ARM/TYPING/STATUS
        v
   arm_master -> arm_safety_limits -> hardware / arm_sim
```

---

## 4. Frames and units

### Arm IK frame

The kinematics model uses:

```text
+X = right
+Y = forward
+Z = up
origin = arm base yaw axis
units = inches
```

The public typing interfaces use metres:

- `/ARM/CAMERA/CORNERS` positions are metres.
- `ArmJointsPose` joint angles are radians.
- The FK/IK solver works in inches, so the typing controller converts metres
  to inches with `INCHES_PER_METER`.

### Tool axis

The FK model's tool direction is local `+Y`. A key target must use:

```text
tool +X = keyboard x_axis       (along the key row)
tool +Y = -keyboard z_axis      (into the keyboard)
tool +Z = keyboard y_axis       (up the key face)
```

The key point is offset from the keyboard face by:

```text
position = key_center + standoff * keyboard.z_axis
```

`standoff` is measured along the outward normal, toward the arm.

### Corner order

Corners are passed in TL, TR, BR, BL order. The plane fit uses that order to
derive a right-handed keyboard frame whose `z_axis` points out of the
keyboard toward the arm.

If the order is wrong, the normal check must fail rather than silently
mirroring the keyboard.

---

## 5. `arm_camera`

### 5.1 `engine.py` contract

`src/arm_camera/engine.py` is the only place CV belongs. The placeholder
implementation does no camera I/O and no OpenCV work; it returns a synthetic
keyboard so typing can be tested end-to-end.

```python
def detect_corners():
    """Return four geometry_msgs/Pose corners in TL, TR, BR, BL order.

    Positions and orientations are in the arm IK frame (``arm_ik_base``).
    Return None when detection is unavailable.
    """
```

The real CV work replaces this function (or this file) without changing the
node.

The placeholder should use a reachable synthetic keyboard. Initial suggestion:

```text
horizontal keyboard on the rover's right
center ~ (0.50, 0.00, -0.15) m in the arm frame
width  ~ 0.36 m
depth  ~ 0.15 m
normal ~ +Z
```

This is in the right-low octant, which is allowed in `PNP_NORMAL`, and the
tool approaches downward.

### 5.2 `arm_camera_node.py`

Responsibilities:

- Import `engine` from the same package.
- Declare `rate_hz` (default `10.0`) and `frame_id`
  (default `"arm_ik_base"`).
- On a timer:
  - call `engine.detect_corners()` inside `try/except`;
  - reject `None`, wrong count, or non-finite poses;
  - publish `geometry_msgs/PoseArray` on `/ARM/CAMERA/CORNERS` with a fresh
    stamp and the configured `frame_id`.
- Log throttled warnings for invalid engine output.
- Never publish joint targets or authorize motion.

### 5.3 Dependencies

- Add `geometry_msgs` to `arm/package.xml`.

---

## 6. `arm_typing` pure helpers

Create `src/arm_typing/typing_plan.py` with no ROS imports. Keep the geometry,
keyboard, text parsing, and PI math testable without a ROS node.

### 6.1 Keyboard layout

Store the US QWERTY key centers in key units (the layout used by the old
typing prototype). Compute the layout bounding box from the key centers and
key widths, then normalize each key center to:

```text
u, v in [-0.5, 0.5]
u increases to the right
v increases up the key face
```

`parse_key_sequence(text)`:

- maps literal space, tab, and newline to `space`, `tab`, and `enter`;
- supports `{space}`, `{enter}`, `{tab}`, `{backspace}`;
- lowercases uppercase letters; the node logs a one-time warning;
- rejects unknown keys;
- rejects shifted symbols such as `!`, `@`, `{`, `?`, and `~`.

### 6.2 Plane estimation

`plane_from_corners(corners)` accepts four `(x, y, z)` tuples in metres and
returns:

```python
KeyboardPlane(
    center_m,   # mean of the four corners
    x_axis,     # unit TL -> TR
    y_axis,     # unit up the key face
    z_axis,     # unit out of the keyboard toward the arm
    width_m,    # average of top/bottom edge lengths
    height_m,   # average of left/right edge lengths
)
```

Construction:

```text
x_axis = normalize(TR - TL)
z_axis = normalize(cross(BL - TL, TR - TL))
y_axis = cross(z_axis, x_axis)
```

Validation:

- all inputs finite;
- edges non-degenerate;
- the four corners are roughly coplanar;
- opposite edges roughly parallel and equal in length;
- corner angle near 90 degrees;
- `z_axis` points roughly toward the arm base.

Return `None` with a diagnostic when the geometry is not a usable keyboard.

### 6.3 Key target

`key_target(plane, key, standoff_m)`:

```text
position =
    plane.center_m
  + u * plane.width_m  * plane.x_axis
  + v * plane.height_m * plane.y_axis
  + standoff_m         * plane.z_axis

rotation columns:
    tool +X = plane.x_axis
    tool +Y = -plane.z_axis
    tool +Z = plane.y_axis
```

Return a small `KeyTarget` object with metres and a 3x3 rotation matrix.

### 6.4 Cartesian PI controller

Implement `TypingPI` in the same helper module.

Per cycle:

```text
position_error       = target_position - measured_position
orientation_error    = axis_angle(R_target @ R_measured.T)

integral_position   += position_error * dt      (clamped)
integral_orientation+= orientation_error * dt   (clamped)

linear_velocity      = Kp_pos * position_error
                     + Ki_pos * integral_position
angular_velocity     = Kp_ori * orientation_error
                     + Ki_ori * integral_orientation

linear_velocity      = clamp_norm(linear_velocity, max_linear_speed)
angular_velocity     = clamp_norm(angular_velocity, max_angular_speed)

command_position     = measured_position
                     + clamp_norm(linear_velocity * dt, max_linear_step)
command_rotation     = exp(angular_velocity * dt) @ measured_rotation
```

When the error is inside tolerance, command the target exactly and reset the
integrals. The per-cycle step caps are the main anti-overshoot mechanism; the
safety limits node still owns the final acceleration and velocity ceiling.

Suggested initial parameters, all ROS parameters on the node:

| Parameter | Suggested value |
| --- | --- |
| `position_kp` | `3.0` 1/s |
| `position_ki` | `0.5` 1/(s^2) |
| `orientation_kp` | `2.0` 1/s |
| `orientation_ki` | `0.3` 1/(s^2) |
| `max_linear_step` | `0.003` m/cycle |
| `max_angular_step` | `0.01` rad/cycle |
| `position_tolerance` | `0.005` m |
| `orientation_tolerance` | `0.05` rad |
| `settle_sec` | `0.2` s |
| `standoff_m` | `0.05` m |
| `press_dwell_sec` | `0.2` s |
| `max_joint_speed` | `20 deg/s` |

---

## 7. `arm_typing_node.py`

### 7.1 Inputs

| Topic | Type | Purpose |
| --- | --- | --- |
| `/ARM/CAMERA/CORNERS` | `geometry_msgs/PoseArray` | Keyboard corners |
| `/ARM/TYPING/START` | `std_msgs/String` | Start a run; empty payload reads `text_file` |
| `/ARM/TYPING/STOP` | `std_msgs/Bool` | Stop the current run |
| `/ARM/STATE/CONTROL_SOURCE` | `std_msgs/UInt8` | Ownership |
| `/ARM/READY` | `std_msgs/Bool` | Motion gate |
| `/ESTOP` | `std_msgs/Bool` | Stop |
| `/ARM/STATE/LIMIT_MODE` | `std_msgs/UInt8` | IK bounds |
| `/ARM/STATE/LOCKED_JOINTS` | `std_msgs/UInt8MultiArray` | Lock awareness |
| `/ARM/JOINT/CURRENT_*` | `std_msgs/Float32` | Measured joint angles |

### 7.2 Outputs

| Topic | Type | Purpose |
| --- | --- | --- |
| `/ARM/CONTROL/REQUEST` | `std_msgs/UInt8` | Request `TYPING` |
| `/ARM/JOINTS/REQUEST` | `custom_interfaces/ArmJointsPose` | `source="typing"` |
| `/ARM/COMMAND` | `std_msgs/String` | `fire_solenoid` |
| `/ARM/STATE/ERROR` | `std_msgs/UInt32` | Packed rejection |
| `/ARM/STATE/ERROR_REASON` | `std_msgs/String` | Human-readable reason |
| `/ARM/TYPING/STATUS` | `std_msgs/String` | Progress diagnostics |

### 7.3 Start behavior

- The node is idle at launch and does not request ownership by itself.
- On `/ARM/TYPING/START`:
  - use the message text if it is non-empty;
  - otherwise read `text_file` (installed `config/typing.txt`, initial content
    `Hello`);
  - otherwise fall back to `default_text` (`Hello`);
  - parse the key sequence and reject empty or invalid input.
- On `/ARM/TYPING/STOP`: abort, release control, stop publishing.

### 7.4 State machine

```text
IDLE
  -> REQUEST_CONTROL       request TYPING once per second
  -> WAIT_READY            wait for grant, readiness, valid corners
  -> MOVING                PI + IK toward the current key
  -> SETTLE                hold until position/orientation tolerance
  -> PRESSING              fire solenoid and dwell
  -> MOVING / DONE
  -> ABORTED               release TELEOP, stop publishing
```

### 7.5 Motion loop

Run at the shared arm control period `DT` (20 Hz):

1. Abort on E-stop.
2. Stop if the control source is no longer `TYPING`.
3. Pause output during a short readiness loss; abort after the grace window.
4. Abort if corners are stale or invalid beyond a grace window.
5. Abort if any joint is operator-locked. Typing requires all five joints.
6. Mirror the active limit mode into the IK solver.
7. Compute the measured TCP pose with the shared FK model.
8. Compute the current key target from the fitted plane.
9. Run one PI step to get a bounded Cartesian setpoint.
10. Solve IK from the measured angles to that setpoint.
11. Verify the resulting FK pose is close to the requested setpoint. Abort
    with a clear reason if the key is unreachable.
12. Publish `ArmJointsPose(source="typing")` with a slow typing speed cap.
13. When the measured pose stays inside tolerance for `settle_sec`:
    - publish `fire_solenoid` on `/ARM/COMMAND`;
    - dwell for `press_dwell_sec`;
    - advance to the next key.
14. On completion, release control to `TELEOP` and stop publishing.

### 7.6 Safety behavior

- Typing does not change the limit mode, locks, planar/flipped state, or
  hardware levels.
- It plans against the active limit mode.
- It refuses to start if the arm is not ready or if the active mode is
  action-owned (`FULL_RANGE` / `RESTING`).
- It applies the same allowed-octant target check as the route planner for the
  active mode. A key outside the allowed set is rejected with a reason on
  `/ARM/STATE/ERROR_REASON`.
- It never auto-resumes after E-stop, readiness loss, or ownership change.
- It publishes no pose while E-stop is asserted or readiness is false.

---

## 8. Master integration

`arm_master_node` currently recognizes `route_planner`, `action_driver`,
`cobot`, and `calibration` pose sources.

Add:

- `ARM_POSE_SOURCE_TYPING = "typing"` in `helpers/arm_constants.py`.
- `__typing_pose` / `__typing_at` state.
- Acceptance of `source="typing"` only while the effective control source is
  `ArmControlSource.TYPING`.
- A typing slot in `__authorized_pose`, preferred over the planner slot while
  `TYPING` owns the arm.
- Clearing the typing slot on:
  - control handover,
  - action start,
  - E-stop.

`TYPING` is already a requestable source and already leaves the limit mode and
locks unchanged. No policy change is needed.

Also update the `ArmJointsPose.msg` source comment to list `typing`.

---

## 9. Launch and configuration

- Install `config/typing.txt` with the initial text.
- Add `arm_camera_node` to `main_launch.xml`.
- Add `arm_camera_node` to the `arm_drivebase` branch of
  `simulation_launch.xml`.
- `arm_typing_node` is already launched in both.
- Keep the camera node harmless when the engine returns `None` or invalid
  data.

---

## 10. Documentation

Update `README.md`:

- node status table (`arm_camera` and `arm_typing` become implemented);
- camera engine contract;
- corner ordering and frame convention;
- start/stop topics and text file;
- keyboard layout and lowercase-only behavior;
- PI/IK behavior and limits;
- a short usage example.

Update `CONTRACTS.md`:

- add typing to the pose-producer contract;
- add `/ARM/CAMERA/CORNERS`;
- add typing's `fire_solenoid` command path;
- add typing to the topic summary;
- state that typing never writes `/ARM/JOINTS/POSE` or joint targets.

Update `ArmJointsPose.msg` source comment.

---

## 11. Tests

### Pure helper tests

- layout normalization and key lookup;
- text parsing, whitespace mapping, lowercase handling;
- rejection of shifted symbols and unknown keys;
- plane fit from the synthetic corners;
- rejection of malformed, non-planar, or wrongly ordered corners;
- `key_target` position and tool orientation;
- PI step clamping, anti-windup, zero-error hold, and rotation step.

### `arm_camera` tests

- publishes exactly four poses with the configured frame;
- engine exception or invalid output produces no message;
- output preserves TL, TR, BR, BL order.

### `arm_typing` tests

- no pose is published before `TYPING` is granted;
- published pose has `source="typing"`;
- E-stop aborts and releases;
- control takeover aborts;
- completion requests `TELEOP` and stops publishing;
- readiness grace and corner-staleness handling;
- solenoid fires only after settle;
- locked joints reject a run.

### Master tests

- typing pose accepted only while `TYPING` owns the arm;
- typing pose preferred over a stale planner pose;
- typing pose cleared on handover, action start, and E-stop.

### Contract and lint tests

- typing and camera do not publish `/ARM/JOINTS/POSE` or joint targets;
- `flake8` and `pydocstyle` clean;
- full arm suite and sim suite.

---

## 12. Simulation end-to-end validation

1. Start the sim stack with `arm_camera_node`.
2. Clear E-stop.
3. Publish `/ARM/TYPING/START` with a short string.
4. Verify:
   - control source becomes `TYPING`;
   - poses have `source="typing"`;
   - the arm moves to each key;
   - `fire_solenoid` appears on `/ARM/COMMAND`;
   - ownership returns to `TELEOP`.
5. Repeat with a one-key string, a stop command, and an E-stop.

`ros2 topic pub --once` is unreliable in this environment; use a short
repeating publish for the start/stop signals.

---

## 13. Open tunables

These are parameters or implementation details to tune during bring-up:

- synthetic keyboard pose in `engine.py`;
- solenoid standoff and press dwell;
- PI gains and per-cycle step caps;
- number of settle cycles before firing;
- key travel tolerance and arrival timeout;
- whether to add an explicit lift between keys;
- exact camera-engine return type if the real CV implementation prefers a
  different shape than `list[geometry_msgs/Pose]`.
