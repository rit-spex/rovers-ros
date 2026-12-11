# Simulation

All Gazebo-facing assets live under this directory.

```text
src/simulation/
  rover_simulation/
    description/   robot xacro, Gazebo plugins, ros2_control interfaces
    worlds/        empty.world, obstacles.world
    config/        Gazebo params and controller config
    rviz/          sim.rviz (RViz view for the simulated rover)
    launch/        launch_sim.launch.py, rsp.launch.py,
                   simulation_launch.xml (simulated rover node stack)
    rover_simulation/
      arm_sim_node.py        simulated arm hardware (replaces arm_hardware)
      drivebase_sim_node.py  simulated drive hardware (replaces the Teensy)
      sim_config_node.py     publishes the selected build to telemetry
  gazebo_sim_control/
    Gazebo GUI plugin: robot configuration and restart panel
```

## Why the simulation-only nodes live here

`arm_sim_node.py`, `drivebase_sim_node.py`, and `sim_config_node.py` only
exist for simulation. They are not used by `main_launch.xml` on the real
rover, so they are installed by `rover_simulation` rather than by `arm`,
`chassis`, or `main`.

They are not a second command path. They are the simulated hardware
backends: they implement the same interfaces as `arm_hardware_node` and the
chassis Teensy, and only the final link to Gazebo is different.

## Topic namespaces

Topics that exist only for Gazebo are namespaced under `/GAZEBO` so they
cannot be confused with the real rover's interfaces:

```text
/GAZEBO/JOINT/CURRENT                          shared all-joint state bus
/GAZEBO/ARM/JOINT/CURRENT                      arm-only filtered joint state
/GAZEBO/ARM/JOINT/TARGET                       arm forward command controller
/GAZEBO/CHASSIS/diff_cont/cmd_vel_unstamped    drive controller velocity command
/GAZEBO/CHASSIS/diff_cont/cmd_vel_joy          simulated joystick input
/GAZEBO/CHASSIS/diff_cont/odom                 drive odometry
```

Arm topics live under `/GAZEBO/ARM/JOINT/` and drivebase topics under
`/GAZEBO/CHASSIS/`. `/GAZEBO/JOINT/CURRENT` is shared because it carries
both arm and wheel joints; `arm_sim_node` republishes the arm-only view on
`/GAZEBO/ARM/JOINT/CURRENT`.

The controller topics come from the ros2_control controller manager, which
runs in the `GAZEBO` namespace. Topics that emulate the real rover (the
`/ARM/JOINT/*`, `/ARM/STATE/*`, `/ROVER/*`, `/ESTOP`,
`/BASESTATION/*` interfaces) deliberately keep their hardware names.

### URDF comment gotcha

`gazebo_ros2_control` passes the robot description through
`--param robot_description:=...`, and rcl parses that value as YAML. Avoid
`: ` (colon followed by a space) in xacro comments that end up in the
URDF, otherwise the controller manager fails to start and no controllers
(including the arm) load.

## Running

Use the workspace entry point:

```bash
./scripts/sim.sh start
./scripts/sim.sh reset
./scripts/sim.sh stop
./scripts/sim.sh view      # RViz view, once the stack is running
```

`launch_sim.launch.py` starts Gazebo, the robot state publisher, the
controllers, and `drivebase_sim_node`. The drivebase node handles `/ESTOP`,
the CAN `Drive_Power` path, navigation input, joystick input, and the motor
deadzone. `simulation_launch.xml`
starts the simulated rover nodes (`xbee_udp`, `can_udp`, chassis,
`arm_sim_node`, `arm_simulated_teensy_node`, and the arm nodes). The
simulated Teensy supplies the arm heartbeat and follows the enable/E-stop
levels; it runs with `publish_feedback=false` because `arm_sim_node` already
owns the joint feedback. `sim_config_node` supplies the simulated build's
subsystem presence, including `/ARM/STATE/ENABLED`, so the basestation can
show the Arm module before the master has re-armed the rover. The real
enable and timeout path is still exercised by the master and simulated
Teensy.

`arm_sim_node` mirrors the hardware boundary, not just the topic names. It
uses the same static hardware envelope as `arm_hardware_node` (the normal
calibration plus the resting pad), drops targets while disabled, E-stopped,
or OpenCAN-torque-disabled, and follows the action driver's torque level
without owning the resting latch or restore policy. Once the arm has been
enabled, an E-stop or disable holds the measured pose. Before the first
enabled tick it keeps the boot target instead, so a controller that is still
starting cannot latch the gravity sag and park the arm below home. It also
publishes `/ARM/STATE/HARDWARE_ARMED` and `/ARM/STATE/TORQUE_ENABLED` so the
arm master's readiness contract is the same in simulation and on hardware. The
arm-specific node contracts and shared constants are
documented in `src/subsystems/arm/README.md`.

The arm joints set their Gazebo `initial_value` to `HOMING_TARGET` in
`description/ros2_control.xacro`, so the model spawns at `[0, 45, -45, 0, 0]`
degrees before any controller or ROS node runs. `arm_sim_node` uses the
first shared `/GAZEBO/JOINT/CURRENT` sample only to seed the initial pose.
After that it republishes the arm-only view on
`/GAZEBO/ARM/JOINT/CURRENT` from the commanded target and publishes
`/ARM/JOINT/CURRENT_*` from the same value. The planner sees the commanded
pose immediately.

The simulated arm is kinematic.  `arm_sim_node` forwards each target
directly to the Gazebo `arm_cont` position controller and publishes that
same value as `/ARM/JOINT/CURRENT_*`; it does not run an arm PID or wait for
a plant to converge.  The arm joints therefore show exactly the commanded
angles, and `current == target` in simulation.

`launch_sim.launch.py` activates the controllers with long service timeouts
and, because the Humble spawner hard-codes a 10 s load call, runs a fallback
that configures and activates `arm_cont` if the spawner exits with it loaded
but unconfigured. On a loaded host the first load can exceed 10 s while still
succeeding; the spawner then retries into "already loaded" and leaves the arm
without a position controller. The fallback is a no-op on a normal startup.

### Camera and perception

The tall camera mast is mounted on the chassis rear-left corner
(negative X, positive Y), with a short GPS/comms mast on the rear-right
corner. The camera looks forward and level over the arm, matching the CAD. When the arm
is extended forward it passes through the lower part of the camera field of
view, so perception runs should either stow the arm to the side or rear, or
filter the arm links out of the depth/point-cloud pipeline. This is a
mounting-geometry consequence, not a URDF error.

`drivebase_sim_node` applies a small per-wheel motor deadzone
(`motor_deadzone`, default `0.1` m/s) so tiny drive commands do not creep the
simulated rover. Override it with `-p motor_deadzone:=<m/s>`;
`wheel_separation` and `wheel_radius` default to the shared robot geometry in
`constants/geometry.py` and must match `config/my_controllers.yaml`. Its
command-freshness timeouts use the node clock, so they stay in the same time
base as the navigation commands when the simulation runs below real time.
That module is also the single source for the wheel width, chassis box, axle
height, arm link lengths, and wheelbase; `rsp.launch.py` passes them into the
xacro as arguments, and `test/test_geometry_sync.py` keeps the xacro defaults
and controller config from drifting.

The URDF's +X axis is the front, where the LiDAR is mounted; the tall
camera mast, short GPS/comms mast, and E-stop end are at -X. Positive wheel
velocity produces +X thrust, so `+cmd_vel.linear.x` drives toward the LiDAR
end.

The chassis box is longer than it is wide, and its bottom sits roughly half
a wheel diameter above the ground. The rocker pivots are high on the chassis
sides, so the arms visibly angle down to the steering knuckles. Each rocker
carries the CAD's lower four-bar as merged visuals: a white drop link at the
pivot housing and a rearward pushrod to a tab just below the rear hub. The
real linkage holds the rear steering axis upright as the rocker pitches.
This rover is skid-steer with fixed steer joints, so the simulated pod tilts
with the rocker; that is acceptable on the mostly flat test terrain, and the
merged visuals remain aligned because both ends ride the same rocker link.
The steering axis passes through the wheel hub so the tyre has zero scrub
radius, and the inboard servo sits on a C-bracket around the inner hub.

## Drive path parity

The real rover has one way to reach its motors: `chassis_node` turns
basestation joystick axes into a `Drive_Power` CAN frame, and the chassis
Teensy turns that into motor power. The simulation keeps that path rather
than inventing a second one:

```text
chassis_node -> CAN/TX/CHASSIS/Drive_Power
             -> drivebase_sim_node (stands in for the Teensy)
             -> /GAZEBO/CHASSIS/diff_cont/cmd_vel_unstamped
             -> diff_cont -> 4 wheels
```

`drivebase_sim_node` decodes the frame with the same `constants` helpers the
CAN transports use, scales per-side power in `[-1, 1]` by
`max_wheel_angular_velocity` (default `12.383` rad/s, the geared NEO free
speed and the wheel joint command limit) times the wheel radius, and writes
the result directly to the diff-drive controller. There is no separate twist
mux or relay stage.

It is only authoritative while it is commanding motion: a neutral stream
goes passive, and a released command publishes zero for `0.3` s before
letting another source take over. The same node accepts `/cmd_vel`
navigation (priority `10`) and the direct `joystick.launch.py` topic
(priority `100`), while basestation input (priority `200`) wins when the
sticks move. `/ESTOP` stays highest.

Because the CAN input is latched, extended silence on `Drive_Power`
(`1.0` s) is treated as a lost command path: the node publishes a final stop
and goes passive. Link loss itself is handled upstream, where `master_node`
latches `/ESTOP` after the basestation heartbeat stops; the latch clears
only when the operator presses Enter.

## Robot configuration

The simulated build is selected with the `robot_config` launch argument:

```text
drivebase        drivebase only
arm_drivebase    drivebase + arm
life_drivebase   drivebase + life telemetry (no life hardware model)
```

`life_drivebase` currently enables the life-detection telemetry flag; it does
not add life hardware to the Gazebo model.

Set it with the script:

```bash
./scripts/sim.sh start arm_drivebase
./scripts/sim.sh stack life_drivebase
```

or directly:

```bash
ros2 launch rover_simulation launch_sim.launch.py robot_config:=arm_drivebase
```

The default is saved in `~/.config/rovers-ros/sim_config` and is `arm_drivebase`. The Gazebo
**Simulation Control** panel can change it and restart the simulation.

`master_node` starts with E-STOP latched. It tolerates up to 1 second
without a basestation heartbeat before latching again, so a single delayed
UDP/radio packet does not stop the rover. A recovered heartbeat does **not**
clear the latch: the operator must press **Enter** on the basestation
keyboard (`/BASESTATION/operator/enter`) while the link is live. `sim.sh
start` runs the basestation, so press Enter once there; `sim.sh stack` alone
stays stopped until a heartbeat is published and Enter is pressed.

## Keyboard

Arm keys are mapped to actions on the basestation and arrive over the radio
as per-action press states (0 idle, 1 just pressed, 2 held, 3 just released).
`basestation_node` converts the just-pressed states into `/ARM/COMMAND`
messages, so the arm nodes never hold the key map or do any edge detection;
`arm_master_node` only routes them. The simulator does not capture keys or
drive arm joints directly; arm motion comes from the normal `/ARM/JOINT/*`
interfaces (IK, SpaceMouse, or keyboard).

