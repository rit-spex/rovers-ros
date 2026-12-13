# scripts

Helper scripts for building, sourcing, and running the rover workspace.

| Script | Purpose |
|---|---|
| `source.sh` | Source ROS 2, the workspace overlay, and the workspace `.venv` (created/installed by default) |
| `common.sh` | Shared paths, build helpers, and process cleanup (source only) |
| `stop_stack.sh` | Stop this workspace's rover/simulation processes (keeps the external basestation) |
| `sim.sh` | Start/stop the simulation, run the rover stack headless, or open the RViz view |
| `restart_gazebo.sh` | Rebuild and restart Gazebo + rover stack (used by the GUI panel) |
| `autoboot/install.sh` | Install the systemd unit that launches the rover stack at boot (`--maker-faire` adds the simulated Teensy) |
| `autoboot/uninstall.sh` | Stop, disable, and remove the autoboot systemd unit |
| `can/install.sh` | Install the narrow passwordless sudo rule for `can0` setup |

## Usage

```bash
# Shell environment
source scripts/source.sh

# Source, then build the workspace with colcon
source scripts/source.sh --build

# Source, then build every package except the simulation-heavy ones
# (skips Gazebo and pointcloud; --arm is a --build modifier)
source scripts/source.sh --build --arm

# Source, then stop any previous stack and launch the real rover
source scripts/source.sh --run

# Same, plus the simulated wrist/gripper Teensy node
source scripts/source.sh --run --astn

# Both
source scripts/source.sh --build --run

# Full simulation: Gazebo + rover stack + basestation
./scripts/sim.sh start [drivebase|arm_drivebase|life_drivebase]

# Rover stack only, no Gazebo or GUI
./scripts/sim.sh stack [config]

# RViz view of the simulated rover
./scripts/sim.sh view

# Restart / stop / inspect
./scripts/sim.sh restart [config]
./scripts/sim.sh stop
./scripts/sim.sh status
```

`sim.sh start` requires `gnome-terminal` and a graphical session. Use
`sim.sh stack` on a headless machine.

The Gazebo and rover-stack tabs start together. The basestation tab waits
until `/master_node`, `/xbee_udp`, `/telemetry_uplink`, and `/basestation` are
running; for `arm_drivebase` it also waits for the arm nodes and the
`/ARM/ACTION/ACTIVE` and `/ARM/JOINT/CURRENT_*` topics to exist. It does not
wait for arm feedback to become `ready`: the simulated arm withholds feedback
until the master leaves its boot E-STOP, which needs the basestation heartbeat
(and an Enter press), so waiting on feedback would deadlock startup. The wait
is bounded by `ROVER_READY_TIMEOUT_SEC` (default 90 s); on timeout it logs a
warning and starts the basestation anyway so the failure remains visible.

`source.sh --build` runs `colcon build --symlink-install` after sourcing and
refreshes the overlay. `--arm` is a modifier for `--build`: it skips the
simulation-heavy packages (`rover_simulation`, `gazebo_sim_control`, and
`pointcloud_to_laserscan`), so an arm/hardware rebuild does not touch Gazebo or
pointcloud. On its own `--arm` does nothing (it prints a reminder), so it can
never trigger an implicit build. `source.sh --run` first stops
`rovers-autoboot.service` if it is active and
then runs `stop_stack.sh` to clear this workspace's previous rover/simulation
processes (including Gazebo), so a stale stack cannot hold the status LED GPIO
lines, CAN interface, or XBee radio. The service stop is requested
non-blocking, then `stop_stack.sh` terminates the processes directly, so
`--run` does not wait on systemd's default 90-second stop timeout. It then
runs
`ros2 launch main main_launch.xml`, or `main maker_faire_launch.xml` when
`--astn` is also set, which adds `arm_simulated_teensy_node` (the stand-in for
the wrist/gripper Teensy). If the build fails, `--run` is skipped.
The autoboot unit is left enabled for the next boot; restart it with
`sudo systemctl start rovers-autoboot.service`. Set
`ROVER_ALLOW_DUPLICATE_LAUNCH=1` to skip both the stop and the cleanup.

`source.sh --build` stops before colcon if the ament index cannot see the
underlay, so the `rosidl_typesupport_c` failure is reported directly instead
of once per affected package.

`restart_gazebo.sh` is what the in-Gazebo Simulation Control panel calls. It
rebuilds the sim packages, stops the Gazebo GUI and rover stack, then starts
them again. The external basestation process is left running.

## Environment variables

| Variable | Default | Meaning |
|---|---|---|
| `ROS_SETUP` | `/opt/ros/humble/setup.bash` | ROS 2 underlay to source |
| `ROVER_VENV` | `$ROS_WS/.venv` | Python venv location |
| `ROVER_VENV_CREATE` | `1` | Create the venv when missing; set `0` to skip |
| `ROVER_VENV_INSTALL` | `1` | Install `requirements.txt` when modules are missing; `force` retries |
| `ROVER_VENV_ACTIVATE` | `1` | Activate the workspace venv; set `0` to keep the system `python3` and only add its `site-packages` to `PYTHONPATH` |
| `ROS_WS` | directory containing `scripts/` | Rover workspace root |
| `BASE_WS` | `$ROS_WS/../rovers-basestation` | Basestation workspace |
| `WORLD` | `empty.world` | World file in `rover_simulation/worlds/` |
| `ROBOT_CONFIG` | saved config, else `arm_drivebase` | Build selection |
| `ROVER_READY_TIMEOUT_SEC` | `90` | Max basestation wait for the rover stack |
| `ROVER_ALLOW_DUPLICATE_LAUNCH` | `0` | Set `1` to let `--run` launch without stopping autoboot or previous processes |
| `SIM_STATE_DIR` | `${XDG_RUNTIME_DIR:-/tmp}/rovers-sim` | Tab state and logs |

`source.sh` also appends the venv's `site-packages` directories to
`PYTHONPATH`. ROS console scripts are generated with `#!/usr/bin/python3`, so
activation alone does not make them use the venv interpreter; this keeps
`ros2 launch` nodes able to import pip-installed modules such as `can` and
`digi.xbee`.

If a venv is already active when `source.sh` is sourced, it is dropped in
favour of the workspace venv so `python3`/`colcon` cannot be shadowed by
another environment. A workspace venv created without
`--system-site-packages` is **not activated**: the script keeps the system
`python3` for ROS/colcon and only appends the venv's packages to
`PYTHONPATH`. This avoids the `rosidl_typesupport_c`/`std_msgs` CMake failures
that an isolated venv causes. Recreate it with
`python3 -m venv --system-site-packages .venv` to get normal activation, or
set `ROVER_VENV_ACTIVATE=0` to opt out without recreating it.

## CAN permissions

`can_comms` configures `can0` at startup with `ip link set`, which normally
requires root. Install the one-time rule:

```bash
./scripts/can/install.sh
```

This writes `/etc/sudoers.d/rovers-can` allowing only
`ip link set can0 ...` for the invoking user. `reset_can.zsh` then uses
`sudo -n`, so autoboot never blocks on a password prompt.

## `No 'rosidl_typesupport_c' found`

This CMake error means the ament index cannot see the ROS 2 underlay. The
usual cause is sourcing `setup.bash` from zsh: `BASH_SOURCE` is empty there,
so the setup script registers the current directory as its prefix instead of
`/opt/ros/humble`. CMake can still find `ament_cmake`, but not
`rosidl_typesupport_c`:

```text
CMake Error at /opt/ros/humble/share/rosidl_typesupport_c/cmake/get_used_typesupports.cmake:35 (message):
  No 'rosidl_typesupport_c' found
```

`source.sh` checks `AMENT_PREFIX_PATH` after sourcing ROS, appends the real
underlay prefix when it is missing, and warns if the underlay has no
`rosidl_typesupport_c`/`rosidl_typesupport_cpp` index entries. In a fresh
zsh use the zsh flavour, or let the script pick it:

```zsh
source /opt/ros/humble/setup.zsh
# or
source scripts/source.sh
```

If the warning says the underlay itself is missing the package:

```bash
sudo apt install ros-humble-rosidl-typesupport-c \
                 ros-humble-rosidl-typesupport-cpp
```

An isolated Python venv produces the same error (`em`/`rosidl` imports from
the wrong interpreter), so keep the system `python3` for colcon as described
under Environment variables.

## Stale build caches

CMake remembers the absolute source path it was configured from. If a package
is moved in the repo, an existing `build/<pkg>` directory aborts with:

```text
The source directory ".../src/autonomous/pointcloud_to_laserscan" does not exist
```

`build_workspace()` in `common.sh` now detects this and removes only the
affected `build/<pkg>` and `install/<pkg>` trees before rebuilding. To fix a
checkout by hand:

```bash
rm -rf build/pointcloud_to_laserscan build/pathfinding \
       install/pointcloud_to_laserscan install/pathfinding
```

Deleting `install/` while a shell still has it sourced leaves dead entries in
`AMENT_PREFIX_PATH` / `CMAKE_PREFIX_PATH`; colcon then warns that those paths
do not exist. `source.sh` prunes entries whose directory is gone, or you can
open a fresh shell and source `/opt/ros/humble/setup.bash` again.

`gazebo_sim_control` is optional at CMake level: if Gazebo Classic or Qt5 is
not installed, it configures and installs as an empty package instead of
failing. That lets a hardware-only Jetson build the entire workspace with
`colcon build`, even though the simulation GUI plugin is not needed there.

## Gazebo ros2_control plugin

`gazebo_ros2_control` supplies `libgazebo_ros2_control.so`, which loads the
controller manager inside Gazebo. It is a system dependency (declared in
`rover_simulation/package.xml`), so install it system-wide:

```bash
sudo apt install ros-humble-gazebo-ros2-control
```

`setup_gazebo()` in `common.sh` exports the workspace GUI plugin path and
stops with install instructions if `gazebo_ros2_control` is missing.

## Logs

`restart_gazebo.sh` writes to `$SIM_STATE_DIR/logs/`:

```text
build.log    colcon output
gazebo.log   Gazebo launch output
stack.log    rover stack launch output
```
