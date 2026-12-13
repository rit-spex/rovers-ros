# autoboot

Run the rover stack automatically at boot through a systemd service.

`autoboot.sh` sources `scripts/source.sh` and runs:

```bash
ros2 launch main main_launch.xml
```

That is the real rover stack only: no Gazebo and no basestation. The service
runs it with `/bin/bash` and sets `SHELL=/bin/bash`, so a zsh login shell on
the rover does not affect autoboot; `autoboot.sh` also re-execs itself under
bash if started from another shell.

## Maker Faire mode

Pass `--maker-faire` to also start `arm_simulated_teensy_node` alongside the
normal rover stack:

```bash
./scripts/autoboot/install.sh --maker-faire
```

This uses the `main` package's `maker_faire_launch.xml`
(`ros2 launch main maker_faire_launch.xml`), an autoboot-only profile
that includes `main_launch.xml` and adds the simulated wrist/gripper Teensy.
`main_launch.xml` itself is not changed, so manual launches are unaffected.
Re-run `install.sh` without the flag to go back to the normal profile.

`autoboot.sh` accepts the same flag for direct foreground runs:

```bash
./scripts/autoboot/autoboot.sh --maker-faire
```

## Install

```bash
./scripts/autoboot/install.sh [--maker-faire]
```

The installer asks for sudo, then:

- makes `autoboot.sh` executable,
- writes `/etc/systemd/system/rovers-autoboot.service` with **this**
  workspace's absolute path, the invoking user, and the selected boot profile,
- reloads systemd and enables the unit at boot.

Nothing is hardcoded to `/home/rovers`; the same script works on the rover,
a dev laptop, or a differently named checkout.

## Manage

```bash
sudo systemctl start rovers-autoboot.service     # start now
systemctl status rovers-autoboot.service         # state
journalctl -u rovers-autoboot.service -f         # follow logs
sudo systemctl stop rovers-autoboot.service      # stop the stack
sudo systemctl disable rovers-autoboot.service   # do not start at boot
```

Re-run `install.sh` after moving the workspace or changing users.

## Manual launch while autoboot is active

Two stacks fight over the status LED GPIO lines
(`OSError: [Errno 16] Device or resource busy`), CAN, and the XBee radio, so
`source scripts/source.sh --run` stops the service automatically:

```bash
source scripts/source.sh --run
```

It leaves `rovers-autoboot.service` **enabled**, so autostart still happens on
the next boot. When the manual stack exits, restart the service with:

```bash
sudo systemctl start rovers-autoboot.service
```

If passwordless sudo is not configured, `--run` prompts for the password when
run interactively; otherwise it prints the `systemctl stop` command and
refuses to start a second stack. Set `ROVER_ALLOW_DUPLICATE_LAUNCH=1` only
when a duplicate is deliberate.

The stop request is non-blocking. `source.sh --run` immediately runs
`scripts/stop_stack.sh` to terminate the rover processes, so it does not wait
for systemd's default 90-second stop timeout. The installed unit also uses
`KillSignal=SIGINT` and `TimeoutStopSec=15`, so a manual
`sudo systemctl stop rovers-autoboot.service` stays bounded as well.
Re-run `install.sh` after updating the unit template.

Stop the service yourself if you prefer:

```bash
sudo systemctl stop rovers-autoboot.service
source scripts/source.sh --run
```

## Disable

| Goal | Command |
|---|---|
| Stop now, keep installed | `sudo systemctl stop rovers-autoboot.service` |
| Stop starting at boot, keep installed | `sudo systemctl disable rovers-autoboot.service` |
| Remove the unit completely | `./scripts/autoboot/uninstall.sh` |

`uninstall.sh` stops and disables the service, deletes
`/etc/systemd/system/rovers-autoboot.service`, and reloads systemd. It uses
sudo automatically. Re-run `install.sh` to turn autoboot back on.

## Files

| File | Purpose |
|---|---|
| `autoboot.sh` | Sources the workspace and launches the rover stack |
| `autoboot.service` | systemd unit template (`@USER@`, `@HOME@`, `@ROS_WS@`, `@AUTOBOOT_ARGS@`) |
| `install.sh` | Fills in the template and installs the unit |
| `uninstall.sh` | Stops, disables, and removes the unit |

The Maker Faire profile now ships with the `main` package
(`src/main/launch/maker_faire_launch.xml`) and is launched as
`ros2 launch main maker_faire_launch.xml`.
