#!/bin/bash
# ------------------------------------------------------------------
#                          SPEX ROVER 2025
# ------------------------------------------------------------------
# Purpose  : Autorun the rover stack at boot.
#
# Installed as a systemd unit by scripts/autoboot/install.sh. It launches
# the real rover stack only (no Gazebo); use scripts/sim.sh for simulation.
#
# Usage:
#   autoboot.sh                 normal rover stack
# ------------------------------------------------------------------
# The systemd unit already runs /bin/bash; re-exec here so a manual launch
# from zsh still uses standard bash rather than the caller's shell.
if [ -z "${BASH_VERSION:-}" ]; then
    exec /bin/bash "$0" "$@"
fi
set -u

_usage() {
    echo "Usage: $0"
}

for _arg in "$@"; do
    case "$_arg" in
        -h|--help) _usage; exit 0 ;;
        *)
            echo "Unknown option: $_arg" >&2
            _usage >&2
            exit 2
            ;;
    esac
done

_ws_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$_ws_dir" || exit 1

# shellcheck disable=SC1091
source scripts/source.sh || exit 1

exec ros2 launch main main_launch.xml
