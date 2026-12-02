#!/usr/bin/env bash
# Stop every rover/simulation process belonging to this workspace.
#
# Used by `source scripts/source.sh --run` before launching, so a previous
# stack does not keep the status LED GPIO lines, CAN interface, or XBee radio
# busy. Safe to run on its own:
#
#   ./scripts/stop_stack.sh
#
# The external basestation process is deliberately left running.

set -u

_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# shellcheck disable=SC1091
source "$_here/common.sh"

if ! any_matching "${STACK_PATTERNS[@]}"; then
    echo "[+] No existing rover or simulation processes."
    exit 0
fi

echo "[+] Stopping existing rover/simulation processes..."
stop_matching_batch "${STACK_PATTERNS[@]}"
echo "[+] Existing stack stopped."
