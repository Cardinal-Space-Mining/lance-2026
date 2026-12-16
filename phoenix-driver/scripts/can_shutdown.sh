#!/bin/bash
set -euo pipefail

# Run a command as root: directly when already root, else through sudo.
# Without a terminal (started by Orca or at boot) sudo can't ask for a
# password: -n makes it fail at once instead of waiting.
as_root() {
    if [[ "$(id -u)" -eq 0 ]]; then
        "$@"
    elif [[ -t 0 ]]; then
        sudo "$@"
    else
        sudo -n "$@"
    fi
}

echo "[INFO] Shutting down all slcand-managed CAN interfaces..."

# Bring down all canX interfaces
for IFACE in $(ip -o link show | awk -F': ' '{print $2}' | grep '^can'); do
    echo " - Bringing down $IFACE"
    as_root ip link set "$IFACE" down || true
    as_root ip link delete "$IFACE" 2>/dev/null || true
done

# Kill any slcand processes
if pgrep slcand > /dev/null; then
    echo " - Killing slcand processes"
    as_root pkill slcand
fi

echo "[OK] All CAN interfaces shut down."
