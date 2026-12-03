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

echo "[INFO] Starting CANable bringup..."

# Without a terminal, sudo must allow these commands without a password.
# Checked up front, so the failure says what to do.
if [[ "$(id -u)" -ne 0 && ! -t 0 ]] \
        && ! sudo -n -l "$(command -v slcand || echo /usr/bin/slcand)" >/dev/null 2>&1; then
    echo "[ERROR] No terminal for a sudo password, and sudo needs one for slcand."
    echo "        Run this from a terminal, or allow slcand, ip link and pkill slcand"
    echo "        without a password (orca/docs/machine-setup.md, \"CAN without a"
    echo "        password prompt\")."
    exit 1
fi

# Known CANable vendor:product ID
CANABLE_VID="16d0"
CANABLE_PID="117e"

# Each record: "serial:interface:bitrate"
CAN_DEVICES=(
    "206E31745230:canable_A:1000000"
    "206531765230:canable_B:1000000"
    "207B338D3630:canable_C:1000000"
)

FOUND=0

# Stop slcand left over from an earlier run (a CANable's interface can't be
# set up again while one still holds it). All of them, by name: sudo-rs
# (Ubuntu 25.10+) refuses sudoers rules with a wildcard inside an argument,
# so the sudo rule can't allow "pkill -f slcand.*<interface>".
if pgrep -x slcand >/dev/null; then
    echo "[INFO] Stopping slcand left from an earlier run"
    as_root pkill slcand || true
    sleep 0.5
fi

for DEV in /dev/ttyACM*; do
    [ -e "$DEV" ] || continue

    # echo "[DEBUG] Checking $DEV"

    # Get USB device info
    USB_PATH=$(udevadm info -q path -n "$DEV")
    USB_INFO=$(udevadm info -q all -p "$USB_PATH")

    # echo "[DEBUG] USB info for $DEV:"
    # echo "$USB_INFO"

    VID=$(echo "$USB_INFO" | grep ID_VENDOR_ID | cut -d'=' -f2)
    PID=$(echo "$USB_INFO" | grep ID_MODEL_ID | cut -d'=' -f2)
    SERIAL=$(echo "$USB_INFO" | grep ID_SERIAL_SHORT= | cut -d'=' -f2 || true)

    # if [[ -z "${SERIAL:-}" ]]; then
    #     echo "[WARN] No serial found for $DEV"
    # fi

    # Skip non-CANable devices
    if [[ "$VID" != "$CANABLE_VID" || "$PID" != "$CANABLE_PID" ]]; then
        echo "[INFO] Skipping $DEV: not a known CANable device ($VID:$PID)"
        continue
    fi

    FOUND_DEVICE=false
    for REC in "${CAN_DEVICES[@]}"; do
        IFS=":" read -r REC_SERIAL IFACE BITRATE <<< "$REC"
        if [[ "$SERIAL" == "$REC_SERIAL" ]]; then
            FOUND_DEVICE=true
            echo "[INFO] Found $DEV (serial $SERIAL) → $IFACE @ ${BITRATE}bps"

            # Clean up old interface
            as_root ip link delete "$IFACE" 2>/dev/null || true

            # Start slcand
            as_root slcand -o -c -s8 "$DEV" "$IFACE"
            sleep 0.5

            # Set CAN bitrate and bring up interface
            as_root ip link set "$IFACE" type can bitrate "$BITRATE"
            as_root ip link set "$IFACE" up
            as_root ip link set "$IFACE" txqueuelen 1000

            echo "[OK] $IFACE is up and running."
            FOUND=$((FOUND+1))
            break
        fi
    done

    if [ "$FOUND_DEVICE" = false ]; then
        echo "[INFO] Found CANable $DEV with serial $SERIAL, no mapping configured."
    fi
done

if [ "$FOUND" -eq 0 ]; then
    echo "[ERROR] No configured CANable devices found."
    exit 1
fi
