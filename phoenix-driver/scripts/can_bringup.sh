#!/bin/bash
# Bring up each configured CANable plugged in as a SocketCAN interface.
#
#   can_bringup.sh           bring them all up (stops leftover slcand first)
#   can_bringup.sh --watch   from then on, every 2 s, bring up again a
#                            configured CANable whose interface is gone:
#                            unplugging one removes its interface, and
#                            Phoenix 6 picks it up again once it's back.
#                            Runs until stopped (run.sh --canbus starts it).
set -euo pipefail

WATCH=false
if [[ "${1:-}" == "--watch" ]]; then
    WATCH=true
fi
WATCH_PERIOD_S=2
# Where the CANables appear (overridable for testing)
TTY_GLOB="${CANABLE_TTY_GLOB:-/dev/ttyACM*}"

# Run a command as root: directly when already root, else through sudo.
# Without a terminal (started by Orca or at boot), or in the background
# (--watch), sudo can't ask for a password: -n makes it fail at once
# instead of waiting.
as_root() {
    if [[ "$(id -u)" -eq 0 ]]; then
        "$@"
    elif [[ -t 0 && "$WATCH" == false ]]; then
        sudo "$@"
    else
        sudo -n "$@"
    fi
}

slcandPath() {
    command -v slcand || echo /usr/bin/slcand
}

# Whether sudo runs slcand and ip link without asking for a password. Tried
# for real (`sudo -n -l` only says whether they may run at all, password or
# not): ip link with something harmless, slcand with its usage text (it exits
# 1 then, so only sudo's own complaint counts as a no).
sudoNeedsNoPassword() {
    sudo -n ip link show lo >/dev/null 2>&1 || return 1
    ! sudo -n "$(slcandPath)" -h 2>&1 | grep -q '^sudo:'
}

# Without a terminal, sudo must allow these commands without a password.
# Checked up front, so the failure says what to do.
checkSudo() {
    if [[ "$(id -u)" -eq 0 ]] || sudoNeedsNoPassword; then
        return
    fi
    if [[ "$WATCH" == true ]]; then
        echo "[WARN] Not watching the CANables: sudo needs a password for slcand, so a"
        echo "       CANable unplugged and plugged in again stays down. Allow slcand and"
        echo "       ip link without a password (orca/docs/machine-setup.md, \"CAN"
        echo "       without a password prompt\") to have it brought up again."
        exit 0
    fi
    if [[ ! -t 0 ]]; then
        echo "[ERROR] No terminal for a sudo password, and sudo needs one for slcand."
        echo "        Run this from a terminal, or allow slcand, ip link and pkill slcand"
        echo "        without a password (orca/docs/machine-setup.md, \"CAN without a"
        echo "        password prompt\")."
        exit 1
    fi
}

# Known CANable vendor:product ID
CANABLE_VID="16d0"
CANABLE_PID="117e"

# Each record: "serial:interface:bitrate"
CAN_DEVICES=(
    "206E31745230:canable_A:1000000"
    "206531765230:canable_B:1000000"
    "207B338D3630:canable_C:1000000"
)

# Stop slcand left over from an earlier run (a CANable's interface can't be
# set up again while one still holds it). All of them, by name: sudo-rs
# (Ubuntu 25.10+) refuses sudoers rules with a wildcard inside an argument,
# so the sudo rule can't allow "pkill -f slcand.*<interface>".
stopLeftoverSlcand() {
    if pgrep -x slcand >/dev/null; then
        echo "[INFO] Stopping slcand left from an earlier run"
        as_root pkill slcand || true
        sleep 0.5
    fi
}

# The serial number of the CANable at a tty; nothing when it isn't one
canableSerial() {
    local usb_info vendor product
    usb_info="$(udevadm info -q all -p "$(udevadm info -q path -n "$1")")"
    vendor="$(echo "$usb_info" | grep ID_VENDOR_ID | cut -d'=' -f2)"
    product="$(echo "$usb_info" | grep ID_MODEL_ID | cut -d'=' -f2)"
    if [[ "$vendor" == "$CANABLE_VID" && "$product" == "$CANABLE_PID" ]]; then
        echo "$usb_info" | grep ID_SERIAL_SHORT= | cut -d'=' -f2 || true
    fi
}

# "INTERFACE BITRATE" configured for a serial number; nothing when none is
configuredInterface() {
    local record serial interface bitrate
    for record in "${CAN_DEVICES[@]}"; do
        IFS=":" read -r serial interface bitrate <<< "$record"
        if [[ "$1" == "$serial" ]]; then
            echo "$interface $bitrate"
        fi
    done
}

bringUp() {
    local device="$1" interface="$2" bitrate="$3"
    # Clean up old interface
    as_root ip link delete "$interface" 2>/dev/null || true

    as_root slcand -o -c -s8 "$device" "$interface"
    sleep 0.5

    # Set CAN bitrate and bring up interface
    as_root ip link set "$interface" type can bitrate "$bitrate"
    as_root ip link set "$interface" up
    as_root ip link set "$interface" txqueuelen 1000
}

bringUpAll() {
    local device serial interface bitrate found=0
    for device in $TTY_GLOB; do
        [ -e "$device" ] || continue
        serial="$(canableSerial "$device")"
        if [[ -z "$serial" ]]; then
            echo "[INFO] Skipping $device: not a known CANable device"
            continue
        fi
        interface="" bitrate=""
        read -r interface bitrate <<< "$(configuredInterface "$serial")" || true
        if [[ -z "$interface" ]]; then
            echo "[INFO] Found CANable $device with serial $serial, no mapping configured."
            continue
        fi
        echo "[INFO] Found $device (serial $serial) → $interface @ ${bitrate}bps"
        bringUp "$device" "$interface" "$bitrate"
        echo "[OK] $interface is up and running."
        found=$(( found + 1 ))
    done
    if [ "$found" -eq 0 ]; then
        echo "[ERROR] No configured CANable devices found."
        exit 1
    fi
}

# Bring up again each configured CANable plugged in whose interface is gone.
# (The slcand of an unplugged CANable may linger, holding the old tty; it
# can't be stopped on its own here, see stopLeftoverSlcand, and does no
# harm: the replugged CANable gets a tty of its own.)
watchCanables() {
    local device serial interface bitrate
    while true; do
        sleep "$WATCH_PERIOD_S"
        for device in $TTY_GLOB; do
            [ -e "$device" ] || continue
            serial="$(canableSerial "$device" 2>/dev/null)" || continue
            [[ -n "$serial" ]] || continue
            interface="" bitrate=""
            read -r interface bitrate <<< "$(configuredInterface "$serial")" || true
            if [[ -z "$interface" ]] || ip link show "$interface" >/dev/null 2>&1; then
                continue
            fi
            echo "[INFO] $interface is gone and its CANable is at $device: bringing it up again"
            if bringUp "$device" "$interface" "$bitrate"; then
                echo "[OK] $interface is up again."
            else
                echo "[WARN] Couldn't bring $interface up again; trying again in ${WATCH_PERIOD_S} s"
            fi
        done
    done
}

checkSudo
if [[ "$WATCH" == true ]]; then
    watchCanables
else
    echo "[INFO] Starting CANable bringup..."
    stopLeftoverSlcand
    bringUpAll
fi
