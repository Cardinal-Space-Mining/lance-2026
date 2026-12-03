#!/bin/bash
# Let the workspace's ROS programs through the macOS application firewall.
#
# usage: allow_firewall.sh WORKSPACE [--non-interactive]
#
# With the firewall on, incoming UDP to a program it doesn't allow is dropped
# at the socket (no prompt appears for a command-line program): the multiScan
# driver gets no scans, and DDS from the Phoenix container (run.sh --canbus)
# never arrives. Exceptions survive rebuilds (by path), but new programs need one,
# and a stale entry for a program of the same name (an old build or
# workspace) keeps the firewall from adding the new path. So build.sh runs
# this after every build on macOS, non-interactively: that needs the
# sudoers rule Orca's checklist installs ("Firewall exceptions for ROS
# programs"), which allows socketfilterfw --add / --unblockapp for paths
# inside the workspace only, and --remove (which only makes the firewall
# stricter). Without it the build skips this step.
#
# Programs: the workspace's executables (install/<pkg>/lib/<pkg>/, by real
# path: the firewall ignores symlinks and --symlink-install links them into
# build/) and the pixi environment's python, foxglove_bridge,
# robot_state_publisher and joy. Keep in step with rosPrograms() in Orca's
# agent.

WORKSPACE="$(cd "$1" && pwd -P)" || exit 1
SUDO=(sudo)
if [[ "$2" == "--non-interactive" ]]; then
    SUDO=(sudo -n)
fi
FIREWALL=/usr/libexec/ApplicationFirewall/socketfilterfw

[[ "$(uname)" == "Darwin" && -x "$FIREWALL" ]] || exit 0
"$FIREWALL" --getglobalstate | grep -q enabled || exit 0

# Paths the firewall lists, and those it allows incoming connections for
listedApps() {
    "$FIREWALL" --listapps | awk '
        /^ *[0-9]+ *:/ { sub(/^ *[0-9]+ *: */, ""); sub(/ *$/, ""); print }'
}
allowedApps() {
    "$FIREWALL" --listapps | awk '
        /^ *[0-9]+ *:/ { sub(/^ *[0-9]+ *: */, ""); sub(/ *$/, ""); path = $0; next }
        /Allow incoming/ && path != "" { print path; path = "" }'
}
ALLOWED="$(allowedApps)"
# Entries whose file is gone (an old build or workspace). One with the same
# name as a program keeps the firewall from adding the program's new path
# (it matches them by signing identifier), so those are removed first.
STALE="$(listedApps | while IFS= read -r path; do
    [[ -e "$path" ]] || echo "$path"; done)"

ENVIRONMENT="$WORKSPACE/.pixi/envs/default"
NUM_ALLOWED=0
NUM_FAILED=0
for program in "$WORKSPACE"/install/*/lib/*/* \
        "$ENVIRONMENT/bin/python3" \
        "$ENVIRONMENT/lib/foxglove_bridge/foxglove_bridge" \
        "$ENVIRONMENT/lib/robot_state_publisher/robot_state_publisher" \
        "$ENVIRONMENT/lib/joy/joy_node"; do
    real="$(readlink -f "$program")" || continue
    [[ -f "$real" && -x "$real" ]] || continue
    file -b "$real" | grep -q Mach-O || continue
    grep -qxF "$real" <<< "$ALLOWED" && continue
    name="$(basename "$real")"
    while IFS= read -r stale; do
        [[ -n "$stale" && "$(basename "$stale")" == "$name" ]] || continue
        "${SUDO[@]}" "$FIREWALL" --remove "$stale" > /dev/null 2>&1 \
            && echo "[firewall] removed stale entry $stale"
    done <<< "$STALE"
    "${SUDO[@]}" "$FIREWALL" --add "$real" > /dev/null 2>&1
    "${SUDO[@]}" "$FIREWALL" --unblockapp "$real" > /dev/null 2>&1
    # socketfilterfw can report success without adding the entry
    if allowedApps | grep -qxF "$real"; then
        echo "[firewall] allowed ${real#"$WORKSPACE"/}"
        NUM_ALLOWED=$((NUM_ALLOWED + 1))
    else
        echo "[firewall] could not allow ${real#"$WORKSPACE"/}"
        NUM_FAILED=$((NUM_FAILED + 1))
    fi
done

if (( NUM_FAILED > 0 )); then
    echo "[firewall] $NUM_FAILED program(s) still blocked. If sudo needs a" \
         "password for socketfilterfw, run Orca's checklist fix (Firewall" \
         "exceptions for ROS programs); if another program with the same name" \
         "is still listed (e.g. another workspace), remove that entry."
fi
