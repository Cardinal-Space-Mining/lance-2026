#!/bin/bash

usage() {
    echo "Usage:"
    echo "  $0 [options] [launch args]"
    echo ""
    echo "Options:"
    echo "  --canbus    Bring the motor CAN bus up before the ros nodes and down"
    echo "              after them. On macOS: run the Phoenix drivers the presets"
    echo "              select in the Phoenix container (phoenix-driver/container)"
    echo "  --local     Use cyclonedds middleware with localhost-only discovery"
    echo "  --help      Print this message"
    echo ""
    echo "Launch Args:"
    echo "> Dynamic config reassignments of the form KEY:=VALUE"
    echo "> See lance/config/launch.json for main configuration."
    exit 1
}

SCRIPT=$(readlink -f "$0")
SCRIPTPATH=$(dirname "$SCRIPT")

WORKSPACE=$(dirname "$SCRIPTPATH")
source "$SCRIPTPATH/project/pixi/activate.sh"
source "$WORKSPACE/install/setup.bash"

RUN_CANBUS=false
LOCAL_ONLY_ROS=false

while [[ $# -gt 0 ]]; do
    case "$1" in
        --canbus) RUN_CANBUS=true; shift ;;
        --local) LOCAL_ONLY_ROS=true; shift ;;
        --vm-link)
            echo "[ERROR] --vm-link is gone: on a mac, --canbus runs the motor" \
                 "drivers in the Phoenix container (phoenix-driver/container)"
            exit 1 ;;
        --help) usage ;;
        *) break ;;
    esac
done

# Relative outputs (bag recordings) go to the workspace root wherever run.sh
# was started from, so a relative json_path:= is made absolute first
LAUNCH_ARGS=()
for arg in "$@"; do
    if [[ "$arg" == json_path:=* && "${arg#json_path:=}" != /* ]]; then
        arg="json_path:=$PWD/${arg#json_path:=}"
    fi
    LAUNCH_ARGS+=("$arg")
done
cd "$WORKSPACE" || exit 1

if [[ "$LOCAL_ONLY_ROS" == true ]]; then
    # Set env vars to change dds and disable net discovery
    export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
    export CYCLONEDDS_URI="file://$SCRIPTPATH/project/cyclonedds.xml"
fi

# Takes the CAN bus (or the Phoenix container) down again once, however the
# script ends: a normal exit, Ctrl-C, or being stopped (SIGTERM/SIGHUP, e.g.
# by Orca or a closed terminal). Only SIGKILL skips it.
CAN_IS_UP=false
CAN_WATCH_PID=""
PHOENIX_CONTAINER_PID=""
shutdown_can() {
    if [[ -n "$CAN_WATCH_PID" ]]; then
        kill "$CAN_WATCH_PID" 2>/dev/null
        wait "$CAN_WATCH_PID" 2>/dev/null
        CAN_WATCH_PID=""
    fi
    if [[ "$CAN_IS_UP" == true ]]; then
        CAN_IS_UP=false
        "$SCRIPTPATH/phoenix-driver/scripts/can_shutdown.sh"
    fi
    if [[ -n "$PHOENIX_CONTAINER_PID" ]]; then
        # its own trap stops the container and the CANable server
        kill -TERM "$PHOENIX_CONTAINER_PID" 2>/dev/null
        wait "$PHOENIX_CONTAINER_PID" 2>/dev/null
        PHOENIX_CONTAINER_PID=""
    fi
}

# macOS: Phoenix 6 needs Linux, so the Phoenix actions the presets select run
# in the Phoenix container, which serves the CANables to it itself, and the
# rest of the launch runs here. DDS then uses the container link only (it
# includes this machine, so it replaces --local).
start_phoenix_container() {
    local container_dir="$SCRIPTPATH/phoenix-driver/container"
    local actions_file="$WORKSPACE/build-container/phoenix-actions.json"
    local actions status
    mkdir -p "$(dirname "$actions_file")"
    actions="$(python3 "$container_dir/phoenix_actions.py" "$actions_file" \
        "${LAUNCH_ARGS[@]}")"
    status=$?
    if [[ $status -eq 3 ]]; then
        echo "[INFO] --canbus: the presets start no Phoenix driver, so no Phoenix container"
        return 0
    elif [[ $status -ne 0 ]]; then
        echo "[ERROR] --canbus: couldn't resolve the Phoenix actions of the presets"
        exit 1
    fi
    if grep -q '^lance1_' <<< "$actions"; then
        echo "[ERROR] --canbus: the Phoenix container has the LANCE 2 driver only" \
             "($(echo $actions))"
        exit 1
    fi
    if ! PATH="/usr/local/bin:$PATH" command -v container >/dev/null; then
        echo "[ERROR] --canbus on macOS needs Apple's container tool: see" \
             "phoenix-driver/container/README.md"
        exit 1
    fi

    echo "[INFO] --canbus: running $(echo $actions) in the Phoenix container"
    local fake=()
    [[ -n "${PHOENIX_CONTAINER_FAKE:-}" ]] && fake=(--fake)
    "$container_dir/phoenix-container.sh" run "${fake[@]}" \
        "json_path:=$actions_file" &
    PHOENIX_CONTAINER_PID=$!

    local dds_config="" tries
    for (( tries = 60; tries > 0; tries-- )); do
        if ! kill -0 "$PHOENIX_CONTAINER_PID" 2>/dev/null; then
            PHOENIX_CONTAINER_PID=""
            echo "[ERROR] --canbus: the Phoenix container didn't start"
            exit 1
        fi
        dds_config="$("$container_dir/phoenix-container.sh" dds-config 1 2>/dev/null)" \
            && break
    done
    if [[ -z "$dds_config" ]]; then
        echo "[ERROR] --canbus: the Phoenix container didn't start within a minute"
        exit 1
    fi
    export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
    export CYCLONEDDS_URI="file://$dds_config"
    # the drivers run in the container instead
    LAUNCH_ARGS+=(lance1_phx5_driver:=null lance1_phx6_driver:=null phx6_driver:=null)
}

# Run the can bus bringup script if enabled
if [[ "$RUN_CANBUS" == true ]]; then
    trap shutdown_can EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    if [[ "$(uname)" == "Darwin" ]]; then
        start_phoenix_container
    else
        # (set first, so a bringup that fails halfway is undone too)
        CAN_IS_UP=true
        "$SCRIPTPATH/phoenix-driver/scripts/can_bringup.sh"
        # brings a CANable up again after it's unplugged and plugged back in
        "$SCRIPTPATH/phoenix-driver/scripts/can_bringup.sh" --watch &
        CAN_WATCH_PID=$!
    fi
fi

# Base ROS2 launch command
BASE_CMD=(
    ros2
    launch
    lance
    lance.launch.py
)
"${BASE_CMD[@]}" "${LAUNCH_ARGS[@]}"
LAUNCH_STATUS=$?

# The EXIT trap runs the can bus shutdown script if bringup was run
exit $LAUNCH_STATUS
