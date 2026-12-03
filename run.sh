#!/bin/bash

usage() {
    echo "Usage:"
    echo "  $0 [options] [launch args]"
    echo ""
    echo "Options:"
    echo "  --canbus    Run canbus bringup and shutdown before/after ros nodes"
    echo "  --local     Use cyclonedds middleware with localhost-only discovery"
    echo "  --vm-link   Like --local, plus the host-only link between a mac and"
    echo "              its VM (split robot: native mac + motor drivers in the VM)"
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
VM_LINK=false

while [[ $# -gt 0 ]]; do
    case "$1" in
        --canbus) RUN_CANBUS=true; shift ;;
        --local) LOCAL_ONLY_ROS=true; shift ;;
        --vm-link) VM_LINK=true; shift ;;
        --help) usage ;;
        *) break ;;
    esac
done

if [[ "$VM_LINK" == true ]]; then
    # localhost plus the mac <-> VM host-only link (project/vm_link_dds.sh)
    source "$SCRIPTPATH/project/vm_link_dds.sh"
    export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
    export CYCLONEDDS_URI="file://$(writeVmLinkDdsConfig)"
elif [[ "$LOCAL_ONLY_ROS" == true ]]; then
    # Set env vars to change dds and disable net discovery
    export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
    export CYCLONEDDS_URI="file://$SCRIPTPATH/project/cyclonedds.xml"
fi

# Takes the CAN bus down again once, however the script ends: a normal exit,
# Ctrl-C, or being stopped (SIGTERM/SIGHUP, e.g. by Orca or a closed
# terminal). Only SIGKILL skips it.
CAN_IS_UP=false
shutdown_can() {
    if [[ "$CAN_IS_UP" == true ]]; then
        CAN_IS_UP=false
        "$SCRIPTPATH/phoenix-driver/scripts/can_shutdown.sh"
    fi
}

# Run the can bus bringup script if enabled
if [[ "$RUN_CANBUS" == true ]]; then
    trap shutdown_can EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    # (set first, so a bringup that fails halfway is undone too)
    CAN_IS_UP=true
    "$SCRIPTPATH/phoenix-driver/scripts/can_bringup.sh"
fi

# Base ROS2 launch command
BASE_CMD=(
    ros2
    launch
    lance
    lance.launch.py
)
"${BASE_CMD[@]}" "$@"
LAUNCH_STATUS=$?

# The EXIT trap runs the can bus shutdown script if bringup was run
exit $LAUNCH_STATUS
