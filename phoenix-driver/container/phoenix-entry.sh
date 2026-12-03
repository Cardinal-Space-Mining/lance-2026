#!/bin/bash
# Entry point of the phoenix container (see README.md): bring up each bridged
# CANable as a SocketCAN interface, set up DDS to the mac, enter ROS and the
# workspace's container build, then run the command.
#
# CAN_BRIDGES  "canable_C=192.168.64.1:47003 ...": interface=host:port, where
#              the mac serves the CANable's serial stream (canable_serve.py)
# CAN_BITRATE  default 1000000
# WORKSPACE    lance-ws root, mounted at the same path as on the mac
set -euo pipefail

for spec in ${CAN_BRIDGES:-}; do
    interface="${spec%%=*}"
    address="${spec#*=}"
    link="/run/${interface}.tty"
    python3 /opt/phoenix-container/pty_tcp_bridge.py \
        "${address%:*}" "${address##*:}" "$link" &
    # the bridge makes the terminal once it has reached the mac (up to 30 s)
    for _ in $(seq 310); do [[ -L "$link" ]] && break; sleep 0.1; done
    if [[ ! -L "$link" ]]; then
        echo "[phoenix-container] $interface: nothing served at $address" >&2
        exit 1
    fi
    terminal="$(readlink "$link")"
    # slcand puts /dev/ in front of the name itself
    slcand -o -c -s8 "${terminal#/dev/}" "$interface"
    for _ in $(seq 50); do ip link show "$interface" >/dev/null 2>&1 && break; sleep 0.1; done
    ip link set "$interface" type can bitrate "${CAN_BITRATE:-1000000}"
    ip link set "$interface" up
    ip link set "$interface" txqueuelen 1000
    echo "[phoenix-container] $interface <- $address"
done

# DDS to the mac only, unicast over the container network, the way
# run.sh --vm-link does it for a VM (the mac's end is the gateway)
if [[ -n "${WORKSPACE:-}" ]]; then
    export VM_LINK_HOST_ADDRESS="${DDS_PEER:-$(ip route | awk '/^default/ { print $3 }')}"
    export VM_LINK_GUEST_ADDRESS="$(ip -4 -o addr show eth0 | awk '{ sub("/.*", "", $4); print $4 }')"
    source "$WORKSPACE/src/project/vm_link_dds.sh"
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="file://$(writeVmLinkDdsConfig)"
    echo "[phoenix-container] DDS on $VM_LINK_GUEST_ADDRESS with the mac at $VM_LINK_HOST_ADDRESS"
fi

# ROS setup scripts read unset variables
set +u
source /opt/ros/lyrical/setup.bash
if [[ -n "${WORKSPACE:-}" && -f "$WORKSPACE/install-container/setup.bash" ]]; then
    source "$WORKSPACE/install-container/setup.bash"
fi
set -u
exec "$@"
