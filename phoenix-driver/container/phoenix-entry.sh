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

# The workspace's copy of these scripts wins over the one built into the
# image, so changing them doesn't need a new image
SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_COPY="${WORKSPACE:-}/src/phoenix-driver/container"
if [[ -n "${WORKSPACE:-}" && -f "$WORKSPACE_COPY/phoenix-entry.sh" \
        && "$SELF_DIR" != "$WORKSPACE_COPY" ]]; then
    exec "$WORKSPACE_COPY/phoenix-entry.sh" "$@"
fi

# Gratuitous ARP for an address just added: each start the container has a new
# MAC address, and the mac kept sending to the old one (its ARP cache entry
# lasts 20 min) until told, so it didn't reach a restarted container
announceAddress() {
    python3 - "$1" "$2" <<'PYTHON' || echo "[phoenix-container] couldn't announce $2" >&2
import socket, struct, sys
interface, address = sys.argv[1], socket.inet_aton(sys.argv[2])
with socket.socket(socket.AF_PACKET, socket.SOCK_RAW) as link:
    link.bind((interface, 0))
    own_mac = link.getsockname()[4]
    # an ARP request and an ARP reply, both from and about the address
    for operation, target_mac in ((1, b'\0' * 6), (2, b'\xff' * 6)):
        link.send(b'\xff' * 6 + own_mac + struct.pack('!H', 0x0806)
                  + struct.pack('!HHBBH', 1, 0x0800, 6, 4, operation)
                  + own_mac + address + target_mac + address)
PYTHON
}

for spec in ${CAN_BRIDGES:-}; do
    interface="${spec%%=*}"
    address="${spec#*=}"
    link="/run/${interface}.tty"
    python3 "$SELF_DIR/pty_tcp_bridge.py" \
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

# DDS to the mac only, unicast over the container network (the mac's end is
# the gateway); run.sh on the mac writes the matching config for its side.
# DDS_ADDRESS: a fixed address added next to the one `container` assigned
# (which changes every start), so the mac finds a restarted container again
if [[ -n "${WORKSPACE:-}" ]]; then
    mac_address="${DDS_PEER:-$(ip route | awk '/^default/ { print $3 }')}"
    own_address="$(ip -4 -o addr show eth0 | awk '{ sub("/.*", "", $4); print $4 }' | head -n 1)"
    if [[ -n "${DDS_ADDRESS:-}" ]]; then
        # (already there when entering a running container, or when it's
        # the address `container` assigned)
        if ! ip -4 -o addr show eth0 | grep -qF " $DDS_ADDRESS/"; then
            ip addr add "$DDS_ADDRESS/24" dev eth0
            announceAddress eth0 "$DDS_ADDRESS"
        fi
        own_address="$DDS_ADDRESS"
    fi
    source "$WORKSPACE/src/project/link_dds.sh"
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="file://$(writeLinkDdsConfig "$own_address" "$mac_address")"
    echo "[phoenix-container] DDS on $own_address with the mac at $mac_address"
fi

# ROS setup scripts read unset variables
set +u
source /opt/ros/lyrical/setup.bash
if [[ -n "${WORKSPACE:-}" && -f "$WORKSPACE/install-container/setup.bash" ]]; then
    source "$WORKSPACE/install-container/setup.bash"
fi
set -u
exec "$@"
