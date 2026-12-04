#!/bin/bash
# The phoenix driver on a mac, in an Apple `container` instead of a VM (see
# README.md). Needs macOS 26 and `container` (github.com/apple/container).
#
#   phoenix-container.sh kernel        build the CAN-enabled container kernel
#   phoenix-container.sh image         build the phoenix-driver image
#   phoenix-container.sh build [--if-ready]
#                                      colcon build the driver in the image
#                                      (--if-ready: skip, with a note, when
#                                      container or the image isn't set up)
#   phoenix-container.sh run [ARGS]    serve the CANables, run the driver
#                                      (ARGS go to phoenix.launch.py)
#   phoenix-container.sh run --fake [ARGS]
#                                      the same against a fake CANable that
#                                      only counts frames (no hardware)
#   phoenix-container.sh dds-config [TIMEOUT_S]
#                                      wait for the running container's
#                                      address, write the mac's DDS config
#                                      for the container link, print its path
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
WORKSPACE="$(cd "$SCRIPT_DIR/../../.." && pwd -P)"
DATA_DIR="${PHOENIX_CONTAINER_DATA:-$HOME/.local/share/phoenix-container}"
IMAGE="phoenix-driver:dev"
NAME="phoenix"
# The mac's end of the container network (vmnet's bridge100)
GATEWAY="192.168.64.1"
MAC_PYTHON="/usr/bin/python3"
FAKE_PORT=47003
# The container's DDS address: a fixed second address it adds to its own,
# since `container` hands out a new one on every start. The mac's DDS config
# names only this one, so a restarted container is found again without
# restarting anything on the mac.
DDS_ADDRESS="${PHOENIX_CONTAINER_DDS_ADDRESS:-192.168.64.250}"
# The container (or the CAN server) is started again when it ends on its own;
# when it keeps ending within QUICK_EXIT_S, `run` gives up
RESTART_DELAY_S=2
QUICK_EXIT_S=10
MAX_QUICK_EXITS=5

export PATH="/usr/local/bin:$PATH"

usage() {
    sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 1
}

# `container`'s services don't come back by themselves when the mac restarts:
# start them when they aren't running (they then run until the next restart).
# --enable-kernel-install, so it asks nothing (under Orca or run.sh there's no
# terminal to answer); once the default kernel is installed it does nothing.
ensureServices() {
    if container system status >/dev/null 2>&1; then
        return
    fi
    echo "[INFO] Starting the container services (container system start)" >&2
    container system start --enable-kernel-install >&2
}

kernelPath() {
    ls -t "$DATA_DIR"/vmlinux-*-can 2>/dev/null | head -n 1
}

buildKernel() {
    ensureServices
    mkdir -p "$DATA_DIR"
    local work="$DATA_DIR/kernel-build"
    rm -rf "$work" && mkdir -p "$work"
    cp "$SCRIPT_DIR/kernel/can.fragment" "$SCRIPT_DIR/kernel/build-kernel.sh" "$work/"
    # Start from the config of the kernel `container` installed
    container run --rm docker.io/library/debian:trixie \
        sh -c 'uname -r > /dev/stderr; zcat /proc/config.gz' \
        > "$work/config-base" 2> "$work/version"
    local version
    version="$(grep -Eo '^[0-9]+\.[0-9]+(\.[0-9]+)?' "$work/version" | tail -n 1)"
    echo "Building $version with CAN (about 5 minutes on an M2)..."
    container run --rm --cpus "$(sysctl -n hw.ncpu)" --memory 8g \
        -v "$work:/kernel" docker.io/library/debian:trixie \
        /kernel/build-kernel.sh "$version"
    mv "$work/vmlinux-$version-can" "$DATA_DIR/"
    rm -rf "$work"
    echo "Kernel: $DATA_DIR/vmlinux-$version-can"
}

buildImage() {
    ensureServices
    container build -t "$IMAGE" "$SCRIPT_DIR"
}

buildDriver() {
    if [[ "${1:-}" == "--if-ready" ]] && ! command -v container >/dev/null; then
        echo ">> Skipping the Phoenix container's driver: no container tool" \
             "(see src/phoenix-driver/container/README.md)"
        return 0
    fi
    ensureServices
    if [[ "${1:-}" == "--if-ready" ]] \
            && ! container image inspect "$IMAGE" >/dev/null 2>&1; then
        echo ">> Skipping the Phoenix container's driver: no $IMAGE image" \
             "(see src/phoenix-driver/container/README.md)"
        return 0
    fi
    container run --rm --cpus "$(sysctl -n hw.ncpu)" --memory 4g \
        -v "$WORKSPACE:$WORKSPACE" "$IMAGE" bash -c "cd '$WORKSPACE' && colcon --log-base log-container build \
            --base-paths src/csm-utils src/launch-utils src/phoenix-driver \
            --build-base build-container --install-base install-container \
            --cmake-args -DROBOT_TARGET=LANCE2 -DCMAKE_BUILD_TYPE=Release"
}

# The running container's IPv4 address; there's no fixed one (`container`
# 1.7 has no static addresses), so it is read once the container is up
containerAddress() {
    container inspect "$NAME" 2>/dev/null | "$MAC_PYTHON" -c '
import json, sys
try:
    network = json.load(sys.stdin)[0]["status"]["networks"][0]
    print(network["ipv4Address"].split("/")[0])
except Exception:
    pass'
}

# Waits for the container to be running (it has an address), then writes the
# mac's DDS config, with the container's fixed DDS address as the peer
writeDdsConfig() {
    local timeout_s="${1:-60}" address="" tries
    for (( tries = timeout_s * 2; tries > 0; tries-- )); do
        address="$(containerAddress)"
        [[ -n "$address" ]] && break
        sleep 0.5
    done
    if [[ -z "$address" ]]; then
        echo "The '$NAME' container isn't running (waited ${timeout_s} s)" >&2
        exit 1
    fi
    source "$WORKSPACE/src/project/link_dds.sh"
    writeLinkDdsConfig "$GATEWAY" "$DDS_ADDRESS"
}

# Run a command again whenever it ends, until this (background) shell gets
# SIGTERM, which also stops the command
superviseServer() {
    local server_pid=""
    trap 'kill "$server_pid" 2>/dev/null; exit 0' TERM
    while true; do
        "$@" &
        server_pid=$!
        wait "$server_pid" || true
        echo "[WARN] CAN server ended; starting it again" >&2
        sleep "$RESTART_DELAY_S"
    done
}

runContainer() {
    local kernel="$1" bridges="$2"
    shift 2
    container rm -f "$NAME" >/dev/null 2>&1 || true
    container run --rm --name "$NAME" --kernel "$kernel" --cap-add NET_ADMIN \
        --cpus 2 --memory 1g -v "$WORKSPACE:$WORKSPACE" \
        -e CAN_BRIDGES="$bridges" -e WORKSPACE="$WORKSPACE" \
        -e DDS_ADDRESS="$DDS_ADDRESS" \
        "$IMAGE" ros2 launch phoenix_ros_driver phoenix.launch.py \
        "${@:-phx6_driver:=enabled}" &
    # In the background and waited for: bash runs a trap only once the
    # foreground command ends, and a signal interrupts `wait` at once
    wait $!
}

run() {
    local fake=false
    if [[ "${1:-}" == "--fake" ]]; then
        fake=true
        shift
    fi
    ensureServices
    local kernel
    kernel="$(kernelPath)"
    if [[ -z "$kernel" ]]; then
        echo "No CAN kernel yet: run '$0 kernel' first" >&2
        exit 1
    fi
    if [[ ! -f "$WORKSPACE/install-container/setup.bash" ]]; then
        echo "The driver isn't built for the container: run '$0 build' first" >&2
        exit 1
    fi

    local bridges server_pid
    if [[ "$fake" == true ]]; then
        superviseServer "$MAC_PYTHON" "$SCRIPT_DIR/tools/fake_canable.py" \
            "$GATEWAY" "$FAKE_PORT" 0 listen &
        server_pid=$!
        bridges="canable_C=$GATEWAY:$FAKE_PORT"
    else
        bridges="$("$MAC_PYTHON" "$SCRIPT_DIR/canable_serve.py" --bind "$GATEWAY" --bridges)"
        if [[ -z "$bridges" ]]; then
            echo "[WARN] No configured CANable is plugged in: running without CAN" >&2
        fi
        superviseServer "$MAC_PYTHON" "$SCRIPT_DIR/canable_serve.py" --bind "$GATEWAY" &
        server_pid=$!
    fi
    trap 'container stop "$NAME" >/dev/null 2>&1 || true; kill "$server_pid" 2>/dev/null || true' EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM

    local started quick_exits=0
    while true; do
        started=$SECONDS
        runContainer "$kernel" "$bridges" "$@" || true
        if (( SECONDS - started < QUICK_EXIT_S )); then
            quick_exits=$(( quick_exits + 1 ))
        else
            quick_exits=0
        fi
        if (( quick_exits >= MAX_QUICK_EXITS )); then
            echo "[ERROR] The phoenix container ended within ${QUICK_EXIT_S} s" \
                 "$MAX_QUICK_EXITS times in a row: giving up" >&2
            exit 1
        fi
        echo "[WARN] The phoenix container ended; starting it again" >&2
        sleep "$RESTART_DELAY_S"
    done
}

case "${1:-}" in
    kernel) buildKernel ;;
    image) buildImage ;;
    build) shift; buildDriver "$@" ;;
    run) shift; run "$@" ;;
    dds-config) shift; writeDdsConfig "$@" ;;
    *) usage ;;
esac
