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

export PATH="/usr/local/bin:$PATH"

usage() {
    sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 1
}

kernelPath() {
    ls -t "$DATA_DIR"/vmlinux-*-can 2>/dev/null | head -n 1
}

buildKernel() {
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
    container build -t "$IMAGE" "$SCRIPT_DIR"
}

buildDriver() {
    if [[ "${1:-}" == "--if-ready" ]] && ! { command -v container >/dev/null \
            && container image inspect "$IMAGE" >/dev/null 2>&1; }; then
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
    writeLinkDdsConfig "$GATEWAY" "$address"
}

run() {
    local fake=false
    if [[ "${1:-}" == "--fake" ]]; then
        fake=true
        shift
    fi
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
        "$MAC_PYTHON" "$SCRIPT_DIR/tools/fake_canable.py" "$GATEWAY" "$FAKE_PORT" 0 listen &
        server_pid=$!
        bridges="canable_C=$GATEWAY:$FAKE_PORT"
    else
        bridges="$("$MAC_PYTHON" "$SCRIPT_DIR/canable_serve.py" --bind "$GATEWAY" --bridges)"
        if [[ -z "$bridges" ]]; then
            echo "[WARN] No configured CANable is plugged in: running without CAN" >&2
        fi
        "$MAC_PYTHON" "$SCRIPT_DIR/canable_serve.py" --bind "$GATEWAY" &
        server_pid=$!
    fi
    trap 'container stop "$NAME" >/dev/null 2>&1 || true; kill "$server_pid" 2>/dev/null || true' EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM

    container rm -f "$NAME" >/dev/null 2>&1 || true
    container run --rm --name "$NAME" --kernel "$kernel" --cap-add NET_ADMIN \
        --cpus 2 --memory 1g -v "$WORKSPACE:$WORKSPACE" \
        -e CAN_BRIDGES="$bridges" -e WORKSPACE="$WORKSPACE" \
        "$IMAGE" ros2 launch phoenix_ros_driver phoenix.launch.py \
        "${@:-phx6_driver:=enabled}" &
    # In the background and waited for: bash runs a trap only once the
    # foreground command ends, and a signal interrupts `wait` at once
    wait $!
}

case "${1:-}" in
    kernel) buildKernel ;;
    image) buildImage ;;
    build) shift; buildDriver "$@" ;;
    run) shift; run "$@" ;;
    dds-config) shift; writeDdsConfig "$@" ;;
    *) usage ;;
esac
