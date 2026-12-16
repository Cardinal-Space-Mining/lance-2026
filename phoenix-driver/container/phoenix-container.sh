#!/bin/bash
# The phoenix driver on a mac, in an Apple `container` instead of a VM (see
# README.md). Needs macOS 26 and `container` (github.com/apple/container).
#
#   phoenix-container.sh install       install the pinned `container` release
#                                      (asks for the admin password)
#   phoenix-container.sh configure     `container` settings it needs (Rosetta
#                                      off for builds)
#   phoenix-container.sh status        what is set up, as key=value lines
#                                      (read by Orca's setup checklist)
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
#
# With diagnostics_port above 0 in a driver's settings (as on Linux), `run`
# publishes that port on the mac for Phoenix Tuner (best effort: Tuner over
# the diagnostic server is unreliable on Linux too).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
WORKSPACE="$(cd "$SCRIPT_DIR/../../.." && pwd -P)"
DATA_DIR="${PHOENIX_CONTAINER_DATA:-$HOME/.local/share/phoenix-container}"
# The `container` release this is built and tested with. The CAN kernel is
# built from that release's default kernel: after changing the version,
# build the kernel again (`status` shows it as out of date).
CONTAINER_VERSION="1.7.1"
CONTAINER_PKG_URL="https://github.com/apple/container/releases/download/$CONTAINER_VERSION/container-$CONTAINER_VERSION-installer-signed.pkg"
CONTAINER_PKG_SHA256="b6739caf3d47ca53a78f1a7edf32521420a75c7941838c3cefa75f30b80f5a97"
CONTAINER_CONFIG="$HOME/.config/container/config.toml"
CONTAINER_KERNELS="$HOME/Library/Application Support/com.apple.container/kernels"
# What the image is built from; its hash is recorded after a build, so
# `status` can tell when the image is older than these files
IMAGE_FILES=(Dockerfile pty_tcp_bridge.py phoenix-entry.sh)
IMAGE_RECIPE_RECORD="$DATA_DIR/image-recipe.sha256"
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
    sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 1
}

# --- Setting up a mac ---------------------------------------------------------

installedVersion() {
    command -v container >/dev/null || return 0
    container --version 2>/dev/null | grep -Eo '[0-9]+\.[0-9]+\.[0-9]+' | head -n 1
}

installTool() {
    local installed
    installed="$(installedVersion)"
    if [[ "$installed" == "$CONTAINER_VERSION" ]]; then
        echo "container $CONTAINER_VERSION is already installed"
        return
    fi
    local package
    package="$(mktemp -d)/container-$CONTAINER_VERSION.pkg"
    echo "Downloading container $CONTAINER_VERSION${installed:+ (installed: $installed)}"
    curl -fL --progress-bar -o "$package" "$CONTAINER_PKG_URL"
    if [[ "$(shasum -a 256 "$package" | cut -d' ' -f1)" != "$CONTAINER_PKG_SHA256" ]]; then
        echo "The download doesn't match the expected sha256: not installing" >&2
        exit 1
    fi
    if [[ -n "$installed" ]] && container system status >/dev/null 2>&1; then
        container system stop
    fi
    sudo installer -pkg "$package" -target /
    rm -rf "$(dirname "$package")"
    container system start --enable-kernel-install
    echo "Installed container $(installedVersion)"
}

# rosetta = false in the [build] table of container's config.toml
rosettaIsOff() {
    [[ -f "$CONTAINER_CONFIG" ]] && awk '
        /^[[:space:]]*\[/ { section = $0; gsub(/[][[:space:]]/, "", section) }
        section == "build" && /^[[:space:]]*rosetta[[:space:]]*=[[:space:]]*false[[:space:]]*(#.*)?$/ { found = 1 }
        END { exit !found }' "$CONTAINER_CONFIG"
}

# `container build` fails with "Rosetta is not installed" unless Rosetta is
# off for builds
configureTool() {
    if rosettaIsOff; then
        echo "$CONTAINER_CONFIG already turns Rosetta off for builds"
        return
    fi
    mkdir -p "$(dirname "$CONTAINER_CONFIG")"
    touch "$CONTAINER_CONFIG"
    if grep -Eq '^[[:space:]]*rosetta[[:space:]]*=' "$CONTAINER_CONFIG"; then
        sed -i '' -E 's/^([[:space:]]*rosetta[[:space:]]*=).*/\1 false/' "$CONTAINER_CONFIG"
    elif grep -Eq '^\[build\]' "$CONTAINER_CONFIG"; then
        sed -i '' -E 's/^\[build\].*/&\
rosetta = false/' "$CONTAINER_CONFIG"
    else
        # (a newline first if the file doesn't end with one)
        [[ -s "$CONTAINER_CONFIG" && -n "$(tail -c 1 "$CONTAINER_CONFIG")" ]] \
            && echo >> "$CONTAINER_CONFIG"
        printf '[build]\nrosetta = false\n' >> "$CONTAINER_CONFIG"
    fi
    rosettaIsOff || { echo "Couldn't turn Rosetta off in $CONTAINER_CONFIG" >&2; exit 1; }
    echo "Turned Rosetta off for builds in $CONTAINER_CONFIG"
    # the services read it when they start
    if container system status >/dev/null 2>&1; then
        container system stop && container system start
    fi
}

imageRecipe() {
    (cd "$SCRIPT_DIR" && cat "${IMAGE_FILES[@]}") | shasum -a 256 | cut -d' ' -f1
}

# Kernel version of a vmlinux-<version>-... file name
kernelVersionOf() {
    [[ -n "${1:-}" ]] || return 0
    basename "$1" | sed -nE 's/^vmlinux-([0-9]+\.[0-9]+(\.[0-9]+)?).*/\1/p'
}

# What is set up, without changing anything (the services aren't needed)
status() {
    local kernel base=""
    kernel="$(kernelPath)"
    if [[ -L "$CONTAINER_KERNELS/default.kernel-arm64" ]]; then
        base="$(kernelVersionOf "$(readlink "$CONTAINER_KERNELS/default.kernel-arm64")")"
    fi
    echo "container_version=$(installedVersion)"
    echo "container_pinned=$CONTAINER_VERSION"
    echo "rosetta_off=$(rosettaIsOff && echo yes || echo no)"
    echo "kernel=$kernel"
    echo "kernel_version=$(kernelVersionOf "$kernel")"
    echo "kernel_base_version=$base"
    echo "image_recipe=$(imageRecipe)"
    echo "image_built_recipe=$(cat "$IMAGE_RECIPE_RECORD" 2>/dev/null || true)"
    echo "driver_built=$([[ -f "$WORKSPACE/install-container/setup.bash" ]] && echo yes || echo no)"
}

# --- Building -------------------------------------------------------------------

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
    ls -t "$DATA_DIR"/vmlinux-*-can 2>/dev/null | head -n 1 || true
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
    local recipe
    recipe="$(imageRecipe)"
    container build -t "$IMAGE" "$SCRIPT_DIR"
    mkdir -p "$DATA_DIR"
    echo "$recipe" > "$IMAGE_RECIPE_RECORD"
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

# -p options for the diagnostics ports (above 0) the driver actions in a
# launch's json_path:= file set, so Phoenix Tuner can reach the drivers
publishedPorts() {
    local argument
    for argument in "$@"; do
        [[ "$argument" == json_path:=* ]] || continue
        "$MAC_PYTHON" - "${argument#json_path:=}" <<'PYTHON'
import json, sys
with open(sys.argv[1]) as file:
    actions = json.load(file)
ports = sorted({int(action.get('diagnostics_port') or 0) for action in actions.values()
                if isinstance(action, dict)} - {0})
for port in ports:
    print('-p')
    print('%d:%d' % (port, port))
PYTHON
    done
}

runContainer() {
    local kernel="$1" bridges="$2"
    shift 2
    local published=() line
    while IFS= read -r line; do
        [[ -n "$line" ]] && published+=("$line")
    done < <(publishedPorts "$@")
    if (( ${#published[@]} )); then
        echo "[INFO] Phoenix Tuner can reach the driver on port(s)" \
             "$(printf '%s\n' "${published[@]}" | grep -v '^-p$' | cut -d: -f1 | xargs)" >&2
    fi
    container rm -f "$NAME" >/dev/null 2>&1 || true
    container run --rm --name "$NAME" --kernel "$kernel" --cap-add NET_ADMIN \
        --cpus 2 --memory 1g -v "$WORKSPACE:$WORKSPACE" ${published[@]+"${published[@]}"} \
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
    install) installTool ;;
    configure) configureTool ;;
    status) status ;;
    kernel) buildKernel ;;
    image) buildImage ;;
    build) shift; buildDriver "$@" ;;
    run) shift; run "$@" ;;
    dds-config) shift; writeDdsConfig "$@" ;;
    *) usage ;;
esac
