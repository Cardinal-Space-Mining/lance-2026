#!/bin/bash

SCRIPTPATH=$(dirname "$(readlink -f "$0")")
WORKSPACE=$(dirname "$SCRIPTPATH")
source "$SCRIPTPATH/project/pixi/activate.sh"
# colcon builds into the current folder: always the workspace root (build/,
# install/, log/ next to src/), wherever build.sh was started from
cd "$WORKSPACE" || exit 1

FREE_MEM_THRESH=$((8 * 1024 * 1024 * 1024))
BYTES_PER_JOB=$((3 * 1024 * 1024 * 1024))

if [[ "$(uname)" == "Linux" ]]; then
    AVAIL_MEM=$(awk '/MemAvailable/ { print $2 * 1024 }' /proc/meminfo)
elif [[ "$(uname)" == "Darwin" ]]; then
    # "Pages free" stays tiny on macOS (spare RAM holds caches and compressed
    # pages); the kernel's available-memory percentage is what memory_pressure
    # and Activity Monitor report
    AVAIL_PERCENT=$(sysctl -n kern.memorystatus_level)
    AVAIL_MEM=$(($(sysctl -n hw.memsize) * AVAIL_PERCENT / 100))
fi

if [ -n "$AVAIL_MEM" ] && [ "$AVAIL_MEM" -le "$FREE_MEM_THRESH" ]; then
    JOBS=$((AVAIL_MEM / BYTES_PER_JOB))
    THREADS=$(getconf _NPROCESSORS_ONLN)
    if (( JOBS < 1 )); then JOBS=1; fi
    if (( JOBS > THREADS )); then JOBS=$THREADS; fi

    echo "USING $JOBS THREADS FOR BUILD"
    export MAKEFLAGS="-j $JOBS"
fi


while [[ $# -gt 0 ]]; do
    case "$1" in
        --la) ROBOT_TARGET="-DROBOT_TARGET=ALL" ;;
        --l1) ROBOT_TARGET="-DROBOT_TARGET=LANCE1" ;;
        --l2) ROBOT_TARGET="-DROBOT_TARGET=LANCE2" ;;
        --no-sim) SIM_IGNORE="csm_sim" ;;
        # offline dev tools (e.g. ms136_codec_train); sticky in the CMake cache
        --tools) BUILD_TOOLS="-DNET_ADAPTER_BUILD_TOOLS=ON" ;;
        --no-tools) BUILD_TOOLS="-DNET_ADAPTER_BUILD_TOOLS=OFF" ;;
        --clean) CLEAN="true"; break ;;
        --native-arch) NATIVE_ARCH=("-DCMAKE_CXX_FLAGS=-march=native" "-DCMAKE_C_FLAGS=-march=native") ;;
    esac
    shift
done

# Gazebo (csm_sim) isn't available on macOS
if [[ "$(uname)" == "Darwin" ]]; then
    SIM_IGNORE="csm_sim"
fi

if [ "$CLEAN" == "true" ]; then
    rm -rf build install log
    exit 0
fi

SECONDS=0

colcon build \
    --symlink-install \
    --executor parallel \
    --event-handlers console_direct+ \
    --packages-ignore lance ${SIM_IGNORE} \
    --cmake-args \
        "${NATIVE_ARCH[@]}" \
        -Wno-dev \
        -DCMAKE_EXPORT_COMPILE_COMMANDS:BOOL=ON \
        ${ROBOT_TARGET} \
        ${BUILD_TOOLS}

colcon build \
    --symlink-install \
    --event-handlers console_direct+ \
    --packages-select lance \
    --cmake-args \
        "${NATIVE_ARCH[@]}" \
        -Wno-dev \
        -DCMAKE_EXPORT_COMPILE_COMMANDS:BOOL=ON \
        ${ROBOT_TARGET}

# macOS: give new programs a firewall exception (needs the sudoers rule
# from Orca's checklist; skipped without it)
if [[ "$(uname)" == "Darwin" ]]; then
    "$SCRIPTPATH/project/pixi/allow_firewall.sh" "$WORKSPACE" --non-interactive
fi

# macOS: also build the Phoenix driver for the Phoenix container (run.sh
# --canbus runs it there), once the container is set up
if [[ "$(uname)" == "Darwin" ]]; then
    "$SCRIPTPATH/phoenix-driver/container/phoenix-container.sh" build --if-ready
fi

echo ">> Build finished in $SECONDS seconds."
