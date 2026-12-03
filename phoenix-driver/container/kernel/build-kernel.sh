#!/bin/bash
# Runs inside a Debian container (phoenix-container.sh kernel): the default
# `container` kernel's own config (/kernel/config-base) plus can.fragment,
# built from kernel.org source of the same version.
set -euo pipefail
VERSION="$1"
apt-get update -qq
apt-get install -y -qq build-essential flex bison bc libssl-dev libelf-dev \
    xz-utils curl cpio >/dev/null
mkdir -p /kbuild && cd /kbuild
curl -fsSL "https://cdn.kernel.org/pub/linux/kernel/v${VERSION%%.*}.x/linux-${VERSION}.tar.xz" \
    | tar -xJ --strip-components=1
cp /kernel/config-base .config
scripts/kconfig/merge_config.sh -m .config /kernel/can.fragment >/dev/null
make olddefconfig >/dev/null
missing=$(grep -v '^#' /kernel/can.fragment | grep . | while read -r line; do
    grep -qx "$line" .config || echo "$line"; done)
if [[ -n "$missing" ]]; then
    echo "not taken by this kernel version:" $missing >&2
    exit 1
fi
make -j"$(nproc)" LOCALVERSION=-can Image >/dev/null
cp arch/arm64/boot/Image "/kernel/vmlinux-${VERSION}-can"
echo "built vmlinux-${VERSION}-can"
