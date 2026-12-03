# Sourced by run.sh for --vm-link: DDS between a mac and its csm-vm VM over
# the host-only link, and nothing else (no Wi-Fi or arena network). Writes a
# CycloneDDS config for this machine and prints its path.
#
# The link's addresses (csm-vm's vmnet host-only network) can be overridden
# with VM_LINK_HOST_ADDRESS / VM_LINK_GUEST_ADDRESS.
#
# If this machine has one of the link's addresses, DDS uses that interface
# only, with this machine and the other end as discovery peers (processes on
# the same machine find each other through its own address). Otherwise it is
# loopback-only, like --local: a mac's link interface disappears while its VM
# is stopped. Loopback and the link are never combined: with both, Cyclone
# (11.0, macOS) sent no discovery to the other end at all.

writeVmLinkDdsConfig() {
    local host="${VM_LINK_HOST_ADDRESS:-192.168.18.1}"
    local guest="${VM_LINK_GUEST_ADDRESS:-192.168.18.2}"
    local addresses
    addresses="$( (ifconfig 2>/dev/null || ip -4 addr 2>/dev/null) \
        | awk '/inet / { sub("/.*", "", $2); print $2 }')"

    local own="" peer=""
    if grep -qx "$host" <<< "$addresses"; then
        own="$host"; peer="$guest"
    elif grep -qx "$guest" <<< "$addresses"; then
        own="$guest"; peer="$host"
    fi

    local path="${TMPDIR:-/tmp}/cyclonedds-vm-link-$(id -u).xml"
    local interface="${own:-127.0.0.1}"
    {
        echo '<CycloneDDS>'
        echo '  <Domain>'
        echo '    <General>'
        echo '      <Interfaces>'
        echo "        <NetworkInterface address=\"$interface\" />"
        echo '      </Interfaces>'
        echo '      <AllowMulticast>false</AllowMulticast>'
        echo '    </General>'
        echo '    <Discovery>'
        echo '      <Peers>'
        echo "        <Peer address=\"$interface\" />"
        [[ -n "$peer" ]] && echo "        <Peer address=\"$peer\" />"
        echo '      </Peers>'
        echo '      <ParticipantIndex>auto</ParticipantIndex>'
        echo '      <MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>'
        echo '    </Discovery>'
        echo '  </Domain>'
        echo '</CycloneDDS>'
    } > "$path"
    if [[ -z "$own" ]]; then
        echo "[WARN] --vm-link: no $host / $guest address here, so DDS stays" \
             "on this machine (is the VM running?)" >&2
    fi
    echo "$path"
}
