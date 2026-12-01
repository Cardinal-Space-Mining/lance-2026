# Sourced by run.sh for --vm-link: DDS between a mac and its csm-vm VM over
# the host-only link, and nothing else (no Wi-Fi or arena network). Writes a
# CycloneDDS config for this machine and prints its path.
#
# The link's addresses (csm-vm's vmnet host-only network) can be overridden
# with VM_LINK_HOST_ADDRESS / VM_LINK_GUEST_ADDRESS.
#
# Loopback is always used. The link is added only if this machine has one of
# its addresses, with the other end as the one extra discovery peer: a mac's
# link interface disappears while its VM is stopped, and then the config is
# loopback-only instead of sending discovery to a peer that isn't there.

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
    {
        echo '<CycloneDDS>'
        echo '  <Domain>'
        echo '    <General>'
        echo '      <Interfaces>'
        echo '        <NetworkInterface address="127.0.0.1" />'
        [[ -n "$own" ]] && echo "        <NetworkInterface address=\"$own\" />"
        echo '      </Interfaces>'
        echo '      <AllowMulticast>false</AllowMulticast>'
        echo '    </General>'
        echo '    <Discovery>'
        echo '      <Peers>'
        echo '        <Peer address="127.0.0.1" />'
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
