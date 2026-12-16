# DDS between this machine and one other over a point-to-point link, and
# nothing else (no Wi-Fi or arena network): used between a mac and its
# Phoenix container (run.sh --canbus on macOS, phoenix-driver/container).
# Source it, then:
#
#   export CYCLONEDDS_URI="file://$(writeLinkDdsConfig OWN_ADDRESS PEER_ADDRESS)"
#
# DDS uses the interface with OWN_ADDRESS only, with both ends as unicast
# discovery peers (processes on the same machine find each other through its
# own address, so this also replaces run.sh --local). Loopback and the link
# are never combined: with both, Cyclone (11.0, macOS) sent no discovery to
# the other end at all.
#
# Neither peer is ever given up on (PruneDelay inf). By default Cyclone stops
# pinging a configured peer that hasn't answered within 30 s, and pings
# again only on its own restart: a process started while the container was
# still coming up (or restarting) then never found it, nor it the process,
# though the link was fine. Pinging all participant ports of both addresses
# every SPDP interval (8 s) is about 200 small packets per process, on a
# link that only joins these two machines.

writeLinkDdsConfig() {
    local own="$1" peer="$2"
    local path="${TMPDIR:-/tmp}/cyclonedds-link-$(id -u).xml"
    cat > "$path" <<EOF
<CycloneDDS>
  <Domain>
    <General>
      <Interfaces>
        <NetworkInterface address="$own" />
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <Peers>
        <Peer address="$own" PruneDelay="inf" />
        <Peer address="$peer" PruneDelay="inf" />
      </Peers>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
    echo "$path"
}
