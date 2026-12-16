# The phoenix driver in a container on a mac

A lighter way to run the Phoenix 6 motor driver on the robot mac than the
csm-vm Ubuntu VM: an [Apple `container`](https://github.com/apple/container)
(macOS 26), which starts in under a second from a ~315 MB image, with no disk
image to install or maintain and no USB passthrough.

> **Status:** the robot mac's native runtime (the csm-vm VM is the backup).
> Drives real Kraken motors through real CANables on the robot mac. See
> [What's tested](#whats-tested) and [Still to do](#still-to-do).

## Why it can be light

The VM is there for two things:

1. **Phoenix 6 needs Linux**, and talks to the motors through Linux's
   SocketCAN. The container runs a small Linux VM per container, with a kernel
   we build once with CAN added (the default `container` kernel has no CAN and
   can't load modules).
2. **The CANables have to reach Linux.** The VM passes them through as USB
   devices (QEMU as root). Here they don't need to: the CANables run slcan
   firmware, so macOS already sees each one as a serial port
   (`/dev/cu.usbmodem…`). `canable_serve.py` serves each port over TCP to the
   container, where `slcand` turns the stream back into a CAN interface
   (`canable_A`, `canable_B`, `canable_C`, as on Linux). Phoenix 6 can't tell
   the difference.

```
 mac                                        container (Linux VM, ~600 MB RAM)
 CANable ─USB─ /dev/cu.usbmodem… ─ canable_serve.py ─TCP─ pty_tcp_bridge.py
                                                          └ slcand → canable_C
 native ROS (run.sh) ◀──── DDS over 192.168.64.0/24 ────▶ lance2_phx6_driver
```

## Use

Needs macOS 26 and `container` at the version `phoenix-container.sh` pins
(`CONTAINER_VERSION`; the CAN kernel is built from that release's default
kernel). On a robot mac in Orca's inventory (`"setup": ["can"]`), the setup
checklist does all of this, one item per step. By hand, once per mac:

```bash
cd src/phoenix-driver/container
./phoenix-container.sh install     # the pinned container release (admin password)
./phoenix-container.sh configure   # Rosetta off for builds (no sudo)
./phoenix-container.sh kernel      # the CAN kernel, ~5 min
./phoenix-container.sh image       # the image, ~4 min; again after Dockerfile changes
./phoenix-container.sh build       # the driver for it (build.sh does this too)
./phoenix-container.sh status      # what's set up, as key=value lines
```

`install` downloads the signed installer from the
[releases](https://github.com/apple/container/releases), checks its sha256
and installs it. `configure` exists because without Rosetta, which the image
doesn't need (it's arm64 only), `container build` fails with "Rosetta is not
installed" unless the builder is told not to use it. `container`'s services
don't come back after the mac restarts; every command here starts them when
they aren't running. `status` changes nothing: it tells whether the kernel
matches `container`'s current kernel and whether the image was built from
the current Dockerfile (`image` records a hash of the files it's built
from).

From then on the workspace's own scripts use it:

- `build.sh` also builds the driver for the container (`phoenix-container.sh
  build`, ~20 s).
- `run.sh --canbus` runs the Phoenix drivers the presets select in the
  container, with the settings lance's config gives them
  (`phoenix_actions.py` resolves the presets and writes those actions to
  `build-container/phoenix-actions.json`), and the rest of the launch
  natively, with DDS over the container link. It stops the container when the
  launch ends. With `PHOENIX_CONTAINER_FAKE=1` it uses the fake CANable.

`phoenix-container.sh` can also be used by hand:

- **Phoenix Tuner** (best effort: Tuner over the driver's diagnostic server
  is unreliable on Linux too; a CANivore on the bus is the dependable way to
  configure motors). With `diagnostics_port` above 0 in a driver's settings
  (LANCE 2: set `diagnostics_port` to 1250 for `phx6_driver` in Orca's
  launch page or scenario, `"set": {"phx6_driver": {"diagnostics_port":
  1250}}`, or use a preset in lance's `phoenix_driver.json` that sets it),
  `run` publishes that port on the mac, so Tuner connects to the mac's
  address as it would to a Linux robot.
- `run` passes its arguments to `phoenix.launch.py` (default
  `phx6_driver:=enabled` from the driver's own `config/phoenix.json`; run.sh
  passes `json_path:=` instead) and stops the container and the CAN server
  on Ctrl-C or SIGTERM.
- `run --fake` runs against `tools/fake_canable.py` instead of hardware: a
  stand-in CANable that only counts the frames it receives.
- The driver builds into `build-container/` and `install-container/` at the
  workspace root (the workspace is mounted into the container at the same
  path), apart from the mac's own build.
- The kernel goes to `~/.local/share/phoenix-container/`.
- `dds-config` waits for the container to be running and writes the mac's
  DDS config for the container link
  ([`project/link_dds.sh`](../../project/link_dds.sh)). `container` gives
  the container a new address on every start, so the entry adds a fixed
  second one, `192.168.64.250` (`PHOENIX_CONTAINER_DDS_ADDRESS`), and DDS
  uses only that one at both ends. The container also has a new MAC address
  every start, so the entry announces the fixed address (gratuitous ARP):
  otherwise the mac keeps sending to the last container's MAC for up to
  20 min. Neither end ever stops pinging the other (`PruneDelay="inf"`;
  Cyclone's default gives up after 30 s), so a native node started while
  the container wasn't reachable yet still finds it.
- `run` starts the container again when it ends on its own (the driver
  exited or crashed, or its VM died), and the CAN server too; the mac's
  native nodes find the new container at the same DDS address, about 5 s
  after it ended. If the container keeps ending within 10 s, `run` gives
  up after 5 tries.
- The entry script and the CAN bridge are built into the image, but when the
  workspace is mounted its copies run instead, so changing them needs no new
  image.

## What's tested

On the M2 mac mini (macOS 26.2, `container` 1.7.1, kernel 6.18.56 + CAN):

- The container starts in 0.7 s. The driver uses ~4% CPU and ~150 MB inside
  the container, and its VM ~600 MB on the mac (the csm-vm VM: 3.2 GB
  resident of 12 GB, and 64 GB of disk images on the robot mac). Everything
  `container` stores: ~3.4 GB.
- The bridge, in the csm-vm VM, mac → VM over TCP into `slcand`: 2,000 round
  trips with none lost, median 0.67 ms (p99 1.05 ms) with 1,000 frames/s of
  other traffic, and every frame of a 5,000 frames/s stream (about half a
  full 1 Mbit/s bus) with no errors or drops.
- Phoenix 6 in the container brings `canable_C` up and sends to the fake
  CANable exactly what it sends on a local virtual CAN bus (the same 11
  configuration frames, then "Could not transmit" since no motor answers).
- The driver's topics (`/lance/<motor>/info|faults|ctrl`) reach native ROS on
  the mac, `info` at 20.0 Hz.
- On the robot mac with real CANables and a Kraken X60: the driver reads and
  spins the motor; unplugging a CANable (or killing the CAN server) for a few
  seconds, the driver sees the motor again about two seconds after it's back,
  with nothing restarted. Each bridge keeps its CAN interface up meanwhile,
  drops what's sent to it, and repeats slcand's setup (bitrate, open) once
  reconnected, since a replugged CANable comes back closed.
- On the robot mac (2026-12-15) with a Kraken X44 (ID 0, 24 V) and an X60
  (ID 1, 12 V) on canable_A, canable_B listening on the same bus: both spin
  together from native ROS (19.2 and 19.3 rps at 20 rps). Unplugging
  canable_A's USB, both motors come back by themselves once it's replugged.
  Pulling its CAN wires while sending leaves the CANable bus-off, neither
  sending nor receiving, until its channel is closed and opened again; the
  bridge does that once a second while the adapter is quiet and frames are
  sent to it, and both motors were back within seconds of the wires.
- Native nodes started 16 s after `run` (the container still coming up), or
  running across a container restart, get the driver's topics within a
  second of the driver being up.
- With the fake CANable and native ROS on the mac: killing the driver in the
  container, or the container's VM, the info topics are back on the mac
  ~5 s later (a new container, a new assigned address, the same DDS
  address); killing the CAN server, it's started again and the bridge
  reconnects.
- `container` runs in the user's launchd session over SSH with nobody logged
  in to the desktop, so Orca can start it.

## Still to do

- **Latency against the VM**, measured with motors on the bus.
- **A clash on the DDS address.** Another container that's handed
  `192.168.64.250` while this one runs would clash with it (`container`
  doesn't know about the second address). Only `container build`'s builder
  runs next to it, and addresses are handed out in order, so it's unlikely.
- **Starting at power-on.** `run` and the build start `container`'s services
  when they aren't running, which works from an SSH session (and from Orca);
  untested from a boot with nobody logged in.
- **The other drivers.** LANCE 1 (Phoenix 5) isn't built here.
