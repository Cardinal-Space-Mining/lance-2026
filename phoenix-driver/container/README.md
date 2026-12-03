# The phoenix driver in a container on a mac

A lighter way to run the Phoenix 6 motor driver on the robot mac than the
csm-vm Ubuntu VM: an [Apple `container`](https://github.com/apple/container)
(macOS 26), which starts in under a second from a ~315 MB image, with no disk
image to install or maintain and no USB passthrough.

> **Status: prototype.** Tested on the M2 test mac against a fake CANable and
> a virtual CAN bus, not yet with real CANables and motors. See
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

On a mac with macOS 26 and `container` installed (the signed `.pkg` from the
[releases](https://github.com/apple/container/releases); then
`container system start --enable-kernel-install`). Without Rosetta, which
the image doesn't need (it's arm64 only), tell the builder not to use it, or
`image` fails with "Rosetta is not installed":

```bash
mkdir -p ~/.config/container
printf '[build]\nrosetta = false\n' >> ~/.config/container/config.toml
container system stop && container system start
```

Then:

```bash
cd src/phoenix-driver/container
./phoenix-container.sh kernel   # once: the CAN kernel, ~5 min on an M2
./phoenix-container.sh image    # once per Dockerfile change, ~4 min
./phoenix-container.sh build    # after driver changes, ~20 s
./phoenix-container.sh run      # serves the CANables, runs the driver
```

- `run` passes its arguments to `phoenix.launch.py` (default
  `phx6_driver:=enabled`, LANCE 2) and stops the container and the CAN server
  on Ctrl-C or SIGTERM.
- `run --fake` runs against `tools/fake_canable.py` instead of hardware: a
  stand-in CANable that only counts the frames it receives.
- The driver builds into `build-container/` and `install-container/` at the
  workspace root (the workspace is mounted into the container at the same
  path), apart from the mac's own build.
- The kernel goes to `~/.local/share/phoenix-container/`.
- The native stack on the mac reaches the driver with
  `VM_LINK_HOST_ADDRESS=192.168.64.1 VM_LINK_GUEST_ADDRESS=<container address>
  ./run.sh --vm-link …`. The container prints its address
  (`DDS on 192.168.64.x`).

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
- `container` runs in the user's launchd session over SSH with nobody logged
  in to the desktop, so Orca can start it.

## Still to do

- **Real hardware.** Run with the CANables and motors on the robot mac, and
  compare control latency with the VM.
- **Reconnects.** If the CAN server or a CANable goes away, the bridge ends
  and the container has to be restarted.
- **Orca and run.sh.** A scenario that starts this instead of the VM, and the
  container's address passed to the mac's `--vm-link` DDS config.
- **Starting at power-on.** `container system start` needs the user's launchd
  session; untested from a boot with nobody logged in.
- **The other drivers.** LANCE 1 (Phoenix 5) isn't built here.
