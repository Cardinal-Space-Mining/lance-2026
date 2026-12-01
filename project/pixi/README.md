# Native macOS workspace (pixi)

lance-ws builds and runs natively on Apple-silicon macs, with ROS 2 Lyrical
from [RoboStack](https://robostack.github.io) conda packages managed by
[pixi](https://pixi.sh). Everything builds except `csm_sim` (Gazebo isn't
available on macOS) and the Phoenix motor drivers: CTRE ships Phoenix 6 for
Linux only, so `phoenix_ros_driver` builds just its messages there, and the
drivers keep running on a Linux machine or the mac's VM.

## Setup

From the workspace root (the folder that contains `src/`):

```bash
curl -fsSL https://pixi.sh/install.sh | bash        # once per mac
cp src/project/pixi/pixi.toml src/project/pixi/pixi.lock .
~/.pixi/bin/pixi install
./src/build.sh --l2
```

Orca's setup checklist does the same ("ROS 2 (pixi)"), and shows when the
manifest here has changed and the environment needs updating.

`pixi.toml` and `pixi.lock` live at the workspace root, outside `src/`, so
the environment (`.pixi/`) survives pushes that replace `src/`.

## Split robot (native mac + motor drivers in the VM)

`run.sh --vm-link` is `--local` plus the host-only link between a mac and
its csm-vm VM (192.168.18.1 / .2, see [`../vm_link_dds.sh`](../vm_link_dds.sh)):
the mac runs everything but the CAN motor drivers natively, the VM only the
drivers. Orca scenarios: "Competition run (native mac)" and, without
hardware, "Split robot, motor sim".

## How it's used

- `run.sh` and `build.sh` source [`activate.sh`](activate.sh): if the
  workspace root has a `pixi.toml`, they enter its environment first.
  Machines without one keep using `/opt/ros`. Nothing else changes, so
  presets and launch arguments are the same on both.
- `run.sh --local` uses [`../cyclonedds.xml`](../cyclonedds.xml), which picks
  the loopback interface by address, so the same file works on Linux (`lo`)
  and macOS (`lo0`).

## macOS specifics

- **Firewall:** with the macOS application firewall on, incoming UDP to a
  program it doesn't allow is dropped at the socket (no prompt appears for a
  command-line program): the multiScan driver gets no scans, and DDS from
  the mac's VM (`run.sh --vm-link`) never reaches the mac's nodes. Allow the
  ROS programs by their real paths (the firewall ignores symlinks, and
  `--symlink-install` links executables into `build/`). Orca's checklist
  item "Firewall exceptions for ROS programs" checks and fixes this, and
  installs a sudoers rule so `build.sh` allows new programs after each build
  ([`allow_firewall.sh`](allow_firewall.sh)). Exceptions survive rebuilds;
  an old entry for a program of the same name (another workspace) keeps the
  firewall from adding the new path, so the script removes stale ones. By
  hand, for one program:
  ```bash
  P="$(readlink -f install/multiscan_driver/lib/multiscan_driver/multiscan_driver)"
  sudo /usr/libexec/ApplicationFirewall/socketfilterfw --add "$P"
  sudo /usr/libexec/ApplicationFirewall/socketfilterfw --unblockapp "$P"
  ```
- **Homebrew:** `brew install rsync` (Orca deploys to the mac with GNU
  rsync; macOS's openrsync works but shows no progress).
- **Zenoh:** the environment has zenoh-c/zenoh-cpp 1.10 (conda-forge), while
  Ubuntu machines use 1.8. net_adapter between a native mac and an Ubuntu
  laptop works with this pair (tested with the motor-sim pair scenario).
- **Low power mode** (`pmset -g`) roughly halves package power and slows
  every stage about 1.7x; compare timings in the same mode.
