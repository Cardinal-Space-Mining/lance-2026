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

## How it's used

- `run.sh` and `build.sh` source [`activate.sh`](activate.sh): if the
  workspace root has a `pixi.toml`, they enter its environment first.
  Machines without one keep using `/opt/ros`. Nothing else changes, so
  presets and launch arguments are the same on both.
- `run.sh --local` uses [`../cyclonedds.xml`](../cyclonedds.xml), which picks
  the loopback interface by address, so the same file works on Linux (`lo`)
  and macOS (`lo0`).

## macOS specifics

- **LiDAR driver:** with the macOS application firewall on, the multiScan
  driver needs an exception, or the sensor's UDP stream is dropped at the
  socket (no prompt appears for a command-line program). Use the binary's
  real path; the firewall ignores symlinks, and `--symlink-install` makes
  `install/.../multiscan_driver` one:
  ```bash
  DRIVER="$(readlink -f install/multiscan_driver/lib/multiscan_driver/multiscan_driver)"
  sudo /usr/libexec/ApplicationFirewall/socketfilterfw --add "$DRIVER"
  sudo /usr/libexec/ApplicationFirewall/socketfilterfw --unblockapp "$DRIVER"
  ```
  Orca's checklist item "LiDAR driver firewall exception" checks and fixes
  this.
- **Zenoh:** the environment has zenoh-c/zenoh-cpp 1.10 (conda-forge), while
  Ubuntu machines use 1.8. net_adapter between a native mac and an Ubuntu
  laptop works with this pair (tested with the motor-sim pair scenario).
- **Low power mode** (`pmset -g`) roughly halves package power and slows
  every stage about 1.7x; compare timings in the same mode.
