## LANCE-2026
This repo houses all client and robot code used for running LANCE-2 (2026) as well as backwards compatibility for LANCE-1. If setting up from scratch, you will want to read this entire document.

## Setup
> [!TIP]
> Setting up a brand-new machine (or new to Linux)? Follow the [install guide](project/doc/full-install-guide.md), which goes from a fresh Ubuntu 26.04 install all the way to running the simulation.
> - **Already set up with the distrobox container?** Follow the [migration guide](project/doc/migrate-to-native.md) to switch to the native setup.
> - **Need ROS 2 Jazzy?** See the [container install guide](project/doc/container-install-guide.md).
> - **On Windows (WSL)?** Also read the [WSL guide](project/doc/wsl-guide.md). It includes a required fix to make Gazebo use your GPU.

1. Install [ROS2](https://docs.ros.org/en/lyrical/Get-Started/Installation.html) if not already done. We use **Lyrical** on Ubuntu 26.04; **Jazzy** (Ubuntu 24.04) is also supported.

2. Setup your workspace and clone this repo.
    - Create directory:
        ```bash
        mkdir lance-ws && cd lance-ws
        ```
    - Clone this repo into the `src` directory:
        ```bash
        git clone --recurse-submodules -b main https://github.com/Cardinal-Space-Mining/lance-2026 src
        ```
    - If you previously cloned and forgot to clone submodules, or need to update them:
        ```bash
        git submodule update --init --recursive
        ```

3. Use rosdep to install dependencies.
    - Initialize rosdep if not already done:
        ```bash
        sudo rosdep init
        ```
    - Update and install:
        ```bash
        rosdep update
        rosdep install --ignore-src --from-paths . -r -y
        ```

4. Install apt dependencies.
    - Add phoenix6 apt sources:
        ```bash
        YEAR=2026
        sudo curl -s --compressed -o /usr/share/keyrings/ctr-pubkey.gpg "https://deb.ctr-electronics.com/ctr-pubkey.gpg"
        sudo curl -s --compressed -o /etc/apt/sources.list.d/ctr${YEAR}.list "https://deb.ctr-electronics.com/ctr${YEAR}.list"
        ```
    - Add gazebo apt sources (hacky way to install zenohc and zenohcpp as apt packages):
        ```bash
        sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
        echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
        ```
    - Install apt packages:
        ```bash
        sudo apt update
        sudo apt install libpcl-dev libopencv-dev python3-netifaces phoenix6 patchelf libzenohc-dev libzenohcpp-dev
        ```

> [!TIP]
> Installing `zenohc` and `zenohcpp` using the gazebo apt repository is a hacky workaround to avoid building and installing locally, which takes a while and requires the Rust toolchain. If this method fails in the future or manual install is deemed beneficial, the included script automatically builds and installs zenoh locally:
> ```bash
> ./src/net-adapter/zenoh_install.sh
> ```

5. Build the project using the included script.
    ```bash
    ./src/build.sh
    ```

> [!TIP]
> Certain nodes are compiled twice with different compile options (for each robot version), resulting in doubled build time. When only targetting one version, flags can be used to limit which versions are built:
> * `./src/build.sh --l1` : Build for LANCE-1 only
> * `./src/build.sh --l2` : Build for LANCE-2 only
> * `./src/build.sh --la` : Explicitly build for both (default behavior)

## Running
The easiest way to run the entire project is to use the provided script. This automatically sources all packages in the workspace and handles any other environment startup/shutdown actions:
```bash
./src/run.sh
```

The following flags may be used to enable different features:
* `--canbus` : Runs `phoenix-driver/scripts/can_bringup.sh` on startup and `phoenix-driver/scripts/can_shutdown.sh` on shutdown. This is required when running CANbus actuators!
* `--local` : Sets the required environment variables so that ROS uses cyclonedds configured for localhost-only discovery. This is necessary to enforce bandwidth reduction strategies.
* `--help` : Displays a usage message.

Following any flag arguments come any number of "launch overrides" which directly interface with the config/launch system and determine what software is run. More info on the underlying system which manages this can be found [here](https://github.com/Cardinal-Space-Mining/launch-utils). Overrides come in two flavors:
* **Presets** (`robot:=`, `client:=`, `gz_full:=`, etc.) select a whole group of actions at once. Most presets are named `<robot>_<arena>`, where robot is `lance1` or `lance2` and arena is `ksc`, `ucf_left` or `ucf_right`.
* **Actions** (`foxglove_bridge:=`, `redux:=`, `gz_gui:=`, etc.) enable or swap out a single component, and override whatever the preset chose.

Some common examples are listed below:

**On the robot / driver station**
1. Run the **robot code** for LANCE-2 in the KSC arena:
    ```bash
    ./src/run.sh --canbus --local robot:=lance2_ksc
    ```
2. Run the **client code** (driver station) for LANCE-2 in the UCF right-side arena:
    ```bash
    ./src/run.sh --local client:=lance2_ucf_right
    ```
3. Run the **robot code** for LANCE-2 but also start a foxglove bridge on the robot for debugging:
    ```bash
    ./src/run.sh --canbus --local robot:=lance2_ksc foxglove_bridge:=all
    ```
4. Run the **client code** for LANCE-2 but target a development mac-mini over its ethernet interface instead of the default (assumes the standard networking layout defined in the config):
    ```bash
    ./src/run.sh --local client:=lance2_ksc redux:=client_mac_eth
    ```

**Simulation** (requires [csm-sim](#simulation))

5. Run a full **Gazebo simulation** (simulator + robot code + client code) of LANCE-2 in the KSC arena, with the Gazebo window open:
    ```bash
    ./src/run.sh gz_full:=lance2_ksc gz_gui:=enabled
    ```
    - Without `gz_gui:=enabled` the simulator runs headless (use Foxglove to view it).
    - `gz_robot:=` and `gz_client:=` run only the robot or client side alongside the simulator.
6. Same as above, but also automatically open Foxglove Studio connected to the local bridge:
    ```bash
    ./src/run.sh gz_full:=lance1_ucf_left gz_gui:=enabled foxglove_gui:=local
    ```
7. Run the same stack in **LunaSIM** (`luna-sim/`, GPU simulator with deformable regolith) instead of Gazebo. Set up LunaSIM's environment first (see `luna-sim/README.md`); the launch uses `luna-sim/.venv` when it exists:
    ```bash
    ./src/run.sh --local luna_full:=lance2_ksc_menu
    ```
    LunaSIM's launch menu opens first: choose the arena, its seed, the soil, the sensors, the robot's state and whether to show the run in a window or headless. The robot code waits until you press **Start**, and closing the menu ends the launch.
    - Without the menu and without a window:

      | `luna_full:=` | Arena |
      | --- | --- |
      | `lance2_ksc`, `lance2_ucf_left`, `lance2_ucf_right` | Drawn from seed 7, in that venue |
      | `lance2_ksc26_run1`, `lance2_ksc26_run2` | The ground LANCE-2 met in its runs at KSC in 2026 |
      | `lance2_ksc luna_sim:=lance2_ksc_last` | What was chosen in the menu last (`lance2_ucf_left_last` and `lance2_ucf_right_last` with the UCF presets) |

    - The UCF menus are `lance2_ucf_left_menu` and `lance2_ucf_right_menu`. Each menu offers only the venue that the robot code is configured for.
    - `luna_robot:=lance2_ksc` and `luna_client:=lance2_ksc` split it over two machines through net_adapter, as `gz_robot` and `gz_client` do. `luna_client:=lance2_ksc_localhost` runs the client on the same machine; give each side its own `ROS_DOMAIN_ID`.
    - For the UCF arenas use `lance2_ucf_left` or `lance2_ucf_right` with `luna_full`, or select the same half on both `luna_robot` and `luna_client`. `luna_full:=lance2_ksc_cpu` runs without an NVIDIA GPU, slowly.
    - For a split UCF check on one machine, run these commands in separate terminals. The domains keep DDS traffic separate so the scans and clock go through net_adapter.

      ```bash
      ROS_DOMAIN_ID=84 ./src/run.sh --local luna_robot:=lance2_ucf_right foxglove_bridge:=null
      ROS_DOMAIN_ID=85 ./src/run.sh --local luna_client:=lance2_ucf_right redux:=client_localhost_luna_sim
      ```

8. Run robot control with **simulated motors only** (no Gazebo or perception) - a lightweight way to test control/mission logic:
    ```bash
    ./src/run.sh dev:=motor_sim
    ```

**Replaying recorded data**

8. Replay a recorded bag through the **perception** pipeline (useful for tuning perception without the robot):
    ```bash
    ./src/run.sh replay:=lance2_perception bag:=<path/to/bag>
    ```
9. Replay a recorded bag through perception **and** mission control for a specific arena:
    ```bash
    ./src/run.sh replay:=rerun_lance2_ucf_left bag:=<path/to/bag>
    ```

> [!NOTE]
> The `robot:=` and `client:=` presets automatically record bags into a `bag_recordings/` folder in the directory you launched from.

> [!TIP]
> All available presets can be found in the `lance/config/presets` directory, and all low-level action configs can be found in the `lance/config/actions` directory.

### Zenoh on ROS 2 Lyrical

If both net_adapter endpoints abort at startup, compare the Zenoh library
in `build/net_adapter/CMakeFiles/robot_endpoint.dir/link.txt` with the
one shown by `ldd install/net_adapter/lib/net_adapter/robot_endpoint` after
sourcing the workspace. A system Zenoh 1.8 build failed here when ROS
loaded its bundled 1.10.1 library. If the runtime uses `zenoh_cpp_vendor`,
rebuild both endpoints against the matching headers and library from a
ROS-sourced workspace root.

```bash
vendor="$(ros2 pkg prefix zenoh_cpp_vendor)/opt/zenoh_cpp_vendor/lib/cmake"
colcon build --symlink-install --packages-select net_adapter \
    --cmake-args -Wno-dev -DCMAKE_EXPORT_COMPILE_COMMANDS:BOOL=ON \
    -Dzenohc_DIR="$vendor/zenohc" -Dzenohcxx_DIR="$vendor/zenohcxx"
```

## Orca (running the robot from a laptop)
[Orca](https://github.com/Cardinal-Space-Mining/orca) is the team's robot orchestrator, included as the `orca` submodule. It's a web app you run on your laptop that drives every machine over SSH: it shows which machines are up and what code they have, launches the robot and driver station together with live output (the same `./src/run.sh` commands as above, with each side pointed at the other's current address), deploys and builds code, pulls bags, reads and cleans up logs, and browses and edits `lance/config`.

```bash
./src/orca/orca
```

It needs Python 3.10+ and nothing else on the laptop (the workspace doesn't even need to be built). Each robot computer needs SSH access with your key and a little one-time setup. Start with Orca's [README](https://github.com/Cardinal-Space-Mining/orca#getting-started), then see [preparing a machine](https://github.com/Cardinal-Space-Mining/orca/blob/main/docs/machine-setup.md). The team's machine list and launch scenarios live in `project/orca/`.

## Foxglove Studio
A foxglove studio layout configuration (`project/foxglove_layout.json`) is included which provides a main control dashboard as well as tabs for each perception stage and motor status info. This can be loaded by clicking the **"LAYOUT"** dropdown in the top right corner of foxglove studio, then clicking **"Import from file..."** and navigating to the json.

## Simulation
Simulation assets (Gazebo and Nvidia Isaac) and launch utilities are contained in a separate repo since including them here by default would make the repo quite bloated. Conveniently, the repo just needs to be cloned alongside the other packages to be built and used (see included readme for dependencies!):
```bash
pushd src && git clone https://gitlab.com/csm2.0/csm-sim && popd
```

## VSCode
The build script exports compile commands which can help VSCode's C/C++ extension resolve correct syntax highlighting. To ensure this is working, paste the following code into the `c_cpp_properties.json` file (under .vscode directory in a workspace):
```json
{
    "configurations": [
        {
            "name": "Linux",
            "includePath": [
                "${workspaceFolder}/**"
            ],
            "defines": [],
            "compilerPath": "/usr/bin/gcc",
            "intelliSenseMode": "linux-gcc-x64",
            "cStandard": "c17",
            "cppStandard": "c++20",
            "compileCommands": [
                "build/compile_commands.json"
            ]
        }
    ],
    "version": 4
}
```

### Python Formatting
Install the `autopep8` extension and add the following block to `.vscode/settings.json`:
```json
{
    "[python]": {
        "editor.defaultFormatter": "ms-python.autopep8",
        "editor.formatOnSave": false,
    },
    "autopep8.args": [
        "--max-line-length", "80",
        "--ignore", "E302,E303,E402"
    ]
}
```
__*Last updated: 11/25/26*__
