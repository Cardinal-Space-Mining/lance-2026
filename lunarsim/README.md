# LunarSim

A CUDA simulator for LANCE perception experiments in the Kennedy Space Center Artemis Arena. The terrain, track contact, digging, geometry, ray tracing and sensor generation run locally. The default launch requires an NVIDIA GPU. No ROS, Gazebo, Isaac or game engine is required. The optional Rocklabel export uses the team's existing training software.

## Start

The simulator is standalone. A checkout of this branch without submodules is sufficient. On Ubuntu, install the prerequisites and start from the root of the Git repository (the `src` directory in a LANCE workspace).

```sh
sudo apt install build-essential python3-venv python3-tk
python3 -m venv lunarsim/.venv
. lunarsim/.venv/bin/activate
python3 -m pip install -r lunarsim/requirements.txt
make -C lunarsim test
```

For NVIDIA systems with a CUDA 13 compatible driver and compute capability 8.9 or newer, use the following commands in that environment.

```sh
python3 -m pip install nvidia-cuda-nvrtc==13.2.86
make -C lunarsim demo
```

For a laptop without a compatible NVIDIA GPU, run `make -C lunarsim cpu`. On a headless system use `make -C lunarsim`, then `python3 lunarsim/run.py lunarsim/runs/check --cpu --seconds 1`. The commands below assume you have changed directories into `lunarsim`.

**make demo** opens a desktop window and runs a dig, reverse, turn and dump cycle. It requires a graphical desktop and Tk (Ubuntu package `python3-tk`). It does not write training files. It is safe to run repeatedly.

* **W A S D** or arrow keys take over driving. Hold **E** to lower the cutter, or **Q** to empty the hopper. Try holding **W + E** together for several seconds and reverse with **S**.
* **Space** pauses. **R** starts over. **Run plan** switches back to automatic driving. **New seed** changes soil and rock geometry.
* **Change** shows displacement from the start in teal for excavation and amber for deposits. **Soil** shows shaded relief. Pause and switch to **Before** for comparison. Drag the white line to inspect a cross section. Both curves show absolute height at the same location. The heights use 32 pixels per 10 cm. **Outline** hides the chassis overlay. Zoom changes the width of the plot.
* **Rocks** loads the close survey. Choose **Rock detail**, **Next rock** and **Orbit** to inspect the surface from different angles. The inspector is a separate camera with the robot hidden. The main camera and LiDAR views use the vehicle mounts.
* For a saved training run use `make record OUT=runs/new_run` and open `runs/new_run/replay.html`. Use a new output name each time. Replay files contain frozen images and do not change with simulator updates.

On another Linux machine install a C++17 compiler with OpenMP, Make, Python 3.10+, Tk and the packages in `requirements.txt`. Run `make` after editing trace.cpp.

### GPU execution

The window header displays CUDA or CPU. Both `make demo` and `python3 run.py` default to CUDA. They stop with an error if CUDA cannot start. Use `make cpu` or `python3 run.py runs/cpu_sample --cpu` for explicit CPU execution.

The GPU handles track load and soil displacement, cutting, dumping, paired slope exchanges, LiDAR ray tracing, RGB and depth generation, material shading, shadow rays, and the live relief map. Python on the CPU handles motion integration, obstacles, chassis attitude, mesh generation and acceleration tree construction, LiDAR timing/noise and filtering, transfer to and from GPU memory, Tk controls and file output. Device memory for the mesh hierarchy is reused across frames. Soil transfers use a local window. The CPU and CUDA paths differ in avalanche update order and texture/noise details. They do not promise identical images or trajectories.

The native CUDA driver and NVRTC runtime compiler are required. The local loader finds NVRTC in the workspace's .venv-rocks. On another machine install `nvidia-cuda-nvrtc` in the current Python environment or set `LUNARSIM_NVRTC` to the shared library. The current CUDA target is compute capability 8.9 or newer. The first launch includes compilation. `make gpu-test` compares a clean frame to CPU geometry, times a dig cycle and runs eight checks with CUDA enabled. `make test` runs the CPU checks. A standalone relaxation unit test uses the CPU helper in either mode. The dig-cycle test exercises the GPU slope solver.

On the RTX 2000 Ada laptop, the 22 s benchmark gave median step times of 3.4 ms for soil, 5.5 ms for LiDAR and 32.8 ms for 640 × 360 camera capture. These are individual timings. Live view renders a 400-pixel-wide camera or another selected view plus the terrain plot. The more expensive rock inspector and machine power settings can change frame rates.

### Rock surface

Default random stones have a maximum horizontal span of 44.5 cm and a maximum exposed height of 22.5 cm above the center ground sample. The cap applies after splitting and tilting. Explicit dimensions in a custom plan bypass it. The team’s KSC point clouds gave approximate median exposed heights of 20 cm and 17 cm across ten selected labels per run, using a subsample of returns and a local ground ring. These caps are design choices for training variety. They are not competition limits.

Each rock component starts from an irregular hull. A subdivided icosphere samples its rounded fracture planes, with localized grooves and multiscale erosion. Each component has 20,480 triangles. A split rock uses two components. A bounding volume hierarchy accelerates exact triangle intersections for camera, shadows and LiDAR. Rock footprints for vehicle blocking and the legacy exporter remain convex approximations. The live terrain plot draws simplified footprints. Use the optical views for the detailed shapes.

### Example plans

| Run | What to look at |
| --- | --- |
| [cycle.json](cycle.json) | An 8 s moving cut followed by reversing, turning and dumping. Pause at 12 s to see the rut and trench in the camera. |
| [return.json](return.json) | The robot unloads, advances and turns back to see its own pile. |
| [survey.json](survey.json) | Close survey of a buried slab, split rock, angular block and rounded stone. |

Generated runs are ignored by Git. Choose fresh output names.

```sh
python3 run.py runs/a --seed 7 --camera-stride 5
python3 run.py runs/b --plan return.json --seed 19 --camera-stride 10
python3 run.py runs/c --plan survey.json --seed 34 --camera-stride 5
python3 replay.py runs/a
```

### Design a training scene

Copy a JSON plan. The start is [x m, y m, yaw radians], with positive yaw counterclockwise from +x. Each command is [seconds, left belt m/s, right belt m/s, cutter depth m, dump]. Positive speeds drive forward. The cutter follows the local vehicle plane. Steps are 50 ms, durations round to whole steps. Use `--seconds 3` for a short check. To drive from Python, construct `arena.Arena(seed)` and call `step(left, right, cut, dump)` per tick. A true return indicates blocked motion. Set pose and call attitude() before stepping from a custom start.

Omit features for a random layout. Provide an empty list for open soil. Entries follow the examples in survey.json. Rock dimensions are full length, width and height in metres before burial and tilt. The two-piece split style can extend past that envelope. Pit arguments are radius and depth. Keep custom objects inside the arena, away from one another, walls and the start. The generator checks starting clearance but does not certify a traversable competition route. Roughness scales the background, gravel and older impressions. Random geometry varies with seed. Split datasets by arena and seed, never by neighboring frames alone.

### Soil and vehicle

The 689 × 501 grid stores a 1 cm sample spacing and a bed floor at −45 cm. Multiscale surface relief, loose patches, old track patterns, gravel, boot marks and asymmetric depressions all alter the geometry. A tracked body estimates height, pitch and roll from both footprints. A nonlinear pressure solve distributes half of the loaded weight to each track. Peak load limits repeated compaction. Grousers, lateral skid and slip move material toward the edges. A cylindrical cutter removes up to 4 L/s. The hopper accepts 90% until its 26 L loose capacity, with surplus returned around the trench. Dumping adds loose material behind the robot. Eight-neighbor relaxation lets loose slopes slide at about 38 degrees while compact banks hold steeper slopes.

The conserved mass in kg is 1800 times cell area times the sum of compact thickness, plus 1450 times cell area times the sum of loose thickness, plus hopper mass. The two densities, 61 kg empty mass, local pressure law, cut limit, spill pattern and illumination are modeling assumptions. This is a column and contact model. It does not resolve individual grains, undercuts, dust, moving boulders, motor dynamics, load-induced pitch or force feedback at the cutter. Rocks and walls stop footprint motion. The soil affects slip and attitude. Slumping runs locally around the current vehicle. Deep ruts over 3 cm count as trenches in the change labels. This can confound a model intended to recognize cutter-only trenches.

### Data contract

* Coordinates are metres, right handed, z up. Body and LiDAR use x forward, y left, z up. Camera uses right, down, forward. Transforms multiply column vectors. Time is seconds.
* `raw.npz` contains scan_t and scan_ptr. Scan i uses rows scan_ptr[i] through scan_ptr[i+1] exclusive. pts_mm contains noisy integer LiDAR coordinates in millimetres. intensity is a normalized proxy. semantic and instance are per-return truth. truth_xyz is the noiseless world hit, **for evaluation only**. beam indexes beams, whose columns are sweep fraction, hardware layer, and three unit direction components. pose_t and pose give base x,y,z and quaternion x,y,z,w. T_base_lidar and T_base_camera are extrinsics.
* The first sweep is stationary. Later sweeps interpolate sensor translation and rotation from the previous pose. The surface and body geometry use the end-of-sweep state. Frame `frames/000240.png` matches scan 240. The accompanying NPZ holds K, T_world_camera, depth in metres along the optical axis, semantic, instance, time and scan_index. Zero depth is a miss. Project a world point by applying the inverse camera pose and K, then dividing by camera z. Respect occlusions and motion when matching points.
* Class IDs 0 through 8 mean miss, soil, rock, crater, trench, pile, track, structure and robot. Rock instances start at 1. Zero means no rock. Ground change labels use ±30 mm from initial elevation. The RGB camera is a proposed 90° pinhole mount above the LiDAR, with randomized lighting, shadows and approximate noise. Use `--width 1280 --height 720 --fov 90 --camera-stride 4` for 5 Hz images. `--clean` removes measurement noise and stochastic dropout.
* `env/` includes rock meshes, crater outlines and the initial field. `dump/z_*.f32` stores row-major elevations by milliseconds. `soil.npz` contains final soil, loose thickness, ground classes and fixed mask. `physics.csv` logs pose, hopper kg, obstructions, softness and mass error. `run.json` records the plan and an absolute env path for the legacy reader. Update env if moving a run.
* The replay shows true hit positions, with robot and high returns hidden. Its overhead robot and rock footprints are schematic.

### Rocklabel

Use the project's environment and the existing full-sweep generator. This requires the Rocklabel checkout, volleyball manifest, campaign and the earlier terrain POC dependencies on this laptop. Pick a new output folder each time.

```sh
r=$HOME/Documents/Rocklabel/rocklabel
"$r"/.venv/bin/python export_rocklabel.py runs/train runs/a runs/b runs/c --every .2
```

This produces the classifier manifest, labels and neighborhood files. The existing converter adds localization and scan noise and ignores RGB and intensity. Use clean simulation runs to avoid applying random measurement noise twice. Legacy labels are convex outlines and may bridge gaps in split rocks. Use the per-ray and per-pixel IDs for exact simulated visibility. Never train on truth_xyz, perfect poses or semantic colors as input features unless the experiment explicitly calls for them.

### Calibration and checks

The [NASA Artemis Arena overview](https://www.nasa.gov/artemis-arena-6/) describes the indoor BP-1 bed. The precise 6.88 × 5 m footprint, column and divider follow the team's KSC layout in `~/Documents/lanceDataSim/lance-2026/csm-sim/config/terrain_layouts.json`. The team's `docs/real_run_analysis.md` informed belt separation, straight and turning efficiency, tool width and hopper scale. The KSC profile uses the team's lidar_link mount and the real 14-layer firing schedule. The optional `--nominal` mode uses the 16-layer pattern from the team's SICK_multiScan136 profile.

The included ksc136.npz holds firing directions, times, layer loss rates and a stable near-field housing mask from the first 200 KSC run 2 scans. It contains no arena map. To rebuild in a scratch directory, invoke calibrate.py by absolute path from that directory. It writes ksc136.npz in the current directory. The parser is specific to the little-endian LANCE 52-byte PointCloud2 layout. To compare a separate window using the Rocklabel Python environment, run

```sh
r=$HOME/Documents/Rocklabel/rocklabel
"$r"/.venv/bin/python compare.py "$r"/recordings/archive/misc/ksc-r2/*.lidar.mcap runs/a runs/b
```

| Source | Valid returns per sweep p10 / median / p90 | Range in m p10 / median / p90 |
| --- | --- | --- |
| KSC2 scans 5000–5499 | 4841 / 4852 / 4873 | 0.180 / 0.800 / 4.432 |
| ksc07 | 4868 / 4885 / 4901 | 0.202 / 0.984 / 3.562 |
| ksc19 | 4872 / 4886 / 4901 | 0.202 / 0.996 / 3.208 |

These earlier baseline runs predate the current rock geometry. These are unfiltered returns including self hits on different trajectories. The simulator has fewer long-range returns in these runs. The comparison cannot establish terrain accuracy or model transfer. Hold out a separate real competition run for neural network evaluation. The most important remaining physical check is a pose-aligned before/after survey of real tracks, trench cross sections and pile volumes. The numerical tests cover mass conservation, settling, collapse, repeatability, solid occlusion, plane depth and cross-sensor geometry.
