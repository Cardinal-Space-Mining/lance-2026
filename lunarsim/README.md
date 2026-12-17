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

For NVIDIA systems with a CUDA 13 compatible driver, use the following commands in that environment.

```sh
python3 -m pip install nvidia-cuda-nvrtc==13.2.86
make -C lunarsim demo
```

For a laptop without a compatible NVIDIA GPU, run `make -C lunarsim cpu`. On a headless system use `make -C lunarsim`, then `python3 lunarsim/run.py lunarsim/runs/check --cpu --seconds 1`. The commands below assume you have changed directories into `lunarsim`.

**make demo** opens the live crossing demo. Watch the robot descend into a wide trench, climb out and drive its left track along a narrower rut. **Dig** runs the excavate, reverse, turn and dump cycle. It requires a graphical desktop and Tk (Ubuntu package `python3-tk`). It does not write training files. It is safe to run repeatedly.

* **1** selects a north-up overhead camera. **2** follows the robot from behind. **3** shows the height change. The right pane can show the front camera (**F**), LiDAR or individual rocks. The external view is independent of the robot sensors.
* The two belt profiles run rear to front. A white dot carries load. A gray dot has lost contact or is lightly loaded. Height is measured at the body reference plane relative to the nominal arena floor. Positive nose and roll angles raise the front and left side respectively.
* **W A S D** or arrow keys take over driving. Hold **E** to lower the cutter, or **Q** to empty the hopper. Try holding **W + E** together for several seconds and reverse with **S**.
* **Space** pauses. **R** starts over. **Run plan** switches back to automatic driving. **New seed** changes soil and rock geometry.
* **Change** shows displacement from the start in teal for excavation and amber for deposits. **Soil** shows shaded relief. Pause and switch to **Before** for comparison. Drag the white line to inspect a cross section. Both curves show absolute height at the same location. The heights use 32 pixels per 10 cm. **Outline** hides the chassis overlay. Zoom changes the width of the plot.
* **Rocks** loads the close survey. Choose **Rock detail**, **Next rock** and **Rotate rock** to inspect the surface from different angles. The inspector is a separate camera with the robot hidden. The main camera and LiDAR views use the vehicle mounts.
* For a saved training run use `make record OUT=runs/new_run` and open `runs/new_run/replay.html`. Use a new output name each time. Replay files contain frozen images and do not change with simulator updates.

On another Linux machine install a C++17 compiler with OpenMP, Make, Python 3.10+, Tk and the packages in `requirements.txt`. Run `make` after editing trace.cpp.

### Looking around

Use the left pane in Overhead or Chase, including while paused. The first drag switches to an orbit view. In the terrain plots, a drag still selects a cross section.

| Control | Action |
| --- | --- |
| V | Cycle north-up overhead, nose-up overhead and chase. Nose-up follows turns even after zooming. |
| Right or left drag | Orbit around the robot or the current focus point. Drag down to tilt away from overhead. |
| Middle drag or Shift + left drag | Pan along the ground and detach from the robot. |
| Scroll wheel or + / − | Zoom. In free view the zoom follows the point under the pointer. |
| Double-click | Center the orbit on a visible rock, trench or other surface using its rendered depth. |
| Ctrl + left drag | Look around from the camera position. |
| I / K, J / L, U / O | Move the camera forward/back, left/right, or up/down. Hold Shift to move faster. |
| 4 or Home | Frame the whole arena. |
| G or double middle-click | Return to following the robot at the current angle. |
| Tab or F11 | Toggle the expanded view. Escape restores both panes. |

In free view the ceiling and near perimeter panels are cut away when necessary. This has no effect on sensor captures. Resize the window to enlarge the driving view. The readout shows the rendered resolution. With CUDA and CAD the preview renders up to 1280 pixels wide while driving and 1920 when paused.

### Manual response

Manual driving brakes the released axis on the next physics tick. A tap between ticks lasts one tick, and losing focus pauses manual driving and clears input. A drive key takes over from the plan. A fresh press also resumes manual driving after a pause. Automatic plans retain the acceleration and braking model. The status line shows active controls, braking or the obstacle in contact. The collision check uses three rectangular sections sized from the LANCE CAD. A combined command can still execute a clear pivot or translation when the other component is blocked.

### LANCE visuals

External views automatically use the LANCE 2026 base and hopper visuals in the neighboring `csm-sim/assets/gz/lance2` checkout. The first run reads the Blender COLLADA exports and caches link-local geometry. The team CAD and generated cache stay outside this branch. If unavailable, a procedural robot is used. The view identifies the active model.

Run `LUNARSIM_LANCE2=/path/to/lance2 python3 robot_cad.py` to rebuild the cache after changing the team model or using a different checkout. This importer expects the LANCE 2026 Z-up metre export and the full Git LFS files. It clusters vertices within 4 mm cells. The CAD origin accounts for the 6.36 mm cleat offset and a 2 mm contact allowance. The hopper rotates about the SDF pivot as the cutter clears material. The live CUDA CAD preview rasterizes the robot, rocks and terrain with a single shadow map. Recorded images retain ray tracing. The CAD track assembly is rigid. The rolling contacts represent the belt support, not individually animated CAD rollers. Training sensors retain their simplified self-occlusion geometry.

### GPU execution

The window header displays CUDA or CPU. Both `make demo` and `python3 run.py` default to CUDA. They stop with an error if CUDA cannot start. Use `make cpu` or `python3 run.py runs/cpu_sample --cpu` for explicit CPU execution.

The GPU handles track load and soil displacement, cutting, dumping, paired slope exchanges, LiDAR ray tracing, RGB and depth generation, material shading, shadow rays, and the live relief map. Python on the CPU handles motion integration, obstacles, chassis attitude, mesh generation and acceleration tree construction, LiDAR timing/noise and filtering, transfer to and from GPU memory, Tk controls and file output. Device memory for the mesh hierarchy is reused across frames. Soil transfers use a local window. The CPU and CUDA paths differ in avalanche update order and texture/noise details. They do not promise identical images or trajectories.

The native CUDA driver and NVRTC runtime compiler are required. The local loader finds NVRTC in the workspace's .venv-rocks. On another machine install `nvidia-cuda-nvrtc` in the current Python environment or set `LUNARSIM_NVRTC` to the shared library. NVRTC compiles for the compute capability of the installed GPU (tested on 8.6 and 8.9). The first launch includes compilation. `make gpu-test` compares a clean frame to CPU geometry, times a dig cycle and runs eight checks with CUDA enabled. `make test` runs the CPU checks. A standalone relaxation unit test uses the CPU helper in either mode. The dig-cycle test exercises the GPU slope solver.

On the RTX 2000 Ada laptop, the 22 s benchmark gave median step times of 2.6 ms for soil, 4.4 ms for LiDAR and 30.5 ms for 640 × 360 camera capture. These are individual timings. A short hidden-window test with the CAD overhead view and front camera active reported about 16 FPS. The more expensive rock inspector and machine power settings can change frame rates.

### Rock surface

Default random stones have a maximum horizontal span of 44.5 cm and a maximum exposed height of 22.5 cm above the center ground sample. The cap applies after splitting and tilting. Explicit dimensions in a custom plan bypass it. The team’s KSC point clouds gave approximate median exposed heights of 20 cm and 17 cm across ten selected labels per run, using a subsample of returns and a local ground ring. These caps are design choices for training variety. They are not competition limits.

Each rock component starts from an irregular hull. A subdivided icosphere samples its rounded fracture planes, with localized grooves and multiscale erosion. Each component has 20,480 triangles. A split rock uses two components. A bounding volume hierarchy accelerates exact triangle intersections for camera, shadows and LiDAR. Rock footprints for vehicle blocking and the legacy exporter remain convex approximations. The live terrain plot draws simplified footprints. Use the optical views for the detailed shapes.

### Example plans

| Run | What to look at |
| --- | --- |
| [crossing.json](crossing.json) | Use seed 11. Compare pitch through the first cut with roll through the second. |
| [cycle.json](cycle.json) | An 8 s moving cut followed by reversing, turning and dumping. Pause at 12 s to see the rut and trench in the camera. |
| [return.json](return.json) | The robot unloads, advances and turns back to see its own pile. |
| [survey.json](survey.json) | Close survey of a buried slab, split rock, angular block and rounded stone. |

Generated runs are ignored by Git. Choose fresh output names.

```sh
python3 run.py runs/cross --plan crossing.json --seed 11 --observers --camera-stride 10
python3 replay.py runs/cross
python3 run.py runs/a --seed 7 --camera-stride 5
python3 run.py runs/b --plan return.json --seed 19 --camera-stride 10
python3 run.py runs/c --plan survey.json --seed 34 --camera-stride 5
python3 replay.py runs/a
```

### Design a training scene

Copy a JSON plan. The start is [x m, y m, yaw radians], with positive yaw counterclockwise from +x. Each command is [seconds, left belt m/s, right belt m/s, cutter depth m, dump]. Positive speeds drive forward. The cutter follows the local vehicle plane. Steps are 50 ms, durations round to whole steps. Use `--seconds 3` for a short check. To drive from Python, construct `arena.Arena(seed)` and call `step(left, right, cut, dump)` per tick. A true return indicates blocked motion. Set pose and call attitude() before stepping from a custom start.

Omit features for a random layout. Provide an empty list for open soil. Entries follow the examples in survey.json. Rock dimensions are full length, width and height in metres before burial and tilt. The two-piece split style can extend past that envelope. Pit arguments are radius and depth. Pre-cut trenches use `["trench", x, y, length, lip_width, depth, yaw]` with distances in metres and axis angle in radians. These depressions are part of the initial terrain. They appear under Soil and in the semantic masks even when the Change map is blank. Keep custom objects inside the arena, away from one another, walls and the start. The generator checks starting clearance but does not certify a traversable competition route. Roughness scales the background, gravel and older impressions. Random geometry varies with seed. Split datasets by arena and seed, never by neighboring frames alone.

### Soil and vehicle

The 689 × 501 grid stores a 1 cm sample spacing and a bed floor at −45 cm. Multiscale surface relief, loose patches, old track patterns, gravel, boot marks and asymmetric depressions all alter the geometry. Seven support stations per belt roll a 69.9 mm radius profile across three strips. Damped, compression-only contact forces integrate body height, pitch and roll in substeps of at most 5 ms. Hopper weight and acceleration change the reaction loads. The soil pressure solve uses each side’s dynamic load and belt offsets. A narrow gap can leave the center of a track unsupported while both ends bridge the gap. Wider cuts permit descent. Speed responds to rising terrain, uneven support and throttle changes. These stiffness, damping, travel and traction parameters are estimates and have not been fitted to instrumented trench crossings. Peak load limits repeated compaction. Grousers, lateral skid and slip move material toward the edges. A cylindrical cutter removes up to 4 L/s. Seeded spatial variation changes the bite depth and trench edges. Ten percent falls back near the cutter. The hopper takes the rest until it holds 26 L (37.7 kg). Further overflow forms a berm ahead of the cutter, with local spill if the forward path is blocked. Dumping adds loose material behind the robot. Eight-neighbor relaxation starts loose soil sliding at about 32° and runs six sweeps per tick. A thin loose layer can slide off a compact bank without eroding the underlying material until its own steeper threshold is exceeded.

**Hull** shows the vertical support force carried outside the belts in newtons. A ridge between the tracks can lift the belly, unload the belts and slow steering and travel. The raised cutter can push a bank without collecting soil. Watch the belt profiles while crossing a trench, then use Change to inspect the scrape. The chassis solver samples the rotated footprint at 1 cm spacing using approximate CAD clearances for the pan, rails, mounts, rear brackets, hopper and cutter. The active cutting strip uses the excavation model. The shared CPU chassis solver computes loads before CUDA or CPU soil updates. A final CPU pass checks the underside and belt ends after slumping. Deep compact banks lift the chassis, and displaced soil moves to available neighboring columns. Contact uses an approximate envelope, so small intersections are still possible.

Hold **A** or **D** for five seconds on level soil, then back away and press **3** to see pivot ruts and ridges. Loaded cleats shear compact material as well as loose soil. More lateral sliding moves more material to the sides. Stationary belts hold soil back until they move away. To see a front berm, hold **W + E** past the point where the hopper reaches 37.7 kg. The overflow model deposits mass directly on the surface without rendering airborne grains. The contact stiffness, soil flow and drag are estimates pending physical calibration.

The conserved mass in kg is 1800 times cell area times the sum of compact thickness, plus 1450 times cell area times the sum of loose thickness, plus hopper mass. The two densities, 61 kg empty mass, local pressure law, cut limit, spill pattern and illumination are modeling assumptions. This is a column and contact model. It does not resolve individual grains, undercuts, dust, moving boulders, motor dynamics, a fully articulated suspension or cutter reaction torque. Rocks and walls stop footprint motion. The soil affects slip and attitude. Slumping runs locally around the current vehicle. Deep ruts over 3 cm count as trenches in the change labels. This can confound a model intended to recognize cutter-only trenches.

### Data contract

* Coordinates are metres, right handed, z up. Body and LiDAR use x forward, y left, z up. Camera uses right, down, forward. Transforms multiply column vectors. Time is seconds.
* `raw.npz` contains scan_t and scan_ptr. Scan i uses rows scan_ptr[i] through scan_ptr[i+1] exclusive. pts_mm contains noisy integer LiDAR coordinates in millimetres. intensity is a normalized proxy. semantic and instance are per-return truth. truth_xyz is the noiseless world hit, **for evaluation only**. beam indexes beams, whose columns are sweep fraction, hardware layer, and three unit direction components. pose_t and pose give base x,y,z and quaternion x,y,z,w. T_base_lidar and T_base_camera are extrinsics.
* The first sweep is stationary. Later sweeps interpolate sensor translation and rotation from the previous pose. The surface and body geometry use the end-of-sweep state. Frame `frames/000240.png` matches scan 240. The accompanying NPZ holds K, T_world_camera, depth in metres along the optical axis, semantic, instance, time and scan_index. Zero depth is a miss. Project a world point by applying the inverse camera pose and K, then dividing by camera z. Respect occlusions and motion when matching points.
* Class IDs 0 through 8 mean miss, soil, rock, crater, trench, pile, track, structure and robot. Rock instances start at 1. Zero means no rock. Ground change labels use ±30 mm from initial elevation. The RGB camera is a proposed 90° pinhole mount above the LiDAR, with randomized lighting, shadows and approximate noise. Use `--width 1280 --height 720 --fov 90 --camera-stride 4` for 5 Hz images. `--clean` removes measurement noise and stochastic dropout.
* `env/` includes rock meshes, crater outlines and the initial field. `dump/z_*.f32` stores row-major elevations by milliseconds. `soil.npz` contains final soil, loose thickness, ground classes and fixed mask. `physics.csv` logs pose, hopper kg, obstructions, softness, mass error, height, nose and roll angles, forward speed, vertical acceleration and left/right belt and hull normal forces. `run.json` records the plan and an absolute env path for the legacy reader. Update env if moving a run.
* The replay shows true hit positions, with robot and high returns hidden. Terrain and change maps use schematic footprints. Pass `--observers` to run.py to add ray-traced overhead and chase views synchronized with the front camera at terrain snapshot times.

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
