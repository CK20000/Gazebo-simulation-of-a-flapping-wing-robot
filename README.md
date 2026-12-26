# Flapping-wing robot simulator v3 · bird2, bird3 and your own ornithopters

A physics-based simulator for flapping-wing robots. Run the C++ simulator on its own, or fly the same airframe in
ROS 2 Jazzy and Gazebo Harmonic with a Qt flight-lab panel. An importer reads your own SDF or URDF model, finds the
wings, tail, fin and control surfaces, lets you review and correct what it found, and writes an airframe file and a
Gazebo model that fly.

The physics include blade-element wings, an unsteady vortex wake, dynamic stall, gusts and turbulence, a battery,
and a motor-driven linkage with hinge springs.

![Simulated bird3 ornithopter flying curved paths in Gazebo](docs/images/bird3_curved_flight.webp)

*Simulation of the bird3 ornithopter flying curved paths in Gazebo, shown at about 60 % of real-time speed. This is not a
flight of real hardware.*

![Flight lab panel, bird3 in level flight](results/qt_panel/flight_lab.png)

> **Simulation only.** Aerodynamic, motor and battery values are estimates. Nothing here has been checked against
> a real flight or a wind tunnel.

**The bird3 airframe** (FreeCAD models, build guide, flight-controller PCB and firmware) is in its own repository:
**[bird3-ornithopter-design](https://github.com/CK20000/bird3-ornithopter-design)**. This repository holds the
simulator and the airframe files that describe bird3 to it.

## What is new in v3

- **Bring your own ornithopter:** the importer classifies every moving part (wing, tail, fin, canard, control,
  mechanism), shows it on a review page, takes your corrections and writes `airframe.json` plus a Gazebo model.
- **Unsteady aerodynamics:** vortex-ring wake with an implicit lifting-line solve (wing–wing and wing–tail
  interference, ground effect), Wagner lift lag, dynamic stall, pitch-rate terms, wind, gusts and turbulence.
- **Drive:** motor, gearbox and plane crank-rocker with hinge torsion springs, servo models with torque limits,
  and a battery model.
- **One generic Gazebo system** flies any `airframe.json`, replacing v2's four bird-specific plugins.
- **Flight lab panel** ported from v2 to the v3 topics: works with every model, including imported ones.
- **Launch fixed:** the start transient that threw the bird up on release is gone (launch peak 3.08 m → 2.38 m).

## Same-speed comparison

Stand-alone simulator, full physics, 9.5 m/s target, last 10 s of 30 s level flight. Drive power is simulated
electrical power to the flapping motor, not including avionics. Full table: [results/v3_comparison/summary.md](results/v3_comparison/summary.md).

| Configuration | Mass (g) | Flap (Hz) | Drive (W) | Motor current RMS (A) | Peak pushrod load (N) | Glide sink (m/s) |
|---|---:|---:|---:|---:|---:|---:|
| bird2, retrimmed | 408 | 6.74 | 18.77 | 4.25 | 88 | 1.56 |
| v3 mechanism in bird2 (equal mass) | 408 | 6.74 | 18.15 | 3.88 | 45 | 1.23 |
| **bird3** | **421** | **5.90** | **14.93** | **3.60** | **45** | **0.97** |
| bird3b (alternative gearbox) | 412 | 5.89 | 14.55 | 3.05 | 41 | 0.97 |

bird3 uses **20.5 % less simulated drive power** than bird2 at the same speed.

![Level flight comparison](results/v3_comparison/comparison.png)

## Quick start (no ROS)

CMake ≥ 3.13 and a C++17 compiler (on Windows: MSYS2 UCRT64 g++ or MSVC).

```bash
cmake -S core -B build/core -DCMAKE_BUILD_TYPE=Release
cmake --build build/core -j 4
build/core/ornithopter_tests                     # 93 tests
build/core/ornithopter_cli info --airframe airframes/bird3/airframe.json
build/core/ornithopter_cli fly  --airframe airframes/bird3/airframe.json --duration 30 --out-dir build/run/flight
python tools/plot_results.py --results build/run # build/run/flight/flight_history.png
```

The Python tools need Python 3.9+ with `numpy`, `scipy` and `matplotlib`.

## Quick start (ROS 2 Jazzy + Gazebo Harmonic)

Ubuntu 24.04 (native or WSL 2), with this repository in `~/ws/src/ornithopter_sim`:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-sim-vendor ros-jazzy-gz-plugin-vendor qtbase5-dev libqcustomplot-dev
cd ~/ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ornithopter_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch ornithopter_sim ornithopter.launch.py model:=bird3 panel:=true
```

![bird3 flying in Gazebo Harmonic](docs/images/gazebo_flight.png)

Click **Launch** in the panel. Keys (with the panel focused): **W/S** climb/descend or pitch, **A/D** bank,
**Q/E** yaw, **↑/↓** manual flapping frequency, **H** help.

```bash
ros2 launch ornithopter_sim ornithopter.launch.py model:=bird3b                # alternative gearbox
ros2 launch ornithopter_sim ornithopter.launch.py model:=bird2 world:=simple   # the v2 bird
ros2 launch ornithopter_sim ornithopter.launch.py gui:=false panel:=true       # panel only, no 3D view
```

Without the panel, use the command tool: `ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 start`.
Launch options and topics: [docs/ros2_gazebo.md](docs/ros2_gazebo.md) · panel: [ros2/gui/README.md](ros2/gui/README.md).

## Your own ornithopter

```bash
python -m tools.ornithopter_import path/to/model.sdf --out build/import/mybird     # analyse + review page
#   open build/import/mybird/review.html, correct, download mapping.json
python -m tools.ornithopter_import path/to/model.sdf --out build/import/mybird --mapping mapping.json
python tools/tune_airframe.py build/import/mybird/gazebo/mybird/airframe.json --speed 8
build/core/ornithopter_cli fly --airframe build/import/mybird/gazebo/mybird/airframe.json
ros2 launch ornithopter_sim ornithopter.launch.py model:=mybird model_path:=$PWD/build/import/mybird/gazebo
```

What your model needs and how to correct the mapping: **[import guide](docs/bring_your_own_ornithopter.md)**.

## CFD setup (v3.2)

An OpenFOAM v2412 case set for checking the simulator's wake and dynamic-stall model against CFD. It models three
bird3 wing sections as the real wing is built: a round leading-edge spar and a single flexible fabric sail with an
open underside, with the sail shape coupled to the air loads. The meshes pass `checkMesh`; **the campaign is still
running**, so there are no final CFD results in this release.

![Single-surface section meshes](cfd/single-surface/sections.png)

v3.2 adds speed improvements (fewer MPI ranks, a capped higher Courant target, lighter pressure iterations, local mesh fixes),
a warm start from the coarse result, pause-and-continue, a live browser monitor and an optional Windows GPU watcher
that pauses the CFD while a game runs. **[Illustrated OpenFOAM guide (PDF)](cfd/single-surface/Bird3-OpenFOAM-Guide.pdf)**: what
OpenFOAM is, the equations, the mesh, the moving sail and how this setup works.

Setup, assumptions and run instructions: **[cfd/single-surface/README.md](cfd/single-surface/README.md)**.

## Documentation

| document | content |
|---|---|
| [docs/user_guide.md](docs/user_guide.md) | building, the command-line simulator, the tools, the airframes |
| [docs/bring_your_own_ornithopter.md](docs/bring_your_own_ornithopter.md) | importing and flying your own model |
| [docs/airframe_format.md](docs/airframe_format.md) | every key of `airframe.json` |
| [docs/physics_model.md](docs/physics_model.md) | the physics: wake, dynamic stall, unsteady terms, drive |
| [docs/ros2_gazebo.md](docs/ros2_gazebo.md) | ROS 2 / Gazebo build, launch, topics |
| [ros2/gui/README.md](ros2/gui/README.md) | the flight lab panel |
| [docs/wing_design.md](docs/wing_design.md) | wing sections, twist, jointed wings |
| [cfd/single-surface/README.md](cfd/single-surface/README.md) | OpenFOAM single-surface flexible-sail setup (campaign not finished) |
| [cfd/single-surface/Bird3-OpenFOAM-Guide.pdf](cfd/single-surface/Bird3-OpenFOAM-Guide.pdf) | illustrated guide to OpenFOAM and this CFD setup |
| [RELEASE_NOTES.md](RELEASE_NOTES.md) | what changed from v2 |

## Layout

| folder | content |
|---|---|
| `core/` | physics library `ornithopter_core` (C++17, no ROS), `ornithopter_cli`, unit tests |
| `airframes/` | bird2 (v2's bird), bird3, bird3b |
| `ros2/` | Gazebo Harmonic system, chase camera, flight lab panel, launch, worlds, models, command tool |
| `tools/` | importer, trim and tuning, studies (mechanism, wing, linkage loads, v2 vs v3), Gazebo model writer |
| `results/` | study results (tables, plots) referenced by the docs |
| `cfd/` | OpenFOAM setup for the single-surface flexible-sail sections (Apache-2.0, OpenFOAM extension GPL-3.0) |
| `legacy_v2/` | v2's ROS 1 / Gazebo Classic sources, for reference |

## Verified

- 93/93 core tests (27,732 checks), 16/16 CTest suites, 6/6 importer tests; 40 stand-alone flight cases.
- Built and run in ROS 2 Jazzy with Gazebo Harmonic 8.15 under WSL: bird2, bird3, bird3b and an imported model,
  both worlds, restart, height hold, steering, manual frequency, telemetry and the flight lab panel.
- Not verified: any physical flight. The wake can produce induced-velocity spikes when wings flap fast at low
  speed; bird3 uses a 3 m/s cap, other airframes may need the same setting.

## How it was made

The project, its model and v1 were created and written by the author. Later versions (v2 and v3) were developed from that original work under the author's direction, with most of the code written by AI coding agents.

## License

Apache-2.0 (`LICENSE`, `NOTICE`). In `cfd/single-surface/` the OpenFOAM motion extension and its build script are
GPL-3.0-or-later; the rest of that folder is Apache-2.0 (see its `NOTICE`). Earlier versions: tags `v1`, `v2` and `v3` of this repository.
