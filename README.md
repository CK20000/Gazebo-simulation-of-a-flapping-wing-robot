# bird2 — flapping-wing robot simulation (v2)

A physics-based simulation of a 0.41 kg ornithopter: blade-element flapping aerodynamics, wings
driven by a DC motor through a crank-rocker, a real tail with pitch / roll / height control, and a
flight-lab control panel. Runs in **ROS 2 Jazzy + Gazebo Harmonic**, in **ROS 1 Noetic + Gazebo
Classic**, and **stand-alone** (no ROS, no Gazebo) on Windows or Linux.

![bird2 flying in Gazebo Harmonic, chase camera](docs/images/gazebo_flight.png)

> v1 (the original ROS 1 / Gazebo Classic version) is kept as the
> [v1 release](https://github.com/CK20000/Gazebo-simulation-of-a-flapping-wing-robot/releases/tag/v1).

---

## What v2 changes

| | v1 | v2 |
|---|---|---|
| Lift | lookup table on whole-number flap frequency + a fixed 1 Hz ripple, applied to the body | blade-element strips on both wings and both tail halves, from flap angle and rate, with added mass; forces on the wing links |
| Wings | moved by `SetPosition`, 2 mg each | driven by motor torque through a crank-rocker with compliant pushrods; CAD mass (19.6 g each) |
| Tail | body torque on the wrong axis, velocity "teleports" | real control surfaces with their own aerodynamics; pitch (with airspeed hold), roll and height controllers |
| Code | physics inside the Gazebo plugins | plain C++17 library `core/` with 115 unit tests; plugins are thin wrappers |
| Platforms | ROS 1 Noetic + Gazebo Classic | + ROS 2 Jazzy + Gazebo Harmonic, + stand-alone |
| Panel | sliders and one plot | flight deck, telemetry health, plots, and a **Lab** tab that sweeps flap frequency |

Optional research models (off by default): compliant **membrane wing** (camber and twist follow
the load), **unsteady lift** lag, a **steerable head**, and a **vertical fin**.

## The control panel

![Control panel](docs/images/control_panel.png)

Four tabs: **Main** (throttle, stick pad, artificial horizon, the bird seen from behind with its
wings moving, gauges), **More** (every number and the health of every topic), **View** (stacked
time plots, CSV/PNG/PDF export) and **Lab** (lift, thrust and motor torque per wingbeat against
flap frequency, with an automatic sweep). **REC** logs every signal to CSV.

| More: every number and topic health | View: live time plots |
|---|---|
| ![More tab](docs/images/control_panel_more.png) | ![View tab](docs/images/control_panel_view.png) |

**Lab** — lift, thrust and motor torque per wingbeat against flap frequency, with the lift table
of the original plugin for comparison:

![Lab tab](docs/images/control_panel_lab.png)

Keys: **W / S** climb / descend, **A / D** turn, **Up / Down** flap frequency by hand.

## Results

All numbers are model predictions; nothing here is validated against the real airframe yet.

**Level flight** — 10.5 m/s, 5.5° nose up, about **7.9 Hz** and **26 W**, height held within
0.1 m. The same flight in Gazebo Harmonic gave 7.93 Hz, 10.51 m/s, 25.7 W and 3.97 N of
cycle-averaged lift against 4.00 N of weight.

![Level flight: height, attitude, airspeed, flapping, tail](results/flights/level/flight_history.png)

**The old lift table could not be right.** It made lift depend on flap frequency alone, reaching
2.6× the weight at 8 Hz. On a wing moving forward, lift comes from speed and attitude, and
flapping mainly makes thrust.

![Old lift table against the new model](results/lift_table_comparison.png)

**Drive** — lift, thrust, motor torque and power against flap frequency (body held at cruise):

![Frequency sweep](results/frequency_sweep.png)

What the model says about the airframe:

- It needs about 8 Hz in level flight, so the default drive is a **3S** pack with a 10 Hz ceiling.
- The fuselage mass must sit **47 mm further forward** than in the v1 model, or the bird is
  unstable in pitch.
- With **no vertical fin** it spirals in when the motor stops; a **40 cm² fin** gives a steady
  glide (glide ratio 4.3).
- Level flight exists between **9.5 and 14 m/s**.

## Quick start

### ROS 2 Jazzy + Gazebo Harmonic (Ubuntu 24.04, also under WSL 2)

```bash
sudo apt install ros-jazzy-ros-gz qtbase5-dev libqcustomplot-dev
mkdir -p ~/bird2_ws/src && cd ~/bird2_ws/src
git clone https://github.com/CK20000/Gazebo-simulation-of-a-flapping-wing-robot.git bird2
cd ~/bird2_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select bird2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch bird2 bird2.launch.py gui:=true
```

Press **Start** in the panel. The bird launches, holds its height, and the Gazebo camera follows
it over a marked flight field.

### ROS 1 Noetic + Gazebo Classic

```bash
sudo apt install ros-noetic-gazebo-ros qtbase5-dev libqcustomplot-dev
cd ~/catkin_ws/src && git clone https://github.com/CK20000/Gazebo-simulation-of-a-flapping-wing-robot.git bird2
cd ~/catkin_ws && catkin_make && source devel/setup.bash
roslaunch bird2 simple.launch
rosrun bird2 flight_simulator_gui
```

### Stand-alone (no ROS, no Gazebo — Windows or Linux)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBIRD2_ROS_VERSION=0
cmake --build build
ctest --test-dir build --output-on-failure        # 115 unit tests
build/core/ornithopter_cli fly --duration 30 --out-dir out
build/core/ornithopter_cli drive --out sweep.csv
```

`bash tools/run_core_checks.sh` builds, tests and runs every study in one command.

## Repository layout

| Folder | Content |
|---|---|
| `core/` | physics library (C++17, no ROS/Gazebo), unit tests, `ornithopter_cli` |
| `gui/` | the control panel (Qt), also as a stand-alone program |
| `ros2/` | Gazebo Harmonic systems, ROS 2 panel transport, launch, bridge, worlds |
| `include/`, `src/` | Gazebo Classic plugins and the ROS 1 panel transport |
| `models/bird2/` | the bird2 model and meshes |
| `tools/` | mesh planform extraction, model generator, consistency checker, check script |
| `docs/` | user guide, physics model, model changes, ROS 2 port notes, panel |
| `results/` | CSV data and plots of every study quoted here |

Full instructions (topics, parameters, CSV logs, conventions): [`docs/user_guide.md`](docs/user_guide.md).
Equations and assumptions: [`docs/physics_model.md`](docs/physics_model.md).

## Limits

- Aero, motor and battery values are estimates; nothing is validated against a real flight or a
  wind tunnel.
- Quasi-steady aerodynamics: no dynamic stall, no wake model.
- The ROS 1 / Gazebo Classic build has not been run since the rework.

## How v2 was made

The v2 rework (physics library, ROS 2 port, control panel) was implemented with an AI coding
agent under the author's direction, from the author's original v1 code, model and bug analysis,
and tested by the author in Gazebo Harmonic.

## License

Apache License 2.0 — see [`LICENSE`](LICENSE).
