# bird2 v2 — user guide

A simulated ornithopter ("bird2") with a Qt control panel.  Version 2 keeps the model, the topic
names and the four plugin names of the original package, and replaces what is behind them:

| Part | Original | Version 2 |
|---|---|---|
| Lift | table for whole-number frequencies + a 1 Hz sine, applied at the body | blade-element aerodynamics on both wings and both tail halves, forces applied on those links |
| Wings | `SetPosition` every step | motor torque through a crank-rocker mechanism, wings have their CAD mass |
| Tail | body torque on the wrong axis, velocity "teleport" | real control surface with its own aerodynamics; pitch, roll and height controllers |
| Code | physics inside the Gazebo plugins | plain C++ library `core/` with unit tests; plugins are thin wrappers |
| Platforms | ROS 1 Noetic + Gazebo Classic | the same, plus ROS 2 + Gazebo Harmonic wrappers, plus a stand-alone build (Windows/Linux) |

![model](image.png)

## Layout

| Folder | Content |
|---|---|
| `core/` | physics library `ornithopter_core` (C++17, no ROS, no Gazebo), unit tests, `ornithopter_cli` |
| `include/`, `src/` | ROS 1 / Gazebo Classic 11 model plugins, the ROS 1 transport of the control panel, its layout `src/test1.ui` |
| `gui/` | the control panel itself (Qt, no ROS): window, painted instruments, stand-alone program |
| `ros2/` | Gazebo Harmonic systems (four for the bird, one for the chase camera), ROS 2 control panel, launch file, bridge configuration, worlds, models |
| `models/bird2/` | the model (meshes are shared by both Gazebo versions) |
| `launch/`, `worlds/` | ROS 1 launch file and world |
| `tools/` | planform extraction from the meshes, model generator, flight field generator, consistency checker, stub compile check, `wsl_setup.sh` (ROS 2 + Gazebo under WSL 2) |
| `docs/` | physics model, model changes, ROS 2 port notes, provenance data |
| `dashboard/` | progress dashboard used while this version was written |

One `CMakeLists.txt` and one `package.xml` serve all three builds; the ROS version is taken from
`ROS_VERSION` (set by the ROS setup script) or from `-DBIRD2_ROS_VERSION=0|1|2`.

## 1. Stand-alone build (no ROS, no Gazebo) - Windows or Linux

Needs CMake 3.13+ and a C++17 compiler (tested with MinGW-w64 g++; see `REPORT.md` for versions).

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBIRD2_ROS_VERSION=0     # Windows/MinGW: add -G "MinGW Makefiles"
cmake --build build -j 1
ctest --test-dir build --output-on-failure
```

The command-line tool runs the same code the Gazebo plugins run, on a small built-in multibody
simulator:

```bash
build/core/ornithopter_cli params                      # every parameter with its default, model summary
build/core/ornithopter_cli trim --from 9 --to 14 --step 0.5        # level flight over speed: attitude, frequency,
                                                       # elevator, power, sideslip derivatives (the power curve)
build/core/ornithopter_cli stability --at-trim         # neutral point, static margin, sideslip derivatives in the
                                                       # glide and while flapping
build/core/ornithopter_cli table --out table.csv       # cycle-averaged lift 1-8 Hz at the cruise condition vs the old table
build/core/ornithopter_cli equilibrium --out eq.csv    # the same at the self-propelled speed
build/core/ornithopter_cli drive --out sweep.csv --trace-frequency 8 --trace-out trace.csv
                                                       # frequency sweep with motor and crank: lift, thrust, motor torque
build/core/ornithopter_cli fly --duration 30 --out-dir results     # free flight with all controllers
build/core/ornithopter_cli fly --motor-off-time 15 fin_area=0.006  # ... motor off after 15 s: the glide, here with a fin
build/core/ornithopter_cli calibrate                   # fit of attitude, wing twist and body drag to the old table
build/core/ornithopter_cli maneuver                    # turns with the tail, with a steerable head, with both
build/core/ornithopter_cli fly membrane_enabled=true   # the same flight with the compliant membrane wing
```

`bash tools/run_core_checks.sh` does all of this in one go (build, tests, studies) and collects
the results in `results/check/` - for a Linux machine or a cloud workspace.

Any parameter can be overridden on the command line as `name=value`; the tail controllers take a
prefix (`pitch.kp=1.0`, `roll.max_deflection=0.2`).  `--body-com-x <m>` moves the centre of mass
of the fuselage for one run (battery position).

## 2. ROS 1 Noetic + Gazebo Classic 11

```bash
sudo apt install ros-noetic-gazebo-ros qtbase5-dev libqcustomplot-dev
cd ~/catkin_ws/src && git clone <this repository> bird2
cd ~/catkin_ws && catkin_make && source devel/setup.bash

roslaunch bird2 simple.launch            # Gazebo, paused
rosrun bird2 flight_simulator_gui        # control panel
```

`bird2_panel_standalone` is the same control panel on the built-in flight simulator: it needs
Qt 5 and QCustomPlot but neither ROS nor Gazebo, and is also built by the stand-alone CMake build
when those two are installed.

QCustomPlot comes from the system package `libqcustomplot-dev`.  To build it from a source folder
instead, pass `-DQCUSTOMPLOT_DIR=/path/with/qcustomplot.h+.cpp` (or set the environment variable
`QCUSTOMPLOT_DIR`).  Without Qt 5 or QCustomPlot the package still builds; only the control panel
is skipped (CMake prints a warning).

## 3. ROS 2 + Gazebo Harmonic

```bash
sudo apt install ros-jazzy-ros-gz qtbase5-dev libqcustomplot-dev      # Jazzy ships Gazebo Harmonic
cd ~/ros2_ws/src && git clone <this repository> bird2
cd ~/ros2_ws && colcon build --packages-select bird2 && source install/setup.bash

ros2 launch bird2 bird2.launch.py              # Gazebo (paused) + topic bridge
ros2 launch bird2 bird2.launch.py gui:=true    # ... and the control panel
```

Launch arguments: `gui:=true` starts the control panel; `world:=simple.sdf` loads the plain world
of the original package instead of the flight field (`world:=flight_field.sdf`, the default);
`chase:=false` leaves the camera of the Gazebo window free instead of following the bird
(`chase:=direct` is a fallback: the camera follows the bird model itself, not the level rig).

On Windows the same works under WSL 2 (Ubuntu 24.04): `bash tools/wsl_setup.sh` installs the
packages, copies the repository into `~/bird2_ws`, builds it and prints the start commands.

The port has been built and flown with ROS 2 Jazzy and Gazebo Harmonic (gz-sim 8.15, Ubuntu 24.04
under WSL 2): the four systems of the bird, the control panel, the chase camera, the flight field
and the climb command of the pitch stick.  `docs/ros2_port_notes.md` lists what was checked,
every external API call the port relies on, and what to look at first if something fails.

## Flying

The control panel has four tabs: **Main** (throttle, stick pad, horizon, the moving bird,
gauges), **More** (all numbers, topic health), **View** (time plots) and **Lab** (lift, thrust
and motor torque against flapping frequency, wingbeat by wingbeat, with an automatic sweep).

1. Start the launch file and the control panel.
2. Press **Start**: the simulation runs, the bird is put at its start pose (2 m up, nose up
   5.6 deg) and a launch assist accelerates it to its cruise speed of 10.5 m/s with forces (1 s).
   The height controller then holds the start height by adjusting the flapping frequency (about
   8 Hz in level flight), and the tail holds the speed.
3. Moving the **frequency** slider (keys Up/Down) switches to manual frequency (0-10 Hz, fractions
   allowed).  Below about 7.5 Hz the bird descends; at 0 Hz the wings stop and it glides (see the
   note on the glide in `docs/physics_model.md`, section 9).
4. **Pitch** stick (keys W/S): back (W) climbs, forward (S) descends, as long as the height
   controller is on (it is after Start).  The stick raises or lowers the nose by 2.3 deg and the
   height controller flaps faster or slower for the commanded climb rate: up to 0.8 m/s up -
   about all the drive has at its 10 Hz ceiling - and 0.8 m/s down, levelling out 1 m above the
   ground (`height_descent_floor`).  Let go, the bird holds the height it has reached.
   With the frequency set by hand (step 3) the stick only trades speed against
   attitude: nose up and about 0.5 m/s slower, nose down and faster; in the control panel W or S
   then give the height back to the controller.
   **Roll** stick (keys D/A): +1 = right wing down (turn right, up to 26 deg of bank), -1 = left.
5. **Stop** pauses the simulation.

The same commands are available as topics, so a script can fly the bird without the panel.

### Flying it like a game: the chase camera (ROS 2 + Gazebo Harmonic)

The camera of the Gazebo window follows the bird from behind (2.6 m back, 0.8 m up, looking at the
bird), so it can be flown by sight:

1. `ros2 launch bird2 bird2.launch.py gui:=true`, put the control panel next to the Gazebo window.
2. Click on the control panel (it needs the keyboard) and press **Start**.
3. Fly with **W / S** (climb / descend) and **A / D** (turn left / right) while watching the
   Gazebo window.  Let go of W / S and the bird holds the height it has.  **Up / Down** set the
   flapping frequency by hand instead (height controller off until W or S is pressed again).

The flight field (`ros2/worlds/flight_field.sdf`) gives the eye something to fly against: 50 m
squares, lines every 100 m, range rings around the start, a gate 150 m straight ahead of the
launch, a ring of pylons at 150 m and four coloured towers at 400 m (red ahead, yellow behind,
blue to the left, white to the right).  Pylons and towers have no collision shape.

How it works: the camera does not follow the bird itself - the fuselage pitches about 2 degrees
with every wingbeat, which would shake the picture - but a camera rig, an empty model that the
system `bird2_chase_camera_system` keeps at the bird, level and turned to its heading.  Distance,
height and the time the camera takes to swing behind the bird in a turn are parameters of that
system in the world file (`<distance>`, `<height>`, `<look_up>`, `<turn_time>`, `<gain>`).

To look around freely: start with `chase:=false`, or switch while it runs with

```bash
gz topic -t /bird2/chase_camera -m gz.msgs.Boolean -p 'data: false'    # true = follow again
```

While the camera follows, the mouse cannot move it and Esc does not release it.

## Topics

All topics are under `/bird2/`.  ROS 1 types are `std_msgs` / `geometry_msgs`; with ROS 2 the same
names and types go through `ros_gz_bridge` (`ros2/config/bridge.yaml`).

| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `frequency` | Float32 | in | manual flapping frequency [Hz]; ends a height hold |
| `height_setpoint` | Float32 | in | hold this height [m] with the height controller |
| `position` | Float32 | in | pitch stick -1..+1 (+1 = back, nose up); while the height is held it also commands climb (+) and descent (-) |
| `pitch_setpoint` | Float32 | in | nose-up angle to hold [rad] (replaces the stick until the next stick message) |
| `direction` | Float32 | in | roll stick -1..+1 (+1 = right wing down) |
| `roll_setpoint` | Float32 | in | bank angle to hold [rad] |
| `head` | Float32 | in | head command -1..+1 (+1 = to the right); only with a steerable head (`head_max_deflection` > 0) |
| `states` | Bool | in | true = start (start pose + launch assist), false = stop |
| `height` | Float32 | out | body height [m] |
| `airspeed` | Float32 | out | [m/s] |
| `velocity`, `acceleration` | Vector3 | out | body, world axes |
| `attitude` | Vector3 | out | x = roll (right wing down +), y = pitch (nose up +), z = heading (left +) [rad] |
| `t4` | Vector3 | out | aerodynamic moment about the centre of mass, body axes [N m] |
| `lift`, `thrust` | Float32 | out | cycle-averaged over the last wingbeat [N] |
| `wing_angle` | Float32 | out | mean flap angle, tip up + [rad] |
| `motor_torque` | Float32 | out | motor shaft torque now [N m] |
| `motor_torque_mean`, `flap_frequency` | Float32 | out | of the wingbeat just completed |
| `elevator`, `tail_differential` | Float32 | out | tail commands of the pitch / roll controller [rad] |
| `wingbeat` | Float64MultiArray | plugin to plugin | motor data of each wingbeat (flapping controller to aerodynamics) |

## Parameters

Every number of the model is a named parameter with a default in the library.  `ornithopter_cli
params` prints all of them.  In Gazebo they are child elements of the `<plugin>` elements in
`model.sdf`, for example:

```xml
<plugin name="flapping_controller_plugin" filename="libflapping_controller.so">
  <gear_ratio>20</gear_ratio>
  <height_kp>1.5</height_kp>
</plugin>
```

`tools/generate_models.py` writes both `model.sdf` files from the library defaults, and
`tools/check_consistency.py` reports any difference between the library, the two model files,
the bridge configuration and the topic names used in the sources.

Four options go beyond the quasi-steady rigid-plate wing and the airframe of the 3-D model:

| Option | Parameter | What it needs on the real robot |
|---|---|---|
| Membrane wing: camber and twist follow the air load | `membrane_enabled` (+ `membrane_stiffness`, `membrane_slack`, `membrane_pretension`, `membrane_twist_compliance`, ...) | nothing new: it describes the film-on-spar wing of the 3-D model; the numbers are the choice of skin material, cut and spar stiffness |
| Unsteady lift: the lift lags behind the angle of attack | `unsteady_lift_enabled` (+ `unsteady_lag_amplitude`, `unsteady_lag_rate`) | nothing: pure aerodynamics |
| Steerable head: the front of the fuselage plate as a rudder | `head_max_deflection` (+ `head_hinge_x`, `head_roll_mix`) | a cut in the fuselage plate at the hinge line, a hinge and a micro servo |
| Vertical fin on the rear fuselage: weathercock stability, needed for gliding | `fin_area` (+ `fin_height`, `fin_position`) | a flat plate of 40 to 80 cm^2 glued onto the fuselage plate |

## CSV logs

| File (default name) | Written by | One row per | Content |
|---|---|---|---|
| `bird2_wingbeats.csv` | aerodynamics plugin, `<wingbeat_csv>` | wingbeat | flap frequency, cycle-averaged lift and thrust, motor torque mean / rms / peak, power, airspeed |
| `bird2_torque_trace.csv` | flapping plugin, `<torque_trace_csv>` | n-th step (`<torque_trace_decimation>`) | motor torque, crank torque and speed, voltage, current, wing angles inside each wingbeat |
| (off by default) | flapping plugin, `<drive_wingbeat_csv>` | wingbeat | motor data only |

Relative paths end up in the working directory of the simulator (`~/.ros` with `roslaunch`).  An
empty element switches a log off.  `ornithopter_cli drive` and `ornithopter_cli fly` write the same
files without Gazebo.

## Conventions

- Body frame = link `dummy`: x forward, y left, z up.  The plane of symmetry is y = 0.023 m.
- Flap angle and tail deflection are "up positive" (wing tip up, trailing edge up) on both sides;
  the library converts to the joint coordinates of the model (`up_sign` of each hinge).
- Pitch is positive nose up, roll is positive right wing down, heading is positive to the left.
- The simulation step must stay at 1 ms or smaller (set in the world files).

## More

- `docs/physics_model.md` - the equations and the assumptions behind them
- `docs/state_of_the_art.md` - how this compares with current flapping-wing simulation; membrane wing and head
- `docs/model_changes.md` - what changed in `model.sdf` and why (masses, centre of mass, joint limits)
- `docs/ros2_port_notes.md` - the ROS 2 / Gazebo Harmonic port and its test status
- `docs/control_panel.md` - the redesigned control panel: what it shows, how it is built, its test status
- `REPORT.md` - what changed against the original, test results, comparison with the old lift table

## License

Apache License 2.0, see `LICENSE`.
