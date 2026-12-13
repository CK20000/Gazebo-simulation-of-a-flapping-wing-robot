# ROS 2 Jazzy + Gazebo Harmonic

v3 ships one ROS 2 package, `ornithopter_sim`, with one generic Gazebo system that flies any `airframe.json`, a chase
camera system, the models (bird2, bird3, bird3b), two worlds, a launch file and a command tool.  ROS 1 / Gazebo Classic
is not part of v3 (use v2 for it).

> **Status:** built and run in ROS 2 Jazzy with Gazebo Harmonic 8.15 under WSL (Ubuntu 24.04): bird2, bird3, bird3b
> and an imported model, both worlds, restart, height hold, steering, telemetry and the Qt flight lab panel.

## Build

On Ubuntu 24.04 with ROS 2 Jazzy (which brings Gazebo Harmonic through the `gz_*_vendor` packages):

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-sim-vendor ros-jazzy-gz-plugin-vendor
mkdir -p ~/ws/src && cd ~/ws/src
git clone <this repository> ornithopter_sim          # the repository root is the package
cd ~/ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select ornithopter_sim
source install/setup.bash
```

The build compiles the physics library (`core/`), `ornithopter_cli`, `libornithopter_system.so` and
`libornithopter_chase_camera_system.so`, and installs the models, worlds and airframes.  The environment hook adds
them to `GZ_SIM_SYSTEM_PLUGIN_PATH`, `GZ_SIM_RESOURCE_PATH` and `ORNITHOPTER_AIRFRAME_PATH`.

## Fly

```bash
ros2 launch ornithopter_sim ornithopter.launch.py                       # bird3 in the flight field
ros2 launch ornithopter_sim ornithopter.launch.py model:=bird2 world:=simple
ros2 launch ornithopter_sim ornithopter.launch.py model:=mybird model_path:=/path/to/import/out/gazebo
```

| argument | default | content |
|---|---|---|
| `model` | `bird3` | model folder name (model.sdf + airframe.json) |
| `model_path` | | extra folder with model folders (the importer's `<out>/gazebo`) |
| `world` | `flight_field` | `flight_field`, `simple`, or a path to a world template with `{{MODEL}}` |
| `height` | 1.0 | spawn height [m] |
| `step` | 0.001 | physics step [s]; 0.0005 for wings with passive (sprung) joints (`ornithopter_cli info` says) |
| `chase` | true | the camera follows the bird |
| `bridge` | true | ROS 2 topics through `ros_gz_bridge` |
| `gui` | true | false: server only |

Then, in a second terminal:

```bash
ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 start          # launch, height hold on
ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 height 5       # hold 5 m
ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 sticks 0.3 0 0 # roll right (roll, pitch, yaw: -1..1)
ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 frequency 7.5  # manual flapping frequency [Hz]
ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 hold off
ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 watch          # telemetry
```

## Topics

Under `/<model>/` (gz-transport; bridged to ROS 2 with the same names):

| topic | type (ROS 2 / gz) | direction |
|---|---|---|
| `start` | `std_msgs/Bool` / `gz.msgs.Boolean` | command: launch |
| `frequency` | `std_msgs/Float32` / `gz.msgs.Float` | command: manual flapping frequency [Hz] |
| `height_hold`, `height_setpoint` | Bool, Float32 | command |
| `sticks` | `geometry_msgs/Vector3` / `gz.msgs.Vector3d` | command: roll, pitch, yaw sticks (-1..1) |
| `telemetry/height`, `airspeed`, `flap_frequency`, `electrical_power`, `current`, `state_of_charge`, `wing_angle`, `lift`, `thrust` | Float32 | telemetry |
| `telemetry/attitude`, `telemetry/velocity` | Vector3 | telemetry (roll, pitch, yaw; world velocity) |

Without ROS: `gz topic -t /bird3/start -m gz.msgs.Boolean -p 'data: true'`.

## How the Gazebo side works

* `model.sdf` holds the links, inertials, joints, visuals and collisions, and the plugin
  `<plugin filename="ornithopter_system" name="ornithopter_gz::OrnithopterSystem"><airframe>bird3/airframe.json</airframe></plugin>`.
* Each step the system reads the link poses and velocities from Gazebo, runs the same aerodynamics, drive and control
  logic as the stand-alone simulator, and applies link wrenches and joint torques back (`ros2/src/ornithopter_system.cpp`,
  adapters in `ros2/include/ornithopter_sim/gz_adapters.hh`).  Gazebo integrates the multibody dynamics.
* The model folders are generated: `python tools/make_gazebo_models.py` (bird2, bird3, bird3b, with previews in
  `results/gazebo_models/`) or the importer for your own model.  Each is checked after writing: the SDF parses, every
  mesh exists, joints name existing links, the airframe loads in `ornithopter_cli`.

## What to check first

1. `colcon build` succeeds (first compile against the real gz-sim 8 headers).
2. `ros2 launch ornithopter_sim ornithopter.launch.py model:=bird2` - bird2 should fly like in v2.
3. bird3: launch, `start`, watch the telemetry: it should settle near 9.5 m/s at ~5.4 Hz and ~12 W
   (`results/v3_comparison/summary.md`).  Gazebo's integrator differs from the stand-alone one; small differences in
   frequency and power are expected, large ones are a bug worth reporting.
4. The wake makes the system ~2-3x slower than the quasi-steady model; if Gazebo cannot keep real time, set
   `"wake": {"enabled": false}` in the model's `airframe.json` for interactive flying.
