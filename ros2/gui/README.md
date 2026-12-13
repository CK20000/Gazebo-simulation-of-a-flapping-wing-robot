# Ornithopter flight lab — ROS 2 Jazzy / Gazebo Harmonic

This is the v2 Qt Widgets and QCustomPlot flight deck ported to the v3 simulator. The legacy directory is not needed
at build or run time. The panel loads the active `airframe.json` through the same C++ loader as the simulator. Mass,
launch speed and height, trim, frequency ceiling, battery and yaw capabilities are model-specific.

## Run

In Ubuntu/WSL, after a colcon build:

```bash
source /opt/ros/jazzy/setup.bash
source ~/orni_ws/install/setup.bash
ros2 launch ornithopter_sim ornithopter.launch.py model:=bird3 panel:=true
```

The defaults are bird3 and the flight field. `panel:=auto` follows the Gazebo GUI when the bridge and panel are
available. `panel:=false` leaves the panel out. `gui:=false panel:=true` runs the server and only the Qt window;
`gui:=false` alone stays headless. The panel requires `bridge:=true` and a desktop display (WSLg for interactive WSL).
To attach a panel to an existing bridged world, use `ros2 run ornithopter_sim ornithopter_panel --ros-args -p model:=bird3`.
`world_name` defaults to `default`, the world name inside both bundled templates, not the template filename.

```bash
ros2 launch ornithopter_sim ornithopter.launch.py model:=bird2 world:=simple
ros2 launch ornithopter_sim ornithopter.launch.py model:=bird3b
ros2 launch ornithopter_sim ornithopter.launch.py model:=mybird model_path:=/path/to/import/gazebo
```

Use the directory **containing** `mybird/`, not the directory of the mesh files. Use a valid ROS name for the imported
model. The model name, its SDF plugin namespace and folder must agree, as written by the importer. To attach to an
imported model separately, pass `-p model_path:=/path/to/import/gazebo` as well as `-p model:=mybird`.

## Controls

- **Launch** sends one reset/launch event. **Pause / Resume** controls the entire world via its service without
  relaunching. **Motor off** requests zero frequency; it is not a world pause.
- **W/S**: climb/descend while holding height, pitch in manual. **A/D**: bank. Drag the two-axis pad or use the keys.
  **Q/E** or the yaw slider commands yaw; airframes without a yaw mix do not gain a rudder. Releasing keys, the
  pad, or the yaw slider returns the affected channels to neutral. Switching tabs or leaving the window centres all axes.
- **Set height** enables hold at a specified altitude. **Hold here** captures the current altitude. **Manual** takes
  over at the current frequency target. Moving the throttle or using **↑ / ↓** selects manual frequency directly.
- **More** shows raw telemetry and wall-clock topic rates/ages. Mixer angles are controller demands, not encoders.
  The animated bird is a schematic. Cycle force, torque and power readouts use the last completed wingbeat; the
  time histories use instantaneous crank rate, electrical power and motor current. Charge is blank without a pack model.
- **View** plots selected channels over up to five minutes. Its Pause freezes only the plots. Save the history as CSV
  or export the three plots as PNG/PDF. **REC** writes a uniquely named CSV in the process working directory. Data,
  flight clock and sweep dwell use simulation time and stop advancing when the world pauses.
- **Lab** plots completed wingbeats. A frequency sweep changes the real simulated aircraft's throttle and leaves it
  in manual mode. Each table row averages cycles ending in the second half of that dwell. Blank means no cycle was
  available. Save CSV exports the sweep or, if no rows exist, the recorded wingbeats. The original v2 lift reference
  is off by default. Use **H** for help.

## Interface

Commands under `/<model>/`: `start` and `height_hold` (Bool), `height_setpoint` and `frequency` (Float32), `sticks`
(Vector3: roll, pitch, yaw; positive right bank, nose up, nose left). The world-control service is
`/world/<world_name>/control` (`ros_gz_interfaces/srv/ControlWorld`). Time comes from the one-way `/clock` bridge.

Telemetry under `/<model>/telemetry/`:

- Float32: `height`, `airspeed`, `flap_frequency`, `electrical_power`, `current`, `state_of_charge` (fraction),
  `wing_angle` (rad), `lift`, `thrust`, `motor_torque` (N m), `frequency_setpoint` (Hz), `height_setpoint` (m).
- Vector3: `attitude` (roll, pitch, heading in rad), `velocity` and `acceleration` (world axes), `moment`
  (aerodynamic, flight axes), `mixer` (pitch, roll, yaw demands in rad). Bool: `height_hold`.
- String: `wingbeat`, an atomic JSON object per completed drive cycle, with `time_s`, `frequency_hz`, `lift_N`,
  `thrust_N`, `motor_torque_Nm`, `electrical_power_W`. These are cycle means, not samples at the 50 Hz publish rate.

## Build and verification

The package's existing ROS branch enters the panel CMake subdirectory via the core build. Plain CMake builds of
`core` remain Qt/ROS-free. The GUI uses Ubuntu `qtbase5-dev`, `libqcustomplot-dev`, ROS `rclcpp`, `std_msgs`,
`geometry_msgs`, `rosgraph_msgs`, `ros_gz_interfaces` and the existing `ros_gz_bridge`. Missing Qt dependencies
leave a headless build; set `-DORNITHOPTER_BUILD_PANEL=OFF` to request one explicitly.

```bash
cd ~/orni_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ornithopter_sim --cmake-args -DCMAKE_BUILD_TYPE=Release -DORNITHOPTER_BUILD_PANEL=ON -DORNITHOPTER_PANEL_TESTS=ON
source install/setup.bash
python3 src/ornithopter_sim/tools/ros2_panel_check.py --model bird3 --world flight_field \
  --checker build/ornithopter_sim/core/flight_lab/ornithopter_panel_check --out build/sim_checks/qt_panel/retest
```

`ORNITHOPTER_PANEL_TESTS` is optional. The test starts the installed launch panel offscreen, drives the same UI and
transport in a QtTest client and independently observes the ROS command and clock topics. No test client is installed
as a runtime node. Use `--model-path` for an imported test model. The test needs a powered model with a working
trim and height controller; a deliberately unpowered glider cannot pass a motor or sweep exercise.
