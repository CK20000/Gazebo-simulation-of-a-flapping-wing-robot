# Release notes · v3.0.0

Snapshot of 13–14 December 2026. Simulation results only; nothing has been flown.

## What changes for users

- **Import your own model.** Read SDF or URDF geometry, inspect the inferred surfaces on the review page, correct the
  mapping, then generate a Gazebo model and an `airframe.json` for the stand-alone solver. See the
  [import walkthrough](docs/bring_your_own_ornithopter.md).
- **One generic Gazebo system.** The [ROS 2 Jazzy / Gazebo Harmonic system](docs/ros2_gazebo.md) replaces the four
  bird-specific v2 systems. ROS 1 Noetic and Gazebo Classic are no longer supported (use the `v2` tag). The C++17
  library and CLI do not need ROS.
- **Flight lab panel.** The v2 Qt panel is ported to the v3 topics and works with every model, including imported
  ones: Main, More, View (live plots, CSV/PNG/PDF export, recorder) and Lab (wingbeat plots, frequency sweep).
  See [ros2/gui/README.md](ros2/gui/README.md).
- **Physics.** The [physics](docs/physics_model.md) add a coupled unsteady wake, Wagner lag, ground effect, dynamic
  stall, pitch-rate terms, wind, gusts, turbulence, battery, torsion springs, plane-crank dynamics and servo limits.
  The induced-speed cap (3 m/s on bird3) suppresses wake spikes at low speed; evaluate it for each airframe.
- **Launch and restart fixed.** The plugin resets motion and joints for one physics step, clears stale drive,
  controller, wake, telemetry and pilot state, and restarts from fresh link data. In the matched test the launch
  peak fell from 3.082 m to 2.378 m.

## Airframes

- **bird2** is now `airframes/bird2/airframe.json`; with v2's physics it reproduces v2's flights to every printed digit.
- **bird3** (421 g, CG x = 57.51 mm) and **bird3b** (412 g, alternative gearbox) describe the new airframe designed
  in the [bird3 design repository](https://github.com/CK20000/bird3-ornithopter-design).

## Results (stand-alone simulator, 9.5 m/s target)

- bird3: 9.51 m/s, 5.90 Hz, **14.93 W**, 3.60 A RMS, 45 N peak pushrod load, limit climb 1.66 m/s, glide sink
  0.97 m/s. **20.5 % less drive power** than the retrimmed bird2 (18.77 W); the v3 mechanism alone in bird2's body
  gives 18.15 W. These figures exclude avionics.
- The normal model limit is 10.5 Hz flapping. The 16 Hz case in the comparison is a numerical stress test only.
- [Comparison](results/v3_comparison/summary.md) · [linkage loads](results/linkage/bird3_a3/report.md).

## Verification

- 93/93 tests, 27,732 checks, 16/16 CTest suites, 6/6 importer tests.
- Native Jazzy / Harmonic 8.15.0 in WSL: headless starts, restart, commands, both worlds, bird3, bird3b, bird2,
  an imported model, and the flight lab panel with all four tabs.
- The bird2 regression reproduces v2: 10.509 m/s, 7.931 Hz, 25.620 W.

## Known limits

- Aerodynamic, motor and battery values are estimates; no wind-tunnel or flight comparison.
- The wake model can still need a per-airframe induced-speed cap.
- The body drag area of bird3 (38 cm²) is a component estimate.
