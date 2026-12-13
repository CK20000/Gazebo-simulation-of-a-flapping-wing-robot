# The control panel ("bird2 flight lab")

**Status: built and flown.**  The panel was built with Qt 5.15 and QCustomPlot 2.1 in the ROS 2
Jazzy build (Ubuntu 24.04 under WSL 2) and used to fly the bird in Gazebo Harmonic.  The ROS 1
transport has not been compiled since the rework; `tools/check_consistency.py` checks by reading
what both transports share (every name the window uses exists in the layout with a class that
has the members called; every slot and signal the transports name exists; both transports use
the same topics with the right types).

## What stayed from the original panel

- the dark palette (#2E2E2E, #4A4A4A, white text) and the animated start / stop buttons
  (white to green, white to red);
- the tabs **Main**, **More** and **View**;
- the three controls Left-Right, Up-Down and Throttle, and the keys W S A D and Up / Down;
- the readouts height, velocity, acceleration, frequency, and the moments table;
- the Graph box with tick boxes, **Print** and **clear**.

## What is new

| Where | What | Why |
|---|---|---|
| header | LIVE / NO DATA lamp, flight mode (IDLE, MANUAL x Hz, HEIGHT HOLD x m), flight clock, **REC** | one look tells whether the simulation talks to the panel and who flies; REC writes every signal to a CSV file at 20 rows per second |
| Main | stick pad instead of two sliders; throttle in hertz (0.01 Hz steps); head slider; **Hold height** | the stick is one control for pitch and roll and springs back like the old sliders; fractions of a hertz and the height controller were not reachable before |
| Main | artificial horizon; the bird seen from behind, wings moving with a fading trail, tail halves, lift arrow against the weight; four gauges | attitude, wingbeat and "does the lift carry the bird" at a glance |
| More | every number in one table; a table of all telemetry topics with message count, rate and age | finding out what is wrong when something is wrong |
| View | three stacked plots (flight path, angles, forces and drive) with 13 selectable series, time window, pause, clear, Print (PNG or PDF), Save CSV | series of different units no longer share one axis |
| Lab | one dot per wingbeat: cycle-averaged lift, thrust and mean motor torque against flapping frequency, with the lift table of the original plugin and the weight as reference lines | the question of Step 3 and Step 7, answered live |
| Lab | **Run sweep**: steps the frequency from A to B, waits, averages the second half of each step, fills a table, saves CSV | a repeatable experiment instead of moving a slider by hand |

## How it is built

```
gui/panel_window.h/.cpp       the window: no ROS inside; commands are Qt signals, telemetry are Qt slots
gui/panel_instruments.h/.cpp  the painted widgets: stick pad, horizon, bird view, gauge, colour button
gui/panel_style.h             colours and stylesheet
src/test1.ui                  the layout (open it in Qt Designer); compiled by uic at build time
src/flight_controller_gui.cpp             ROS 1 transport   -> flight_simulator_gui
ros2/src/flight_controller_gui_ros2.cpp   ROS 2 transport   -> flight_simulator_gui
gui/standalone_main.cpp                   built-in simulator -> bird2_panel_standalone
```

The same window is used three ways.  `bird2_panel_standalone` needs neither ROS nor Gazebo: it
flies the bird on the flight simulator of the physics library (the same aerodynamics, drive and
controllers), in real time, and accepts model parameters on the command line, for example
`bird2_panel_standalone membrane_enabled=true head_max_deflection=0.35`.

`include/ui.h` (the hand-kept output of uic) is gone: CMake runs uic on `src/test1.ui` itself
(AUTOUIC), so the layout file and the code cannot drift apart again.  In the original repository
`src/test1.ui` was an older design than the `ui.h` the program used.

## Topics

Commands: `/bird2/frequency`, `/bird2/height_setpoint`, `/bird2/position` (pitch stick),
`/bird2/direction` (roll stick), `/bird2/head`, `/bird2/states`.

Telemetry: `/bird2/height`, `airspeed`, `velocity`, `acceleration`, `t4`, `attitude`, `lift`,
`thrust`, `wing_angle`, `motor_torque`, `motor_torque_mean`, `flap_frequency`, `elevator`,
`tail_differential`.

## Keys

W / S climb / descend (nose up / down), A / D left / right, Up / Down throttle by 0.5 Hz by hand,
H help.

## What the controls do to the bird

- **Throttle**: 0 to 10 Hz (the `max_frequency` of the drive).  Level flight needs about 8 Hz;
  with **Hold height** on, the height controller sets the frequency and the throttle only shows it.
- **Stick up / down**: moves the pitch setpoint by up to 2.3 degrees.  The tail also holds the
  airspeed, so by itself the stick only makes the bird about 0.5 m/s slower with the nose up
  (back) or faster (forward): climbing takes power.  So while the height controller is on, the
  flapping controller listens to the same stick: back commands a climb rate (up to 0.8 m/s, about
  what the drive gives at its 10 Hz ceiling), forward a descent (0.8 m/s, levelling out 1 m above
  the ground), and the height to hold follows the bird; let go, it holds the height reached.  The header shows CLIMB / DESCEND and
  then HEIGHT HOLD with the new height.  With the throttle set by hand the stick moves the nose
  only; the panel then gives the height back to the controller as soon as the stick is used.
- **Stick left / right**: bank angle, up to 20 degrees commanded (the bird settles near 26).
- **Head**: only with a steerable head in the model (`head_max_deflection` > 0).
- The Lab sweep now runs to 10 Hz; the dashed curve is the lift table of the original plugin,
  which ends at 8 Hz.

## Known limits

- The head slider shows what was commanded; the model publishes no head angle, and a fixed head
  (the default) ignores the command.
- The Lab tab pairs each wingbeat frequency with the lift, thrust and torque values that arrive
  within 40 ms of it.  At a very low simulation speed (real-time factor far below 1) a value can
  belong to the neighbouring wingbeat.
- Plots hold the last five minutes.
