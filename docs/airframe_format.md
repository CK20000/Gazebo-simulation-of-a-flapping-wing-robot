# airframe.json - the description of an ornithopter

Everything the simulator knows about an aircraft is in one JSON file: the rigid bodies and joints, the lifting
surfaces, the body aerodynamics, the flapping drive, the control surfaces with their servos, the flight controller,
the launch and the physics options.  The stand-alone simulator (`ornithopter_cli --airframe FILE`) and the Gazebo
system (`<airframe>` in `model.sdf`) read the same file.  Examples: `airframes/bird3/airframe.json` (v3, full
physics), `airframes/bird2/airframe.json` (v2's bird, v2 physics), the importer's output (`docs/bring_your_own_ornithopter.md`).

Rules of the reader (`core/src/airframe.cpp`):

* **SI units**: m, kg, s, rad, N.  Every angle may also be given in degrees with the suffix `_deg`
  (`"alpha_stall_deg": 14` instead of `"alpha_stall": 0.244`).
* **Unknown keys are errors** (they are almost always typos): the message lists the keys that are known at that place.
  Keys starting with `_` and the key `comment` are notes and are ignored (`"_source": "..."`).
* Missing keys take the defaults listed below (most are bird2's values).
* Any value can be overridden on the command line: `--set controller.roll.kd=0.2`, `--set surfaces.left_wing.strips=16`,
  `--set links.dummy.com=[0.06,0.023,0]` (array elements by index or by their `name`).
* `ornithopter_cli info --airframe FILE` prints what was understood and a list of things that look wrong.

## Top level

| key | type | content |
|---|---|---|
| `format` | text | `"ornithopter-airframe/1"` |
| `name`, `description` | text | name (topic namespace in Gazebo) and free text |
| `flight_frame` | object | `{"rpy": [r, p, y]}` - orientation of the flight frame (x forward, y left, z up) in the body link frame, if the model's body frame is not already that |
| `links` | array | rigid bodies and joints (first entry = body) |
| `surfaces` | array | lifting surfaces (wings, tails, fins, canards) |
| `body` | object | fuselage drag, keel (side force), optional fin, head |
| `drive` | object | motor, gearbox, mechanism, linkage, battery, speed control |
| `controls` | array | control surfaces (joint, mixer, servo) |
| `controller` | object | height, pitch, roll and yaw controllers |
| `launch` | object | start position, attitude and launch speed |
| `aero` | object | air, wind, gusts, turbulence, wake, dynamic stall, unsteady terms |
| `logs` | object | optional CSV logs (`wingbeat_csv`, `torque_trace_csv`, `torque_trace_decimation`, `drive_wingbeat_csv`) |

## links

```json
{"name": "link_4", "parent": "dummy", "mass": 0.018177, "com": [0.0632, 0.0202, -0.2091],
 "inertia": {"ixx": 4.53e-4, "iyy": 4.98e-4, "izz": 5.45e-5, "ixy": -5.96e-6, "ixz": 5.34e-5, "iyz": 4.46e-5},
 "joint": {"name": "joint_4", "type": "revolute", "xyz": [0, 0.045, 0.0375], "rpy": [1.5708, 0, 0],
           "axis": [-1, 0, 0], "lower": -0.45, "upper": 0.45, "effort": 8, "velocity": 80, "damping": 0.001}}
```

| key | default | content |
|---|---|---|
| `name` | required | unique link name (= the Gazebo link name) |
| `parent` | body | parent link (must come earlier in the array) |
| `mass` [kg], `com` [m] | 0, origin | mass and centre of mass in the link frame |
| `inertia` [kg m^2] | 0 | about the centre of mass, link axes: `{ixx, iyy, izz, ixy, ixz, iyz}` or `[ixx, iyy, izz, ixy, ixz, iyz]` |
| `joint.name` | `<link>_joint` | |
| `joint.type` | `revolute` | `revolute`, `continuous` or `fixed` |
| `joint.xyz`, `joint.rpy` | 0 | pose of the joint frame (= the link frame) in the parent frame |
| `joint.axis` | `[1, 0, 0]` | hinge axis in the joint frame |
| `joint.lower`, `upper` [rad] | unlimited | joint limits |
| `joint.effort` [N m], `velocity` [rad/s] | unlimited | limits (Gazebo) |
| `joint.damping` [N m s/rad] | 0 | viscous joint damping |
| `joint.spring_stiffness` [N m/rad], `spring_reference` [rad] | 0, 0 | passive spring on the joint (e.g. a passive hand-wing hinge) |

The link frame of a moving link is its joint frame, so the hinge passes through the link origin.

## surfaces

One entry per lifting surface, each attached to a link and cut into spanwise strips (blade elements).

| key | default | content |
|---|---|---|
| `name` | `surface_<k>` | |
| `link` | required | the link the surface moves with |
| `role` | `wing` | `wing`, `tail` (also `elevator`, `stabilizer`), `fin` (`rudder`), `canard`, `other` |
| `side`, `partner` | `center`, none | `left` / `right` / `center` and the mirror surface (shares a root vortex in the wake) |
| `strips` | 12 (wing), 8 | number of strips |
| `planform.root` [m] | origin | root point (leading-edge line reference) in the link frame |
| `planform.span_axis` | `[0, 0, 1]` | unit vector from root to tip, link frame |
| `planform.span_length` [m] | required | length along the span axis |
| `planform.chord_axis` | `[1, 0, 0]` | unit vector towards the leading edge (perpendicular to the normal) |
| `planform.normal_axis` | `[0, 1, 0]` | unit vector of the surface normal (the lift side when the angle of attack is positive) |
| `planform.stations` | required | rows `[span_fraction, chord, leading_edge]`: chord [m] and chordwise position of the leading edge [m] along the chord axis, at least two rows from 0 to 1 |
| `section.*` | see below | 2-D polar of the section |
| `aspect_ratio` | computed | of the lifting system the surface belongs to (finite-wing correction without the wake) |
| `twist.*` | off | wing twist (feathering): `joint` (the flapping joint that drives it), `up_sign`, `incidence`, `washout`, `rate_gain`, `span_exponent`, `max_dynamic_twist` |
| `membrane.*` | off | compliant membrane: `enabled`, `stiffness`, `pretension`, `slack`, `free_chord_fraction`, `camber_time_constant`, `max_camber`, `stall_gain`, `twist_compliance`, `twist_time_constant`, `areal_mass` |
| `unsteady.*` | off | v2's two-term lift lag (`amplitude_1`, `rate_1`, `amplitude_2`, `rate_2`); with the wake on, the wake supplies the lag |
| `dynamic_stall.*` | `aero.dynamic_stall` | Goman-Khrabrov separation: `enabled`, `separation_delay`, `rate_delay`, `rate_filter_time` |
| `pitch_rate_effects` | `aero.pitch_rate_effects` | rotational circulation and pitch-rate added mass of the strip |
| `added_mass_factor` | 1.0 | scales the strip added mass |
| `legacy_downwash` | true for tails | without the wake: the surface sees v2's lagged wing downwash |
| `sheds_wake` | aspect ratio >= `aero.wake.min_aspect_ratio` | whether the surface is resolved by the lifting line / sheds a wake |

`section` (2-D strip polar):

| key | default | content |
|---|---|---|
| `lift_slope_2d` [1/rad] | $2\pi$ | |
| `alpha_zero_lift` [rad] | 0 | negative for a cambered section (4 % camber plate: -0.08) |
| `alpha_stall`, `stall_blend` [rad] | 0.2443, 0.0698 | stall angle and width of the blend to the separated branch |
| `cd0`, `profile_drag_factor` | 0.02, 0 | $c_d = c_{d0} + k\,c_l^2$ |
| `cn_separated` | 1.8 | normal-force coefficient of the separated plate |
| `suction_efficiency` | 1.0 | leading-edge suction recovered (thin plate ~0.6, rounded nose ~0.85) |
| `oswald_efficiency`, `lift_slope_3d`, `induced_drag_factor_3d` | 0.8, -, - | finite-wing corrections used only without the wake |
| `cp_attached`, `cp_separated` | 0.25, 0.5 | centre of pressure (chord fraction) |

## body

| key | default | content |
|---|---|---|
| `drag_area` [m^2] | 0 | $[C_D A_x, C_D A_y, C_D A_z]$ of the fuselage along body x, y, z |
| `drag_point` [m] | origin | where the fuselage drag acts |
| `keel.stations` | none | rows `[x, height, z_centre]` of the side silhouette (slender-body side force: `potential_factor`, `vortex_factor`, `slice_length`, `plane_y`) |
| `keel.head_hinge_x`, `head_max_deflection`, `head_time_constant` | off | optional steerable head (v2 research option) |
| `head_roll_mix` | 1.0 | |
| `fin.area` [m^2], `height` [m], `position` [m], `cross_flow_drag` | 0 (no fin) | flat vertical fin; Helmbold side-force slope from the aspect ratio height^2 / area |

## drive

| key | default | content |
|---|---|---|
| `type` | `motor` | `motor` (motor + gearbox + mechanism dynamics) or `prescribed` (the wing angle follows the stroke; the motor model only computes the power) |
| `layout` | `dual_crank` | `dual_crank` / `single_crank` (four-bar per wing: `four_bar`), `plane_crank` (crank on a lateral axis, RSSR pushrods: `plane_crank`) |
| `four_bar` | | `design: "explicit"` with `crank_radius`, `coupler_length`, `rocker_length`, `hinge_u`, `hinge_v`, `branch`, `lever_angle`; or a design target (`amplitude`, `mid_stroke`, `downstroke_ratio`, `rocker_length`, `hinge_distance`) that the designer solves |
| `plane_crank` | | `crank_radius`, `pin_offset`, `coupler_length`, `rocker_length`, `lever_x`, `hinge_y`, `hinge_z`, `branch`, `lever_angle` (or a design target) |
| `joints` | | the driven joints: `[{"joint": "joint_4", "side": "left", "gain": 1, "up_sign": 1}, ...]` |
| `motor` | | `supply_voltage`, `torque_constant` (or `kv_rpm_per_volt`), `winding_resistance`, `no_load_current`, `rotor_inertia`, `gear_ratio`, `gear_efficiency`, `current_limit`, `allow_regeneration` |
| `battery` | off | `enabled`, `cells`, `capacity_mah`, `internal_resistance`, `initial_charge`, `cutoff_cell_voltage` (sag and cut-off) |
| `linkage` | | pushrod compliance (`coupling_stiffness`, `coupling_damping`, `differential_*`, `coupling_torque_limit`), `crank_inertia`, `crank_viscous_friction`, hinge springs (`spring_stiffness` [N m/rad], `spring_rest_angle` [rad]) |
| `speed_control` | | flapping-frequency loop: `kp`, `ki`, `frequency_slew`, `max_frequency`, `min_frequency` |

`ornithopter_cli mechanism --airframe FILE` prints the kinematics of the mechanism (stroke, time ratio, transmission
angles, pushrod force per torque) and writes them over one crank revolution with `--out`.

## controls

```json
{"name": "left_tail", "joint": "joint_8", "up_sign": -1, "mix": {"pitch": 1, "roll": -1, "yaw": 0},
 "limit": 0.52, "trim": 0, "servo": {"stiffness": 4, "damping": 0.03, "slew_rate": 6, "torque_limit": 0.2}}
```

The controller's pitch, roll and yaw commands are mixed into every control joint (`mix`), limited (`limit` [rad])
and followed by a position servo (`stiffness` [N m/rad], `damping`, `slew_rate` [rad/s], `torque_limit` [N m] at the
joint).  `up_sign` makes a positive deflection trailing-edge up.

## controller

| block | keys |
|---|---|
| `height` | `kp`, `ki`, `kd`, `correction_min`, `correction_max`, `integral_limit`, `trim_frequency` (start frequency), `filter_time`, `climb_rate_up`, `climb_rate_down`, `climb_feedforward`, `climb_slew`, `capture_lead`, `descent_floor` - holds height with the flapping frequency |
| `pitch` | `kp`, `ki`, `kd`, `max_deflection`, `integral_limit`, `trim_setpoint` (pitch attitude), `trim_deflection`, `stick_range`, `stick_sign`, `filter_time`, `speed_reference`, `speed_gain`, `speed_range`, `speed_filter_time` - holds the pitch attitude, which holds the airspeed |
| `roll` | as `pitch` without the speed terms - wings level / roll stick |
| `yaw` | `damper_gain`, `stick_range`, `roll_coordination`, `max_deflection`, `filter_time` - needs a control with a `yaw` mix |
| top level | `hold_height_after_start`, `ground_cutoff`, `ground_cutoff_height` |

`tools/tune_airframe.py` writes the trims (`trim_setpoint`, `trim_deflection`, `trim_frequency`, launch attitude)
for a design speed.

## launch

`start_position` [m], `start_pitch_up`, `start_heading` [rad], `launch_speed` [m/s], `launch_duration` [s],
`launch_gain`, `launch_max_acceleration`: the aircraft is accelerated to the launch speed (a hand launch), then
released to the controllers.

## aero

| key | default | content |
|---|---|---|
| `air_density` [kg/m^3] | 1.225 | |
| `wind` [m/s] | 0 | steady wind, world frame |
| `gust` | off | `enabled`, `start_time`, `duration`, `amplitude` [m/s, world] (1-cos gust) |
| `turbulence` | off | Dryden: `enabled`, `wind_speed_6m`, `intensity_scale`, `min_height`, `seed` |
| `wake` | off (on for v3 airframes) | vortex-ring wake: `enabled`, `shed_interval`, `length`, `core_fraction`, `wake_core_chord_fraction` (0.15; bird3 0.3), `closure`, `newton_iterations`, `min_aspect_ratio` (3), `solve_interval` (0.002 s), `far_update_sheddings`, `near_rows`, `ground_effect`, `ground_height`, `ground_effect_height`, `merge_root_distance`, `taper_fraction`, `max_induced_speed` (cap on the shed wake's induced velocity at a strip, 0 = none; bird3 3 m/s) |
| `dynamic_stall` | false | Goman-Khrabrov separation lag on every surface |
| `pitch_rate_effects` | false | rotational circulation and pitch-rate added mass |
| `downwash` | `factor` 0.073, `time_constant` 0.05 | v2's lagged downwash at the tail (without the wake) |
| `acceleration_filter_time`, `flap_zero_hysteresis`, `idle_cycle_time` | | numerical details of the cycle averaging |

`docs/physics_model.md` explains what each model does and how it was tested.
