# Changes to the bird2 model (`model.sdf`) and why

Links, joints, frames, collisions, visuals and meshes are the original ones.  What changed are
numbers that the original plugins never used but the new physics depends on.  Both model files
(`models/bird2/model.sdf` for Gazebo Classic, `ros2/models/bird2/model.sdf` for Gazebo Harmonic)
are written by `tools/generate_models.py` from the library (`core/src/bird2.cpp`), so the Gazebo
model and the Windows test simulation describe the same bird; `tools/check_consistency.py`
compares them.

## 1. Mass moved back onto the wings and the tail

| Link | Original mass | New mass | Inertia tensor |
|---|---|---|---|
| `dummy` (fuselage) | 0.4080716 kg | 0.3598516 kg | unchanged |
| `link_4`, `link_6` (wings) | 0.000002 kg | 0.01963 kg each | unchanged (CAD) |
| `link_8`, `link_10` (tail halves) | 0.0000005 kg | 0.00448 kg each | unchanged (CAD) |
| total | 0.4080716 kg | 0.4080716 kg | |

The original file gave the moving links a mass of a few milligrams but kept their CAD inertia
tensors (a 2 mg wing with $3.9\cdot10^{-4}$ kg m$^2$), and put the whole mass into `dummy`.
That only worked because the wings were positioned with `SetPosition`.  For wings driven by
torque the mass must be real: the inertia of the wing is what the motor works against.

The masses were recovered from the meshes: with one material density of about 1011 kg/m$^3$ the
volume of each mesh reproduces the inertia tensor already in the file, which gives 19.63 g per
wing and 4.48 g per tail half.  The body lost exactly that mass, so the total (and the weight,
4.00 N) is the original one.

## 2. Centre of mass of the fuselage moved forward, and onto the plane of symmetry

| | Original | New |
|---|---|---|
| `dummy` centre of mass x | 0.018317 m | 0.0650 m (`kBird2BodyComX` in `core/include/ornithopter/bird2.hpp`) |
| `dummy` centre of mass y | 0.0192 m | 0.023 m (the plane of symmetry) |
| `dummy` centre of mass z | -0.007466 m | unchanged |

**x.**  In the original the lift was a single force at the centre of mass, so its position did
not matter.  Now the lift acts where the wings are.  The wing leading edge is at x = 0.10 m and
the root chord is 0.168 m, so the original centre of mass sat at about 50 % of the wing chord -
behind the neutral point of wing plus tail.  A bird like that is statically unstable in pitch:
it pitches up or down as soon as lift acts on the wings, and the small tail cannot hold it.
The centre of mass of the fuselage was therefore moved forward by 47 mm.  The whole bird then
balances at x = 0.054 m, 14 mm ahead of its neutral point (x = 0.040 m at the cruise speed): a
static margin of 10 % of the mean chord (`ornithopter_cli stability` prints these numbers).
On the real robot this corresponds to mounting the battery further forward.

Why 10 % and not more: a larger margin makes the pitch axis stiffer, but the tail then has to
carry more up elevator, and the fuselage pitches more with every wingbeat (the wings' own
centres of mass lie behind the balance point, so their inertia forces act on a longer lever).
With 22 % the pitch loop saturated the elevator after the launch.  The value is one constant;
`ornithopter_cli <command> --body-com-x <m>` tries others without rebuilding (battery position
study).  With the original value the bird is unstable.

**y.**  The airframe is symmetric about y = 0.023 m (hinge positions, tail position), the
original centre of mass was 3.8 mm to the right of it.  With real aerodynamics that is a steady
rolling moment.  It is now on the plane of symmetry.

## 3. Joint limits, effort and damping

| Joint | Quantity | Original | New | Why |
|---|---|---|---|---|
| `joint_4`, `joint_6` (wings) | limits | ±0.34906 rad | ±0.45 rad | the stroke of the crank is ±0.35 rad; the original stops were inside the stroke |
| | effort | 0 | 8 N m | Gazebo clamps joint torques to this value: 0 means no torque can act |
| | velocity | 0 | 80 rad/s | 0 is read as "no motion allowed" by some physics engines |
| | damping | none | 0.001 N m s/rad | hinge friction |
| `joint_8`, `joint_10` (tail) | limits | ±0.52 rad | unchanged | |
| | effort | 0 | 1 N m | as above |
| | velocity | 0 | 20 rad/s | as above |
| | damping | none | 0.0005 N m s/rad | hinge friction |

The tail authority of the two controllers (pitch + roll) adds up to the ±0.52 rad of the joint.

## 4. Self-collision of the moving surfaces switched off

`<self_collide>` of the two wings and the two tail halves is now 0.  They still collide with the
ground and other models.  Reason: the surfaces are now moved by torques, so a contact between two
parts of the bird would act as a brake (before, `SetPosition` simply overrode it).  The body
keeps its setting; links joined by a joint never collide in Gazebo anyway.

## 5. Plugin blocks

The four `<plugin>` elements keep their names and library names.  Every tunable parameter is now
written into them with its default value and a comment (unit, meaning), so the model file is also
the parameter file.  The namespace elements `namespace_model` .. `namespace_model3` are kept.
Two log files are switched on by default: `bird2_wingbeats.csv` and `bird2_torque_trace.csv`.

The start values in these blocks belong together: `launch_speed` (10.5 m/s), `start_pitch_up`
and `trim_setpoint` (5.6 degrees), `trim_deflection` (4.6 degrees of up elevator),
`speed_reference` (10.5 m/s) and `height_trim_frequency` (7.8 Hz) are the level-flight trim of
this bird.  After a change of mass, wing or drive, `ornithopter_cli trim` prints the new set.

## 6. World

`worlds/simple.world` states the physics step explicitly (1 ms, the Gazebo default the original
relied on), because the pushrod coupling of the wings and the tail servos are tuned for it.

## 7. Geometry data taken from the meshes

`tools/extract_planform.py` projects the meshes and measures, slice by slice, the covered area
and its centroid (overlapping spars, battens and skin are counted once).  The library uses

- the chord distribution and the straight leading edge of the wings,
- the planform of the tail halves, placed by the centroid of each slice (the tail surfaces start
  75 mm behind their hinge, on a stem),
- the side view of the fuselage plate with the gearbox frame and hinge blocks (lateral area).

Nothing in the meshes is changed.  A steerable head (option `head_max_deflection`) is *not* part
of the model files: it would need a cut in the fuselage plate, a hinge and a servo.  Neither is
the vertical fin (option `fin_area`): the aerodynamic model can add one, the meshes have none,
and both options are off in the model files.

## Not changed

- Geometry, meshes, visuals, collisions, link and joint names, joint axes and frames.
- Inertia tensors (including that of `dummy`, although 12 % of its mass moved to the wings and
  the tail - the CAD tensor of the fuselage alone is not known).
- The start position of the model in the world (1 m above the ground).
