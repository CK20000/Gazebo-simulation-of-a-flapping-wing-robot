# Bring your own ornithopter

v3 flies any flapping-wing model, not only bird2 and bird3.  You give it your robot model (SDF or URDF with STL/OBJ
meshes, as exported from CAD or used in Gazebo); the importer finds the wings, tail, fin and other control surfaces,
shows you what it found on a review page, lets you correct it, and writes:

* `airframe.json` - what the simulator flies (masses, joints, surfaces, drive, controller; `docs/airframe_format.md`)
* a Gazebo Harmonic model folder (`model.sdf` + meshes + `airframe.json`) that the generic ornithopter system flies

Everything runs outside ROS: Python 3.9+ with `numpy` (and `matplotlib` for plots).  The stand-alone simulator
(`ornithopter_cli`) checks, trims and flies the result before you ever start Gazebo.

## 0. What your model needs

| needed | why |
|---|---|
| a root link (the body) and one link per moving surface | each wing, tail half, fin or flap is a link of its own |
| revolute (or continuous) joints for the wings | the hinge axis must be the flapping axis; put the joint origin on the hinge |
| revolute joints for control surfaces | elevator / elevon / stabilator halves, rudder, ailerons, canards |
| inertials (mass, centre of mass, inertia) | the flight dynamics depend on them; the importer warns and estimates from the mesh volume when they are missing |
| meshes (STL binary/ASCII or OBJ) on the surfaces | the wing and tail planforms are measured from them |

Recommended, not required: names that say what a part is (`wing_left`, `tail`, `rudder`...: they raise the
confidence), joint limits matching the real stroke, the model built with x forward and z up (any orientation works:
the flight frame is detected from the wing pair and the tail).

Mechanism links (cranks, pushrods, gears) may stay in the model: they are kept for their mass and frozen; the
simulator's drive model moves the wings.

## 1. Analyse

```bash
python -m tools.ornithopter_import path/to/model.sdf --out build/import/mybird
# URDF: path/to/robot.urdf;  model:// or package:// URIs in other folders:  --search path/to/models
```

This writes into `build/import/mybird/`:

| file | content |
|---|---|
| `mapping.json` | the proposal: every link's role, side, mirror partner, driven/controlled, confidence and reasons; the flight frame; the drive settings |
| `review.html` | the review page (open it in any browser; no server, no internet) |
| `airframe.json`, `gazebo/mybird/` | a first build from the proposal (so you can try it at once) |

How the roles are found (`tools/ornithopter_import/analyze.py`): every moving link is measured from its meshes with
all joints at zero - flatness (thinnest / largest extent), planform area, span and normal axes, position relative to
the body and to the largest pair, hinge-axis direction, and name hints.  A wing is a large flat plate out to the side
whose hinge runs fore-and-aft; a tail is a flat, roughly horizontal plate behind the wings hinged about a lateral
axis; a fin a vertical plate behind; a canard a horizontal plate ahead; a control surface a small plate on a wing;
anything thick and small is mechanism.  Each role gets a score, the best one is proposed with its confidence and the
reasons.  Left/right partners are matched by mirrored position and area.

## 2. Review and correct

Open `review.html`:

* **top / side / front views** in the detected flight frame, every link coloured by its role - check that forward is
  forward and up is up, and that the colours make sense;
* **the table**: link, joint, proposed role, side, partner, *driven* (moved by the flapping drive) and *controlled*
  (moved by the flight controller), confidence (low ones are highlighted) and the reasons;
* **flight frame**: forward / up axes of your model, if the detection got them wrong;
* **drive**: stroke amplitude and mid-stroke angle, maximum flapping frequency, type (prescribed flapping or the
  motor + crank model), gear ratio.

Change what is wrong in the drop-downs and fields, then press **Download corrected mapping.json**.

Typical corrections: a tail made of one piece hinged at the body (role `tail`, side `center`); a stabilator vs. an
elevator on a fixed stabiliser (only the moving link is a control surface; a fixed one can be part of the body or a
`tail` link with a fixed joint); ailerons on the wings (role `control`, partner set); a battery or a camera on its own
link (`ignore`: kept for its mass).

## 3. Build from the corrected mapping

```bash
python -m tools.ornithopter_import path/to/model.sdf --out build/import/mybird --mapping ~/Downloads/mapping.json
```

The importer prints what it built and every warning (missing inertials, a wing without a hinge limit, surfaces with
very low aspect ratio, ...).  Read them.

## 4. Check, trim and fly - stand-alone

```bash
build/core/ornithopter_cli info --airframe build/import/mybird/gazebo/mybird/airframe.json
```

`info` prints masses, centre of gravity, surfaces (area, aspect ratio, strip count), the drive and the controls, and
a list of what looks wrong (centre of gravity far behind the wings, a control surface without a servo, a tail that is
too small, a hinge spring that makes the wing resonate far from the flapping frequency, the time step the model
needs).  Then trim it for level flight and let the controller fly it:

```bash
python tools/tune_airframe.py build/import/mybird/gazebo/mybird/airframe.json --speed 8
build/core/ornithopter_cli trim  --airframe build/import/mybird/gazebo/mybird/airframe.json --from 5 --to 12
build/core/ornithopter_cli fly   --airframe build/import/mybird/gazebo/mybird/airframe.json --duration 20
```

`tune_airframe.py` trims at the given speed (pitch attitude, flapping frequency, elevator), writes those values as
the launch attitude, the pitch set point, the elevator trim and the height controller's start frequency, then flies
30 s and corrects the pitch set point until the airspeed settles at the design speed.  `fly` writes
`flight_history.csv` and `flight_wingbeats.csv` (with `--out-dir build/import/mybird/run/flight`,
`python tools/plot_results.py --results build/import/mybird/run` plots them).

Pick the design speed from `trim`'s power curve: a little above the speed of least power.  If no speed trims, the
wings are too small for the mass, the stroke or frequency too low, or the tail cannot balance the pitching moment:
`info` says which.

## 5. Fly it in Gazebo

On the ROS 2 Jazzy machine (`docs/ros2_gazebo.md`):

```bash
ros2 launch ornithopter_sim ornithopter.launch.py model:=mybird model_path:=/path/to/build/import/mybird/gazebo
ros2 run ornithopter_sim ornithopter_cmd.py --model mybird start
```

The model folder holds everything the system needs; copy it to another machine as it is.

## Tuning beyond the trim

* **Controller gains** (`controller.pitch`, `controller.roll`, `controller.height` in `airframe.json`) start from
  bird2's.  If the flight oscillates in pitch, lower `pitch.kp` / raise `pitch.kd`; in roll, lower `roll.kp` and raise
  `roll.kd`.  Check with `ornithopter_cli fly` and the roll / pitch columns of `flight_history.csv`.
* **Lateral stability**: a bird-like model without a vertical surface behind the centre of gravity can spiral in a
  glide - the bird3 kit needed a dorsal fin (`docs/mechanism_v3.md` ([bird3 design repository](https://github.com/CK20000/bird3-ornithopter-design)), section 8).  Test with
  `ornithopter_cli fly --motor-off-time 12` from height (`--set launch.start_position=[0,0,40]`).
* **Physics options** (`aero` block): the vortex wake, dynamic stall and pitch-rate terms are on for new airframes
  (`docs/physics_model.md`); `--physics quasi-steady` runs the fast v2 model for comparison.
* **Any value can be tried without editing the file**: `--set controller.roll.kd=0.2`,
  `--set surfaces.left_wing.section.cd0=0.03`, `--set links.dummy.mass=0.3` (arrays: index or element name).

## The mapping file

```json
{
  "format": "ornithopter-import-mapping/1",
  "name": "mybird", "source": "path/to/model.sdf", "reviewed": true,
  "body": "base_link",
  "frame": {"forward": [1, 0, 0], "left": [0, 1, 0], "up": [0, 0, 1]},
  "items": [
    {"link": "wing_l", "joint": "wing_l_joint", "role": "wing", "side": "left", "partner": "wing_r",
     "drive": true, "control": false},
    {"link": "tail", "joint": "tail_joint", "role": "tail", "side": "center", "partner": "",
     "drive": false, "control": true}
  ],
  "drive": {"type": "prescribed", "stroke_amplitude_deg": 25, "mid_stroke_deg": 0, "max_frequency_hz": 10,
            "gear_ratio": null}
}
```

Roles: `wing`, `tail`, `fin`, `canard`, `control`, `mechanism`, `ignore`.  The importer's own fields (scores,
reasons, confidence, centroids) may stay in the file; they are ignored on the way back in.

## Limits of the importer

* Rigid surfaces on revolute joints.  Flexible wings (a membrane with a separate spar link chain) are imported as
  rigid plates; the membrane model (`surfaces[].membrane`) and wing-twist model (`surfaces[].twist`) can be switched
  on in `airframe.json` afterwards.
* One body.  With several links without a parent joint the first is taken as the body and a warning is printed;
  joints not connected to the body are reported and ignored.
* Meshes in STL or OBJ.  Other formats (DAE/Collada, glTF) are refused with a message: convert them to STL.
* The drive is modelled, not taken from your linkage: choose `prescribed` (the wing angle follows a stroke curve,
  the motor model computes the power) or the crank-rocker / plane-crank models of `docs/airframe_format.md` with
  your link lengths.

Tested with (`tools/ornithopter_import/tests/test_import.py`): bird2 (v2's SDF model,
`legacy_v2/models/bird2/model.sdf`, imported and compared with v2's own airframe) and a synthetic URDF ornithopter
(box body, plate wings on roll hinges, split tail on pitch hinges, a fin) built straight and turned in yaw, which
checks the roles, the flight frame, masses and planforms, and the drive and control signs.  bird2's Gazebo model in
`ros2/models/bird2` is built through the importer.
