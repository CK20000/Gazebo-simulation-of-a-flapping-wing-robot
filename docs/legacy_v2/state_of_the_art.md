# Where bird2 v2 stands against current flapping-wing simulation

A reading of the field (December 2026), what was taken from it, and what was deliberately left
out.  The aim is a simulator of a *buildable ornithopter*: film or fabric wings on carbon spars,
one motor with a crank, hobby servos - not a model of a living bird.

## 1. How bird-scale flapping robots are simulated today

| Level | What it is | Used for | Examples |
|---|---|---|---|
| Quasi-steady blade element | strips with CL/CD from the local angle of attack, often with added mass, rotational lift and a dynamic-stall state (Goman-Khrabrov) | real-time flight dynamics, control design | most flight-control work; the 2025 review by Nekoo et al. names it the workhorse because of real-time needs |
| DeLaurier strip theory | blade element with a modified Theodorsen function, leading-edge suction efficiency, post-stall, prescribed or structural dynamic twist | design of bird-scale ornithopters since 1993 | DeLaurier 1993; Harmon 2008 (motion-tracked membrane wing) |
| Unsteady vortex lattice (UVLM) | lifting surface with a shed wake, attached flow | wake and 3-D effects, mid-fidelity reference | PteraSoftware (open source, also coupled to MuJoCo for free flight); Schwab et al. 2022 compare a deformable blade element with UVLM |
| Reduced-order models from CFD | Volterra series or learned surrogates fitted to 3-D CFD | high-amplitude flapping where strip theory fails | Ruiz et al. 2022 for the GRIFFIN ornithopter |
| CFD with structure (FSI) | flexible wing in a resolved flow | understanding, not flight simulation | too slow for control work |

Flexible wings are represented by modal truncation or torsional springs coupled to the
aerodynamic solver; multibody coupling is usually done in a rigid-body engine (MuJoCo in FlapSim
and Flappy, Gazebo here) with aerodynamic wrenches applied on the wing bodies.

Sources: Nekoo et al., "A review on flapping-wing robots: recent progress and challenges", IJRR
2025, https://journals.sagepub.com/doi/full/10.1177/02783649251343638 ; FlapSim,
https://mingshanhe.github.io/FlapSim/ ; PteraSoftware, https://github.com/camUrban/PteraSoftware/ ;
Schwab, Reade, Jankauski, Physics of Fluids 34, 121903 (2022),
https://pubs.aip.org/aip/pof/article/34/12/121903/2843594 ; Gerdes, Bruck, Gupta 2019,
https://doi.org/10.1177/1756829318822325 .

## 2. The wing membrane and lift

What measurements on compliant membrane wings at Reynolds numbers of 10^4 .. 10^5 show:

- The skin takes a camber that balances the pressure: it grows with the load and settles on the
  suction side.  For a skin without pretension the camber ratio follows
  $z/c \approx 0.36\,We^{1/3}$ with $We = C_N\,q\,c/(E h)$; pretension lowers it, excess length
  (slack) raises it.
- Against a rigid flat plate this gives a higher lift slope, a higher maximum lift and a later,
  softer stall.
- On real ornithopter wings (stiff leading-edge spar, diagonal spar or battens, film or kite
  fabric) the dominant deformation is **twist**: the part behind the spar rotates under
  aerodynamic and inertial load, growing roughly linearly towards the tip.  The measured camber
  of such batten-stiffened wings is small.  Without this passive twist a bird-scale ornithopter
  does not produce useful thrust.

Sources: Song et al., "Aeromechanics of membrane wings with implications for animal flight", AIAA
J. 2008, https://doi.org/10.2514/1.36694 ; Hu, Tamai, Murphy, J. Aircraft 2008 ; Rojratsirikul,
Wang, Gursul 2010, https://doi.org/10.1016/j.jfluidstructs.2010.01.005 ; Gehrke et al., "Aeroelastic
characterisation of a bio-inspired flapping membrane wing", Bioinspir. Biomim. 2022,
https://doi.org/10.1088/1748-3190/ac8632 ; scaling relations, https://arxiv.org/html/2212.12112v2 ;
Harmon 2008 (University of Maryland thesis) ; Wissa et al. 2015,
https://doi.org/10.1260/1756-8293.7.1.21 .

**What the 3-D model allows.**  The wing meshes of bird2 are exactly this construction: a straight
leading-edge spar, a root rib, two crossing diagonal battens and a thin skin.  So the model now
has an optional *membrane wing* (`membrane_enabled`):

- camber per strip from the tension balance of the skin (stiffness $E h$, pretension, slack, free
  length between spar and battens), which reproduces the $0.36\,We^{1/3}$ law in the limit; the
  camber shifts the zero-lift angle, delays the stall, adds the nose-down couple of a cambered
  section, and flips sides when the load reverses;
- aeroelastic twist as one torsional mode per wing (linear in span), driven by the aerodynamic
  moment about the spar, the added mass and the inertia of the skin.  It replaces the kinematic
  twist law of the rigid-plate model.

Everything is a property one chooses when building the wing: film or fabric (its $E h$), how
tight or slack it is cut, where the battens are, how stiff the spar root is in torsion.  The
default numbers are estimates for kite fabric on carbon rods, not measurements.

## 3. The head and manoeuvring

- In birds the head is mainly a sensor platform: it is stabilised against the body and turned in
  saccades ahead of a turn; neck posture also gives the bird information about the wind.  It is
  not a primary aerodynamic control.  (Ros and Biewener 2017,
  https://www.frontiersin.org/journals/neuroscience/articles/10.3389/fnins.2017.00655/full ;
  Quinn et al., PNAS 2019, https://www.pnas.org/doi/10.1073/pnas.1903422116 ; Pete et al. 2015,
  https://pmc.ncbi.nlm.nih.gov/articles/PMC4614461/ .)
- A robot can use it differently.  Festo's SmartBird moves head and torso sideways with cables to
  steer, shifting weight and bending the body aerodynamically
  (https://media.festo.com/media/113631_documentation.pdf).

**What the 3-D model allows.**  The fuselage of bird2 is a flat plate in the plane of symmetry
with a bird-shaped outline; the head is the front 5 cm of that plate.  As built it cannot move.
Two things follow:

1. The plate - head included - is a long, low fin.  The original code had no side force at all;
   the first version of v2 had a single drag area at one point.  Now the side view of the plate
   is cut into slices taken from the meshes, each with its own cross-flow, so sideslip, yaw rate
   and the position of the side area relative to the centre of mass act as they should.  Side
   area ahead of the centre of mass (the head) is destabilising in yaw, area behind it
   stabilising.  `ornithopter_cli stability` prints the numbers.
2. A *steerable head* is available as an option (`head_max_deflection`, off by default because
   it needs a cut in the plate, a hinge and a micro servo).  The head then works as a small
   rudder ahead of the centre of mass: turning it yaws the nose, the sideslip rolls the bird
   through the dihedral of the wings, and the bird turns - the way a rudder-only model aircraft
   turns.  `ornithopter_cli maneuver` compares turns with the tail, the head and both.

Tilting the head sideways (roll) does nothing for a flat plate in symmetric flow, and the weight
shift of a 5 to 10 g head is negligible on a 408 g bird, so only yaw is modelled.

## 4. What bird2 v2 has, and what it does not

| Topic | Common practice | bird2 v2 |
|---|---|---|
| Wing aerodynamics | quasi-steady strips + added mass | the same, valid for all angles of attack; forces applied on the wing links |
| Wing flexibility | prescribed twist or torsional spring | both: twist law (default) or load-driven twist and camber of a membrane (`membrane_enabled`) |
| Unsteady lift lag (Wagner/Theodorsen) | in DeLaurier-type models | option `unsteady_lift_enabled`: indicial lag states per strip, finite-wing form of DeLaurier's model by default; with R. T. Jones' two terms it reproduces Theodorsen's function to 0.02 (unit test).  At the reduced frequency of this bird (about 0.3) the quasi-steady model overpredicts the oscillating part of the lift by an estimated 25-45 % |
| Dynamic stall / leading-edge vortex | Goman-Khrabrov state in several models | **not included** (static stall blend); the membrane's stall delay is a static effect here |
| Wake, wing-wing interference | UVLM | **not included**; only a lagged downwash at the tail |
| Drive | usually prescribed wing kinematics | DC motor, gearbox, crank-rocker, compliant pushrods; the motor feels wing inertia and air loads; torque logged over each wingbeat |
| Body dynamics | rigid body, often wings massless | multibody with wing and tail inertia, exact momentum balance each step |
| Leading-edge suction | efficiency factor in DeLaurier-type models | per section (`wing_suction_efficiency` 0.6, `tail_suction_efficiency` 0): it sets the drag of the loaded wing, part of its thrust, and its yawing moment in a sideslip |
| Lateral aerodynamics | often omitted | fuselage plate from the meshes; sideslip derivatives in the glide and averaged over the wingbeat; optional steerable head, optional fin |
| Trim and flight envelope | trim of the cycle-averaged model, where reported | `levelFlightTrim`: attitude, frequency and elevator of level flight at a given speed; `ornithopter_cli trim` tabulates it over speed (power curve, limits by stall and by drive) |
| Flight control | attitude loops, often with a prescribed speed | tail: attitude with airspeed hold; flapping frequency: height; the start values are the level-flight trim |
| Verification | flight-test comparison where hardware exists | unit tests of every model against closed-form results; no hardware data for this airframe |

**Honest position.**  This is a careful real-time model of the kind used for control design, with
a drive train and a multibody that most such models leave out, and with the membrane and
fuselage effects tied to the actual meshes.  It is not higher fidelity than UVLM or CFD-based
models in the aerodynamics, and nothing in it is validated against measurements of this airframe.
The two rows marked "not included" are the next steps in fidelity; a dynamic-stall state fits
into the strip model the same way the lift lag does.

## 5. Plausibility against built ornithopters of the same size

| Robot | Span | Mass | Flapping | Speed | Power |
|---|---|---|---|---|---|
| bird2 (this model) | 1.11 m | 0.41 kg | 7.9 Hz in free flight (6.4 Hz on a mount) | 10.5 m/s, level flight possible from 9.5 to 14 m/s | 26 W electrical, 12 W delivered to the air |
| Park Hawk / Slow Hawk | 1.2 m | 0.43-0.44 kg | - | - | - |
| Robo Raven variants | 1.1-1.3 m | 0.2-0.7 kg | 4-6 Hz | 5.6-10 m/s | 13-18 W cruise |
| E-Flap (GRIFFIN) | 1.5 m | 0.51 kg | up to 5.5 Hz | 2-6 m/s | - |
| Festo SmartBird | 2.0 m | 0.45 kg | about 4 Hz | - | 23-25 W |

Numbers as reported by the cited documents (Zufferey et al. 2021,
https://doi.org/10.1109/lra.2021.3061373 ; Festo SmartBird documentation).

The simulated bird2 is at the upper edge of this family in speed and power and above it in
flapping frequency.  Two properties of the airframe explain most of that, and they are not
modelling choices:

- **Small stroke.**  The wings flap +/-0.35 rad (the amplitude of the original controller), a
  total of 40 degrees.  The tip travels 0.38 m per stroke; at 7.9 Hz and 10.5 m/s that is a
  Strouhal number of 0.29, inside the 0.2 to 0.4 band in which flapping flyers cruise (Taylor,
  Nudds and Thomas, Nature 425, 2003).  A larger stroke would give the same tip travel at a lower
  frequency.
- **High wing loading.**  0.41 kg on 0.14 m^2 of wing is 28 N/m^2: with a lift coefficient of
  0.4 to 0.5 that is a flight speed of 9.6 to 10.7 m/s.

What is a modelling choice is the suction efficiency of the wing section, the twist gain and the
drag areas (`docs/physics_model.md`, sections 3 and 11); with full leading-edge suction the same
bird needs 5.2 Hz on a mount.  None of it is measured.
