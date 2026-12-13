# Physics model (library `core/`)

Everything is plain C++17 in `core/`, used unchanged by the stand-alone simulator `ornithopter_cli`, the unit tests and
the Gazebo Harmonic system (`ros2/src/ornithopter_system.cpp`).  Part I describes what v3 adds and changes; Part II is
v2's base model (blade elements, polars, drive, controllers), which v3 keeps and generalises from bird2 to any airframe
(`docs/airframe_format.md`).

# Part I - v3

## I.1 Any airframe

v2 had bird2 compiled in.  v3 reads everything from `airframe.json`: a tree of rigid links with revolute or fixed
joints (`multibody.cpp`, articulated-body dynamics), any number of lifting surfaces on any links with their own
planforms and polars, a body with drag, keel and fin, a drive (motor, gearbox, mechanism, linkage compliance, hinge
springs, battery), control surfaces with servos, and the controllers.  bird2 is one airframe among others
(`airframes/bird2/airframe.json`, exported from v2's code: `ornithopter_cli export-bird2`) and flies exactly as in v2
(the regression test compares every printed digit of a 30 s flight).

## I.2 Vortex wake (`wake.cpp`)

The quasi-steady model of v2 gives each strip a lift from its local angle of attack, with a finite-wing correction and,
at the tail, a lagged downwash.  v3 adds an unsteady lifting-line / vortex-ring wake (`aero.wake.enabled`, on for the
v3 airframes):

* every strip carries a bound vortex at its quarter-chord line; every `shed_interval` (5 ms) the bound circulation of
  the last interval is shed as a row of vortex rings that convect with the free stream (wind included);
* the rings are kept for `length` (0.12 s, about 1.3 wing chords per wingbeat at cruise); beyond the oldest row the
  mean wake is closed by semi-infinite trailing vortices (`closure`), so the induced drag and downwash of a long wake
  are kept and the starting vortex (Wagner effect) is not lost;
* the bound circulation is solved implicitly each `solve_interval` (2 ms) from the influence of the attached rings on
  every strip (Newton, `newton_iterations`, with a line search): the explicit, one-step-lagged coupling was unstable
  (loop gain ~ chord / strip width);
* partner surfaces (left/right wing) share one root vortex when their roots are closer than `merge_root_distance`;
* every surface feels every wake: wing-wing interference, the wing's wake at the tail (replaces v2's downwash
  model), and with `ground_effect` mirror images below the ground;
* low-aspect-ratio surfaces (aspect ratio < `min_aspect_ratio` = 3, e.g. a tail of AR 2) keep their finite-wing polar
  and shed no wake but feel the others' (their Newton solve diverged);
* regularised vortex cores of `core_fraction` (0.1 of the strip width) for the bound / attached
  vortices and `wake_core_chord_fraction` (0.15 of the mean chord) for the shed rings.  **At high flapping
  frequency and low advance ratio the wing passes close to its own last wake rows**; with thin cores this gave
  intermittent induced-velocity spikes in bird3's climbs at the frequency limit (the airspeed jumps 2-3 m/s in one
  10 ms sample, then the aircraft departs in roll).  Two parameters handle it: a larger shed-vortex core (the v3
  airframes use 0.3 chord) and **`max_induced_speed`** (bird3: 3 m/s), a cap on the velocity the shed wake
  induces at any strip.  Normal induced velocities are a few tenths of a m/s, so the cap changes cruise power by
  0.2 % and only acts on the singular events; with it bird3's climbs at the limit are smooth (largest airspeed
  change between two samples 0.2 m/s instead of 2.3 m/s).  Signature of the problem in your own runs: a jump in
  `airspeed_mps` of more than ~0.5 m/s between two rows of `flight_history.csv`; remedy: set
  `aero.wake.max_induced_speed` to about a third of the flight speed.

Cost: bird2 with all v3 physics runs 2.3 x faster than real time on the development PC (quasi-steady: 39 x);
`ornithopter_cli timing` measures it on yours.

Tests (`core/tests`): lifting-line lift slope and induced drag of an elliptic wing against Prandtl's theory, the
Wagner indicial lift after an impulsive start, ground-effect lift increase, the wake convected by the wind.

## I.3 Dynamic stall and pitch-rate terms

* **Goman-Khrabrov separation** (`aero.dynamic_stall`): the attached-flow fraction $p$ of every strip lags its
  static value, $\tau_1 \dot p + p = p_0(\alpha - \tau_2 \dot\alpha)$, with `separation_delay` $\tau_1$ and
  `rate_delay` $\tau_2$ in chord-transit times; the rate is filtered (`rate_filter_time`, 4 ms) because the 2 ms
  wake refresh otherwise kicks it.  Gives the lift overshoot and hysteresis of a flapping wing near stall.
* **Pitch-rate effects** (`aero.pitch_rate_effects`): rotational circulation of a strip pitching about a point off
  its three-quarter chord and the pitch-rate part of the added mass.
* With the wake on, v2's two-term unsteady-lift lag (`surfaces[].unsteady`) is not used: the shed wake is the lag.

bird2, 30 s free flight: quasi-steady 7.93 Hz 25.6 W; + wake 7.87 Hz 23.2 W; + dynamic stall 7.81 Hz 23.2 W; full
(+ pitch-rate terms) 7.17 Hz 19.5 W.

## I.4 Wind, gusts and turbulence

Steady wind (`aero.wind`), a 1-cos gust (`aero.gust`) and Dryden turbulence (`aero.turbulence`, low-altitude
intensities from the 6 m wind speed, seeded) act on every strip, the body and the wake.  The unit test
checks the Dryden spectra's variance and correlation length statistically.

## I.5 Drive: mechanisms, springs and battery

* Four-bar per wing (`layout` `dual_crank` / `single_crank`) with an explicit geometry or a designer that solves a
  target stroke, mid-stroke and down/up time ratio (`designSymmetricFourBar`, branch -1 for a centric crank-rocker:
  a quick-return four-bar has a second asymmetry, where it dwells).
* **Plane crank** (`layout` `plane_crank`): crank on a lateral axis, RSSR pushrods to the wing levers (concept B).
* Pushrod compliance, crank inertia and friction; the drive reports per wing the wing angle, the signed pushrod
  force, the lever arm and the spring torque (`fly --linkage-log T` writes them every step).
* **Hinge torsion springs** (`linkage.spring_stiffness`, `spring_rest_angle`): carry the wing's inertial load at
  the stroke ends; $k \approx I (2\pi f)^2$ halves the pushrod peaks.
* **Battery** (`drive.battery`): cells, capacity, internal resistance and cut-off; the supply voltage sags with the
  current and the state of charge, the motor sees it.
* **Servos**: position servos with stiffness, damping, slew rate and torque limit; light control surfaces switch to
  an implicit "stable PD" form when $(c\,\Delta t + k\,\Delta t^2)/I > 1$ (otherwise they chatter).

## I.6 What v3 still leaves out

* Flexible wings beyond the membrane camber/twist model (no structural FEM of the spar or the battens).
* The leading-edge vortex as a separate vortex system (dynamic stall is the Goman-Khrabrov state, not a vortex model).
* Wing-body interference (the body is drag, a keel and a fin), propeller-like effects of the flapping on the tail
  beyond the wake rows.
* The wake rings are rigid: no free-wake roll-up or vortex stretching; core radii are model parameters.
* Mechanical losses beyond the gear efficiency and viscous friction (bearing and bush friction, backlash).

# Part II - base model (from v2)

Everything below is implemented in plain C++ in `core/` and is used unchanged by the Gazebo
Classic plugins, the Gazebo Harmonic systems, the unit tests and `ornithopter_cli`.
Parameter names in `code font` are the names printed by `ornithopter_cli params` and accepted as
child elements of the `<plugin>` elements in `model.sdf`.

## 1. Frames and signs

- World: z up.  Body frame = link `dummy`: x forward, y left, z up.
- Wing links `link_4` (left) and `link_6` (right), tail halves `link_8` (left) and `link_10`
  (right).  In every link frame x is chordwise (towards the nose), y is up and z is spanwise.
- Flap angle $\phi$ and tail deflection $\delta$ are "up positive" on both sides (tip up,
  trailing edge up).  `HingeDefinition::up_sign` converts to the joint coordinate of the model.
- Pitch $\theta$ positive nose up, roll positive right wing down.

## 2. Blade-element aerodynamics of one surface (`surface.cpp`)

Each wing is cut into `wing_strips` (12) strips along the span, each tail half into `tail_strips`
(8).  Chord and leading-edge position of every strip come from the STL meshes
(`tools/extract_planform.py` writes `bird2_planform_data.hpp`).

For a strip with chord $c$, width $\Delta r$, leading-edge point $\mathbf{r}_{LE}$ (link frame),
unit chord direction $\mathbf{e}_c$ (trailing edge to leading edge) and unit normal
$\mathbf{e}_n$ (lower to upper side):

**Kinematics.**  The velocity of the 3/4-chord point relative to the air follows from the rigid
motion of the link, so flap angle and flap rate enter through the link pose and angular velocity:

$$\mathbf{v} = \mathbf{v}_{link} + \boldsymbol{\omega}_{link} \times \mathbf{r}_{3/4} - \mathbf{v}_{air},
\qquad u_c = \mathbf{v}\cdot\mathbf{e}_c,\quad u_n = \mathbf{v}\cdot\mathbf{e}_n$$

The spanwise component is discarded: $\mathbf{v} - (\mathbf{v}\cdot\mathbf{s})\,\mathbf{s}$ with the
span direction $\mathbf{s}$ (this is bug 2 of the original plugin, which multiplied by the velocity
direction instead of $\mathbf{s}$).

$$V^2 = u_c^2 + u_n^2, \qquad \alpha = \operatorname{atan2}(-u_n,\; u_c)$$

**Circulatory forces.**

$$\mathbf{L} = \tfrac12 \rho V^2\, c\,\Delta r\; C_L(\alpha)\; \mathbf{e}_L, \qquad
\mathbf{D} = \tfrac12 \rho V^2\, c\,\Delta r\; C_D(\alpha)\; \mathbf{e}_D$$

$\mathbf{e}_D$ points against the motion through the air, $\mathbf{e}_L$ is $\mathbf{e}_D$ turned
90 degrees towards the upper side.  Both act at the centre of pressure, `cp` chords behind the
leading edge (0.25 attached, moving to 0.5 for the plate normal to the flow).

**Added mass.**  The air accelerated with the strip reacts on it normal to the chord, at mid-chord:

$$\mathbf{F}_{am} = -\,k_{am}\,\frac{\pi}{4}\,\rho\,c^2\,\Delta r\;(\mathbf{a}_{1/2}\cdot\mathbf{e}_n)\;\mathbf{e}_n$$

with $\mathbf{a}_{1/2}$ the acceleration of the mid-chord point (linear, angular and centripetal
parts) and $k_{am}$ = `wing_added_mass_factor` / `tail_added_mass_factor` (1).  The link
accelerations are finite differences of the link velocities, low-pass filtered with
`acceleration_filter_time` (4 ms).  The filter keeps the explicit coupling smooth: the added
inertia of a wing about its hinge is roughly 0.4 of the wing's own inertia, and an added-mass
force of that size applied one step late would alternate from step to step without it.

**Passive twist.**  The wing membrane behind the stiff leading-edge spar feathers with the flap
rate.  Strip twist (leading edge up positive):

$$\tau(\eta) = \tau_0 + \tau_w\,\eta + \operatorname{clamp}\!\big(k_\tau\,\eta^{\,p}\,\dot\phi,\ \pm\tau_{max}\big)$$

$\eta$ = span fraction, $\tau_0$ = `wing_incidence`, $\tau_w$ = `wing_washout`, $k_\tau$ =
`wing_twist_rate_gain` [s], $p$ = `wing_twist_span_exponent`, $\tau_{max}$ =
`wing_max_dynamic_twist`.  On the downstroke ($\dot\phi<0$) the leading edge goes down, the lift
vector tilts forward: this is where the thrust comes from.  With $k_\tau = 0$ a flat plate
flapping about a hinge parallel to the flight direction produces almost no thrust.

The law ties the twist to the flap rate only, not to the air load, so it suits one combination of
speed and frequency.  In free flight the bird flies level for $k_\tau$ between 0.030 and 0.034 s
(default 0.032 s): with less twist the outer wing stalls on every downstroke, the lift drops and
the bird starts to rock in roll; with more the wing is feathered so far that the drive runs out
of frequency (9.9 Hz at 0.038 s).  A real skin twists more when it carries more - that is what
the membrane option below models.

The strip forces and their moments are summed to one force at the link origin plus one torque
about it, and applied **to the link that carries the surface** (wing link or tail link), never to
the body.

**Membrane wing (option `membrane_enabled`).**  The wings of the 3-D model are a skin on a
leading-edge spar with a root rib and two diagonal battens.  With the option on, each wing strip
carries a camber state and each wing a twist state (`SurfaceState`):

- *Camber.*  A skin strip of free length $l = \kappa c$ (`membrane_free_chord_fraction`) under
  the pressure difference $p = N/(c\,\Delta r)$ takes the camber ratio $e$ that solves

  $$8\,e\,\Big(T_0 + E h\,\max\big(0,\ \tfrac{8}{3}e^2 - \lambda\big)\Big) = |p|\,l$$

  ($T_0$ = `membrane_pretension`, $E h$ = `membrane_stiffness`, $\lambda$ = `membrane_slack`).
  Without pretension and slack this is $e = 0.3606\,(p\,l/(E h))^{1/3}$, the scaling measured on
  compliant membrane wings.  The camber follows the sign of the load with the lag
  `membrane_camber_time_constant`; a slack skin therefore flips at every stroke reversal.
  A camber $f/c = \kappa e$ shifts the zero-lift angle by $-2 f/c$ (thin-aerofoil theory),
  raises the stall angle by `membrane_stall_gain` $\cdot |f/c|$ and adds the nose-down couple
  $-\pi\,(f/c)\,q\,c^2\,\Delta r$ of a cambered section.
- *Twist.*  One torsional mode per wing, shape $\eta^{\,p}$, amplitude $\Theta$ (tip twist,
  nose up positive).  Its generalised moment about the spar collects, for every strip, the
  normal force at its centre of pressure, the camber couple, the added-mass reaction and the
  inertia of the skin (`membrane_areal_mass`) at mid-chord:

  $$\bar M = \sum_i \eta_i^{\,p}\,\Big(-N_i\,x_{cp,i} + M_{camber,i} + (m_{a,i} + \mu\,c_i\Delta r_i)\,a_{n,i}\,\tfrac{c_i}{2}\Big),
  \qquad \tau_\theta\,\dot\Theta = C_\theta\,\bar M - \Theta$$

  ($C_\theta$ = `membrane_twist_compliance`, $\tau_\theta$ = `membrane_twist_time_constant`).
  An upward load twists the wing nose-down, so the wing washes out in a glide and feathers on
  both strokes when flapping; this replaces the kinematic law $k_\tau\,\eta^{\,p}\,\dot\phi$.
  The lag is also what keeps the explicit load-twist loop stable.

With the option off (the default) the wing is the rigid plate with the kinematic twist law
described above.

**Unsteady lift (option `unsteady_lift_enabled`).**  The circulation of a strip does not follow
a change of the angle of attack at once.  Each strip keeps up to two lag states $X_j$; per step
of $\Delta s = 2V\Delta t/c$ semi-chords travelled

$$X_j \leftarrow X_j\,e^{-b_j\Delta s} + A_j\,\Delta\alpha\,e^{-b_j\Delta s/2},\qquad
\alpha_{eff} = \alpha - X_1 - X_2$$

and the polar is evaluated at $\alpha_{eff}$.  For harmonic motion this is the lift deficiency
function $C(k) = 1 - \sum_j A_j\,ik/(ik+b_j)$ with $k = \omega c/(2V)$: Theodorsen's function
for R. T. Jones' pair $(0.165,\,0.0455),\ (0.335,\,0.3)$, and the finite-wing form of
DeLaurier's ornithopter model for the single term $A_1 = 0.5\,AR/(2.32+AR)$,
$b_1 = 0.181 + 0.772/AR$ (the default, 0.395 and 0.270 for the aspect ratio 8.7 of bird2).

## 3. Section polar (`airfoil.cpp`)

Valid for every angle of attack, because a flapping strip can meet the air from any direction.

- Attached: potential lift $C_{L,p} = a\,(\alpha-\alpha_0)$ and $C_D = C_{D0} + k\,C_{L,p}^2$,
  less the part of the leading-edge suction the section does not reach.  Potential flow puts the
  resultant normal to the wind: a force normal to the chord plus a suction force
  $C_{L,p}\sin\alpha$ along the chord, forwards.  A thin plate develops only the fraction
  $\eta_s$ of it (`wing_suction_efficiency`, `tail_suction_efficiency`; DeLaurier's
  leading-edge suction efficiency):

  $$C_L = C_{L,p}\,\big(1-(1-\eta_s)\sin^2\alpha\big),\qquad
  C_D = C_{D0} + k\,C_{L,p}^2 + (1-\eta_s)\,C_{L,p}\sin\alpha\cos\alpha$$

  $\eta_s = 1$ is the round-nosed section (pure lift), $\eta_s = 0$ the sharp flat plate
  (resultant normal to the chord, drag $C_L\tan\alpha$).
- Separated (flat plate): $C_N = C_{N,90}\sin\alpha$, so $C_L = C_N\cos\alpha$, $C_D = C_{D0} + C_N\sin\alpha$
- Blend: $s = \tfrac12\big(1+\tanh\frac{|\alpha-\alpha_0|-\alpha_{stall}}{\Delta\alpha}\big)$,
  coefficients $= (1-s)\,\text{attached} + s\,\text{separated}$

| | wing | tail |
|---|---|---|
| lift slope $a$ [1/rad] | 5.0 (Helmbold, aspect ratio about 8.7) | 2.6 (aspect ratio about 2) |
| stall angle / blend width | 14 deg / 4 deg | 18 deg / 5 deg |
| $C_{D0}$ | 0.025 | 0.02 |
| induced drag factor $k$ | 0.046 | 0.2 |
| $C_{N,90}$ | 1.8 | 1.6 |
| suction efficiency $\eta_s$ | 0.6 | 0 |

These are textbook values for thin plates at a Reynolds number of about $10^5$, not measurements
of this airframe.  $\eta_s$ of the wing is the least certain of them and the most influential:

| $\eta_s$ of the wing | wing $L/D$ at $C_L = 0.5$ | level flight on a mount at 10.5 m/s | weathercock slope: glide / flapping at that trim |
|---|---|---|---|
| 0.3 | 7.0 | 7.4 Hz, 15.5 W to the air | -0.01 / +0.08 N m/rad |
| 0.6 (default) | 8.8 | 6.4 Hz, 11.8 W | -0.07 / +0.04 N m/rad |
| 1.0 | 13.7 | 5.2 Hz, 8.0 W | -0.16 / -0.04 N m/rad |

(`results/sensitivity/`.)  
A skin behind a round spar that cambers under load lies between the flat plate and the
round-nosed section; 0.6 puts the lift-to-drag ratio of the wing where cambered plates are
measured at this Reynolds number.  More suction means more thrust for the same wingbeat, and
less weathercock stability, because the wing on the windward side of a dihedral pair then pulls
forward harder (section 9).

The blend between attached and separated flow is abrupt for a thin plate: the lift falls from
1.2 to about 0.6 across the stall.  Measured thin plates level off more gently, so the model
punishes a stalled downstroke harder than a real wing would (see section 11).

## 4. Tail, downwash and fuselage (`plugin_logic.cpp`, `AeroLogic`)

- Each tail half is a blade-element surface of its own (rigid plate, no passive twist), hinged at
  `joint_8` / `joint_10`.  Deflecting both halves together is the elevator; deflecting them in
  opposite directions gives a rolling moment.
- The tail flies in the downwash of the wings: the air at the tail is turned down by
  $\varepsilon = k_\varepsilon\,C_{L,wing}$ with $k_\varepsilon$ = `downwash_factor`
  (0.073, about $2/(\pi\,AR)$), lagged by `downwash_time_constant` (0.05 s).  $C_{L,wing}$ is the
  instantaneous wing lift divided by $\tfrac12\rho V^2 S$.
- Fuselage drag: $F_i = -\tfrac12\rho\,|\mathbf{V}|\,(C_DA)_i\,V_i$ along the body axes with
  `body_drag_area` (x and z only by default), acting at `body_drag_point`.
- Fuselage side force: the fuselage is a flat plate in the plane of symmetry.  Its side view,
  measured on the meshes, is cut into slices of length $\Delta x$ and height $h_i$.  Each slice
  sees its own axial flow $u_i$ and cross-flow $v_i$ (yaw rate included) and carries

  $$F_{y,i} = -\tfrac12\rho\,h_i\,\Delta x\,\big(K_p\,|u_i|\,v_i + K_v\,v_i\,|v_i|\big)$$

  ($K_p$ = `keel_potential_factor`, the attached slender-plate part; $K_v$ = `keel_vortex_factor`,
  the cross-flow part; together the form $K_p\sin\beta\cos\beta + K_v\sin^2\beta$).  Side
  area behind the centre of mass makes the bird turn its nose into a sideslip, side area ahead
  of it - the head - does the opposite.
- Fin (option): `fin_area` $> 0$ adds a flat vertical plate of span `fin_height` at
  `fin_position` (default: on top of the rear fuselage, 0.21 m behind the centre of mass).  Its side
  force is $-\tfrac12\rho\,S_f\,(a_f\,|u|\,v + C_{D,c}\,v\,|v|)$ with the Helmbold slope $a_f$
  of its aspect ratio.  The 3-D model has no fin and the default is none; section 9 shows what
  one changes.
- Head (option): with `head_max_deflection` $> 0$ the slices ahead of `head_hinge_x` are turned
  about a vertical hinge by a servo (first-order lag `head_time_constant`).  The command is the
  topic `/bird2/head` plus `head_roll_mix` times the roll stick.  The 3-D model has no such
  hinge; the default is a fixed head.

**Lift and thrust** as reported on the topics and in the CSV files are the components of the total
aerodynamic force normal to and along the flight path in the plane of symmetry.  The cycle
averages are time-weighted means over exactly one wingbeat (one crank revolution reported by the
drive; without a drive, one period of the measured flap angle; with the wings at rest, 1 s).

## 5. Flapping drive (`drive.cpp`, `crank_rocker.cpp`)

Battery, DC motor, gearbox, crank, two pushrods, wing levers.  The crank angle $\psi$ is a state
of the model.

**Motor** (steady-state electrical equation, inductance neglected), seen from the crank with gear
ratio $N$ and efficiency $\eta_g$:

$$i = \frac{U - k_t N\dot\psi}{R}\ (\ge 0,\ \le i_{max}),\qquad
T_{motor} = k_t\, i,\qquad T_{crank} = N\,\eta_g^{\pm1}\,\big(k_t i - k_t i_0\tanh(N\dot\psi/5)\big)$$

**Crank-rocker.**  Crank radius $r$, pushrod $l$, wing lever $a$, distance crank shaft to wing
hinge $d$.  `CrankRocker::designSymmetric` chooses $l$ and $d$ so that the lever swings
$\pm A$ (`flap_amplitude`, 0.35 rad as in the original controller) about the position
perpendicular to the ground link:

$$l\,r = a\,d\,\sin A,\qquad l^2 + r^2 = d^2 + a^2$$

The library designs from the two lengths the airframe fixes, the lever $a$ = 16 mm
(`rocker_length`) and the distance $d$ = 33.65 mm (`hinge_distance`): then
$l \pm r = \sqrt{a^2 + d^2 \pm 2 a d \sin A}$, which is a valid crank-rocker for every stroke.
The default stroke gives $r$ = 5 mm and $l$ = 36.92 mm; a smaller stroke simply needs a smaller
crank radius.  The mechanism gives the wing angle $\phi_d(\psi)$ and the kinematic ratio
$n(\psi) = d\phi_d/d\psi$.

**Pushrods.**  Each wing is tied to the crank by a stiff spring-damper (pushrod and lever
compliance) instead of a rigid constraint, so the simulator integrates the wing as an ordinary
torque-driven joint:

$$T_{wing} = k_c\,(\phi_d - \phi) + c_c\,(n\dot\psi - \dot\phi)\quad(\text{limited to } \pm T_{c,max})$$

$k_c$ = `coupling_stiffness` (150 N m/rad), $c_c$ = `coupling_damping` (0.6 N m s/rad).  This
stiff law acts on the *mean* of the two wing angles.  A *difference* between the wings (one up,
one down) is held by a softer pair, `differential_stiffness` (20 N m/rad) and
`differential_damping` (0.02 N m s/rad): that motion works against the roll inertia of the
fuselage alone ($5.8\cdot10^{-5}$ kg m$^2$, a fiftieth of the wings'), and with the full pushrod
stiffness it is a 370 Hz mode that no 1 ms explicit step can integrate - the free-flying bird
diverged within a quarter of a second.  The softer values keep the mode near 130 Hz with a
damping ratio of 0.4; the largest asymmetric air load changes the wing difference by less than
0.3 degrees.  The torques go to the two wing joints.  Their reaction loads the crank:

$$J\,\ddot\psi = T_{crank} - b\,\dot\psi - n(\psi)\,(T_{left} + T_{right}),\qquad J = J_{crank} + N^2 J_{rotor}$$

So the motor feels the inertia of the wings and the aerodynamic hinge moments, and the motor
torque varies over the wingbeat.  It is logged inside each wingbeat (`torque_trace_csv`) and as
mean / rms / peak per wingbeat.

**Speed controller.**  The commanded flapping frequency (slew-limited, `frequency_slew`) is
turned into a crank-speed reference; the motor voltage is a back-EMF feed-forward plus a PI
controller on the crank speed, limited to 0 .. supply voltage, with anti-windup.

The default drive is a 3S pack (`motor_supply_voltage` 11.1 V) on a 1740 rpm/V motor with a 20:1
gearbox, good for `max_frequency` = 10 Hz under load.  Level flight needs about 8 Hz (section 8).
A 2S pack reaches 8.5 Hz at most with this gearing (on the mount at cruise speed: 7.7 Hz when
8 Hz is asked for, 8.2 Hz for 9, 8.5 Hz for 10).  That is enough to fly level and to turn, but it
leaves no reserve: the climb after a height step of 3 m takes about twice as long, and the higher
frequencies of faster flight are out of reach.

## 6. Controllers

| Controller | Measures | Acts on | Law |
|---|---|---|---|
| height (`FlappingLogic`) | body height and climb rate, low-pass `height_filter_time` | flapping frequency | $f = f_{trim} + \mathrm{PID}(h_{set}-h,\ \dot h - \dot h_{cmd}) + k_{ff}\,\dot h_{cmd}$, limited to 0 .. `max_frequency`; $\dot h_{cmd}$ = 0 unless the pitch stick commands a climb (below) |
| pitch (`TailAxisLogic`, pitch) | nose-up angle, pitch rate about body y, airspeed along the nose | both tail halves together | $\delta_e = \delta_{trim} + \mathrm{PID}(\theta_{set}-\theta,\ \dot\theta)$, limited to $\pm$`max_deflection` |
| roll (`TailAxisLogic`, roll) | bank angle, roll rate about body x | tail halves in opposite directions | $\delta_d = \mathrm{PID}(\varphi_{set}-\varphi,\ \dot\varphi)$ |

All three use the same PID: derivative on the measured rate (no derivative kick), conditional
integration against wind-up.

**Pitch axis: attitude with speed hold.**  The setpoint is

$$\theta_{set} = \theta_{trim} + \text{stick}\cdot\text{range}
+ \operatorname{clamp}\big(k_V\,(V - V_{ref}),\ \pm\Delta\theta_{max}\big)$$

with $\theta_{trim}$ = `trim_setpoint`, $V_{ref}$ = `speed_reference` (10.5 m/s), $k_V$ =
`speed_gain` (0.05 rad s/m), $\Delta\theta_{max}$ = `speed_range`, lagged by
`speed_filter_time`.  $V$ is the speed along the nose relative to the air (`wind` is subtracted).
A bird that flies too slowly lowers its nose and one that flies too fast raises it, so the tail
holds the speed and the flapping frequency decides between climb and descent.  With a pure
attitude hold (`speed_gain` 0) the bird also flies level from its trim, but nothing protects its
speed, and the level-flight window is narrow (section 8):

- a pitch stick held back by 2.3 degrees slows it to 9 m/s within 3 s; the outer wing then
  stalls on the downstroke, the bird rocks in roll (more than 40 degrees) and sinks at about
  1 m/s with the drive at its limit.  With the speed hold the same stick costs 0.5 m/s and no
  height;
- after a height step the extra thrust goes into speed (11.9 m/s) instead of climb: 3 m take
  12 s instead of 6 s;
- with the motor off the nose has to come down by itself for the bird to keep flying speed.

The correction is zero below half the reference speed, so it does not act during the launch.

$\delta_{trim}$ = `trim_deflection` is the elevator of level flight; the loop works around it
instead of waiting for its integrator.  The trim values are those of the level-flight trim of
section 8 (`ornithopter_cli trim`).

**Stick.**  Full pitch stick moves the attitude setpoint by `stick_range` (2.3 degrees).  With the
speed hold in the loop the bird settles about 0.5 m/s slower with the nose 0.7 degrees higher
(stick back) or 0.6 m/s faster with the nose slightly lower (stick forward), and keeps its
height.  The roll stick commands a bank angle of up to 20 degrees.

**Stick and height.**  A pilot who pulls the stick expects to climb, and the pitch axis alone
cannot deliver that: the speed window is 1 m/s wide, so there is no speed to trade, and climbing
takes power.  While the height is held, the flapping controller therefore reads the same stick
as a climb-rate command $\dot h_{cmd}$ = stick x `height_climb_rate_up` (0.8 m/s) or stick x
`height_climb_rate_down` (0.8 m/s):

- the height to hold is set to the height the bird has, so the proportional and integral parts
  rest and nothing winds up;
- the damping term works on $\dot h - \dot h_{cmd}$ instead of $\dot h$;
- the frequency that belongs to the rate is added directly, $k_{ff}$ = `height_climb_feedforward`
  = 2.5 Hz per m/s.  It comes from flights in Gazebo (`results/gazebo/summary.txt`): level flight
  at 7.93 Hz, a climb of 0.25 m/s at 8.5 Hz and of 0.74 m/s at 10 Hz;
- the commanded rate follows the stick at `height_climb_slew` (1.5 m/s^2), when it is pulled
  and when it is let go;
- a commanded descent is limited to (height - `height_descent_floor`) / 1.5 s, so it levels out
  at the floor (1.0 m) instead of ending on the ground: the bird has no undercarriage, and in
  the first Gazebo flights the descents flown with the frequency set by hand ended there;
- when the command is back at zero the height to hold becomes $h + \dot h\,t_{lead}$
  (`height_capture_lead`, 0.5 s): where the bird comes to rest, about a metre after the stick
  was let go.

Full back stick asks for about what the drive has, so the climb is flown at or near the 10 Hz
ceiling: 0.7 to 0.9 m/s, 4 to 5 degrees of flight path.  That is the limit of this airframe with
its 3S drive, not of the controller.  The pitch axis adds its 2.3 degrees of nose-up at the same
moment; without it the bird first runs up to 11.5 m/s, where level flight itself costs more.
Without height hold (frequency set by hand) the flapping controller ignores the stick.

This part has been built and flown in ROS 2 Jazzy + Gazebo Harmonic: with the stick held back for
14 s the drive went to its 10 Hz ceiling and the bird climbed 0.64 m/s at 11.4 m/s and 39 W, and
left alone afterwards it held its height within 0.01 m (`results/gazebo/summary.txt`).  Three
unit tests cover its arithmetic; the slew and the lead were chosen with a one-line model of the
climb response fitted to the height step flight of the built-in simulator (0.6 s delay, 0.35 s
lag).  The same flight in the built-in simulator (`ornithopter_cli fly --climb-stick 1
--climb-from 15 --climb-to 22`) has not been run yet.

The tail commands go through a servo model (slew-rate limit, then a position servo with
stiffness, damping and torque limit) that produces **torques on the tail joints**.  The attitude
of the bird changes only through the aerodynamic force of the deflected tail.  No controller
applies a torque to the body or sets a pose or a velocity.

## 7. Start and launch assist

The explicit "start" command places the bird at `start_position` with `start_pitch_up`, at rest.
For `launch_duration` (1.0 s) a uniform acceleration field (the same acceleration for every link,
so no joint is loaded) brings it to `launch_speed` (10.5 m/s) and carries its weight - a hand or
catapult launch, long enough for the drive to reach its frequency.  Start attitude, launch speed,
trim elevator and trim frequency are those of level flight, so the bird leaves the launch in
equilibrium: it stays within 0.5 m of the start height (0.45 m up while it is carried, 0.13 m
below afterwards).  This replaces the original `SetLinearVel` calls;
it is the only place where the model receives a non-aerodynamic external force.

## 8. Level flight: trim, envelope and what free flight costs (`levelFlightTrim`)

`levelFlightTrim()` finds, for one flight speed, the attitude, the flapping frequency and the
elevator at which the cycle-averaged lift carries the weight, the cycle-averaged thrust balances
the drag and the cycle-averaged pitching moment is zero (Newton iteration on the three unknowns,
wings flapping as prescribed).  `ornithopter_cli trim` tabulates it over speed - the power curve
of the bird - together with the sideslip derivatives of section 9:

| speed [m/s] | pitch [deg] | frequency [Hz] | elevator [deg] | aerodynamic power [W] | Strouhal number |
|---|---|---|---|---|---|
| 9.0 | - | - | - | - | no level flight: drag wins at 10 Hz |
| 9.5 | 9.5 | 8.3 | 9.8 | 14.9 | 0.33 |
| 10.0 | 6.9 | 6.9 | 6.1 | 12.2 | 0.26 |
| 10.5 | 5.6 | 6.4 | 4.6 | 11.8 | 0.23 |
| 11.0 | 4.9 | 6.4 | 3.8 | 12.2 | 0.22 |
| 12.0 | 4.0 | 7.0 | 3.0 | 13.6 | 0.22 |
| 13.0 | 3.4 | 8.0 | 2.6 | 15.6 | 0.24 |
| 14.0 | 3.0 | 9.8 | 2.4 | 18.1 | 0.27 |

Level flight exists from 9.5 to 14 m/s.  Below it the wing would have to work beyond its stall on
every downstroke; above it the drag outgrows what 10 Hz can deliver.  The least power is needed
at 10.5 m/s, which is the cruise speed the defaults are set for (launch speed, start attitude,
`trim_setpoint`, `trim_deflection`, `speed_reference`).

**Free flight needs more than the table says.**  The table holds the body on its path, as a
wind-tunnel mount would.  The free bird answers every wingbeat: the wings are 10 % of the mass
and their centres of mass lie 0.22 m out, so the fuselage heaves against them (about 7 mm) and
pitches by about 2 degrees at the wingbeat frequency.  Both take away part of the stroke the wing
makes through the air.  At 10.5 m/s the mounted bird is in equilibrium at 6.4 Hz; the free bird
needs 7.9 Hz and 26 W of electrical power.  `height_trim_frequency` is therefore 7.8 Hz, and
the drive sweep of Step 7 (body on a mount) and the free-flight log are two different curves.

## 9. Sideslip: dihedral, weathercock stability, fin and glide

`lateralStability()` (glide) and `lateralStabilityFlapping()` (cycle averages while flapping) give
the side force, the yawing moment and the rolling moment per radian of sideslip.

- The wings carry 5.8 degrees of dihedral at mid stroke: the rolling moment slope is large
  (about +1 N m/rad at cruise, away from the slip), compared with about 0.2 N m per radian of
  differential tail deflection.  The bank angle of this bird follows its sideslip far more than
  its tail; the roll loop trims, it cannot overpower.
- The only vertical surface is the fuselage plate, and its side area is centred 4 cm behind the
  centre of mass.  Against it works the wing: with leading-edge suction, and with thrust that
  grows with the angle of attack, the windward wing of a dihedral pair pulls forward harder and
  turns the nose out of the wind.  In the glide the weathercock slope is negative (-0.07 N m/rad
  at cruise speed).  While flapping at the level-flight trim it is +0.09 N m/rad at 10 m/s,
  +0.04 at 10.5 m/s, zero at 11 m/s and -0.06 at 12 m/s.
- In powered flight at the cruise speed this is enough: with the roll loop the bird holds its
  wings level within 0.1 degrees, banks to 26 degrees at full roll stick and turns at
  21 degrees per second while holding its height within 0.3 m.
- In the glide it is not.  With the motor off the lift pushes the free-wheeling wings to the top
  of their stroke (26 degrees of dihedral), and within 3 s the bird is in a spiral that the tail
  cannot stop.  A fin of 40 cm^2 or more (`fin_area`) keeps the glide under control: 8 m/s, sink
  rate 1.8 m/s, glide ratio 4.3, in a steady turn of 15 degrees of bank.  The fin is not part of
  the 3-D model and is off by default; it is the smallest change that makes the airframe
  glide, and it is a plate that can be glued onto the fuselage plate.
- A steerable head (`head_max_deflection`, also not in the 3-D model) is a rudder ahead of the
  centre of mass: 20 degrees of head turn the bird by 2 degrees per second with the wings
  held level within 2 degrees.  Together with the tail it adds about a tenth to the turn rate.

## 10. Test simulator (`multibody.cpp`, `flight_sim.cpp`)

For tests and tools on a PC without Gazebo, the library contains the equations of motion of the
same topology: a free-floating body with four revolute children.  The mass matrix is assembled
numerically from the Newton-Euler equations and solved for the 6 + 4 accelerations; integration is
semi-implicit Euler with the 1 ms step of the Gazebo worlds.  Every step ends with the exact
momentum balance of the whole bird: linear and angular momentum change by (external force,
external moment) times the step, so joint torques, joint damping and end stops can never push
the bird as a whole or move its centre of mass.  It takes the same inputs a plugin
produces (a wrench per link, a torque per joint) and returns the same outputs a plugin reads
(link poses and velocities), so `FlightSim` calls `AeroLogic`, `FlappingLogic` and
`TailAxisLogic` exactly as the plugins do.  It is not a replacement for Gazebo (no contacts, no
ground).

## 11. What this model is not

- Quasi-steady by default: no wake, no leading-edge vortex, no wing-wing or wing-body
  interference beyond the simple downwash at the tail.  The lag of the lift behind the angle of
  attack is an option (`unsteady_lift_enabled`).
- The wing is rigid with a prescribed twist law by default.  The membrane option is a reduced
  model (one camber state per strip, one twist mode per wing), not a structural solution of the
  skin, spars and battens.
- The stall of the section is abrupt and the twist law does not adapt to the load.  Together they
  make the window of level flight narrow: 9.5 to 14 m/s, twist gain 0.030 to 0.034 s.  A real
  skin that yields under load will have a wider one; the lower edge of the window should be read
  as pessimistic.
- Polar, suction efficiency, twist gain, drag areas, motor and linkage data are engineering
  estimates.  Nothing was measured on hardware.  The comparison with the old lift table (see
  `REPORT.md`) shows how far the estimates are from the numbers the original author used.
- The lateral results of section 9 depend on the same estimates.  That the finless airframe is
  marginal in yaw is a statement of this model, to be checked on the real bird.
