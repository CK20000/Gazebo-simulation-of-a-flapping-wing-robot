# Wing design for bird3

The study tried any section, single and multi-link (jointed) wings, and the wing-twist mechanisms near the
hinge seen on Festo's birds.  `tools/wing_study.py` flew every option in the simulator on bird3 (full physics, 10.5 m/s,
results in `results/wing_study/summary.md`): first a level-flight trim with prescribed flapping, then 30 s of free
flight with all controllers at the matched speed.

## Sections

| section | trim f [Hz] | aero power [W] | free flight P el [W] |
|---|---:|---:|---:|
| flat membrane (bird2's, baseline) | 5.24 | 6.36 | 13.29 |
| **cambered plate 4 %** | 4.76 | 4.90 | **12.16 (-8.5 %)** |
| thin low-Re airfoil (6 % thick, 3 % camber, rounded nose) | 4.48 | 4.15 | 10.46 (-21 %) |
| compliant membrane (cambers under load) | 5.73 | 11.70 | 18.93 |

The thin airfoil is best aerodynamically but needs a built-up or moulded wing (ribs or foam core, skin) that weighs
more and breaks in a crash.  The **4 % cambered plate** is what a membrane on cambered battens gives, so the CAD wing
(`tools/freecad/build_wings_tail.py` ([bird3 design repository](https://github.com/CK20000/bird3-ornithopter-design))) uses four laminated carbon battens with 4 % camber (flat at the root where the
wing pivots, ramped out) and the simulator uses the cambered-plate polar ($\alpha_{0L} = -0.08$ rad,
$c_{d0} = 0.022$, stall at 12 deg).  A compliant (unbattened) membrane that cambers under load costs power on a
flapping wing: it cambers the wrong way on the upstroke.

## Feathering (wing twist)

| variant | free flight P el [W] |
|---|---:|
| rigid wing (no twist) | 27.18 |
| linear passive feathering 0.032 rad per rad/s (membrane, baseline) | 13.29 |
| linear feathering 0.045 / 0.06 | no level flight (too much twist, the wing unloads) |
| root feathering 0.02 (whole wing pitches at the root, uniform) | 17.64 |

Passive spanwise twist of the membrane wing (a stiff leading-edge spar, a free trailing edge) halves the power
against a rigid wing; more twist is not better.  A powered or sprung pitch joint at the wing root (whole-wing
feathering) is worse than the passive membrane twist and adds a mechanism.  bird3 therefore uses **no active twist
mechanism**: the leading-edge spar with battens and a membrane twists passively.  This also keeps clear of the
patented active-torsion designs (`docs/patents_prescreen.md` ([bird3 design repository](https://github.com/CK20000/bird3-ornithopter-design))).

## Jointed (two-panel) wings

| variant | free flight P el [W] | pushrod peak [N] |
|---|---:|---:|
| one-piece wing (baseline, 0.5 ms step) | 13.25 | 47 |
| two panels, passive hand hinge 0.3 N m/rad | 15.41 | 56 |
| two panels, hand hinge 0.8 N m/rad | 14.19 | 49 |
| two panels, hand hinge 2.0 N m/rad | 13.64 | 45 |
| two panels, one-way hinge (stop on the downstroke, folds on the upstroke) 0.8 N m/rad | 13.61 | 49 |

A passive hand hinge does not pay at bird3's size and frequency: the soft ones cost power, the stiff ones behave like
the one-piece wing.  A driven hand joint (a second linkage) could, but adds mass and a mechanism; it is left for a
later version.  The simulator supports both (a second revolute joint with `spring_stiffness`, its own surface; the
one-way hinge with joint limits); jointed wings need a 0.5 ms time step (`ornithopter_cli info` says so).

## The bird3 wing as built

* 5/3 mm pultruded carbon tube spar to r = 400 mm, 3 mm rod to the tip (550 mm), in the PA66-GF30 spar socket on the
  rocker; the membrane is sewn as a sleeve round the spar.
* **Two-point root**: besides the spar socket, a straight 3 mm root rib from the leading edge to the trailing edge ends
  in an eye in a rear knuckle on the hinge-line longeron (a PA12 hub on a polymer bush, on the same axis as the
  rocker).  The chordwise load of the wing (its centre of mass and lift act behind the spar) is taken as a couple
  between the socket and the knuckle (4 N cruise, 17 N climb peak) instead of twisting the socket, following the
  observation that a single hinge makes the wing twist.
* Four battens at r = 135 / 240 / 345 / 450 mm, laminated carbon 1 x 2 mm, 4 % camber; ripstop membrane 50 g/m^2.
* 18.2 g per wing (CAD), centre of mass at 26 % of the root chord behind the leading edge (the spar is the heaviest
  part), inertia about the hinge 1.26e-3 kg m^2.
* Wing sweep check in CAD (-16 .. +24 deg): >= 7.2 mm to the frame.

Not verified: the membrane's real camber under load and its flutter at 6-11 Hz, the batten bond, and the polars
themselves (model values from thin-plate theory and the literature, not measured).
