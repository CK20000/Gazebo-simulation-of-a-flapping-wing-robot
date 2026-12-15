# Bird3 · flexible single-surface wing in OpenFOAM

**Prepared for owner launch. Not run.** The six native OpenFOAM meshes passed initial geometry and topology checks. The v2412 motion extension compiled and linked. No solver, reference-model evaluation, mock simulation or short run was performed. A valid initial grid and a linked library do not establish dynamic stability, force convergence or agreement between grids. The stopped campaign supplied no results, checkpoints or initial flow fields.

![Actual unloaded meshes, rotated to the section frame](sections.png)

## What is modeled

One airtight, 0.10 mm upper sail leaves the underside open. `clothUpper` and `clothLower` are both wetted sides of **one** thin sheet, not two skins. The circular sleeve surrounds the bare 5 mm tube at s05 and s09 and the 3 mm tube at s11. The nominal wrapped diameters are 5.2 and 3.2 mm. The s05 cut includes the oblique Ø2 mm diagonal. The fabric starts at the unloaded CAD camber, not an arbitrary airfoil envelope. The sleeve is free to rotate; the hem and leech line share displacement without sliding.

The [input register and tension sources](INPUTS.md) distinguish owner instructions from estimates. This baseline uses **18 N/m chordwise, 18 N/m spanwise and 4.5 N leech tension**. These are engineering estimates, not measured rigging loads. The estimated moduli are **E = 1,500 MPa and G = 500 MPa**. The 50 g/m² effective fabric mass is the project's design allowance including seams and thread. The setup is a reduced model for a numerical comparison, not an experimental validation or hardware recommendation.

## Mesh evidence

The single layer of triangular prisms has empty front and back faces, a nominal 16-chord outer radius and a thickness of 0.1 reference chords in the empty direction. The near-wall geometry is newly generated for each resolution. There is a single connected fluid region in each mesh. The initial checks used OpenCFD v2412 `checkMesh -constant -allGeometry -allTopology`. The supporting record is [mesh-check.json](mesh-check.json).

| Native case | Freestream Re | Cells | Max non-orthogonality | Max skewness | Initial mesh |
|---|---:|---:|---:|---:|---|
| s05-coarse | 102,776 | 9,062 | 42.69° | 1.329 | Pass |
| s05-medium | 102,776 | 20,188 | 53.63° | 1.082 | Pass |
| s09-coarse | 77,724 | 7,041 | 42.68° | 1.330 | Pass |
| s09-medium | 77,724 | 15,899 | 53.49° | 1.081 | Pass |
| s11-coarse | 50,020 | 5,187 | 39.19° | 1.317 | Pass |
| s11-medium | 50,020 | 12,057 | 35.32° | 0.960 | Pass |

The parallel partition check is deferred to the owner's launch. These inspections do not certify the moving grid. Do not reuse results or the geometry of the earlier rigid lens.

## Tutorial · what the controller does

**1. Use the same kinematics.** The new input snapshot is based on the archived bird3 A3 assisted-level trajectory, 32 complete beats, 9.50868 m/s, 6.56764 Hz, 3.54414° incidence. Density is 1.23 kg/m³. Kinematic viscosity is the previous setup convention of 1.46 × 10⁻⁵ m²/s. Flow is incompressible and laminar. The airspeed and body incidence are held at their means, with the original Fourier flap waveform and rate-limited twist profile evaluated at each step. The spar axis is the motion datum. The measured-in-CAD section runs differ from the simulator reference chords; they are not rescaled to match the reference area.

**2. Couple the fluid and the sail.** The native `singleSail` motion extension uses pressure and tangential viscous traction from the moving wall patches. Opposed face normals produce the load across the ply. It projects those forces on a hem excursion, a symmetric bow, an antisymmetric bow and a sleeve roll arc, summed across MPI ranks. The 0.10 mm ply, mass, axial and shear stiffness, prestress, bay width and line tension enter a reduced virtual-work balance. The basis follows the actual support intervals. A quarter-wave represents the fabric beyond the final rib. The line still runs to its end tie. Release of axial compression approximates slack; there is no resolved fold/contact model, material hysteresis, independent cord elasticity or measured directional cloth law.

Within the same physical time step, each PIMPLE outer sweep updates the generalized coordinates from the evolving fluid load, displaces the mesh and reapplies moving-wall velocity. The physical-step history is frozen during the outer iterations. A numerical inertia preconditioner and under-relaxation act on the correction, not as a second physical mass. The extension saves displacements and velocities in every partition's checkpoint. Reconstructed foil coordinates, common structural state, field completeness, area and diagonal clearance are checked for restart or rejection. No deflection waveform is prescribed.

**3. Run one section at a time.** The controller uses one MPI rank per available WSL logical CPU, single-threaded numerical libraries, and no free CPU/RAM gate. It begins with s09 coarse, then s09 medium. Four PIMPLE outer sweeps and a Courant target of 2 are the initial settings. Adaptive controls can raise the target toward 5, increase outer sweeps to eight, adjust linear tolerances or reduce the step cap. Co is a target, not a guaranteed instantaneous bound. The first short interval is part of the owner's production calculation; no initial interval was run in preparation.

**4. Watch convergence.** The supervisor reads the native log every time step, writes a rolling assessment every 24 steps and records control changes in UTC and simulated time. It distinguishes numerical instability from an input, MPI or logging error. On numerical divergence it is designed to stop the active segment, reject untrusted later writes, restore the latest verified field and modal state and try safer controls. The automatic recovery limit is six corrective restarts. A machine crash is different: there is no automatic restart service. Controls change only at segment boundaries. The local web viewer refreshes every four seconds. It displays current solver progress, modal motion, coupling correction and the most recent complete native mesh write, with the geometry timestamp separate from the flow clock. It cannot operate the solver.

**5. Qualify only new beats.** Require two adjacent complete beats at the final settings; a control change or rollback resets eligibility. No sample from a straddling beat is included. The fixed phase clock has 360 bins. The relative RMS change in each force channel must be at most 5%, with a 0.02 denominator floor. Absolute mean discrepancies must not exceed 0.02 in lift and 0.01 in thrust. The first harmonic phase difference must stay within 5° when both amplitudes exceed 0.02. Each modal coordinate must also agree to 5% RMS, with a 0.5 mm scale floor. Nonvarying displacement is rejected. The coupling correction must meet 1 µm at p95 and 5 µm maximum over the pair. The controller stops for review if no pair qualifies within the 18-beat motion horizon.

**6. Select a mesh by force and motion, not by cell count.** Compare the two s09 phase-mean waveforms using the same force and modal criteria. Only when they agree does the controller adopt coarse for s05 and s11. If not, the controller stops with the retained evidence; it does not call the medium mesh converged without a finer comparison. This is a combined space/time comparison, not proof of asymptotic grid independence.

**7. Compare against the unchanged simulator.** The local owner bundle supplies an isolated, hash-pinned source snapshot. Only after the CFD is accepted does the controller build the external observer and generate new reference histories at 152 and 304 steps per beat. It checks the strip-force sum and compares coupled wake plus dynamic stall, uninduced native geometry, planar dynamic stall and planar static separation. All forces use the same freestream normalization and positive-up lift, positive-forward thrust convention. Total forces must agree with pressure plus viscous force and with cloth plus frame force. The analysis retains the two accepted physical times while remapping to the last two reference cycles without phase fitting.

The isolated dynamic-stall trials vary one lag at a time by ±10% or ±20%. Rank on s09 and assess the choice on withheld s05 and s11. A trial needs a 10% gain at training and 3% at each held-out station at both reference cadences, with no individual channel more than 2% worse. This produces a provisional recommendation, never an edit to the simulator. A 2-D slice cannot separately identify a finite-wing wake core, tip effects or a 3-D induced-velocity cap. Fabric uncertainty, transition, time step and boundaries need independent study before changing coefficients.

## Data and expected outputs

The six initial cases are under `cases/`. Control and geometry records are native OpenFOAM text, and the sources are editable. Inspect `progress.json`, `changes.jsonl`, each case's `history` directory and the stored MPI checkpoint states. A successful grid comparison produces `mesh-comparison.json`. With a matching source reference, successful analysis additionally produces `RECOMMENDATIONS.md`, phase tables, force plots, `results/scores.json`, `complete.json` and `bird3-single-results.zip`. These are **future** outputs, not supplied simulation results.

For a stopped calculation read the progress and error records first. Retain the working tree, especially after loss of power. Never relaunch over a tree with existing histories or a stale controller lock. The shareable tutorial intentionally excludes the private simulator checkout, compiled extension, machine-specific paths and previous CFD output.

## Open-source distribution

The public ZIP is a standalone case and controller source distribution. It includes the native meshes, signed-package hash pins, model adapter and evidence summary; no OpenFOAM installation or private simulator source is redistributed. For a separate installation use Ubuntu Noble amd64, Bash, Python 3.10+, NumPy, SciPy, Matplotlib, g++, dpkg, coreutils, util-linux, curl, ca-certificates, the Open MPI runtime and shared libraries listed in the launcher. In a new extraction the private runtime installer is `bash foam.sh install`. For a native campaign in that extraction use `bash foam.sh python3 -B -u campaign.py`. The motion library builds from pinned v2412 headers if absent. An unmodified matching `reference/ornithopter-v3` source tree is needed for the optional simulator analysis. Without it the public controller stops after recording the CFD evidence. The owner bundle already has the source pin and private runtime access.

Original case and Python tools are Apache-2.0. The native OpenFOAM extension and its build tooling are GPL-3.0-or-later. See the included licences and notice. Do not publish the local owner bundle. OpenFOAM and MPI remain separate upstream products.
