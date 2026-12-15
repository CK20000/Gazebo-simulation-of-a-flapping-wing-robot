# Bird3 single-surface campaign · assumptions and sources

**Status:** Owner-approved model choices and explicitly identified engineering estimates for a numerical study. None of the tensions below is a measured rigging setting. Do not use them as a physical assembly specification.

## 1. Tension selection

The short-span load path matters. Flight-line pull, fabric breaking load and tension in a wing's thin trailing cord are not interchangeable. The V4 records identify the construction and call for future measurements; they do not give installed pretension. The following estimates set a reproducible baseline, not a fitted material model.

| Quantity | Value used | Why / evidence |
|---|---:|---|
| Chordwise fabric resultant | 18 N/m | A common value across the three cuts, scaled to the dynamic pressure and reference chord of the actual case. |
| Spanwise fabric resultant | 18 N/m | Equal initial tension is a neutral modeling choice in the absence of grain-specific preload measurements, not evidence of isotropic cloth. |
| Leech-line tension | 4.5 N | Constant preload approximation from transverse cable equilibrium over a representative bay. This is a **force**, not a membrane force per unit width. |
| Sheet thickness | 0.10 mm | Owner instruction; the earlier 0.06 mm bar idealization is not used. |
| Effective stiffness | E = 1,500 MPa; G = 500 MPa | **Estimates** authorized from the modal study, not coupon measurements. Extensional and shear resultants use the specified thickness. No Poisson ratio is inferred. |
| Fabric inertia | 50 g/m² effective | V4 CAD mass convention includes an allowance for seams/thread. Do not add 31 g/m² bare mass a second time. No separate lumped mass was invented for the line, tape or folds. |

**Membrane scale.** Reference density and speed give

\[
q_\infty=\tfrac12\rho U^2=55.6053\ \mathrm{Pa},\qquad C_{\mathrm{tension}}=\frac{T_0}{q_\infty c}.
\]

Tiomkin and Jaworski use a fixed-tension, simply supported ideal membrane. Their equations (2.1)–(2.2) use the half chord as length scale; the discussion of figures 7–8 on manuscript p. 21 examines tension coefficients between 2 and 4. Choosing the lower end of this scale for the longest reference chord gives \(2q_\infty c_{05}=17.55\ \mathrm{N/m}\), rounded to \(18\ \mathrm{N/m}\). A common tension gives approximately 2.05, 2.71 and 4.21 on s05, s09 and s11. The shorter tip slice is slightly above that research range. This is a scale comparison only. The paper's idealized stability boundary cannot be applied as a safety or flutter limit for the curved, sewn and rib-supported wing.

**Line scale.** For a transverse load per length \(w\) and shallow deflection \(\delta\) over a bay of width \(b\), a uniformly loaded cable has horizontal force component

\[
H=\frac{wb^2}{8\delta}.
\]

For sizing only, take the chord tension as the in-plane transverse load on the line and choose a reference sag of 5% of a representative 100 mm bay. Then \(H=18(0.100)^2/[8(0.005)]=4.5\ \mathrm N\). With this estimate, the corresponding reference sags at the three nominal bay widths are approximately 5.51, 5.15 and 4.66 mm. These are an **order-of-magnitude estimate**, not offsets added to the CAD profile, predictions of loaded shape, or values from an Icarex datasheet. The outer bay terminates at the sail edge, not at an extra rib. The line is a constant-tension approximation, not a calibrated cord modulus.

**Stiffness scale.** The chosen material inputs give \(Eh=150{,}000\ \mathrm{N/m}\) and \(Gh=50{,}000\ \mathrm{N/m}\). The initial axial strain scale \(T_0/(Eh)=0.00012\) is small; the effective installed response can still be dominated by weave crimp, seams and slip. The CAD shape is a balanced, unloaded reference: the code subtracts the initial axial prestress contribution in that geometry. It does not attempt to flatten the unloaded curved sheet.

### Published sources and limits

1. S. Tiomkin and J. W. Jaworski, *Unsteady aerodynamic theory for membrane wings*, [open manuscript, version 2](https://arxiv.org/pdf/2204.01204v2), §2.1, equations (2.1)–(2.2), and p. 21, figures 7–8 discussion. Source of the nondimensional **scale**, not bird3 pretension data.
2. [Engineering ToolBox, *Cable Loads*](https://www.engineeringtoolbox.com/cable-loads-d_1816.html), uniformly distributed loading. Reference for the shallow-sag force relation. The reference sag and load estimate are choices here.
3. P. Rojratsirikul, Z. Wang and I. Gursul, [*Effect of pre-strain and excess length on unsteady fluid–structure interactions of membrane airfoils*](https://doi.org/10.1016/j.jfluidstructs.2010.01.005), *Journal of Fluids and Structures* (2010). Motivation for treating pretension as a sensitivity, not a universal number.
4. [ICAREX fabric information](https://www.icarex.nl/). Material-class context only; no working leech-line or cloth tension is inferred from tensile strength. The effective mass comes from the owner's design, not a replacement product catalogue.

## 2. Geometry compared with the design

| ID | r from hinge (mm) | Reference chord (mm) | Physical spar OD / ID (mm) | Wrapped OD (mm) | Axis to TE (mm) | CAD rise (mm) | Rib or end interval (mm) |
|---|---:|---:|---:|---:|---:|---:|---|
| s05 | 206.288 | 157.806 | 5 / 3 | 5.2 | 155.805 | 6.312 | 135–240 |
| s09 | 389.655 | 119.341 | 5 / 3 | 5.2 | 117.402 | 4.776 | 343.5–445 |
| s11 | 481.339 | 76.802 | 3 / 2 | 3.2 | 76.339 | 3.134 | 445–541.5, cloth end |

| Feature | Real design / source | Numerical representation and limitation |
|---|---|---|
| Sail | Owner: one upper ply; open lower side. | Fluid contacts the upper and lower **faces of the same 0.10 mm sheet**. No lower covering, artificial cavity or thick lens. Impermeable moving wall. |
| Carbon and sleeve | Main tube from 5 to 400 mm; tip tube from 375 to 550 mm. | s09 is in the overlap but still presents the main-tube diameter. The wetted cylindrical radius includes one cloth thickness, not a second tube. Sleeve and sheet are united at their geometric intersection. Sleeve rotation is a free generalized coordinate; contact and friction are not explicitly resolved. |
| Secondary member | The s05 cut intersects the 2 mm diagonal. | The exposed oblique section is 2.206 by 2.000 mm, centred 62.212 mm aft of the spar. It moves with the imposed frame. No rod is added at s09 or s11. |
| Ribs | Five PA12 ribs at 30.5, 135, 240, 343.5 and 445 mm. The junction itself is at 340 mm. | No rib lies on a sampled section. Use spanwise sine support between ribs and a quarter-sine approximation for the unsupported final cloth bay. The tip is not another rigid rib. |
| Cloth attachment | Segmented sleeves, bonded and laced top flanges. Double 5 mm hem, 0.4 mm line tied at rib tails and end nocks. | Sleeve turns; no sliding between the hem and line. The hem and cord share a displacement. The 0.4 mm cord is a structural restraint, not a separately meshed cylinder. Stitch, adhesive, fold and patch geometry are not resolved. |
| Camber | The CAD lower face of the fitted upper ply has approximately 4% camber. | Owner selected the CAD line as the unloaded equilibrium. Rise changes dynamically; no phase-dependent deflection is prescribed. Thickness is the CAD vertical offset. |
| Material | PC31-class ripstop polyester, nominal bare 31 g/m²; design allowance 50 g/m². | Use the effective mass and scalar estimated moduli. No separate directional coupon curve, physical damping, porosity, bending rigidity, seam creep or wrinkle contact law. Implicit stepping is numerically dissipative, not measured material damping. |
| Support and motion | The simulator prescribes passive pitch as a function of flap rate. | Prescribe the heave and pitch of the spar-centred frame. Solve an incremental cloth response relative to this frame, not a second imposed passive twist. The sleeve coordinate rotates relative to the driven spar. |
| Air and dimensional reduction | The simulator supplies density, nominal flight history and kinematics. | Retain the original viscosity convention \(1.46\times10^{-5}\ \mathrm{m^2/s}\) and laminar incompressible 2-D flow. Real transition, tip flow, spanwise convection and the full 3-D sail are not resolved. |
| OpenFOAM FSI | Loads must affect the shape during the stroke. | Four generalized coordinates, nonlinear extension and shear, geometric prestress, frame inertia and line force. Wet traction is projected at every PIMPLE outer correction, with MPI reductions. Uniform cut loading and approximate bay support replace a full 3-D cloth solve. |
| Comparison | bird3 has the optional membrane branch disabled, but wake, stall, pitch-rate and added-mass terms are enabled. | Compare to the pinned, unchanged model; do not use its inactive material defaults. A discrepancy is not automatically a stall correction. No earlier CFD force or state is an input. |

### Reference geometry and motion

Using aft coordinate \(x\) from the spar axis and normal coordinate \(y\), the prescribed CAD lower face is \(y=R+4f(x/L)(1-x/L)\) before the sleeve overlap is trimmed. \(R\) is the bare tube radius, \(f\) the CAD rise, and \(L\) the tabulated axis-to-TE run. The aerodynamic normalization uses the eight-midpoint strip reference, not the shorter run.

The kinematic fit uses 32 complete revolutions from 25.122327 to 29.994704 seconds of the archived assisted level flight. Six Fourier harmonics give approximately 0.00275° RMS residual. The original heave law is \(h=r\sin\beta+z_0\cos\beta\); the pitch law is \(\theta=\mathrm{clip}(0.032\eta\dot\beta,-0.6,0.6)\). Pitch is positive nose-up. The moving grid is pre-rotated at time zero. The inlet already includes the mean body incidence, so it must not be applied a second time.

### Design provenance

The V4 saved A3 airframe, its wing-generator definitions, the wing parts register and the acceptance note were used for geometry. The material estimates come from the V4 modal study, not its 0.06 mm bar thickness. The local owner's input register records the original project paths and hashes; the public snapshot has the airframe, simulation archive and C++ core fingerprints but no private source installation paths. No flightworthiness or physical hardware validation is implied.
