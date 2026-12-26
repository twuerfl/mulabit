# Stick model and normal modes (ROADMAP step 7)

`mulabit project modes` and the run JSON section `modes` give the normal
modes of the aircraft as a **stick model**: straight beams along the
elastic axes of wing, horizontal tail and fuselage with the stiffness of
the computed cross sections, the mass distribution of a mass case, point
masses, rigid junctions; free-free (6 rigid-body modes) or a half model
with symmetric/antisymmetric conditions on the plane y = 0. Code:
`mulabit_core::modal` (element, assembly, solver, BDF export) and
`mulabit_core::project::modes` (generation from the project,
classification, report).

The eigen solver is the rust-fea dense solver
(`fea_linalg::eigen::DenseEigen`, faer backend; the same backend as the
buckling analysis, docs/BUCKLING.md "Dependency"): K and M reduced to
the independent DOFs, `K x = λ M x` with a negative shift, Cholesky of
`K − σM`, symmetric eigen decomposition, Rayleigh-quotient refinement.

A root counts as a rigid-body motion when its own strain energy is round-off
(library version since 2026-12-15); elastic modes near zero keep their shapes.
Checked by `short_element_does_not_mix_elastic_and_rigid_body_modes`.

## Element

Straight 3D beam, 12 DOF (u, v, w, θx, θy, θz at both ends, global axes
after the transformation; local x along the beam, local z = the component
of the "up" vector normal to it, y = z × x).

* **Stiffness**: EA, GJ, Hermite bending in both planes (EI_w for the
  deflection w along local z, EI_v for v along local y), optional
  transverse shear flexibility (Timoshenko shear parameter
  φ = 12 EI/(kGA L²)) and the product EI_12 = ∫E y z dA (bending of both
  planes coupled, `coupled_bending`: exact flexibility of the prismatic
  Timoshenko cantilever with D = [[EI_w, EI_12], [EI_12, EI_v]] and
  S = diag(1/kGA_w, 1/kGA_v), inverted, end A by equilibrium; without
  EI_12 the Hermite matrices; D must be positive definite, else the
  model error "Biegesteifigkeitsmatrix … nicht positiv definit"). Ported from
  rust-fea `crates/fea-elements/src/bar.rs` (`hermite`, `local_k`, MIT OR
  Apache-2.0, commit bf49d5aa98bd001afb49e71531eab4009ae1b53e; provenance
  comment in `modal/beam.rs`); Przemieniecki, *Theory of Matrix
  Structural Analysis* (1968) §5.4. The stiffness uses the mean of the two
  end sections.
* **Consistent mass** (default): kinetic energy of the section mass
  centre at (e_y, e_z) from the elastic axis, moving rigidly with the
  section — u_c = u − e_y θz + e_z θy, v_c = v − e_z θx,
  w_c = w + e_y θx — plus the torsional inertia I_c about the mass centre;
  u, θx linear, v, w cubic Hermite; mass, offsets and I_c linear along the
  element; 4-point Gauss (exact). Without offsets this is the classical
  m l/420 [156 22l 54 −13l …] matrix (Przemieniecki §11.3). The offset
  couples bending and torsion (a mass centre aft of the elastic axis
  lowers the coupled bending frequency — the classic flutter ingredient).
  Rotary inertia of bending is neglected (slender beams).
* **Lumped mass** (`--lumped`): each end carries half the element as a
  rigid point mass with the mean offset, the torsional inertia and the
  rotary inertia m (l/2)²/3 of the half element about the node (without
  it M would be singular in the bending rotations). Used for the BDF
  export.
* **Point mass** (CONM2-like): mass, offset from the node, inertia tensor
  about its own centre of gravity: M = [[m I, −m[r]×], [m[r]×,
  I_c − m[r]×[r]×]].
* **Rigid links** (RBE2-like, all six DOFs) and single-point constraints
  are eliminated: u = T q with u_s = u_m + θ_m × r, θ_s = θ_m; K_r =
  TᵀKT, M_r = TᵀMT.
* **Hinge links** (`HingeLink`, spherical: forces only): the hinged
  node follows the rigid-body translation of its master, u_s = u_m +
  θ_m × r (the master's rows of T, so the master may itself hang on a
  rigid link); all three rotations θ_s are independent DOFs of their own
  (no moment is transmitted). `HingeTranslation::Sliding` also frees the
  translation along the unit hinge axis e: u_s = u_m + θ_m × r + β e with
  an independent DOF β; `Free` keeps all translations of the node (a
  locked actuator between the hinges). `axis_rotation_locked` (a locked
  actuator) ties the rotation about e: θ_s = e (e·θ_m) + a t₁ + b t₂
  with t₁, t₂ ⊥ e. Constraints on the hinged node (half-model plane)
  remove the constrained global directions from its own DOFs.
* **Rotational springs** (`RotationalSpring`, the actuator): strain
  energy k/2 ((θ_a − θ_b)·e)², i.e. K += k [e; −e][e; −e]ᵀ on the
  rotation DOFs of the two nodes.

## Model generation from the project

* **Wing, horizontal tail**: one beam per half from y = 0 to the half span
  through the computed stations (STRT) of the component deck, subdivided
  to at most `MAX_ELEMENT_LENGTH_M` = 0.25 m. Node = elastic axis at the
  span station: chord fraction and height of the **shear centre** of the
  section analysis (fallback: the shear-centre line of the loads); the
  section lies normal to the beam axis, its x is divided by `x_factor` to
  get the chord fraction. Placed with
  the component placement (sweep, dihedral, incidence;
  `SurfaceGeometry::global_point`). EA, EI about the chord axis (flapwise,
  → EI_w), EI about the vertical axis (chordwise, → EI_v), GJ (Bredt) of
  the section; linear between the stations, constant beyond the first and
  last. Also from the section: the product EI_12 = Σ EA (x−x_s)(y−y_s)
  (section x aft, y up, mapped onto the nearest local axes ±e_y, e_z
  like EI_w/EI_v, so the sign flips between the left and the right half;
  the small turn of the streamwise cut by dihedral/sweep is neglected for
  all three) and the transverse shear stiffness kGA (vertical → w,
  horizontal → v; see "Transverse shear stiffness" below), interpolated
  like EI. A section without kGA is rigid in shear there (noted per
  component). Fin, fuselage (section x lateral = local y, product
  unchanged; symmetric sections give EI_12 ≈ 0) and hinged control
  surfaces (own sections) alike; half-model factors scale every stiffness
  including EI_12 and kGA.

* **Surfaces with dihedral** (horizontal tail, canard, V-tail; both
  panels): the beam of a panel lies **in the panel plane**. The node of a
  station is the point of the elastic axis in the inclined panel
  (`SurfaceGeometry::axis_point`: chord fraction along the chord, height of
  the shear centre along the panel normal n = (0, ∓sin Γ, cos Γ)); the axes
  of both halves meet on y = 0 in one root node. n is the reference of the
  local e_z, so EI_w acts for the deflection normal to the panel, EI_v
  and the hinge lines of the control surfaces in its plane, GJ about the
  elastic axis; the section mass centre lies aft along x and up along n. In
  global axes the bending flexibility of a panel is therefore
  L³/3 (n nᵀ/EI_w + t tᵀ/EI_v), t = e_x × n. V-tail: the span stations are
  true lengths in the panel (y = s cos Γ, z = s sin Γ); tail and canard:
  projected span (z = y tan Γ); mass per beam length = mass per station
  length × ds/dL in both. The root node rides rigidly on the nearest
  fuselage node, so symmetric panel bending couples with the vertical
  bending, antisymmetric panel bending with torsion and lateral bending of
  the rear fuselage. Dihedral 0 gives exactly the flat model. The **wing**
  keeps its nodes at the projected stations (they meet the carry-through
  box at y = const) and global z as the reference of e_z: its section axes
  are turned only by about dihedral × sweep (Legacy 5°: < 0.01 rad).
* **Transverse shear stiffness** (section solver, `section::stress`):
  1/kGA = ∫ q² ds/(G t) of a unit shear force (vertical / horizontal)
  through the shear centre, q = open flow + the zero-twist Bredt closure
  of all cells (the flow the solver uses for the shear centre), G t of
  the homogenized laminate as for GJ (sandwich: the faces, the core's
  own in-plane G·t as entered). The integrator collects ∫ S_i S_j ds/(G t)
  of the running static moments with the same Simpson rule as the other
  flow integrals. JSON `solution.shear_stiffness_vertical_n` /
  `_horizontal_n` (null = not evaluable), stick model
  `beam_sections[].sections[].shear_stiffness_vertical_n` /
  `_in_plane_n` and `ei_product_n_m2`; not in the listing. Validation
  (`tests/section_shear_stiffness.rs`, thin-walled closed form): tube
  k = 1/2 within 5e-7, rectangular box 2e-5, symmetric two-cell box
  1.5e-4. Method: the complementary (shear) energy of the thin-walled
  shear flow, with the open flow and the cell closure of the shear-centre
  analysis of thin-walled open and closed single/multi-cell sections
  (Megson, *Aircraft Structures for Engineering Students*); the energy
  definition of the shear coefficient k is the one discussed by Cowper
  (1966, *J. Appl. Mech.*), which gives k = 1/2 for the thin tube; the
  element is Przemieniecki's Timoshenko beam (above). Assumptions: thin
  walls (membrane flow, no through-thickness shear of the wall itself),
  the force through the shear centre (no twist), plane sections for the
  bending part; a section whose energy is not positive is rigid in shear.
  References: docs/REFERENCES.md.
* **Distributed mass of a lifting surface**: the section mass per length
  (shells, webs, plus the non-structural exterior finish
  `mass_breakdown.finish` on the contour of the computed section: areal
  mass × contour length, at the contour centroid with its polar inertia;
  stiffness unchanged) gives the **shape**, scaled to the entered surface mass
  `mass_kg` minus its control-surface masses; mass centre and radius of
  gyration of the section. The distributions are per span y; along the
  inclined beam the mass per beam length is m(y)·dy/ds.
* **Fuel** (wing, mass cases with `fuel_kg` > 0): the BALL distribution of
  the fuel tanks (docs/PROJECT.md "Fuel tanks"), at the centre of gravity of
  the tank at the station in the chord plane, combined with the structure
  per station (parallel-axis theorem).
* **Control surfaces** (`modes.control_surfaces`, default `hinged`;
  CLI `--control-surfaces rigid|hinged`): see "Hinged control surfaces"
  below. `rigid` keeps the model before (2026-12-13): mass along the
  surface ∝ surface chord, centre of gravity `cg_chord_fraction` behind
  the hinge line, and the mass balance ahead of it, as point masses with
  offset on the nearest parent node (no hinge DOF). Either way the surface
  mass is part of the component mass; the mass balance is added.
* **Hinged control surfaces** (every surface with at least two supports, `hinges`, and a
  `mass`; others stay rigid point masses, noted): a beam of its own on the
  hinge line (chord fraction 1 − `chord_pct`/100, chord plane) from
  `y_start_m` to `y_end_m`, nodes at the hinges, the actuator, the mass
  balance and the surface sections, ≤ 0.25 m apart; the parent beam gets
  nodes at the hinge and actuator stations. Stiffness EA, EI (flapwise →
  EI_w, chordwise → EI_v), GJ from the computed surface sections (the
  control-surface analysis at the hinges, the actuator and the largest
  span moment, `structure` of the surface), linear between, constant
  beyond; without surface sections the parent's sections at the same
  station (noted — too stiff, a placeholder). Mass as before ∝ surface
  chord with the centre of gravity `cg_chord_fraction` behind the hinge
  line, here as the distributed mass of the surface beam with that offset
  (no own torsional inertia: the hinge inertia is m e² of the offset);
  the mass balance a point mass on the nearest surface node. At both
  hinges a **spherical** hinge link from the nearest parent node (offset
  to the hinge line) to the surface node, axis = the line through the
  two hinge points: the hinges transmit forces only, every rotation of
  the surface is free at both — the inner hinge (nearer the parent root;
  rudder: the lower one) **locates** the surface (all three
  translations), the others **slide** along the hinge axis (the two
  transverse translations only), as in real hinge design, so the surface
  beam does not act as a flange of its parent and does not follow its
  bending curvature (antisymmetric half model: the slide of a rudder
  hinge on the plane is locked). The two hinge points fix the rotations
  about the transverse axes, the actuator the one about the hinge axis:
  no mechanism. Tracks (`support: "track"`) also hold the rotation about
  the axis at every support and have no actuator spring. The fitting
  stiffnesses of the supports are not used here (rigid). Between the hinges the surface beam keeps its own
  bending and torsion stiffness. The actuator: a rotational spring about
  the hinge axis between the surface node at the actuator station and
  the nearest parent node with `actuator_stiffness_n_m_per_rad`;
  **absent: locked** — the rotation about the hinge axis of the surface
  node at the actuator station follows the parent node (at a hinge: that
  hinge link; between the hinges: a link of that rotation only, no
  forces), the surface rotates only by its own torsion (noted per
  surface). Rudder: on the fin beam, halved in a half model like the
  fin; under symmetric conditions the plane constraints hold its
  rotations in the plane. Without a fin deck the rudder stays rigid on
  the fuselage.
* **Fuselage**: one beam along x on the neutral axis (E-weighted
  centroid) of the computed fuselage sections — fuselage axis of the
  height table + centroid height of the section, linear between the
  sections; ahead of the first and behind the last computed section the
  middle of the side outline shifted by that section's offset
  (`fuselage_beam_z`) — nose to tail of the outline tables, with the
  stiffness of the computed
  fuselage sections (RUMP, vertical run: EI about the horizontal axis →
  vertical bending, about the vertical axis → lateral bending), linear
  between, **constant beyond the first/last section** (noted).
  Nodes at every section, at the wing and tail junctions, ≤ 0.25 m apart.
* **Vertical tail** (with a fin deck): one beam in the plane y = 0 from
  the fin root to the tip through the computed fin sections
  (`Generator::fin_beam`), node = shear centre at the height h
  (`VerticalTail::global_point_normal`), local e_z = profile normal
  (global −y), so EI about the chord axis is the fin's lateral bending
  and EI about the vertical axis its fore-aft bending. Mass: `mass_kg`
  minus the rudder, shaped by the section masses; the rudder (and a mass
  balance) as point masses on the fin nodes. The root node is joined
  rigidly to the fuselage node at the fin root's shear-centre x (a node of
  the fuselage grid). In a half model the fin lies on the plane: its
  stiffness and masses are halved like the fuselage's. Without a fin deck
  the rudder masses ride rigidly on the fuselage (noted).
* **Mass items** (`mass_breakdown.items`, docs/PROJECT.md "Mass
  breakdown"): every `empty` item and the payload/fuel items loaded in
  the mass case (`loading_kg`) as point masses (CONM2-like) on the
  nearest node of the carrying component: `wing` / `horizontal_tail`
  items on that beam (a mirrored item on both halves, e.g. the retracted
  main gear), `fuselage` and `vertical_tail` items on the fuselage beam
  (engine group, nose gear, occupants, baggage; additional fin items sit
  rigidly on the fuselage); with their inertia about
  their own CG (`inertia_kg_m2` or the cuboid estimate `inertia_box`;
  mirrored items with the mirrored tensor). Positions are the flight
  positions (retracted gear). The fin's own mass is its component `mass_kg`
  (with the rudder), see the vertical-tail item above.
* **Fuselage structure**: the derived fuselage structure of the mass
  breakdown (empty mass minus everything modelled) and the fuselage
  finish (`mass_breakdown.finish`, never weighted to an entered empty CG)
  are the distributed fuselage mass, ∝ the perimeter of the elliptic section
  (thin shell), torsional inertia m (a² + b²)/2, **aft of the firewall**
  only (the frame with purpose `firewall` is a node of the fuselage
  beam; the elements ahead of it carry no shell mass, the engine group
  item covers mount and cowling; without a firewall frame: the whole
  length, as for the remainder of a mass case without a breakdown).
  The model mass equals
  the mass case (the breakdown sums to it, else an error diagnostic and a
  note), the model CG equals the breakdown CG up to the different
  distribution of the surface structure (sections in the model, chord² at
  `mass_cg_chord_fraction` in the breakdown) and the discretization
  (Legacy: 0.4 mm; 1.7 mm with the shell from the nose). Fuel stays the
  BALL distribution in the wing.
* **Without a mass breakdown** (older projects): the concentrated masses
  (`load_cases.regulation.concentrated_masses`) as point masses on the
  fuselage, and the **fuselage mass = remainder**: mass case mass minus
  every modelled mass, distributed ∝ the perimeter times a linear factor
  1 + β(x − x_p) (clipped at 0) with β such that the model CG equals that
  of the mass case; a CG that cannot be reached, or modelled masses above
  the case mass, are noted. The note in the model says which of the two
  was used.
* **Junctions**: tail and fin roots ride rigidly on the fuselage node at
  their x (rigid links); the wing does too when there is no
  carry-through segment (manual segments, one spar frame).
* **Wing carry-through** (with the derived `carry_through` segment,
  docs/PROJECT.md "Wing carry-through"): the wing beam runs from y = 0
  as before; its elements between the fuselage sides (|y| below the
  floor corner at the main spar frame, a grid break) carry the **wing
  root section** (constant; the mass shape too, the wing mass is
  unchanged). The box is no longer linked to the fuselage at the root
  but by **fittings** (`modal::Fitting`) on both sides at the two spar
  frames (frame x, floor corner, box top) in the directions of
  `components.wing.carry_through.{main,rear}_fitting_directions`
  (default main spar x, y, z; rear spar x, z, y free); no moments; rigid arms from the box node and from the
  fuselage node (a grid node at each frame) to the fitting point. Rigid
  fittings are linear constraints e·(u_a + θ_a × r_a) − e·(u_b + θ_b ×
  r_b) = 0 eliminated in the reduction (after rigid links and hinges;
  the dependent DOF is the grid DOF with the largest coefficient, a
  redundant constraint is skipped); with
  `components.wing.carry_through.{main,rear}_fitting_stiffness_n_per_m`
  a spring k per direction instead. The fuselage stations between the
  frames come from the carry-through deck (section clipped by the box,
  open under a canopy cutout); at the frames the cantilever clamp
  sections are kept (the stiffness and the neutral axis pass linearly
  into the clipped section). Static check (`modal::validation`): a tip
  load goes to the main spar fittings, a pitch moment to a z couple over
  the spar distance. The fittings are force-only couples (pin joints of
  the spar attachments; the moments of the box reach the fuselage only as
  force pairs over the fitting distances), the usual idealization of
  spar-to-frame attachments (Niu 1988, wing-fuselage joints;
  docs/REFERENCES.md); the frames themselves are rigid in their plane.
* **Canopy cutout** (docs/PROJECT.md "Torsion in the cutout bay"): the
  fuselage stations inside a cutout are open sections; their bending
  and shear stiffness come from the open section, their torsional
  stiffness is the equivalent **GJ_eq = b² L / Σ_walls (L³/(12 EI) +
  L/(G A))** of the side-wall couple in the bay between its bounding
  frames (each wall a Timoshenko beam guided at both frames; Bruhn 1973,
  Niu 1988: cutouts), constant over the bay, instead of the Saint-Venant
  Σ G t³ s/3. Note in the model ("offene Querschnitte im Ausschnitt").
  Limits: frames rigid in their plane, no warping restraint beyond the
  guided wall ends; the bay stiffness is assigned to the computed
  stations of the bay and interpolated linearly between stations like any
  stiffness.
* **Window row** (docs/PROJECT.md "Side openings with a carrying roof"):
  vertical bending with EI = EI_s/(1 − η c h) (lower shell and roof coupled
  by the posts), the vertical shear stiffness contains the bending of both
  parts between the posts and the slip of the posts, the torsion is GJ_eq
  of the lower side walls alone (too soft).
* **Half model** (`--half symmetric|antisymmetric`): right halves only,
  fuselage stiffness, fuselage mass and point masses on the plane halved;
  nodes on y = 0 constrained (symmetric: u_y = θx = θz = 0; antisymmetric:
  u_x = u_z = θy = 0); 3 rigid-body modes each. The two half models
  reproduce the full spectrum (test).

## Output

Per mode: frequency [Hz], rigid-body flag (f < 0.1 Hz), generalized mass
φᵀMφ [kg] of the shape scaled to a largest translation of 1 m, shape per
node (u, θ global), classification and label. **Classification**: the
strain energy per element split into axial, w-bending, v-bending and
torsion, summed per component (the control surfaces are components of
their own: aileron, flap, elevator, rudder; V-tail: the
ruddervator is the component `elevator`; their torsion and the
actuator spring energy count as **rotation**, e.g. "1.
Querruder-Drehschwingung antisymmetrisch"); the component and deformation with the
largest share; symmetry from the mirror image (translations: u_x, u_z
even, u_y odd); ordinal per (component, deformation, symmetry), e.g.
"1. Flügelbiegung symmetrisch". **Surface rotation by participation**
(2026-12-14): in a dense spectrum (Legacy with its canopy cutout) the
hinge rotation couples with surface and fuselage bending and may never
hold the largest share; for every control surface and symmetry without
such a mode, the mode with the largest share of that surface's rotation
energy among the modes dominated by that surface (the main-structure
modes keep their names) is named its rotation mode if the share is at
least
`SURFACE_ROTATION_PARTICIPATION` = 0.25 (generic threshold). **Flutter indicator**:
f(1st wing torsion)/f(1st wing bending), symmetric and antisymmetric,
with its mode pair (`wing_mode_pair_symmetric|antisymmetric`: mode
numbers and frequencies); a ratio near 1 (below about 1.5 … 2) calls for
a flutter investigation — no flutter analysis is made. The pair is
searched among the first `RATIO_SEARCH_ELASTIC_MODES` = 40 elastic
modes, independent of how many are reported (null only if one of the
two is not among them). In the Legacy example the first antisymmetric
wing torsion is mode 17, beyond the 10 elastic modes of `project run`;
before this search the ratio was null there (GUI "–", listing "n.a.")
although `--count 11` gave 1.88. The listing prints the pair, e.g.
"antisymmetric 1.88 (modes 17/13)".

**Names by role** (`horizontal_surface_role`: `tail`, `canard`,
`v_tail`): the component `horizontal_tail` is called horizontal tail
(HLW), canard or V-tail (VLW), its control surface elevator or
ruddervator; the bending of V-tail panels normal to their plane is
"1. VLW-Flächenbiegung symmetrisch", listing "1st V-tail panel bending,
symmetric". A mode of panels and a soft rear fuselage is named after the
component with the larger strain energy, so the antisymmetric panel
bending can appear as fuselage torsion or lateral bending.

**Mass properties**: mass, centre of gravity (x, y, z) and the inertia
tensor about it (`model_inertia_kg_m2`, global axes, products negative)
of all beams and point masses, equal to the rigid-body rotations of the
consistent mass matrix. Compare them with the gyration ratios of the load
generator (`regulation.pitch_gyration_ratio`, `yaw_gyration_ratio`).

**Control surfaces** (run JSON `control_surfaces`, per surface and side,
both models): mass and mass balance, **static moment** S about the hinge
line [kg m] (surface: ∫ m′ e; mass balance: −m_b d_b; positive = centre
of gravity behind the hinge line, `underbalanced`; |S| < 1e-4 kg m
`balanced`; negative `overbalanced`), hinge inertia I_h [kg m²]
(∫ m′ e² + m_b d_b², perpendicular to the hinge axis), actuator stiffness
as modelled and f₀ = √(k/I_h)/2π, the rotation frequency of the rigid
surface on its spring with the parent held. Hinged: the surface nodes,
the trailing-edge offsets per node (drawing), `hinges` (parent node,
surface node, axis, released) and `actuator_springs`. Listing: one line
per surface (right side).

**Model metadata** (run JSON, additive, no effect on the results): per
node the station (`station_m`: span y or fuselage x) and the origin of
the section properties (`source`: `computed` at a section,
`interpolated` between two, `extrapolated` = the end section continued
constantly; decks and section coordinates); per beam the end sections
as used (`beam_sections`: EA, EI vertical/in-plane, EI_12, kGA vertical/in-plane, GJ, m', I_t, mass
offset local and the global mass centre); per point mass the offset
from its node and the inertia tensor (zero for the generated masses).
Run JSON `modes` (first mass case, full model, consistent mass,
10 elastic modes), listing block "Normal modes", CLI:

    mulabit project modes [--json] [--count N] [--mass-case A] [--half symmetric|antisymmetric]
                          [--lumped] [--control-surfaces rigid|hinged] [--bdf model.bdf] p.json

GUI: *PROJEKT → Eigenformen*, see "GUI" below.

## GUI

*PROJEKT → Eigenformen*: frequency table, flutter ratio with its mode
pair, the details of the clicked element and the notes on the left;
on the right three pages:

* **Modell**: nodes as dots; beams along the elastic axis coloured by a
  selectable section quantity (EI flap/vertical, EI chord/lateral, GJ,
  EA, m'), single-hue sequential scale on a log axis with colour bar
  (min … max of the model); point masses as circles with the area
  proportional to the mass (min. radius 2.5 px) and a thin line to their
  node, labels per name (sum of the pieces, right half; overlapping
  labels move or are left out); rigid links dashed; the mass-centre line
  (global mass centre of every beam end) next to the elastic axis.
* **Eigenform**: undeformed model grey, deflected shape coloured by
  component, amplitude slider, animation; point masses move rigidly with
  their node (u + θ × r); a hinged control surface is drawn as its hinge
  line (the surface beam) and its trailing edge, which moves with the
  surface nodes (u + θ × r), so the surface rotation is visible; the
  amplitude refers to the largest drawn motion including the trailing
  edges (a rotation mode hardly moves the hinge-line nodes). Hinges
  as rings with a dotted line to the parent node, the actuator spring as
  a square (also on the model page, legend). Left panel: table of the
  control surfaces (S, I_h, k, f₀).
* **Verteilungen**: EI₁, EI₂, GJ, EA and m' over the half span (wing,
  horizontal tail) or the fuselage length, x axes linked; computed
  sections as markers, the line linear between them, the ranges
  continued constantly shaded. Values per beam length (the fuselage m'
  jumps where the beam axis kinks: dx/ds).

Layout "3 Risse" (top, side, front view, each fitted) or "3D"
(orthographic, default isometric elevation 35.26° from front left; drag
rotates azimuth/elevation, the wheel zooms, double click resets; axis
triad). Hover over a node, beam or point mass shows station, component,
position, EA/EI₁/EI₂/GJ, m', I_t, mass-centre offset and the source
(computed section / interpolated between / continued constant from,
with deck); point masses: name, mass, position, node, offset, inertia.
Click keeps the element selected (highlighted, details in the side
panel). Painter shapes only, so the headless screenshot rasterizer
renders all of it (`crates/gui/examples/screenshots.rs`, files
`*_00h…00m_*`).

**Fuselage line at the wing (side view)**: the beam runs on the neutral
axis of the computed fuselage sections, between the forward (x ≤ 1.90 m)
and the rear deck (x ≥ 3.50 m) straight from z = −0.003 m to 0.064 m.
Before (2026-12-13) it ran on the middle of the side outline
(`axis_z + (upper − lower)/2`), which in the Legacy rises from z = 0 at
x = 1.90 m to 0.175 m at x = 2.40 m (cockpit outline), a kink of about
19° that coupled axial and vertical bending locally. The wing root
(z = −0.25 m, low wing) hangs 0.27 m below the fuselage node at
x = 2.44 m on a rigid link — drawn dashed. The distributed fuselage
structure keeps its mass centre on the middle of the side outline (a
mass offset from the beam).

## BDF export and cross check

`--bdf file` writes the model as a NASTRAN SOL 103 deck (free field, SI
units): GRID, CBEAM/PBEAM (one per element, mean section, MAT1 with
E = G = 1 so that A, I1, I2, I12, J carry EA, EI_v, EI_w, EI_12, GJ;
shear factors K1 = kGA_v/EA, K2 = kGA_w/EA (shear stiffness K·A·G
with G = 1, A = EA; 0 = rigid, a blank field would mean 1.0); orientation
vector = local y; until 2026-12-26 CBAR/PBAR, which ignores the shear
factors of an element with I12, so the wing was too stiff there), CONM2 for the **lumped** beam masses (offset, torsional
and rotary inertia) and the point masses, RBE2 for the junctions, SPC1 for
the half-model plane, EIGRL with the requested roots, PARAM GRDPNT.
Compare with `--lumped`.

Wing fittings: rigid ones as **MPC** equations (set 2, `MPC = 2` in the
case control), one per transmitted direction on the box and the
fuselage grid, the dependent DOF first (the one the reduction
eliminated). Deviation from an RBE2 123 / 13 per fitting: each side of
the box is tied by two fittings and a grid can be dependent in one rigid
element only, and the fitting point lies off both beam axes (arms); the
MPC rows are exactly the RBE2 rows of 123 / 13 with both arms. Sprung
fittings: an auxiliary grid at the fitting point per node on an RBE2
(123456, the rigid arm) and a CELAS2 per global direction between
them.

Hinged control surfaces (for an external flutter analysis, e.g. rust-fea
from this deck — MULABIT makes none):

| model | cards |
|---|---|
| hinge axis | `CORD2R` per hinge and per actuator spring: origin at the surface node, x axis = hinge axis, z = the global axis least aligned with it made normal |
| hinge (spherical) | the surface node's `GRID` with CD = that CORD2R; `RBE2` independent = parent node, locating hinge CM = `123`, sliding hinge CM = `23` (DOF 1 = translation along the axis free); the rotations 456 are never tied (no hinge moments) |
| actuator spring | an auxiliary `GRID` at the surface node with CD = the spring's CORD2R, `RBE2` (123456) from the parent node; the surface side uses the hinged node itself if it has the same axis system, else a second auxiliary grid on an `RBE2` from the surface node; `CELAS2` k between DOF 4 of both |
| locked actuator | DOF 4 (rotation about the hinge axis) added to the hinge RBE2 at the actuator station (CM `1234` / `234`); between the hinges an `RBE2` parent → actuator node with CM = `4` |
| SPC1 at a hinged grid | written in its CD system (half-model plane: the hinge-system components spanned by the constrained global directions) |
| CBEAM at a hinged GA | orientation vector written in the GA's CD system |

Element IDs of the hinges, auxiliary RBE2 and CELAS2 follow the CONM2
IDs (decks without hinged surfaces are unchanged).

## Validation

`src/modal/validation.rs` (20 elements, closed forms from Blevins,
*Formulas for Natural Frequency and Mode Shape*, 1979):

| case (uniform beam, 20 elements) | exact | consistent | lumped (HRZ) |
|---|---|---|---|
| cantilever bending, mode 1 / 2 / 3 (β l = 1.8751, 4.6941, 7.8548) | Blevins tab. 8-1 | +5e-8 / +2e-6 / +1.6e-5 | −1.3e-3 / −5.0e-3 / −8.9e-3 |
| cantilever torsion, mode 1 / 2 / 3 ((2n−1)π/2) | continuum | +2.6e-4 / +2.3e-3 / +6.4e-3 | −2.6e-4 / −2.3e-3 / −6.4e-3 |
| (torsion against the exact discrete dispersion of linear elements) | Cook et al. | < 1e-9 | — |
| free-free bending, mode 1 / 2 (β l = 4.7300, 7.8532) | Blevins tab. 8-1 | +2e-6 / +1.6e-5 | −9.2e-3 / −1.6e-2 |
| free-free: 6 rigid-body modes | 0 Hz | < 2e-4 Hz | < 2e-4 Hz |
| simply supported shear beam, (π/L)² EI/kGA = 0.1, mode 1 / 2 / 3 | ω_EB/√(1 + (nπ/L)² EI/kGA) (Han, Benaroya, Wei 1999, shear model) | +5.6e-5 / +6.9e-4 / +2.5e-3 (mass with the cubic EB functions) | — |
| element: EI_12 without product = Hermite; EI_12 = principal section rotated about x; tip-load deflection v/w = −EI_12/EI_v (+ shear term) | exact | < 1e-10 | — |
| cantilever with tip mass 0.5 m l | Blevins tab. 8-8 (1 + cos cosh + μ βl (…) = 0) | +6e-9 | −4.6e-4 |
| mass-centre offset aft of the elastic axis: first bending frequency lowers, the mode twists (no twist without offset) | — | ok | — |
| rigid link + point mass on it = point mass with offset | identical model | < 1e-9 | — |
| control surface (2-node beam, mass offset, mass balance) on two hinges of a clamped parent, oblique hinge axis, actuator spring only | exact root of the 2-DOF problem (hinge rotations) | < 1e-9; within 1e-3 of √(k/I_h)/2π (GJ/L = 1e3 k) | — |

Torsion with linear interpolation and consistent mass converges from
above with (kh)²/24, the lumped mass from below (Cook, Malkus, Plesha,
*Concepts and Applications of Finite Element Analysis*, §11.3).

`tests/modes.rs` (Legacy project): six rigid-body modes, model mass and CG
= mass case, half models = full spectrum (1e-6, with hinged surfaces),
lumped within 1 % of consistent, BDF card counts (CORD2R, RBE2 123 / 23
at the spherical hinges, no rotation tied, CELAS2); no spurious
mechanism with spring or locked actuators (exactly 6 / 3 rigid-body
modes, full and half models); hinged against rigid control surfaces: same mass (1e-6 kg), CG
(0.1 mm), hinge inertia and static moment (1 %); the rigid option gives
the frequencies before the hinges; aileron, elevator and rudder rotation
modes found and labelled.

## The Legacy example

Mass case A, full model free-free, consistent mass (112 nodes, 108
beams, 654 DOFs, 861.8 kg, CG x = 2.319 m; fuselage structure 188.9 kg
from the mass breakdown, docs/PROJECT.md "Mass breakdown"). `project
run` and the GUI show the same. Columns: "start" = 2026-12-13 before the
fuselage equipment items (shell 246.9 kg); "items" = with the equipment
items, fuselage beam still on the outline centre; "now" = beam on the
neutral axis of the computed fuselage sections.

| mode | now f [Hz] | items | start | gen. mass [kg] | classification |
|---|---|---|---|---|---|
| 1–6 | 0.000 | 0.000 | 0.000 | | rigid body |
| 7 | 13.745 | 13.743 | 13.727 | 12.84 | 1st wing bending, symmetric |
| 8 | 15.783 | 15.762 | 15.356 | 21.98 | 1st fuselage lateral bending, antisymmetric |
| 9 | 19.126 | 19.124 | 19.122 | 14.38 | 1st wing in-plane bending, symmetric |
| 10 | 19.338 | 19.339 | 19.253 | 2.92 | 1st horizontal tail bending, antisymmetric |
| 11 | 20.281 | 20.266 | 19.796 | 5.90 | 1st fuselage vertical bending, symmetric |
| 12 | 22.795 | 22.711 | 22.305 | 29.42 | 1st wing in-plane bending, antisymmetric |
| 13 | 25.104 | 25.156 | 24.557 | 16.87 | 1st wing bending, antisymmetric |
| 14 | 27.113 | 27.111 | 26.436 | 3.44 | 1st horizontal tail bending, symmetric |
| 15 | 42.588 | 42.376 | 40.964 | 7.07 | 2nd fuselage lateral bending, antisymmetric |
| 16 | 43.375 | 43.368 | 43.062 | 3.31 | 1st vertical tail bending, antisymmetric |
| 17 | 45.059 | 45.053 | | 33.40 | 1st wing torsion, symmetric |
| 18 | 45.618 | 45.643 | | 66.42 | 1st wing torsion, antisymmetric |

Flap mass 1.5 → 1.8 kg per flap (the wing total stays 90 kg; the table
is before this change): 13.776, 15.792, 19.164, 19.344, 20.280, 22.820,
25.131, 27.111, 42.585, 43.347 Hz for modes 7–16, wing torsion 44.53 /
45.14 Hz, torsion/bending 3.23 / 1.80. Before:
wing torsion/bending: symmetric 3.28 (modes 17/7), antisymmetric 1.82
(modes 18/13, also in `project run` and the GUI); with the items before
the neutral axis 3.28 / 1.81. The equipment items (58 kg near the
firewall and the cockpit instead of in the shell) raise the fuselage
modes most (lateral 15.36 → 15.76 Hz, vertical 19.80 → 20.27 Hz); the
neutral axis changes them by at most 0.5 % (2nd lateral 42.38 → 42.59
Hz): the beam no longer kinks at the cockpit, and the wing junction node
is 0.15 m lower. Lumped mass: 0.1 … 0.2 % lower (13.719, 15.765,
19.098, … Hz).

Fuselage as one structure with derived segments (docs/PROJECT.md,
computed sections 1.641 … 2.447 and 2.985 … 6.053 m instead of 1.66 …
1.90 and 3.50 … 5.50 m): modes 7–16 13.801, 15.137, 18.589, 19.164,
20.591, 22.275, 25.088, 27.308, 39.783, 40.644 Hz. The stiffer cockpit
section at the main spar and the softer tail-cone section at the HT spar
frame (continued constant behind it) move the fuselage and tail modes:
lateral 15.79 → 15.14 Hz, HT antisymmetric 19.34 → 18.59 Hz, fin
bending 43.35 → 40.64 Hz; the wing bending changes by 0.2 %.

Mass case B (MTOW, full tanks): 10.097, 13.097, 13.713, 18.572, 20.254,
21.203, 22.227, 26.950, 35.835, 39.806 Hz (beam on the outline centre:
10.096, 13.088, 13.711, 18.548, 20.236, 21.137, 22.253, 26.947, 35.837,
39.659); torsion/bending 4.69 / 2.18 (modes 19/7 and 20/13).

**Hinged control surfaces** (2026-12-13, mass case A, full model,
consistent; actuator stiffness estimates flap 2000, aileron 1000,
elevator 1000, rudder 700 N·m/rad, SOURCES.md; 187 nodes, 176 beams,
1034 DOFs). "rigid" = `--control-surfaces rigid` (= the model before):

| elastic mode | rigid f [Hz] | shape | hinged f [Hz] | shape |
|---|---|---|---|---|
| 1 | 13.801 | 1st wing bending sym. | 13.793 | 1st wing bending sym. |
| 2 | 15.137 | 1st fuselage lateral anti. | 14.934 | 1st fuselage lateral anti. |
| 3 | 18.589 | 1st HT bending anti. | 18.386 | 1st HT bending anti. |
| 4 | 19.164 | 1st wing in-plane sym. | 19.285 | 1st wing in-plane sym. |
| 5 | 20.591 | 1st fuselage vertical sym. | 20.452 | 1st fuselage vertical sym. |
| 6 | 22.275 | 1st wing in-plane anti. | 22.104 | 1st wing in-plane anti. |
| 7 | 25.088 | 1st wing bending anti. | 25.001 | 1st wing bending anti. |
| 8 | 27.308 | 1st HT bending sym. | 26.512 | 1st HT bending sym. |
| 9 | 39.783 | 2nd fuselage lateral anti. | 29.342 | 1st rudder rotation anti. |
| 10 | 40.644 | 1st fin bending anti. | 39.592 | 2nd fuselage lateral anti. |

**Spherical hinges** (2026-12-13, the hinges transmit forces only;
1069 DOFs): elastic modes 1–10 13.779, 14.901, 17.973 (HT anti.),
19.185, 20.075, 21.982, 24.898, 25.262 (2nd fuselage vertical, with the
HT), 29.103 (rudder rotation), 34.033 Hz (1st elevator bending anti.,
36.666 sym.); wing torsion 39.68 / 40.32 Hz, torsion/bending 2.88 /
1.62. The surfaces no longer follow the parent's bending curvature at
the hinges: the HT loses the elevator's stiffening (symmetric HT
bending 26.51 Hz merges into the fuselage/HT mode 25.26 Hz), the
surfaces bend freely between and beyond their hinges (elevator 34.0 /
36.7, flap 54.9 / 56.0, aileron 58.8 Hz). Rotation modes: rudder 29.10,
aileron 49.10 (sym.) / 50.21 (anti.); the elevator rotation couples
into its bending modes (34–92 Hz, underbalanced surface), the classified
one lies at 123.3 Hz; the flap rotation mixes into the flap bending and
wing torsion. The hinge-model table below is before this change.

**Fuselage shell aft of the firewall** (2026-12-13, mass case A now
CG x = 2.429 m; the 38 kg of shell ahead of the firewall move aft):
elastic modes 1–10 13.780, 14.605, 17.897, 19.185, 19.877, 21.890,
24.728 (2nd fuselage vertical), 24.806 (wing bending anti.), 28.794
(rudder rotation), 34.024 Hz; 2nd fuselage lateral 39.44 → 38.88 Hz,
wing torsion 39.63 / 40.15 Hz. The fuselage modes drop by 1–2 %
(lateral 14.90 → 14.61, vertical 20.08 → 19.88 Hz): more mass in the
tail cone.

**Propeller item** (2026-12-13; engine group 227 kg at FS 40, propeller
25 kg with I_xx 3.49 kg m² at x = 0.304 m, battery aft of the
firewall; case A CG x = 2.419 m): elastic modes 1–10 13.774, 14.552,
17.891, 19.185, 19.675, 21.665, 24.564 (2nd fuselage vertical), 24.699
(wing bending anti.), 28.699 (rudder rotation), 34.019 Hz; the
propeller at the nose lowers the fuselage modes slightly (lateral
14.61 → 14.55, vertical 19.88 → 19.68 Hz).

**Paint and larger fuselage items** (2026-12-13; paint 0.30 kg/m² in the
section mass shape of wing and tails and on the fuselage shell; canopy,
interior, wiring, fuel system, gear hydraulics 40 kg as items; case A CG
x = 2.381 m): elastic modes 1–10 13.622, 14.769, 17.918, 18.999,
19.787, 21.711, 24.557 (wing bending anti.), 25.043 (2nd fuselage
vertical), 29.008 (rudder rotation), 34.009 Hz; torsion/bending 2.84 /
1.58. The paint shifts wing mass outboard (contour ∝ chord against the
heavier inboard structure): wing bending 13.77 → 13.62 Hz; the 40 kg in
the cockpit instead of the tail-cone shell raise the fuselage lateral
mode 14.55 → 14.77 Hz. Case B: 10.066, 12.733, … Hz (before 10.110,
12.483).

**Empty CG correlated to the POH** (2026-12-13; fuselage structure
ramp-weighted to the POH p. VI-11 empty CG FS 87.94, its CG 3.577 →
3.636 m; case A CG x = 2.391 m): elastic modes 1–10 13.618, 14.648,
17.890, 18.999, 19.713, 21.668, 24.590 (wing bending anti.), 24.821
(2nd fuselage vertical), 28.870 (rudder rotation), 34.006 Hz;
torsion/bending 2.84 / 1.57. Case B: 10.063, 12.620, 13.674, 17.331,
19.617 Hz.

**Transverse shear flexibility and EI_12 from the sections**
(2026-12-13; mass case A, full model, consistent, hinged surfaces; all
sections have kGA):

| elastic mode | before f [Hz] | now f [Hz] | Δ | now: shape |
|---|---|---|---|---|
| 1 | 13.618 | 13.060 | −4.1 % | 1st wing bending sym. |
| 2 | 14.648 | 14.187 | −3.1 % | 1st fuselage lateral anti. |
| 3 | 17.890 | 17.428 | −2.6 % | 1st HT bending anti. |
| 4 | 19.713 | 18.361 | −6.9 % | 1st fuselage vertical sym. |
| 5 | 18.999 | 18.533 | −2.5 % | 1st wing in-plane sym. |
| 6 | 21.668 | 20.665 | −4.6 % | 1st wing in-plane anti. |
| 7 | 24.821 | 23.604 | −4.9 % | 1st HT bending sym. (before: 2nd fuselage vertical) |
| 8 | 24.590 | 23.982 | −2.5 % | 1st wing bending anti. |
| 9 | 28.870 | 28.085 | −2.7 % | 1st rudder rotation anti. |
| 10 | 34.006 | 33.512 | −1.5 % | 1st elevator bending anti. |
| 11 | 39.407 | 35.436 | −10.1 % | 2nd fuselage lateral anti. |
| 12 | 36.517 | 35.748 | −2.1 % | 1st elevator bending sym. |

(matched by shape; the order of 4/5 and 11/12 changes). Wing torsion
38.70 / 38.65 → 37.49 / 38.43 Hz, torsion/bending 2.84 / 1.57 → 2.87 /
1.60. Rigid surfaces (`--control-surfaces rigid`, the test reference):
13.638 → 13.079 (−4.1 %), fuselage vertical 20.131 → 18.658 (−7.3 %),
2nd fuselage lateral 39.023 → 35.047 (−10.2 %), fin bending 40.260 →
38.397 Hz. Case B: 10.063, 12.620, 13.674, 17.331, 19.617 → 9.557,
12.133, 13.245, 16.788, 18.352 Hz. The shear flexibility does nearly
all of it (EI_12 alone moves no mode by more than 0.3 %; |EI_12| /
√(EI_w EI_v) ≤ 0.07 on the wing, 0 on the symmetric tails and
fuselage). Per component (median of the elements; ℓ = √(EI/kGA) is the
length below which shear dominates, φ = 12 (ℓ/L)² at the element length
L):

| component | L [m] | kGA_w/EA | kGA_v/EA | ℓ_w [m] | φ_w | φ_v |
|---|---|---|---|---|---|---|
| wing | 0.20 | 0.036 | 0.109 | 0.37 | 46 | 36 |
| horizontal tail | 0.10 | 0.034 | 0.201 | 0.14 | 23 | 25 |
| fin | 0.11 | 0.041 | 0.258 | 0.17 | 31 | 63 |
| fuselage | 0.18 | 0.130 | 0.174 | 0.94 | 224 | 118 |

The fuselage (sandwich shell whose faces carry the shear, ℓ ≈ 0.9 m on
a ~4.4 m computed length) and its modes move most; the wing's vertical
shear runs through the two webs only (kGA_w = 3.6 % of EA with the CFRP
caps), hence −4 % on the 1st wing bending.

Wing torsion 44.56 / 45.12 Hz (sym./anti.) → 40.11 / 40.69 Hz:
the flap and aileron rotations couple into it (both surfaces are
underbalanced); torsion/bending 3.23 / 1.80 → 2.91 / 1.63. Surface
rotation modes (classified): rudder 29.34 Hz (anti.), elevator 42.23
(anti.) / 44.42 (sym.), aileron 52.98 (anti.) / 71.48 (sym.); the flap
rotation mixes into the wing torsion. Wing in-plane bending +0.6 % /
−0.8 % against the rigid masses (test: within 2 %): the outer hinges
slide axially. With both hinges locating (first version) the surface
beams acted as a flange about 1 m behind the elastic axis: 19.16 →
21.04 Hz. With the actuators rigid (no stiffness entered) the rotation
modes are the surface torsion between the actuator and the outer hinge.

Static balance (right side; S positive = c.g. behind the hinge line):

| surface | mass + balance [kg] | S [kg·m] | I_h [kg·m²] | k [N·m/rad] | f₀ [Hz] |
|---|---|---|---|---|---|
| flap | 1.8 + 0 | +0.1681 underbalanced | 0.01577 | 2000 | 56.69 |
| aileron | 1.0 + 0.4 | +0.0536 underbalanced | 0.00643 | 1000 | 62.76 |
| elevator | 1.2 + 0.5 | +0.0257 underbalanced | 0.00682 | 1000 | 60.96 |
| rudder | 2.0 + 0 | +0.1949 underbalanced | 0.01944 | 700 | 30.20 |

Aileron: 1.0 kg × 0.35 c_f (≈ 0.25 m … 0.18 m chord) against 0.4 kg ×
50 mm — a 100 % static balance would need S ≤ 0; the mass balances are
estimates of the example (SOURCES.md).

**Cross check** (2026-12-26, all four examples, mass case A, full model
with shear flexibility, EI_12, hinges, springs and fittings): the BDF of the
lumped model (`--lumped --bdf`) run through the rust-fea `analysis` program
(SOL 103, revision 771ff0d) gives

| example | beams | DOFs | elastic modes | largest deviation of a frequency | with CBAR/PBAR instead |
|---|---|---|---|---|---|
| Legacy | 180 | 1089 | 24 | 2.5e-7 | up to +24 % |
| VariEze | 157 | 950 | 24 | 3.1e-7 | up to +29 % |
| V-tail | 197 | 1190 | 24 | 3.3e-7 | up to +20 % |
| Starship | 377 | 2254 | 24 | 3.3e-7 | up to +40 % |

that is the print precision; the same mode shapes (MAC > 0.999999 over the
translations of the nodes), 6 rigid-body modes below 1.1e-5 Hz, the same mass,
the CG within 0.2 mm. The last column is the export before that day: a CBAR
ignores K1 and K2 as soon as I12 is not exactly zero, and on symmetric sections
rounding leaves about 1e-5 N m² of it. Every beam was rigid in shear in the
other program (Legacy, first symmetric wing bending 16.04 instead of 13.94 Hz).
MULABIT's own frequencies did not change. The check shows that the export and
both beam elements agree, not that the stick model represents the aircraft.

**Wing carry-through** (2026-12-14, mass case A, full model, consistent,
hinged control surfaces; canopy cutout x = 2.05 … 3.25 m above z = 0.30
m): the wing on four rigid fittings at the spar frames instead of the
rigid root link, box y = ±0.519 m with the root section, the fuselage
between the frames through the clipped and opened carry-through section
(190 nodes, 179 beams, 1083 DOFs). "before" = 4605ca1.

| elastic mode | before f [Hz] | after f [Hz] | change | shape |
|---|---|---|---|---|
| 1 | 13.060 | 14.509 | +11.1 % | 1st wing bending, symmetric |
| 2 | 14.187 | 14.575 | +2.7 % | 1st fuselage lateral bending, antisymmetric |
| 3 | 17.428 | 17.464 | +0.2 % | 1st HT bending, antisymmetric |
| 4 | 18.361 | 17.915 | −2.4 % | 1st fuselage vertical bending, symmetric |
| 5 | 18.533 | 19.426 | +4.8 % | 1st wing in-plane bending, symmetric |
| 6 | 20.665 | 21.261 | +2.9 % | 1st wing in-plane bending, antisymmetric |
| 7 | 23.604 | 23.300 | −1.3 % | 1st HT bending, symmetric |
| 8 | 23.982 | 23.721 | −1.1 % | 1st wing bending, antisymmetric |
| 9 | 28.085 | 28.265 | +0.6 % | 1st rudder rotation, antisymmetric |
| 10 | 33.512 | 33.528 | +0.0 % | 1st elevator bending, antisymmetric |
| 11 | 35.748 | 35.693 | −0.2 % | 1st elevator bending, symmetric |
| 12 | 35.436 | 36.567 | +3.2 % | 2nd fuselage lateral bending, antisymmetric |
| (13, 14) | 37.488, 38.430 | 41.540, 42.030 | +10.8 %, +9.4 % | 1st wing torsion, symmetric, antisymmetric |

Wing torsion/bending: symmetric 2.87 → 2.86, antisymmetric 1.60 → 1.77.
The symmetric wing modes rise: the fuselage now supports the box at both
sides (y = ±0.519 m) instead of one node on the centre line, the free
wing is shorter. The fuselage vertical bending drops with the softer
clipped and open section between the frames; the antisymmetric wing
bending changes by −1 %.

**Canopy cutout measured, sill longerons, open sections with GJ_eq**
(2026-12-14, mass case A, full model, consistent, hinged control
surfaces; sill 0.07 m, x = 2.16 … 3.22 m, every section inside it open,
torsion by the side-wall couple; "before" = the previous table, sill 0.30
m, only the carry-through open). With Saint-Venant torsion in the open
cantilever stations (GJ 214 … 1188 N m² against 8 × 10⁶ closed) the model
had two zero-frequency fuselage torsion mechanisms counted among the six
"rigid-body" modes (the rigid x translation then appeared as a 1.85 Hz
"elastic" mode); with GJ_eq (1.5 … 2.7 × 10⁶ N m²) all six rigid-body
modes are rigid again; the lowest fuselage torsion mode is the 27th
elastic mode at 63.8 Hz (antisymmetric; with Saint-Venant: two 0 Hz
mechanisms and 5.06 Hz).

| elastic mode | before f [Hz] | after f [Hz] | shape after |
|---|---|---|---|
| 1 | 14.509 | 12.906 | 1st fuselage vertical bending, symmetric |
| 2 | 14.575 | 14.765 | 1st fuselage lateral bending, antisymmetric |
| 3 | 17.464 | 15.413 | 1st wing bending, symmetric |
| 4 | 17.915 | 17.357 | 1st HT bending, antisymmetric |
| 5 | 19.426 | 19.408 | 1st wing in-plane bending, symmetric |
| 6 | 21.261 | 20.918 | 1st wing in-plane bending, antisymmetric |
| 7 | 23.300 | 22.238 | 1st HT bending, symmetric |
| 8 | 23.721 | 23.569 | 1st wing bending, antisymmetric |

The fuselage vertical bending drops (12.9 Hz: the open sections over
1.06 m instead of 0.54 m, the sill 0.23 m lower) and is now the first
elastic mode; the symmetric wing bending moves to 15.4 Hz.

**Sill profile in the sections, computed bay torque split** (2026-12-15,
same model settings; "before" = the "after" column above): the return
flange of the sill caps (25 mm of the cap stack) is smeared into the cap
shell (docs/PROJECT.md "Sill longerons"): EA of the cap run × 1.625, the
sill row 1.33 → 2.17 kg (the derived fuselage structure 147.1 → 146.3
kg).

| elastic mode | before f [Hz] | after f [Hz] | shape |
|---|---|---|---|
| 1 | 12.906 | 13.543 | 1st fuselage vertical bending, symmetric |
| 2 | 14.765 | 14.945 | 1st fuselage lateral bending, antisymmetric |
| 3 | 15.413 | 15.749 | 1st wing bending, symmetric |
| 4 | 17.357 | 17.394 | 1st HT bending, antisymmetric |
| 5 | 19.408 | 19.416 | 1st wing in-plane bending, symmetric |
| 6 | 20.918 | 21.068 | 1st wing in-plane bending, antisymmetric |
| 7 | 22.238 | 22.382 | 1st HT bending, symmetric |
| 8 | 23.569 | 23.528 | 1st wing bending, antisymmetric |

The open sections in the cutout bend mainly in the sill caps: the
flange raises the first fuselage vertical bending by 4.9 %.

## Open points

* Vertical tail without a fin deck: only the rudder masses are attached
  rigidly to the fuselage; the fin's own flexibility and mass are
  missing. With a fin deck the fin root is rigid on the fuselage beam
  (no attachment flexibility); the fuselage beyond its last computed
  section (Legacy: x > 5.5 m, the whole fin root) is the constant
  continuation of that section.
* Hinged control surfaces: the hinges are spherical (forces only) and
  rigid in their translations (no bearing play or flexibility). The
  surface beam lies on the hinge line
  (the surface shear centre is ignored), the surface mass has no
  torsional inertia of its own (only m e² of the centre of gravity), the
  actuator acts on the hinge axis only (no pushrod direction or
  bellcrank); the actuator stiffness is an input (Legacy: estimates),
  absent = rigid. Surfaces without own sections take the parent's
  stiffness (too stiff). The optimizer's frequency constraints use the
  surface sections of the initial design. No flutter analysis: the BDF
  export carries the hinge model for an external one (rust-fea).
* Fuselage stiffness outside the computed segments is extrapolated
  constantly; engine mount and wing/tail attachments are rigid.
* Shear-centre offsets between stations (the beam follows the elastic
  axis, offsets of the axis are not coupled) are not used. Of the
  transverse shear only the two direct stiffnesses kGA_w, kGA_v enter
  (no shear coupling term ∫ q_w q_v/(Gt)); the mass has no rotary
  inertia of bending and keeps the cubic Euler-Bernoulli functions (with
  strong shear flexibility, e.g. the Legacy fuselage, the frequencies of
  higher modes converge more slowly, O(h²)).
* The fuselage structure has no vertical CG information of its own (on
  the beam axis) and is a thin shell ∝ perimeter; concentrated equipment
  (firewall, battery, panel, seats, controls) must be entered as items to
  sit where it is (docs/PROJECT.md "Mass breakdown").
* Landing gear only retracted (flight); the extended positions are used
  only by the ground load cases of the generator, not by the modes.
* Wing carry-through: the box between the fuselage sides is the wing
  root section (no own lay-up input yet); the fittings sit at the floor
  corners of the clipped sections (no fitting geometry input); fitting
  springs are global per direction (no local frame axes).
* Grid breaks closer than `MIN_BREAK_DISTANCE_M` (25 mm) merge into one
  node: a section station 5 mm from the wing-root junction gave a 5 mm
  element and mixed mode shapes of the dense solver.
