# Aircraft project (`mulabit project`)

MULABIT computes the components of an aircraft separately: the wing, the
horizontal tail (as a second wing deck), the vertical tail (a third wing
deck, the fin mirrored at its root) and fuselage segments (RULA/RUMP
decks). With separate decks the same quantity gets typed in several times:
VD, the mass cases, the tail arm, the CG, the material values. Copies can
drift apart, and nothing shows whether the parts actually fit together.

A **project** is one JSON file that describes the whole aircraft:

* every quantity is **entered exactly once**;
* each component carries its **placement** in one global axis system;
* everything that follows from the geometry is **derived**, never entered;
* MULABIT **generates the component decks** from it, runs them, prints one
  aircraft summary, and **checks consistency** (CG in limits, tails on the
  fuselage, flaps outside the fuselage, ...);
* the GUI draws the aircraft as a **three-view**, so a misplaced component
  shows up at a glance.

Schema: `docs/schema/mulabit-project.schema.json` (`mulabit schema --project`).
Example: `examples/legacy/LEGACY_PROJECT.json` (load cases generated from
CS/FAR 23); `LEGACY_PROJECT_EXPLICIT.json` is the same aircraft with the
explicit load cases and regenerates the four committed Legacy decks (test
`crates/core/tests/project.rs`).
Library: `mulabit_core::project`.

## Axes and units

| axis | direction | origin |
|---|---|---|
| x | aft (fuselage station, FS) | the datum, e.g. the firewall or the nose |
| y | right (seen from the pilot) | plane of symmetry |
| z | up | any fixed level (e.g. the fuselage reference line) |

All lengths are in m, masses in kg, speeds in km/h, forces in N and angles
in degrees. As in the input JSON, the unit is part of every field name.

## What is entered once

| block | contents |
|---|---|
| `speeds_kmh` | named speeds (VC, VD, VF, ...); a mass case can override one, e.g. its `VA`; with generated load cases only `VA` (the others are an error there, see "Input" under "Load generation") |
| `load_factors` | named load factors (`maneuver_positive`, ...) |
| `reference_points` | named points (engine CG, gear, ...): x, z, label; usable as load positions |
| `cg_limits` | forward/aft limit, as `{"x_m": ..}` or `{"mac_pct": ..}`; one pair for every mass or a list by mass (section "Centre-of-gravity limits") |
| `mass_cases` | name, title, mass, fuel mass, CG (x or % MAC; with a mass breakdown only a check), loaded payload/fuel items `loading_kg`, case-specific speeds |
| `mass_breakdown` | empty mass, mass items (position, inertia, carrying component, category); section "Mass breakdown" |
| `aerodynamics` | fuselage neutral-point shift [% MAC] (absent: calculated), `slender_body`: the fuselage in the lattice ("Fuselage in the lattice"), downwash parameter (LSTB), lift-coefficient limits `cl_max_clean`, `cl_max_flaps`, `cl_min` (stall speeds); with a canard the upwash factor `canard_upwash_factor` = 1 + dε_u/dα (optional, ≥ 1; absent: from the vortex lattice) and its source `canard_upwash_note`; `lattice`: number of panels ("Vortex lattice"); `drag {zero_lift, oswald_factor}`: drag polar of the flight modes (optional); `drag_penalty {fraction, landing_gear_area_m2, other_area_m2, note}`: empirical drag of what the computed drag leaves out ("Drag polar") |
| `performance` | propeller efficiency, specific fuel consumption [kg/kWh], power lapse (`naturally_aspirated`, `{"density_power": n}` or `{"flat_rated": {"up_to_altitude_m": h, "density_power": n}}`: constant up to h, σⁿ over that altitude above), cruise altitude [m], optional reserve [min] and `runway` (take-off and landing distance) and `propeller` (blade data), `note` ("Performance") |
| `materials` | the material library (SCHI) of smeared materials; force unit N or kgf |
| `laminates` | ply materials, core materials, named stacks and named cap profiles (sections "Lay-up", "Sill longerons"); the components refer to them by `layup_zones` |
| `environments` | environments of the substantiation: material data set per zone, load cases (section "Material data per condition"); absent: the base values "rt_dry" alone |
| `stiffness_targets` | maximum tip deflection, minimum GJ (section "Lay-up") |
| `strength` | safety factor and RF/MoS (applied to every deck) |
| `components.wing`, `components.horizontal_tail` | deck name, title, placement (root LE x/z, incidence, dihedral), planform (UMR), lift slope, NP chord fraction, mass, station step, fuel tanks, control surfaces (section "Control surfaces"), named alpha distributions, structure (PROF, LIVT, SCHA, STEG, EINT, STRT, BIEG) |
| `components.vertical_tail` | placement, root/tip chord, height, tip LE offset, `control_surfaces` (the rudder; replaces the superseded `rudder_chord_pct`), ribs; optionally the fin structure model: `deck_name`, `title`, `lift_slope_fraction_of_2pi`, `neutral_point_chord_fraction`, `mass_kg` (incl. rudder), `output_station_step_m`, `shear_center_chord_fraction`, `structure`, `layup_zones` (all but the profile NP and the mass required together; section "Vertical tail (fin deck)") |
| `components.fuselage` | outline: half width a(x), axis z(x) and half heights b, b'(x), or for a, b and b' a named cross section per station (`cross_sections[]`, `height[].cross_section`; section "Named cross sections"), optionally the RUMP shape factors per station of the side outline (`height[].upper_shape_factor`, `lower_shape_factor`, 0.8 … 1.4, linear between the stations; a station without an entry takes the factor of its structure range or segment); `structure` over the whole length (x ranges with RUMP shape factors, shells and lay-up zones; the two cantilever segments are derived, section "Fuselage: one structure, derived segments") or, as before, manual `segments` (x range, RUMP shape factors, sections, structure) |
| `load_cases` | `source: "explicit"`: wing cases (mass case, load factor, speed, distributions), tail cases (mass case, speed, tail load, elevator angle), fuselage cases (segment, forces, moment, load positions as numbers or point names); or `source: "regulation"` with the generator input `regulation` (section "Load generation") |

### Centre-of-gravity limits

`cg_limits` has two forms:

    "cg_limits": { "forward": { "mac_pct": 10.0 }, "aft": { "mac_pct": 25.0 } }

    "cg_limits": [
      { "mass_kg": 1315.4, "forward": { "x_m": 1.9558 }, "aft": { "x_m": 2.1768 } },
      { "mass_kg": 1542.2, "forward": { "x_m": 2.0853 }, "aft": { "x_m": 2.1438 } }
    ]

The first holds for every mass. The second is the usual CG envelope of a
type certificate: straight lines between the points (in any order, at
least one), constant limits below the lightest and above the heaviest
point. The check `cg_in_limits`, the load-case generator (balancing,
manoeuvre, gust and fin cases, 23.421 ff.) and the mass page of the GUI use
the limits at the mass of the mass case. The nose-gear case 23.499 takes
the mass case with the largest static reaction at its own forward limit.
The three-view and `derived.cg_limits_x_m` of the output show the outer
range over all masses, `derived.cg_limits_by_mass` lists the points. The
generator evaluates the limits at the mass cases only: a corner of the
envelope further than 1 % from every mass case is named (info
`cg_limits`); enter a mass case there if it can govern.

## What is derived

| quantity | from | goes into |
|---|---|---|
| area, span, aspect ratio, MAC and its LE (integrated over the real planform incl. the elliptic tip) | planform | LADA t_mL, LSTB, summary |
| CG in global x and in % MAC | mass case (entered) or the mass items (with `mass_breakdown`), MAC | LADA dx_S (CG to the root shear centre) |
| fuselage structure = empty mass − modelled empty parts; mass table and CG per mass case | `mass_breakdown`, component masses, control surfaces, mass balances | checks, stick model, run JSON `mass_breakdown`, GUI *Massenaufstellung* |
| mass without fuel, non-lifting mass | mass, fuel, wing mass | LADA G, G_ntr |
| fuel distribution (BALL) | fuel mass, `fuel_tanks` (section "Fuel tanks") | BALL cards, emitted again whenever the fuel mass changes |
| tail neutral point = HT MAC LE + ξ_NP·MAC_H | HT placement and planform | point `horizontal_tail_neutral_point` |
| shear-centre line of wing, horizontal tail, V-tail and fin (section "Shear-centre line") | cross-sections of `structure` | LADA set 2, lever of the control-surface reactions, tail arm |
| tail arm L_H = N_H − wing shear centre at the root | placements | LSTB/LAST tail correction |
| z_L = z_HT − z_wing | placements | LSTB |
| Δα_H = i_wing − i_HT | incidences | LSTB |
| fuselage NP shift = % × MAC, or calculated (lattice with the fuselage) | aerodynamics, `components.fuselage` | LSTB, generated loads |
| alpha distributions for flaps/ailerons | control-surface span, effective angle; `control_surface` takes one name or, for a divided flap, a list of adjoining surfaces that move together (inner first) | ALS/ALA cards |
| HT deck: unit load per case, blocks of ≤ 14 cases with UMRA | tail cases | LAST/UMRA |
| fuselage: a(x) within the segment, RUMP a, b, s | outline | RULA/RUMP |
| VT MAC and centre of pressure (c/4 MAC) | VT geometry | point `vertical_tail_center_of_pressure` |
| stall speeds VS, VSF, VS_neg per mass case: V = √(2 m g/(ρ₀ S CL)) | `aerodynamics.cl_max_clean`, `cl_max_flaps`, `cl_min`, mass, wing area | V-n diagram, checks `va_stall`, `vf_stall`, `vb_minimum` |

The lift coefficients are the primary stall input (one value for all mass
cases). Without `cl_max_clean` the V-n diagram assumes VS = VA/√n_max,
without `cl_min` VS_neg = VS, without `cl_max_flaps` VSF = VS (an info
diagnostic `aerodynamics/stall_speed` says so).

Named derived points: `wing_mac_leading_edge`, `wing_neutral_point`,
`horizontal_tail_neutral_point`, `vertical_tail_center_of_pressure`.
Load positions can reference them, as well as the entered reference points.

### Shear-centre line

The spanwise loads refer to a beam axis, and a section takes the torsion
moment about this axis as pure torsion. The axis therefore has to run
through the shear centres of the sections: a distance e between the two is
a torsion error Q e. The shear centre is a property of walls and cells, so
it is a **result** and not entered.

`project::shear_center::compute` starts with a generic line (35 % chord),
computes the decks, takes the shear centre of every section into the axes
of the planform (the section lies normal to the beam axis, its x
coordinates are the streamwise ones times `x_factor` = cos of the axis
sweep) and lays a polygon through them. It repeats this until the line
moves less than 1 mm (the loads do not matter; only the direction of the
section plane feeds back, two to three passes). The polygon is a least
squares fit over fixed knots: root, tip and the bends of planform and
spars, as few as keep the 35 % chord line and the middle of the
continuous spars within 2 % of the chord. A straight tapered surface
gets a straight line. The knots do not depend on the lay-up, so the line
changes continuously with it: a step of the shear centre at the edge of a
lay-up zone or at the end of a web must not kink the axis, because a kink
turns bending into torsion. Beside such a step the line passes through
its middle; the remaining distance e is a torsion error Q e and is reported
(`shear_center`, a warning above 5 % of the chord). Largest distance in the examples: Starship wing at the end
of a web (y = 2.5 to 2.75 m), about 0.17 m or 6 % of the chord, elsewhere
below 3 %. Until 2026-12-26 the knots were chosen by the shear centres; one
ply then moved a knot and the loads by 10 %, and the load update of the
optimizer went back and forth between two designs.

`shear_center_chord_fraction` (wing, tail, fin) is an optional
prescription: for a surface without cross-sections, where nothing can be
computed (an error asks for it), or to reproduce another calculation.

In the optimizer the line follows every design over the same knots
(`shear_center::follow`), so a moved spar takes its axis along.

Effect of the change from entered fractions (30 to 42 % chord) to the
computed line (2026-12-15), smallest section-strength RF: V-tail example
wing 1.786 → 1.568 and tail 1.314 → 1.220, VariEze wing 1.001 → 0.975,
Starship forward wing 0.474 → 0.504, Legacy within 2 %.

## Commands

    mulabit project new --template <name> --name <airplane> --span <m> --mass <kg> [options] <new.json>
    mulabit project build <project.json> --out <dir>
    mulabit project run   [--format listing|json] [--output <file>] <project.json>
    mulabit project check <project.json>
    mulabit project optimize [--apply] [--json] <project.json>
    mulabit project sections [--apply [--keep <value>]...] <project.json>
    mulabit project stall <project.json>
    mulabit project stability [--mass-case <name>] <project.json>
    mulabit schema --project | --project-run | --library
    mulabit library list | show <name> | import <project.json> <name>...

* `new` creates a project file from a template ("New project" below).
* `build` writes one `.dat` and one `.json` per component deck. Each file
  starts with a "GENERATED from project ... DO NOT EDIT" header; you edit
  the project, not the decks. Warnings and errors from the checks go to
  stderr.
* `run` builds the decks in memory, computes them and prints the
  aircraft summary:
  * the derived quantities;
  * the critical RF/MoS per component and control surface: the smallest
    margin of all strength (section, ply) and stability checks (panel
    buckling, wrinkling, dimpling, crimping, column buckling, crippling) with the
    check it belongs to, its zone, station and load case, and the smallest
    strength and stability margins side by side;
  * the smallest RF/MoS of the aircraft, also with its check;
  * section strength and root loads per component: number of load cases,
    governing station, J, RF/MoS, governing load case, root Q/MB/MD;
  * with the regulation generator, the generated load cases: one line
    per case with component, title, mass case, n, speed and the
    paragraphs of the code;
  * the consistency checks.

  `--format json` gives the same as a document (schema
  `docs/schema/mulabit-project-run.schema.json`); top-level sections:
  `critical_margins` (per component `critical`, `strength`, `stability`),
  `components`, `control_surfaces`, `layup_zones`, `stiffness_targets`,
  `buckling` (docs/BUCKLING.md), `ply_strength` (section "Lay-up"),
  `mass_breakdown` (section "Mass
  breakdown"), `modes` (docs/MODES.md), `generated_load_cases` (null
  for explicit load cases), `derived`, `diagnostics`.
* `check` prints only the diagnostics.
* `optimize` sizes the lay-up zones for minimum mass and prints a
  proposal; `--apply` writes it (docs/OPTIMIZER.md).
* `sections` computes the section values from the contours and prints them
  beside the entered ones; `--apply` enters them (section "Section values
  from the contour").
* `modes` computes the normal modes of the stick model (docs/MODES.md).
* Exit codes (same scheme as `run`, docs/USAGE.md section "Exit codes"): 1 if the
  project cannot be read or is invalid (JSON, schema, unknown names); 3 if
  a consistency check reports an error (`build`, `check`, `run`) or, for
  `run`, a component deck has error diagnostics; with `--strict` 4 for
  warnings. RF < 1 (MoS < 0) is a result, not a program failure: it is
  reported in the output and the exit code stays 0. The output is written completely in every case; a
  summary line goes to stderr.

The project is validated like the input JSON. Unknown fields are errors,
and every message names the field path and its unit. Unknown speed,
load-factor or point names are errors, and so are steps that are not
allowed in a component's structure.

### New project

    mulabit project new --template legacy --name "Tourer" --span 8.5 --mass 1100 tourer.json

`project::new_project` scales one of three examples to the span and the
take-off mass (largest mass of the mass cases) of the new airplane; the MCP
tool `project_new` (docs/MCP.md) and the start form of the GUI (*File → New
project…*) do the same.

| template | airplane |
|---|---|
| `legacy` | low wing, conventional tail, tractor propeller |
| `vtail4` | four seats, V-tail, tractor propeller |
| `varieze` | canard, fins at the wing tips, pusher propeller |

* With s = ratio of the spans and m = ratio of the masses, lengths grow with s,
  loads with m, speeds with √(m/s²) (same lift coefficients), power with
  m √(m/s²). Angles, ratios, plies and materials stay.
* Occupants are people: they keep the masses of the template. Empty mass and its
  items, baggage and fuel all grow with one other ratio, so that the mass case
  that reaches the take-off mass first is exactly there; every mass case is the
  sum of its parts, so others can stay below it. If nothing is left beside the
  occupants, or less than the scaled parts and the finish weigh, the take-off
  mass is refused. Because the occupants do not scale, the centre of gravity
  moves in relation to the wing: a mass case can leave the limits of the
  template (reported as info `cg_in_limits`).
* Options replace a scaled start value: `--power` (kW, maximum continuous),
  `--vc`, `--vd`, `--vf` (km/h EAS, `--vf` only for a template with flaps),
  `--n-positive`, `--n-negative`. Numbers have a decimal point. The load
  factors must reach the least ones of CS 23.337. Without `--n-negative` that
  of the template grows to the least one for the positive.
* VA is not an option: it follows the span, the mass of the mass case and the
  positive load factor.
* The deck names begin with the file name. The notes of scaled values say that
  they are assumptions: replace them.
* **The plies are not verified for the new size:** the ply counts are those of
  the template. Compute the project and size the lay-up (`optimize`).
* In the GUI the scaled start values change after a click. The file is asked for
  last and written once the project has been computed. Name and description are
  changed later on the page *Aircraft*, "Name and description"; the titles of the
  decks are entries of their own. Masses, speeds and engine are replaced in the
  "Input tables", the shape on the pages *Grundriss* and *Rumpf*.
* The start values and the warnings and errors of the consistency checks are
  printed. A size far from the template can give errors: the file is written,
  exit code 3. An existing file is never replaced (exit code 1), nor is a file
  written if a start value is wrong or the loads cannot be generated.

## Consistency checks

Each diagnostic has a severity (Hinweis/info, Warnung/warning, Fehler/error),
a component and a check name. The messages are German, like the other core
diagnostics.

| check | severity | what |
|---|---|---|
| `cg_limits` | error/warning/info | forward limit not ahead of aft; limit outside the MAC; limits missing; limits by mass: empty list, mass not above 0 or entered twice (error), a corner without a mass case (info) |
| `cg_in_limits` | error/info | every mass-case CG within the limits at its mass (reports the % MAC) |
| `fuel`, `wing_mass`, `component_masses` | error | fuel within 0..mass; wing + tail mass below the mass without fuel |
| `fuel_mass` | warning/info | integral of the BALL distribution equals the fuel mass (1 %) |
| `control_surface`, `fuel_tank` | error | span ranges within the half span |
| `control_surface_in_fuselage`, `fuel_tank_in_fuselage` | warning | starts inside the fuselage half width at the wing root |
| `root_in_fuselage` | error | wing root LE z within the fuselage height |
| `root_on_fuselage` (HT, VT) | error (x) / warning (z) | tail root on the fuselage |
| `components.vertical_tail` (validation) | error | incomplete fin structure model (the required fields together); lay-up zones without structure; more than one fin control surface with a fin deck |
| `tail_arm` | error/info | L_H > 0 (aft tail) or L_H < 0 (`horizontal_tail.role = "canard"`); reports N_H, L_H, z_L |
| `canard_wash`, `canard_flight_test`, `canard_upwash` | info, info, warning/info | canard: lift loss and moment on the wing; flight test of 23.301(b); entered upwash against the lattice |
| `canard_upwash_factor` | error/warning/info | canard: `aerodynamics.canard_upwash_factor` not ≥ 1 (error); entered without a canard (warning); the value with its note (info) |
| `section_in_segment`, `section_order` | error | RUMP sections inside their segment, ordered forward to aft |
| `load_point_on_fuselage` | warning/info | fuselage load positions on the fuselage (warning); a generated case has the line of action of a resultant, which may lie outside (info) |
| `speed_above_vd` | warning | a load-case speed above VD |
| `va_stall` | warning/info | VA ≥ VS √n_max per mass case (CS 23.335(c)(1)); reports VS, VS_neg, VSF |
| `vf_stall` | warning/info | VF ≥ max(1.4 VS, 1.8 VSF) at the largest mass (CS 23.345(b)) |
| `vb_minimum` | warning | an entered VB below min(stall/66 ft/s-gust intersection, VS √n_g, VC) (CS 23.335(d)) |
| `stall_speed` | info | no `cl_max_clean`: VS assumed from VA |
| `shear_center` | warning/info | (`project run`) computed line: number of knots and largest distance of a section (info; warning above 5 % chord, where the shear centre steps); prescribed line more than 2 % chord off a computed shear centre (warning with the lever of the torsion error) |
| `units` | warning | kgf material library with N loads |
| `hinges` | error/warning | at least two supports at different stations, of one kind, with stiffnesses > 0 (rotational stiffness only on tracks) (warning: surface data without supports, the surface gets no loads) |
| `indeterminate_supports` | info/warning | a surface on more than two hinges or on tracks: what the reactions contain; warning when the parent had to be taken at rest, with the reason |
| `fowler_travel` | info | a wing flap with a split airfoil in the middle of its span: the chord fraction where the extended flap puts its load into the wing ("Split airfoils", Fowler travel) |
| `hinge_range`, `actuator_range`, `mass_balance` | error | hinges, actuator and mass balance inside the surface span; horn arm > 0 |
| `hinge_overhang` | info | a hinge at (within 5 % of the span) or beyond a surface end: higher bending moment than with an overhang of ~0.2 L |
| `hinge_behind_web` | error | the hinge line lies aft of the parent's last STEG web (checked at both ends and at the hinges) |
| `surface_overlap` | error | two surfaces of one parent overlap in span |
| `deflection_limits` | warning | flap, aileron or rudder without deflection limits (no deflection cases) |
| `control_surface_loads` | info | explicit load cases: no control-surface loads |
| `environments` | info/warning | the environments with their data sets per zone (without `environments`: only `rt_dry` is evaluated); components without a load case in an environment (info); load cases no environment covers, and shells of smeared `materials.items`, which have no data sets (warnings) |
| `library_entry` | info | (`check`/`run` and GUI) a project entry with `source = library:<file>#<name>` differs from that library entry, or the entry is no longer in the library (only loaded libraries are checked) |
| `layup_balance` | info | a stack is not balanced (A16, A26 ≠ 0): the section analysis smears every ply group as ±θ |
| `distribution_range` | error | (`project run`) a thickness distribution (LIVT) of a stack does not cover the computed stations and the two evaluations use different thicknesses there: beyond the table the section analysis goes straight on with the last interval, the lay-up (buckling, ply check, damage tolerance) keeps the end value. The margins at these stations do not hold; extend the table to the last station (a constant last interval gives the same value in both). Not seen by `project check`, which computes no sections; tables of explicit `shell` steps are not checked |
| `rib_range` | error | a rib outside 0 … b/2 (fin: height) |
| `load_introduction_on_rib` | warning | where ribs are given: a hinge or actuator more than 30 mm from a rib |
| `frame_range` | error | a frame outside the fuselage outline |
| `load_introduction_on_frame` | warning/info | a wing, HT or fin web at the root (spar attachment) or a gear point more than 30 mm from a frame (main gear inside the wing root chord is carried by the wing); an engine without a `firewall`/`engine_mount` frame; info when a frame `carries` the point |
| `frame_rings` (mass_breakdown) | info | number and mass of the frames with a profile; they reduce the derived fuselage structure ("Frame profiles") |
| `frame_stiffness` (fuselage, run) | warning/info | per frame with a profile: its bending stiffness below (warning) / above (info) the guide value after Shanley, or why it is not checked; no margin ("Frame profiles") |
| `frames` | info | no frames given: nothing checked, long fuselage panels |
| `stiffness_target` | warning/info | (`project run`) a target missed or not evaluated (warning) / fulfilled (info) |
| `buckling` | warning/info | (`project run`) per zone the smallest buckling margin: criterion not met (warning) / met or no compression and shear (info); `buckling_convergence` (warning if one of them is insufficient, else info) panels whose Ritz series still changes by > 2 % and that count with a conservative value from below; `buckling_narrow` (info) one per zone with strips too narrow for a plate, and what is checked there; `buckling_bays` (info) the bays between ribs or frames without a computed station, or with one only at the less loaded end, where the largest load is not checked (docs/BUCKLING.md) |
| `ply_strength` | warning/info | (`project run`) per owner the smallest per-ply margin (first-ply failure, section "Lay-up"): not sufficient (warning) / sufficient (info) |
| `surface_strength` | warning/info | smallest RF of the surface section stations < 1 (warning); no `structure` (info) |
| `surface_section` | error | the section analysis of a surface station failed |
| `mass_balance` | info | static mass balance in % of the surface moment about the hinge line |
| `flap_slipstream` | info | flap with 23.345 cases: slipstream of the take-off case (T, η, V_s/V, q_s/q, radius, overlap), or no `engine.propeller` (cases without slipstream) |
| `outline`, `fuselage_width_at_root` | info | fuselage extent, width at the root |
| `cross_section_between` | info | an entered `half_width` point between two neighbouring stations with the same cross section makes the fuselage more than 1 mm wider or narrower there |
| `mass_sum` (mass_breakdown) | error | per mass case: empty + payload + fuel ≠ `mass_kg` beyond 0.05 kg (nothing is filled in) |
| `fuselage_structure` (mass_breakdown) | error/warning/info | derived fuselage structure negative (error), below 10 % of the empty mass (warning); reports it and the empty CG |
| `finish` (mass_breakdown) | error/info | exterior finish per component: area and mass, in the component mass (error if not smaller than it) or a modelled fuselage row |
| `cg_check` (mass_breakdown) | warning/info | an entered case CG against the derived one (warning beyond 0.5 % MAC); the derived one is used |
| `loading` (mass_breakdown) | warning | a loaded item above its `mass_kg` (largest loadable mass) |
| `item_position` (mass_breakdown) | error | an item's point is unknown (CG n.a.) |
| `item_outside_fuselage` (mass_breakdown) | warning | an item attached to the fuselage lies laterally outside the local fuselage half width, \|y\| > a(x) + 0.02 m (`OUTLINE_TOLERANCE_M`): its mass is carried by the fuselage line mass although it lies outside the shell (e.g. strake/glove fuel, pods) |
| `item_on_horizontal_tail` (mass_breakdown) | warning | a payload or fuel item is attached to the horizontal surface: its inertia is in no load of the tail and the fuselage (only empty items count there) |
| `empty_cg` (mass_breakdown) | warning/info | the entered empty CG cannot be reached by the fuselage-structure ramp (warning) / reports the structure CG (info) |
| `wing_carry_through` (fuselage) | info | the carry-through segment between the spar frames (section "Wing carry-through") |
| `canopy_cutout` (fuselage) | error/info | per cutout: its range and sill, the open carry-through and cantilever stations and the sill longerons; x_end ≤ x_start (also of the longerons) or a width ≤ 0 is an error (section "Canopy cutout") |
| `cutout_bay` (fuselage, run) | info | per cutout bay: the largest side-wall couple force F = T/b with station, load case and deck, reacted ±F at both bounding frames, wall moment F L/2 (section "Torsion in the cutout bay") |
| `side_opening` (fuselage) | error/info | per side opening: range, edges and side, the station range of its row, openings that differ between left and right (computed on both sides); an upper edge not above the lower one is an error (section "Side openings with a carrying roof") |
| `window_posts` (fuselage, run) | warning | per post: largest x force per side with load case and deck, end moment, line load and edge strain; contained in no reserve factor (same section) |
| `flange_stack` (fuselage) | error | the `flange_stack` of a sill longeron profile does not exist or has a thickness distribution over the span; the profile then does not count in the section (section "Sill longerons") |
| `fuselage_line_mass` (fuselage) | error/info | per mass case: the fuselage line mass (structure, fuselage and fin items) against the fuselage and fin rows of the breakdown (error beyond 0.05 kg); the split forward cantilever / wing carry-through / rear cantilever (section "Fuselage line mass") |

## GUI: view "Flugzeug"

*Datei → Öffnen…* accepts a project JSON. The file is recognised by its
`"format": "mulabit-project"`. Opening it builds and computes all decks,
and the navigation gets a **PROJEKT → Flugzeug** entry.

The three-view shows the side, top and front views at one scale, with an
x grid every 0.5 m. It contains:

* the fuselage outline and axis;
* the wing and HT planforms, with control surfaces (hinges as diamonds,
  tracks as a bar with two rollers, the actuator as an open square), STEG web lines (at their
  chord fraction of the local chord, root to the end of the straight part, so
  always inside the planform; see "Spar lines", linear between the
  section stations) and the MAC;
* the root profiles with their incidence and the webs as the root-section
  height at the web station, and the VT with its rudder (hinges, actuator);
* the CG range (a short bar on the fuselage axis / centre line) and the
  mass-case CGs, the aircraft neutral point (LSTB),
  N_H and the VT centre of pressure;
* the fuselage segments, with their RUMP sections and RULA load arrows;
* the reference points;
* a legend with the symbols this project contains. Centre-of-gravity signs
  that would cover each other share one sign (tooltip: every mass case), and
  labels move apart by rows.

Tooltips show the derived values and the governing RF. Clicking a
component loads its generated deck into the other views (Grundriss, or
Rumpf for a fuselage segment). Below the drawing are the summary table
and the diagnostics, plus *Neu laden* and *Decks schreiben…*.

Below **Flugzeug** the navigation lists the control surfaces under their
parent (Flügel → Klappe, Querruder; Höhenleitwerk → Höhenruder;
Seitenleitwerk → Seitenruder); they are also rows of the summary table.
The surface view shows the plan of the surface (hinges, actuator, mass
balance), Q, M and T of the selected load case along the span, the case
table with hinge reactions and hinge moment, the maxima, the
control-system load, the section stations with RF/MoS, and the point loads
fed back to the parent.

Screenshots:

    cargo run --release -p mulabit-gui --example screenshots -- <dir> --project examples/legacy/LEGACY_PROJECT.json

**Fuselage page** (deck of a fuselage segment): the drawing shows the segment
and the outline beside it up to the next segment or the end of the fuselage; the
engine compartment (cowling) is coloured. The outline points of all of it can be
clicked and dragged. The table *Ausschnitte* lists the cutouts, adds a canopy or
a side opening in the longest free frame bay of the segment outside the
engine cowling, or the next one where it fits (without sill
longerons) and removes one together with its sill longerons
(`project::geometry_rows`).

## Named definitions

Stacks, airfoils, ply and core materials, fuselage cross sections, cap
profiles, mass cases and items, points, speeds, load factors and load cases
stand once in the project and are referred to by name.
`project::definition_edit` knows every field that holds such a name and does
the work for the GUI and the MCP tool `definitions` (docs/MCP.md):

| definition | referred to by |
|---|---|
| stack | `layup_zones[]` of the surfaces, control surfaces and fuselage ranges (or entered segments), `carry_through.floor_stack`, `window_posts`, `stack` of a pressure bulkhead, `flange_stack` of a cap profile (at the sill longeron or named), `stack` of a named profile |
| airfoil | `airfoil_stations[]`, `section` of a control surface, `fowler_flap` of another airfoil |
| ply and core material | layers of the stacks |
| fuselage cross section | `components.fuselage.height[].cross_section` ("Named cross sections" below) |
| cap or frame profile | `profile_name` of a sill longeron ("Sill longerons") or a frame ("Frame profiles") |
| frame (listed only) | `frame` of a pressure bulkhead |
| crippling curve (listed only) | `crippling_curve` of a cap profile (at the sill longeron or named) |
| mass case | `mass_case` of the entered wing and tail load cases and of `optimizer.frequency_limits` |
| mass item (without `mass_breakdown` a concentrated mass) | keys of `mass_cases[].loading_kg`, `engine.mass`, `engine.propeller.mass` and `nose_gear.main_gear_mass` of the load generator |
| reference point | `at` of mass items and concentrated masses, `frames[].carries`, `nose_gear.wheel` and `.main_gear`, load points of the entered fuselage load cases |
| speed | `speed` of the entered wing and tail load cases; `mass_cases[].speeds_kmh` where it overrides a speed of the aircraft. A speed only mass cases have (VA) is defined there |
| load factor | `load_factor` of the entered wing load cases |
| title of an entered load case (rename only) | `environments[].load_cases` (paragraphs and titles of generated cases are no references), `load_case` of a stiffness target |
| alpha distribution of the wing (listed only) | `distributions` of the entered wing load cases, `load_cases.regulation.wing` |
| fuselage segment (listed only) | `segment` of the entered fuselage load cases |

* **Copy**: under a free name (`<name>_2`, `<name>_3`, …) at the end of the
  list. Nothing refers to the copy yet. The optimizer can choose every core of
  the project, so also the copy of one.
* **Rename**: every reference follows. The name must be free within its kind;
  a ply material has at most 28 characters, a core material at most 35, the
  title of a load case 26 (fuselage: 35). The names the program itself reads
  or derives are fixed: the speeds VA, VB, VC, VD, VF and VMC, the load factors
  `maneuver_positive`, `maneuver_negative` and `flaps_positive`, the derived
  points. The titles of generated load cases contain the name of the mass
  case; an environment or stiffness target with such a title does not follow.
* **Delete**: only what nothing refers to.

Data sets (`conditions[]`) are renamed on their own page ("Material data per
condition").

GUI: *PROJEKT → Definitionen* lists the definitions of a kind with the number
of their uses and, for the selected one, the places in words. A new stack
starts with one ply of a material the project has; new airfoils come from the
NACA formula or a file ("Airfoils"), materials from the library. The page also
shows the contour of an airfoil and the layers of a stack to be edited, also of
one that no zone uses. *Profile* has the same list of airfoils. Every action is
one step to undo; the file changes with *Projekt speichern*. Mass cases, items,
points, speeds, load factors and load cases are not on this page: they are rows
of the "Input tables".

**Change of a stack that several places use.** In *Lagenaufbau* a change is
made at one zone, but the stack may serve others. After the entry (mouse button
released, field left) a dialog names the other places and asks:

* **for all n places**: the stack itself changes;
* **only here**: the zone gets a copy of the stack under a free name and the
  copy changes; everything else keeps the old stack;
* **cancel** (also Esc): nothing changes.

Until the answer the page shows a preview and the project stays as it is. The
change with its copy is one step to undo. The answer holds while the same zone
with the same stack stays selected; another zone, or another stack for this
zone, asks again. There is no question if nothing else uses the stack, if the
entry leaves the value as it was, for the choice of another stack for the zone
and for a thickness over the span (it belongs to the component, not to the
stack). On the page *Definitionen* there is none either: the stack itself is
edited there, a line says for how many places.

**Drop-downs at the element.** Which definition a place uses is chosen where
the element is selected; every choice is one step to undo:

* *Grundriss*, control surface with a `section`: its airfoil;
* *Rumpf*, frame: its purpose. A spar attachment moves to another frame in two
  choices; in between the number of spar attachments is wrong and the project
  cannot be computed. With the second choice the limits of the structure
  ranges that lay at the old spar frame follow to the new one, as when a frame
  is dragged. Sections, sill longerons and the engine compartment stay: the old
  frame is still there. With a single spar attachment take the purpose from the
  old frame first, otherwise the limits stay;
* *Rumpf*, frame: its profile, or a new one with start values ("Frame
  profiles");
* *Rumpf*, cutout whose sill longeron has an angle or hat profile: the flange
  stack, without one that of the zone;
* *Rumpf*, collapsed section *Zuweisungen* below the tables: frame and stack of
  the two pressure bulkheads (with `pressurization`), stack of the window posts
  (with side openings; without a stack the posts carry nothing), stack of the
  carry-through floor (automatic without an entry, see `floor_stack`).

Stacks with a thickness over the span are not offered: the parts of the
fuselage have no span to take it from.

### Named cross sections

A cross section of the fuselage that several stations share is entered once in
`components.fuselage.cross_sections[]`; a station of the side outline
`height[]` refers to it with `cross_section`. The cabin of
`examples/starship`:

```json
"half_width": [ ...,
  { "x_m": 3.073, "half_width_m": 0.838 },
  { "x_m": 9.106, "half_width_m": 0.826 }, ... ],
"height": [ ...,
  { "x_m": 3.988, "axis_z_m": 0.0, "cross_section": "cabin" },
  { "x_m": 8.23, "axis_z_m": 0.0, "cross_section": "cabin" }, ... ],
"cross_sections": [
  { "name": "cabin", "label": "Kabine",
    "half_width_m": 0.889, "upper_m": 0.889, "lower_m": 0.889 } ]
```

| key | meaning |
|---|---|
| `cross_sections[]` | `name`, `half_width_m` (a), `upper_m` (b) and `lower_m` (b'), each above 0 and up to 5 m, optional `upper_shape_factor` and `lower_shape_factor` (0.8 … 1.4), `label`, `note` |
| `height[].cross_section` | name of the cross section of the station |
| `height[].width_scale`, `height_scale` | optional factors on a and on both half heights at this station (0.1 … 10, absent: 1); the result is rounded to 10⁻⁶ m. The shape factors are not scaled |

A station has either a cross section or numbers of its own:

| value | station with `cross_section` | station without |
|---|---|---|
| axis `axis_z_m` | entered at the station | entered at the station |
| half heights b, b' | cross section × `height_scale` | `upper_m`, `lower_m` (required) |
| half width a | cross section × `width_scale` | `half_width`, linear between its points |
| shape factors | cross section, else the structure range or segment | the station's own, else the structure range or segment |

* Both together is an input error: `upper_m`, `lower_m`, a shape factor or a
  point of `half_width` at the x of a station with `cross_section`. A scale
  without `cross_section` is one too.
* Points of `half_width` *between* the stations stay valid; the width runs
  through them. `cross_section_between` reports one that bulges a stretch with
  the same cross section at both ends.
* Between the stations a, the axis, b, b' and both factors run linearly in x,
  each for itself, whether the numbers come from a cross section or not. There
  is no loft and no tangent condition.
* The shape factors reach the section analysis (RUMP) only. The fuselage in
  the lattice, its free moment, drag, shell mass and paint take width and
  heights, with the perimeter of the ellipse.

**Changing a shared cross section** (`project::cross_section_edit`). A size or
shape factor changed at a station belongs to its cross section: either all its
stations follow, or only this one; it then gets a copy, and the copy changes.
A size entered at a scaled station is divided by its scale; the scale stays, so
the station goes on following the cross section. The axis and x belong to the
station alone. Taking the cross section away writes its values to the station
as numbers of its own and leaves the outline as it is.

In the GUI, page *Rumpf* with a station of the side view selected:

* the drop-down *Querschnitt* assigns a cross section or gives the station its
  own numbers back. The station takes the size of the cross section; with *Maße
  der Station behalten* the scales are set so that it keeps its own. If one
  factor each for width and height cannot do that, a message says so and the
  size of the cross section applies;
* *Als Querschnitt anlegen …* makes a cross section from a station with its own
  numbers;
* the scales change only in their own two fields;
* a grip, a dimension or a number that changes a cross section other stations
  use too asks as for a shared stack above: for all places, only here or
  cancel. The answer holds while the same station stays selected. Moving the
  station or its axis asks nothing.

The values of a cross section itself are edited without a question on the page
*Definitionen* and in the list *Rumpfquerschnitte* of the page *Rumpf*. In the
drawing, stations with a cross section have filled marks.

## Input tables

Masses, speeds, points and load cases are edited in tables beside the results
they change (`project::table_edit`): button *Bearbeiten* on the pages
*Massenaufstellung* and *V-n-Diagramm*. The mass page of the Legacy example
(English) with a new mass case whose VA is still missing:

![Input tables of the mass page: the fields of a new mass case, the missing speed VA named at its field](images/gui_input_tables.png)

| page | table | block of the project file |
|---|---|---|
| *Massenaufstellung* | *Massenfälle* | `mass_cases` with loading and own speeds |
| | *Leermasse* | `mass_breakdown` (empty mass and its CG) |
| | *Posten der Massenaufstellung* | `mass_breakdown.items` |
| | *Lackierung* | `mass_breakdown.finish` |
| | *Schwerpunktgrenzen* | `cg_limits`: none, one pair or pairs by mass |
| | *Bezugspunkte* | `reference_points` |
| *V-n-Diagramm* | *Herkunft der Lastfälle* | `load_cases.source` |
| | *Geschwindigkeiten*, *Lastvielfache* | `speeds_kmh`, `load_factors` |
| | *Lastfallerzeugung*, *Triebwerk*, *Propeller*, *Bugfahrwerk* | `load_cases.regulation` with `engine`, `engine.propeller`, `nose_gear` |
| | *Einzelmassen* | `load_cases.regulation.concentrated_masses`; only without a mass breakdown |
| | *Lastfälle Flügel*, *Höhenleitwerk*, *Rumpf* | `load_cases.wing`, `horizontal_tail`, `fuselage` |

The tables of the load generator are shown once its input exists, those of the
entered load cases with `source: "explicit"` or while there are any. Every field
of these blocks can be edited; the mouse over a label shows its key in the file.
Values have the units of the project file, whatever the unit switch says.

* A click on a heading opens a table, a click on a row its fields, a click on a
  number makes it a field. References and choices are drop-downs. A field that
  is absent shows its default or *nicht angegeben*; *✖* removes an optional entry.
* *Neu*, *Kopieren* (rows with a name), *Löschen* and, where the order is free,
  the arrows change the rows. A new name in the name field takes all references along ("Named
  definitions"). What something else uses cannot be deleted; the button names
  the places. A block goes after the tables below it: *Leermasse* after items and
  finish, the engine after the propeller.
* A new row starts without effect where that is possible: an item without mass,
  a load case in level flight or without load. A new mass case has the empty mass
  and no loading; with generated load cases it needs a VA if the aircraft has
  none. A new *Leermasse* is an assumption (largest mass of the mass cases without
  fuel), its note says so. A new engine has no power and speed and one cylinder,
  a new propeller no diameter: enter them before computing. Without power the
  loads lack the engine torque; a message at the field says so.
* Below the mass of a mass case stand the sum of its parts and, if they differ,
  *Summe übernehmen*.
* Messages of the validation and of the last computation stand at the field they
  name; the row and the heading turn red.
* A speed or load factor the load generator reads says so before it is deleted:
  it is no reference by name.
* *Herkunft der Lastfälle*: generated load cases exclude entered ones. The change
  asks first, names the number of entered cases and where their titles are used,
  then removes them in one step to undo. The way back does not copy the generated
  cases; the input of the generator stays in the file.

Every change is one step to undo. The results stay those of the last computation
until *Neu rechnen*, the file changes with *Projekt speichern*. While the
optimizer runs or its result waits, the tables are locked. Alpha distributions
can be chosen here, their values change in the project file only.

## Lay-up

`laminates` holds the ply materials, the core materials and named
stacks; a component (wing, horizontal tail, control surface, fuselage
segment) lists its `layup_zones`. A zone generates shell `shell` of the
component's cross sections from its stack, instead of a `shell` step
with library materials (giving both is an error). The names are the
stable ids: stacks and zones refer to them, so the same `laminates`
structure can later come from a library file whose entries are copied
into the project (`source` notes the origin).

| key | meaning |
|---|---|
| `ply_materials[]` | `name` (≤ 28 characters), `form` (`unidirectional`/`fabric`/`solid_wood`/`plywood`), `e1_mpa`, `e2_mpa`, `g12_mpa`, `nu12`, `density_g_per_cm3`, `ply_thickness_mm` (cured), `strength` (`tension_1_mpa`, `compression_1_mpa`, `tension_2_mpa`, `compression_2_mpa`, `shear_12_mpa`: design values without j), `label`, `source` |
| `core_materials[]` | `name`, `kind` (`foam`/`honeycomb`), `density_kg_per_m3`, `adhesive_kg_per_m2` (optional, per side: "Adhesive" below), `shear_modulus_xz_mpa`, `shear_modulus_yz_mpa`, `e_in_plane_mpa`, `g_in_plane_mpa` (default 0), `shear_strength_yz_mpa` + `compressive_strength_mpa` (together; optional for a core without in-plane stiffness, required (input error) for a core of a stack with `e_in_plane_mpa` or `g_in_plane_mpa` > 0: it carries part of the wall load, and without strengths the smeared section check would leave out the whole wall), `shear_strength_xz_mpa` (optional; moduli and strengths of a honeycomb: xz = along the ribbon, L, yz = across it, W; absent: the W value, so a foam or a known weaker value is enough; the former single `shear_strength_mpa` is read as W), `shear_strength_thickness_factors[]` (optional: `thickness_mm` of one core layer, `factor` on both shear strengths; linear between, constant beyond the entries; absent: 1), `e_through_thickness_mpa` (optional: face wrinkling; foam default 2 (1 + ⅓) G), `cell_size_mm` (optional: honeycomb dimpling) |
| `stacks[]` | `name`, `layers` from the outside to the inside: `{ply, angle_deg, count}`, `{ply, angle_deg, thickness_distribution}` (thickness in mm from the component's LIVT n, e.g. a tapered spar cap; the table in rising or falling order of y) or `{core, thickness_mm}` with an optional `angle_deg`: the direction of the honeycomb ribbon (absent: 0° = span, fuselage: axis); a stack with a core is a **sandwich**, otherwise a **solid laminate**. `fixed: true` on a layer: the optimizer leaves it as it is ("Fixed plies" below) |
| `profiles[]` | named cap profiles: `name`, `profile` ("Sill longerons"), `label`, `note` |
| `layup_zones[]` | `name`, `label`, `shell` (1 … 20), `stack` |
| `components.*.ribs[]` | `y_m` (fin: height above the root), `label` |
| `components.fuselage.frames[]` | `name`, `x_m`, `purpose` (`firewall`, `engine_mount`, `spar_attachment`, `gear`, `tail_attachment`, `other`), `carries` (point names introduced through this frame although off its station, e.g. the nose wheel of a leg on the firewall), `label`, optional `profile_name` ("Frame profiles") |
| `components.fuselage.engine_compartment` | optional `{x_start_m, x_end_m}`: the x range without distributed fuselage structure (engine group only); must reach the nose or the tail; absent: firewall to the fuselage end on the engine's side ("Fuselage structure" below) |
| `components.fuselage.pressurization` | optional cabin pressure: `max_differential_kpa`, `forward_bulkhead` and `aft_bulkhead` (`frame`, optional `stack` and `dome_radius_m`), `pressure_only_factor` (1.33), `source` ("Cabin pressure" above) |
| `optimizer` | lay-up optimizer settings (docs/OPTIMIZER.md): `rules` (`symmetric`, `balanced`, `max_consecutive_plies`, `max_ply_drop`, `min_thickness_mm`; all off by default), `core_thickness_step_mm` (1), `core_thickness_min_mm` (2), `core_thickness_max_mm` (30), `max_plies_per_group` (20), `max_iterations` (25), `max_search_iterations` (100) and `max_evaluations` (1500) per component, `subproblem` ("dual" or "interior_point") (reached without convergence: message, the search can go on), `confirm_all_neighbours` (false: a component has converged when no neighbour is lighter that the model of the search does not put clearly outside the constraints; true: every neighbour is evaluated at the end, slower; docs/OPTIMIZER.md, "Convergence and limits"), `fixed_zones` ("<component>/<zone>"), `core_allowed_zones` (solid zones that may get a core, "<component>/<zone>"; default none: a solid zone stays solid; docs/OPTIMIZER.md, "Core in a solid zone"), `inactive_variables` (ids of design variables kept at their input value, e.g. "wing/spar_cap/plies/1", "wing/web/2"; absent = all active; grammar in docs/OPTIMIZER.md, "Selection of the design variables"), `excluded_checks` (failure modes that are no constraints of the optimization, e.g. "crippling"; names in docs/OPTIMIZER.md, "Checks left out"), `move_webs`, `change_topology`, `taper` (master switches) |
| `polar_cache` | not input: section polars computed so far, written on saving (see "Kept polars"); may be deleted |
| `stiffness_targets[]` | `name`, `component` (`wing`, `horizontal_tail` or a segment name), `kind`: `tip_deflection` (`max_deflection_m`, optional `load_case` title; needs a `deflection` step) or `torsional_stiffness` (`station_m`, `min_torsional_stiffness_n_m2`); `reason` |

**Fixed plies.** The plies a zone must have whatever the loads (impact, hail,
handling, fabric over and under unidirectional plies) are layers of its stack
with `fixed: true`. The optimizer neither removes nor changes them and adds
plies between them, towards the core. There are no other minimum rules: a solid laminate is at
least as thick as its fixed plies, a sandwich has at least the core
`optimizer.core_thickness_min_mm`. Files with the former `minimum` of a zone
are refused with the name of the field; mark the plies in the stack instead.

**Adhesive.** `adhesive_kg_per_m2` of a core is the mass of the adhesive
between the core and one face; it counts on both sides. In the section the
film lies in the surface of the core, since the resin reaches into the cells:
two layers of the thickness m/ρ with ρ = 1.15 g/cm³ take the place of the
core there, with the stiffness of the core alone and the density of both. The
thickness of the sandwich and the distance of the faces stay. Absent: no
adhesive in the mass. The library entries have no value; the examples take
150 g/m² per side (assumption: film adhesive for honeycomb).

Angles are measured from the laminate x axis: spanwise for wings and
tails, along the axis for the fuselage. Moduli and strengths in MPa.

**Classical lamination theory** (`mulabit_core::laminate`): Q of each
ply, Q̄ rotated by θ, A, B, D (first layer outside, z up), the smeared
membrane moduli E_x = 1/(h a11), E_y = 1/(h a22), G_xy = 1/(h a66),
ν_xy = −a12/a11 (a = A⁻¹), first-ply failure with max-stress or
Tsai-Hill. Unit tests against Kaw's worked examples and the closed forms
of [0/90]s, [±45]s (including D16) and quasi-isotropic lay-ups.

**Smearing for the section analysis.** The section analysis takes per
layer one spanwise modulus, one shear modulus, the density and one σ and
one τ allowable. Each ply group of a stack (ply material at ±θ) becomes
one SCHA layer whose SCHI material is the balanced pair [+θ/−θ]: E, G
from CLT, allowables from the Tsai-Hill first-ply failure under Nx
(smaller of tension and compression) and Nxy; a core becomes a layer with
its in-plane moduli and strengths. The stacking order is kept (the shell
depths of the section analysis follow it). The generated materials come
first in every deck (numbered 1..n over all stacks, so the reference
modulus is the first ply group); library material k becomes n + k and
explicit `shell` steps are renumbered. Without `laminates` the decks are
unchanged.

The **zone report** (`Built::layup`, run JSON `layup_zones`) gives per
zone the plies, the construction, thickness, mass per area, A/B/D, the
smeared moduli and the coupling ratios, at the root
(control surface: its inner end) for variable ply groups.

**Frame profiles** (`project::frame_rings`). A frame takes a cross-section from
`laminates.profiles[]` by `profile_name`. The profile needs two values there
that a sill longeron has itself: `width_m`, the width on the skin, and `stack`,
the lay-up on the skin with 0° around the fuselage (without `flange_stack` also
of the other elements):

```json
"laminates": { "profiles": [
  { "name": "ring", "width_m": 0.03, "stack": "ring_plies",
    "profile": { "shape": "hat", "flange_width_m": 0.025 } } ] }
...
"frames": [ { "name": "baggage", "x_m": 3.581, "purpose": "other", "profile_name": "ring" } ]
```

An unknown profile, one without `width_m` or `stack`, and a stack with a
thickness distribution are input errors at the frame. A frame without a profile
changes nothing: no mass, no check. There are no profiles for ribs.

* **Mass**: areal mass times the widths of the elements times the perimeter of
  the fuselage (ellipse, as for the shell). One row per ring (`<frame>_ring`,
  kind `frame`) at its station; the derived fuselage structure gets smaller by
  the same mass, the empty mass stays. The ring is a point mass of the fuselage
  line mass and an item with the inertia of a thin ring in the stick model.
  **Double counting**: the program cannot tell whether a mass item already
  contains frames; take them out of that item first.
* **Bending stiffness**: the buckling checks take every frame as a rigid
  support. As a hint whether that is justified, E I of the profile about its
  centroid (without skin) is compared with the criterion of Shanley,
  E I ≥ C_f M D²/L with C_f = 1/16000 (H. Becker, NACA TN 3786, p. 24, eq. 14
  and 15, after F. R. Shanley 1949). M: largest bending moment there at ultimate
  load (limit load times safety factor, vertical and horizontal combined,
  linear between the computed stations); D: the larger one of width and height;
  L: mean of both neighbouring bays, at the first and last frame the one bay.
  The use of ultimate load, of D for a section that is not round and of the mean
  bay are choices of this program.

Limits: C_f is the cutoff of tests in pure bending with small metal cylinders
with stringers and frames; a sandwich shell without stringers may need less, and
nothing shows that it holds there. In a light aircraft the guide value is small (a
few N m² in the Legacy example), so nearly every real profile exceeds it: that is
no proof that the frame is stiff enough for its fittings. The formula assumes equal bays: a frame
beside a very short bay (two fittings close together) gets a large guide value.
The result is a diagnostic, no margin, and not known to the optimizer. The full
perimeter counts also under a canopy, where the ring is too heavy. A plate in
the ring (firewall, bulkhead) is not included. Frames stay rigid in the stick
model and in the cutout bay; their strength (fittings, gear, cutout-bay forces
±F, cabin pressure) is not checked.

In the GUI, page *Rumpf* with a frame selected: drop-down *Spantprofil*, *Neues
Spantprofil …* (a hat with start values, labelled as such in its `note`), ring
mass, stiffness, sketch and values. A value of a profile that is used elsewhere
too asks as for a shared stack.

**Panel boundaries** (`frames::panel_boundaries`, per zone owner), for the
buckling analysis (plates and the columns of caps and sills): every rib or
frame of the owner. What holds the skin where none stands at an end:

* **Symmetry plane** of the wing and of a tail or canard with a continuous
  skin: nothing. The first bay reaches from the first rib to its mirror
  image, twice the distance of the rib from the middle. A root rib or
  carry-through fitting that holds the skin is entered as a rib at
  `y_m: 0`. (With the middle as a support the bay of the largest loads had
  half its length: k = 6.25 instead of 4 in compression and 9.34 instead of
  6.34 in shear for a flat bay of a/b = 0.5 and 1.)
* **Kink** in the middle of a V-tail, **root of the fin** (attached to the
  fuselage) and the **tips**: assumed to be supports.
* **Fuselage segment**: the frames of the whole fuselage; a segment that
  starts or ends between two frames gets the whole bay. Nose and tail end
  are assumed to be supports.
* **Control surface**: a structure of its own, the ribs of the wing or tail
  do not hold its skin. Its supports are both ends (assumed end ribs), a rib
  at every hinge, and the optional `control_surfaces[].ribs` (`y_m`, span
  stations of the parent as for the hinges).

**Buckling** (`project::buckling`, docs/BUCKLING.md): every skin and
web panel of the zones (runs of one shell between web junctions and
shell changes, at least 10 thicknesses wide) at every computed station,
between the ribs/frames around it (long panel without them), under
every load case: Ritz eigenvalue λ for combined N_x, N_xy (full ABD
including B and D16/D26, curvature, sandwich core shear) plus face
wrinkling, dimpling and crimping. Sandwich: no buckling up to ultimate,
RF = λ/j; solid laminates: up to limit, RF = λ. Top-level
`buckling.edges` (`simply_supported` default, `clamped`); optional
`buckling.honeycomb_wrinkling_coefficient` (0.60, wrinkling on a honeycomb),
`buckling.cap_crippling_zones` (spar-cap zones checked as columns on the
web's elastic foundation, docs/BUCKLING.md). Run JSON
`buckling` (`zones[]` governing panel per zone, `panels[]`), listing
block "Buckling", diagnostics `buckling`.

**Per-ply strength** (`project::ply_strength`): the section analysis
checks every shell against one normal and one shear allowable of its
smeared layers (the SCHI allowables of a ply group are the first-ply
failure of the balanced ±θ pair under pure N_x and pure N_xy), so it
does not see the interaction of normal and shear load inside a ply, nor
the different stresses of the +θ and −θ plies of a group under combined
load. The project run therefore checks every lamina in its material
axes: at every computed station, every contour segment of a lay-up zone,
its ends and the contour points between them (a skin from crown to belly has
no shear flow at its ends, but V/(πR) at the side; a web and a short cap have
only their ends, so the small rise of the shear flow over the height of a web
is not seen), every load case: membrane load N_x = σ t from the
bending stresses, beside a canopy cutout and in a window row also from the
side-wall couple of the torsion (section "Torsion in the cutout bay"), in a
window row also from the shear force; N_xy = q_Q + q_T, N_y = 0 (as in the
section analysis; with cabin pressure see below), LIMIT. The damage tolerance
uses the same loads;
mid-plane strains ε = A⁻¹ N of the whole stack (B neglected), ply
stresses in the material axes, failure index of the criterion of the
smeared allowables (Tsai-Hill with the tension or compression strengths
by the sign of the stress, `layup::SCHI_FAILURE_CRITERION`; the ply
allowables X_t, X_c, Y_t, Y_c, S of the material library). λ = 1/index
(first-ply failure at λ times the limit load), RF = λ/j against ultimate
like the section RF. The sign of the ply angle against the contour
direction is not defined by the deck geometry, so both shear
directions are checked (equal for balanced stacks). A ply group whose
thickness table is 0 at the station has run out and is not checked. Cores
carry no ply allowables and are not checked here. Only in the project evaluation: the
card-format deck listings stay unchanged. Run JSON `ply_strength`
(`criterion`, `stations[]` per owner and station the governing ply with
layer, material, angle, load case, N_x/N_xy, λ, margin and the smeared
`section_margin` of the same station; `zones[]` per zone its governing
station, over all stations of the zone, also those where another zone governs;
null only if no ply of the zone is loaded), listing block "Per-ply strength", diagnostics `ply_strength`
(per owner the smallest ply margin; warning if not sufficient), GUI
*PROJEKT → Lagenaufbau* (line "Lagenfestigkeit" of the selected zone).

**Cabin pressure** (`project::pressurization`, `project::pressure_bulkhead`):
`components.fuselage.pressurization` puts the largest differential pressure
Δp between two bulkheads:

```json
"pressurization": {
  "max_differential_kpa": 57.9,
  "forward_bulkhead": { "frame": "pressure_bulkhead", "stack": "bulkhead_flat" },
  "aft_bulkhead": { "frame": "rear_spar", "stack": "bulkhead_dome", "dome_radius_m": 0.39 },
  "pressure_only_factor": 1.33
}
```

Load states after 14 CFR 23.365, all LIMIT: every load case of the fuselage
without and with Δp (a), and the pressure alone times `pressure_only_factor`
(d; default 1.33, with j = 1.5 twice Δp as ultimate load). Landing cases get
the full Δp too (conservative). Vessel formula with the radius r of the
section (its larger half extent): N_y = p r around, N_x = p r/2 along. The
plies of a wall are not strained alike: the hoop strain of a ply is w/r_k, and
the inner face moves further than the outer one by the compression of the core
between them, w_i = w_o (1 + S_o t_c/(E_c r_o²)) with the hoop stiffness S_o of
the outer face. Both are small for a thin wall (2 % for 20 mm at 0.9 m).

The pressure enters the per-ply check, the damage tolerance (without the
pressure-only case, which is not a repeated load) and through them the
optimizer. Section strength and buckling use the cases without pressure: the
pressure pulls on the shell, which only raises the buckling load.

A bulkhead with a `stack` is checked under the pressure alone: domed
(`dome_radius_m`) as a sphere in tension, N = p R/2; flat as a simply supported round
plate with the radius of the fuselage, M = (3 + ν) p a²/16, Q = p a/2, i.e.
plies, wrinkling of the faces, their dimpling into the cells of a honeycomb
(docs/BUCKLING.md; either face may be the compressed one, and the middle is
compressed in every direction, so the smallest value of all counts) and shear of the core. Without `e_through_thickness_mpa` or
`cell_size_mm` of a honeycomb, or the shear strengths of a core, the check is left out and named in a diagnostic
`cabin_pressure`. Crimping needs a membrane load, which the flat plate does not
have. A honeycomb thicker than
the tested one carries less shear stress
(`shear_strength_thickness_factors`; Hexcel, *HexWeb Honeycomb Attributes and
Properties*, p. 15); a flat bulkhead may therefore have several cores with plies
between them. The ply groups count as thin sheets: τ = Q ΣE t e/(ΣE t e²), with
two equal cores the same Q/d in both as with one core. A zone of a shell may
have only one core (input error), because buckling, wrinkling and crimping
know one. The margins stand in
`critical_margins[]` as `fuselage/<frame>`, the mass of the lay-up in the
diagnostic `cabin_pressure`. The bulkheads are not variables of the optimizer.

The dome is assumed to curve **away from the cabin** (pressure on its hollow
side); the input does not state the direction. A dome that curves into the cabin
is in compression with the same N and can buckle: not checked, an info
diagnostic `cabin_pressure` names the assumption.

Not covered: bending of the shell at frames, bulkheads, windows and doors;
buckling of a dome that curves into the cabin;
bending of a section that is not round (warning); pressure on the floor of the
carry-through; the joint of the bulkheads and the ring at the edge of a dome.

**Damage tolerance** (`project::damage_tolerance`): a substantiation of its
own beside strength and stability, for the **principal structural elements**
only (elements whose failure would be catastrophic). A lay-up zone is one
with `"pse": true`; which zones are, is an engineering decision of the
project. No-growth approach (23.573(a), AC 20-107B): a damage that may stay
undetected must not grow under the repeated loads. It is shown by a strain
level: at LIMIT load the strain along the fibres (a fabric in both
directions) stays below the no-growth strain of the ply material,
`"no_growth_strain": { "tension_microstrain": 3000, "compression_microstrain": 3000 }`
(3000 to 3300 µm/m is usual for carbon). RF = allowable/strain **without j**,
at the points of the per-ply check and in every environment. The strain is
that of the undisturbed laminate; the allowable covers the damage. Run JSON
`damage_tolerance[]` (per PSE zone strain, allowable, station, load case,
margin) and `critical_margins[].damage_tolerance`, which is **not** part of
`critical`; own block in the listing and in the GUI. A PSE zone without a
material with `no_growth_strain` gives a warning ("nicht nachgewiesen"). The
optimizer keeps the limit in the PSE zones. Not covered: residual strength
with large damage, bonded joints, fittings, and fatigue of metal parts.

**Normal modes** (`project::modes`, docs/MODES.md): a stick model from
the computed decks — wing and horizontal-tail beams along the shear-centre
line, fuselage beam, EA/EI/GJ of the sections, mass shape of the sections
scaled to the component masses, fuel, control surfaces and mass balances,
concentrated masses, the fuselage remainder closing mass and CG of the
mass case, rigid junctions — solved free-free with the rust-fea eigen
solver. Run JSON `modes` (first mass case, full model, 10 elastic modes):
frequencies, generalized masses, shapes per node, classification
(component, deformation, symmetry, ordinal), wing torsion/bending ratio;
listing block "Normal modes"; `mulabit project modes` for other mass
cases, half models, lumped mass and the BDF export. GUI: *PROJEKT →
Eigenformen*.

**Stiffness targets** are evaluated in `project run` against the decks:
the tip |w| of the last BIEG step (case by title, or the largest), GJ
linear between the computed cross sections. Run JSON
`stiffness_targets[]`: value, limit, ratio (≥ 1 fulfilled), margin (RF =
ratio or MoS = ratio − 1); null = not evaluated with a note. LIMIT loads,
no safety factor.

GUI: *PROJEKT → Lagenaufbau* shows the zone selector, a stack sketch, the
ply table with the fixed layers, A/B/D, the zone's buckling margin with its
panel table, the stiffness targets with margins, ribs and frames, and a
table of all zones (with the buckling margin). The cross-section view of
a project deck colours the panels by their buckling margin (overlay
"RF / MoS (Beulen)"). Ribs are drawn in the
three-view and in the planform of a wing/tail deck opened from the
project, frames in the three-view and in the fuselage view.

## Material data per condition

The environment (temperature, moisture) is **not a factor**. A material
has several complete data sets with their own moduli and strengths, as a
rule `rt_dry`, `hot_wet` and `hot_dry`. Zone and load decide which one
applies: a dark upper skin in flight, the structure beside the engine and
a landing on a cold day do not see the same condition. The values must
therefore not contain an environmental knock-down: whoever gives a
`hot_wet` set and keeps base strengths already split by a hot/wet factor
(value convention of library/README.md) has that factor in `rt_dry`.

**Data sets.** The values given directly on a ply or core material are
the set `rt_dry`. The list `conditions` adds the others:

```json
{ "name": "fabric", "form": "fabric", "e1_mpa": 50000, "...": "...",
  "conditions": [
    { "condition": "hot_wet", "temperature_c": 70, "moisture": "wet",
      "source": "test report 12", "e1_mpa": 48000, "e2_mpa": 48000,
      "g12_mpa": 2500, "nu12": 0.05,
      "strength": { "tension_1_mpa": 400, "compression_1_mpa": 250,
        "tension_2_mpa": 400, "compression_2_mpa": 250,
        "shear_12_mpa": 40 } } ] }
```

(Invented numbers.) A set is complete: nothing is taken over from
`rt_dry`. Density, ply thickness, form and cell size belong to the
material. The optional core values (strengths, E_z) must be given in a set
exactly where the material has them. Condition names are free, at most 12
characters. Library files have the same structure; an import copies all
sets, and `library_entry` compares them.

**Environments.** The project lists what is substantiated:

```json
"environments": [
  { "name": "flight hot", "condition": "hot_wet",
    "zones": [ { "component": "wing", "zone": "box_skin",
                 "condition": "hot_dry" } ] },
  { "name": "landing", "condition": "rt_dry",
    "load_cases": ["23.473", "23.479"] } ]
```

- `condition`: the set of every zone without an entry in `zones`.
  `component` is the key of the results ("wing", "wing/aileron",
  "fuselage/rear"); "fuselage" means the zone of this name in every
  segment. Window posts and a floor stack of its own
  (`carry_through.floor_stack`) take the default set, the flange stack of
  a sill profile the set of the sill's zone.
- `load_cases`: paragraphs (with their subparagraphs: "23.473" includes
  "23.473(d)"; a cited range "23.421-23.425" includes "23.423") or exact
  case titles; absent: all cases. Listed load cases have no paragraph, only titles. An entry that means no case is an error.
  The load generator always sees all cases (computed wing, neutral point);
  only the cases of the decks are restricted. A component without any case
  of the environment is not evaluated in it. Cases that no environment
  covers give a warning.
- A zone whose material lacks the set is an **input error** naming
  material, set and zone. There is no fallback to `rt_dry`.

**Evaluation** (`project::environment`). For every environment the
material values are substituted; zones with different sets get copies of
the shared materials and stacks (`<name>@<condition>`). Then the ordinary
chain follows: smeared section materials, section analysis, ply strength,
buckling, stiffness. Buckling and strength therefore use the same set. The
loads that depend on the stiffness (shear centre, torque split) follow the
set as well. A deck holds 21 materials; more with the copies is an error.

**Results.** `critical_margins` is the envelope: per component the
smallest strength and stability margin with the name of its
`environment`. `environments` (JSON) and the block "Environments" (listing)
give the margins and stiffness targets per environment. All other tables,
the modes and the written decks are those of the **first** environment.
Warnings of the others are added with the prefix "Umgebung ...".

Without `environments` one run with `rt_dry` is made, with the same
numbers as before; the info `environments` says so.

Smeared materials (`materials.items`) have no data sets: their values hold
in every environment (warning if shells use them).

GUI: the aircraft page shows the governing environment in brackets behind
the check and a table of the environments. *Werkstoffe & Laminate →
Datensätze und Umgebungen* edits both (`project::condition_edit`): the lists
show names only, a click on a data set (also `rt_dry`, the base values) or on an
environment shows its values, the messages of the validation at the field they
name. A new data set is a copy of the base values, and its source says so: enter
the values of the condition. The environments follow a renamed condition once no
material has the old name. The library preview shows the data sets read-only.

## Material library

Ply materials, cores and stacks need not be typed in. They can be copied
from a **library**: `library/composites.json` (public data sheets and
literature) and `library/wood.json` (aircraft woods and plywood after
H. Winter) ship with the program (see library/README.md for the sources,
the knock-downs and the wood corrections), and user libraries (company
data, own tests) are extra files outside the repository.

**Format** (`format = "mulabit-library"`, schema
`docs/schema/mulabit-library.schema.json`, `mulabit schema --library`):

| key | content |
|---|---|
| `format`, `schema_version`, `name`, `description[]` | as in the project |
| `laminates` | exactly the project's `laminates` (ply_materials, core_materials, stacks); stacks without `thickness_distribution` |
| `ply_fibres` | fibre (material class) per ply material: `carbon`, `glass`, `aramid`, `wood` (filter) |
| `standard_stacks[]` | `stack`, `zone` (`wing_skin`, `d_nose`, `spar_web`, `spar_cap`, `control_surface_skin`, `fuselage_shell`, `rib_cap`); the plies it should keep are `fixed` in the stack |
| `wood[]` | catalogue record per wood material: `name` (= the ply material it describes, or a catalogue-only name), `species`, `product` (`solid_wood`/`plywood`), `grade`, `reference_moisture_pct`, `value_basis` (`calculation_value` = Winter's Festigkeitsrechenwert, `regulation_minimum`), `reference` (section and page), `values` (transcribed values in kg/cm² and g/cm³, keys `mulabit_core::wood::WOOD_VALUE_KEYS`), `notes` (derived values, cautions). Every wood ply material needs a record; catalogue-only records cannot be imported |

All names (plies, cores, stacks, catalogue-only wood records) of a
library form a single namespace. The
library is validated like the project. Lay-ups may be unsymmetric or
unbalanced (common in hand-laminated shells). The label says so, and the
preview shows the coupling |B|/(|A| h).

**Import** (`project::library::import`, CLI `library import`, GUI button
"Zum Projekt hinzufügen") works as follows:

- The named entries are copied into the project's `laminates`, together
  with their dependencies: the plies and cores of a stack.
- Each copy gets `source = "library:<file>#<name>"`. The project stays
  self-contained.
- A name that already exists with **the same content** is reused.
- A name that exists with **different content** is either renamed
  (`<name>_2`, …, the default; stack layers are updated) or skipped, in
  which case the project's entry is used.
- Importing the same entries again changes nothing.

The CLI validates the project and writes the canonical JSON through a
temporary file; the previous file is kept as `<file>.bak` (`project::save`). In
the GUI the import is a change of the opened project like any other: it can be
undone, *Projekt speichern* writes it the same way. It is not possible while an
optimizer run or its result is open.

**Library changed**: `project check|run --library <file>...` and the GUI
(on project open) compare each entry with a `library:` source with its
library entry, ignoring name, source and the adhesive of a core. A difference, or an entry that
is gone, gives an info `library_entry`. Nothing is changed automatically.
The public libraries are always loaded. User library files must have
different file names (`<file>` in the source tag is the file name).

GUI: *EINGABE → Werkstoffbibliothek*. The page has:

- the libraries, with buttons to add or remove user library files (the
  paths are kept in the settings);
- filters for kind, fibre/wood ("Holz"), form (incl. solid wood,
  plywood) and free text;
- the entry list with checkboxes (catalogue-only wood records without);
- a preview: ply or core values with source; for wood the species,
  reference moisture, value basis, page reference, the transcribed values
  (kg/cm² and MPa) and the notes; for stacks the sketch, ply
  table, smeared moduli, A/B/D, coupling, areal mass and zone;
- "Zum Projekt hinzufügen (n)", with an option to skip on a name clash.

*Datei → Projekt speichern* writes the project with the imported entries.

## The Legacy example

`LEGACY_PROJECT_EXPLICIT.json` reproduces `LEGACY.DAT`, `LEGACY_HLW.DAT`,
`LEGACY_RUMPF.DAT` and `LEGACY_RUMPF_VORN.DAT`. The two fuselage decks are
identical card by card. The wing and HT decks differ in three places,
where the separate decks had drifted apart:

* the material name of SCHI 3 differed between the decks (one library now);
* VD was 563.7 km/h in the HT deck and 563.8 km/h in the wing deck;
* t_mL was 0.479 m from the trapezoid formula. It is now 0.478 m, the MAC
  of the real planform including the elliptic tip.

The results agree within 2e-3 relative.

`LEGACY_PROJECT.json` (generated loads) uses ply stacks instead of the
smeared library. Since 2026-12-16 these are tested prepregs and honeycomb with
data sets per environment (SOURCES.md, "Tested materials and present
lay-ups"). The first version, compared here with the smeared library, had glass fabric (0.25 and 0.15 mm), carbon UD and PVC foam
H80, the same layer thicknesses as the library shells (SOURCES.md,
"Lay-up"). Glass fabric 0°, carbon UD 0° and the foam reproduce the
library values exactly; the ±45 group is the CLT rotation (12.74/10.42
instead of 12.7/10.4 GPa) with the Tsai-Hill shear allowable 173 MPa
instead of the hand estimate 148 MPa. RF change: wing 1.354 → 1.355, HT
1.328 → 1.318, rear fuselage 2.756 → 2.742, forward 6.912 → 6.919,
aileron 2.077 → 2.074, elevator 3.487 → 3.479. The flap has a structure
only here (aileron section and lay-up, an assumption, SOURCES.md): RF
1.712 at the inner hinge (1.709 with the former flap mass 1.5 kg). It also has minimum
lay-ups, ribs, frames and two stiffness targets. Buckling: smallest
RF 1.20 in the wing box skin at the root bay (panel buckling with the
SP-8007 knock-down, sandwich against ultimate); table in docs/BUCKLING.md.
`LEGACY_PROJECT_EXPLICIT.json` keeps the smeared library, so the
committed decks stay identical.

Since 2026-12-13 `LEGACY_PROJECT.json` enters the fuselage as one
structure (ranges 0.254 … 2.985 m: the former forward segment's shells,
2.985 … 7.1 m: the rear ones; spacing 0.4 m, torsion printout at both
clamps). Derived: forward 1.641 (firewall) … 2.447 m (main spar), 4
sections; rear 2.985 (rear spar) … 6.053 m (HT spar frame), 10 sections.
Before, forward 1.66 … 1.90 m and rear 3.50 … 5.50 m left the clamp
regions unchecked. The RULA loads are unchanged (all F, M_D and load
points identical). Strength RF: forward 6.250 (1.660 m) → 6.244
(1.641 m, firewall; the clamp 2.447 m has 10.02); rear 2.364 (5.500 m)
→ 1.730 (with the fin centre of pressure; 6.053 m, tail cone at the HT spar frame, 441 full rudder:
fin torsion in the small section; the clamp 2.985 m has 4.33). The
governing stations are the free ends with the small sections, not the
clamps: the shell grows faster than the bending moment. With the
fuselage line mass (section "Fuselage line mass"): forward 5.562, rear
1.724, still at the free ends; with the shell aft of the firewall
forward 6.244, rear 1.723; with the propeller item and the battery aft
of the firewall forward 6.562, rear 1.723.

## Mass breakdown

`mass_breakdown` makes the masses explicit and consistent. Without it the
mass cases give mass and CG alone (older projects; the stick model then
closes the case with a weighted fuselage remainder, docs/MODES.md).

| key | meaning |
|---|---|
| `mass_breakdown.empty_mass_kg` | empty mass, entered once (`source`, `note` for the origin) |
| `mass_breakdown.empty_cg` | optional CG of the empty aircraft (weighing), `{"x_m": ..}` or `{"mac_pct": ..}`: fixes the CG of the derived fuselage structure |
| `mass_breakdown.items[]` | `name`, `label`, `category` (`empty` / `payload` / `fuel`), `mass_kg` (empty: the mass; payload/fuel: the largest loadable mass), `attached_to` (`fuselage` / `wing` / `horizontal_tail` / `vertical_tail`), position `at` (point name; x, z of the point) or `position` {x_m, y_m, z_m}, `mirrored` (on both sides at ±y; mass, loading and inertia per side), `extended_position` (landing gear extended; used by the ground cases 23.473(g)/23.499(c) of the load generator), `inertia_kg_m2` {xx, yy, zz, xy, xz, yz} about the own CG or `inertia_box` {x_m, y_m, z_m} (homogeneous cuboid, I_xx = m (l_y² + l_z²)/12, ...), `source`, `note` |
| `mass_breakdown.finish` | optional non-structural exterior finish (paint system: filler, primer, topcoat): `areal_mass_kg_per_m2`, `components` (`wing` / `horizontal_tail` / `vertical_tail` / `fuselage`; absent: all present), `label`, `source`, `note` |
| `mass_cases[].loading_kg` | item name → loaded mass [kg] (per side for a mirrored item) of the payload/fuel items in this case; items not listed are empty |
| `mass_cases[].fuel_kg` | the wing tank fuel (BALL distribution), as before |
| `components.wing/horizontal_tail.mass_cg_chord_fraction` | CG of the surface structure [fraction of chord] for the breakdown (spanwise ∝ chord²); default 0.40 (`DEFAULT_STRUCTURE_CG_CHORD_FRACTION`) |

Rules (`project/masses.rs`):

* **Modelled empty parts**: the component masses of wing and horizontal
  tail (they include their control surfaces), the mass balances (added
  to the component masses, as in the stick model), and the `empty`
  items. The vertical tail has no component mass: an item attached to
  `vertical_tail` includes the rudder masses (they are placed at their
  own position, the item keeps the rest); without such an item the
  rudder masses count on their own.
* **Fuselage structure = empty mass − modelled empty parts** is the only
  derived quantity, distributed ∝ the perimeter of the elliptic fuselage
  section along the outline **outside the engine compartment** (thin
  shell, on the stick-model beam line): in the compartment there is only
  the engine group, whose item covers engine, propeller, mount, cowling
  and accessories. The compartment is the region between the firewall
  and the fuselage end on the engine's side: the engine CG (the item
  named by `load_cases.regulation.engine.mass`, its `position` or the
  reference point of `at`) aft of the most aft frame with purpose
  `firewall` is a **pusher** (compartment firewall … tail, structure
  nose … firewall); otherwise — also without an engine item — a
  **tractor** (compartment nose … most forward firewall, structure
  firewall … tail). `components.fuselage.engine_compartment`
  `{x_start_m, x_end_m}` overrides the rule; it must reach the nose or
  the tail (tolerance 0.01 m, else an input error), the structure lies
  on the other side. Without a firewall frame and an entered compartment
  the shell spans the whole outline (nose to tail).
  With `empty_cg` its CG is derived too: x_s = (m_E x_E − Σ m_i x_i)/m_s,
  reached by weighting the perimeter with a linear ramp 1 + β(x − x_p)
  (the former remainder weighting; a CG beyond the ramp limit is a
  warning `empty_cg`). Without it the empty CG follows from the shell.
  Negative mass: error; below 10 % of the empty mass: warning.
* **Exterior finish** (`finish`, `project/masses.rs`): an areal mass
  without stiffness or strength. It is **not** a layer of a stack: it
  never enters a deck (a SCHI material with E = 0 would shift the shell
  depths of the section analysis and print n.a. allowables), so no
  strength, buckling, per-ply or stiffness result can change. Wetted
  area: wing and tails the contour length per chord of their airfoil
  at the root (without one: 2, a flat plate) times the planform area (the
  fin: its trapezoid); fuselage the perimeter of the elliptic section
  integrated outside the engine compartment (the shell of the
  structure; the cowling belongs to the engine group). **No double
  counting**: on wing and tails the finish is **part of the entered
  component mass** (`mass_kg`) — the totals do not change, the stick
  model adds it to the section mass shape (areal mass × contour of the
  computed section, with its centre and polar inertia) before scaling to
  the component mass; on the fuselage it is a **modelled row**
  `fuselage_finish` (kind `finish`) that reduces the derived fuselage
  structure by its mass and is spread like the shell, without the ramp
  of an entered empty CG (stick model, fuselage line mass). Run JSON
  `mass_breakdown.finish` (area and mass per component, in the component
  mass or modelled), listing lines "exterior finish", diagnostics
  `finish` (info per component; error if it is not smaller than the
  component mass that contains it).
* **Equipment is entered, not weighted**: the shell distribution knows
  nothing about firewall, battery, panel/avionics, seats or controls.
  These concentrated shares are entered as `empty` items attached to the
  fuselage at their positions; the derived structure shrinks by their
  mass and only the remainder (shell, frames, canopy, interior) is spread
  ∝ perimeter. This keeps the model input-driven: no weighting factor
  is fitted to a target CG, every share has a position and a source or
  an assumption note. Every fuselage item and the structure load the
  cantilever sections they lie on the free side of (load generation,
  "Fuselage line mass").
* **Sum per mass case**: empty + loaded items + wing fuel must equal
  `mass_kg` within 0.05 kg (`MASS_SUM_TOLERANCE_KG`), else an error. No
  silent remainder.
* **CG**: Σ m x / Σ m of all rows (surface structures ∝ chord² at
  `mass_cg_chord_fraction`, control surfaces ∝ surface chord, fuel as the
  BALL distribution of the tanks). It **replaces** the
  entered case CG (deck LADA dx_S, CG-limit check, stick model). An
  entered `cg` stays optional as a check (`cg_check`, warning beyond
  0.5 % MAC). Reason: the positions of the items are the data; a second,
  independent CG input would be entered twice.
* **Loads**: the concentrated masses of the generator are the `empty`
  fuselage/fin items (`concentrated_masses` must be absent); the forward
  segment takes those ahead of its first section, the rear one those
  behind its last section.
* **Wing items in the wing deck**: items carried by the wing (`empty`
  with their mass, payload/fuel with their loading of the case; one not
  mirrored counts half per side) are ballast of the wing deck. LADA has
  no point mass, so each becomes a block of constant mass per length,
  `WING_ITEM_BLOCK_WIDTH_M` = 0.1 m wide (1 mm ramps) at its y and x, in
  the BALL card together with the tank fuel (mass per length summed,
  centre of gravity mass-weighted at the union of the corner points); the
  LADA masses G and G_ntr are reduced by the items (the program adds the
  ballast back), and every load case switches the ballast on. The
  corners are also knots of the LADA shear-centre line, because the
  strip integration of Q/MB/MD is cut only at those knots and stations
  (between them it steps 0.02 m and would smear a corner over half a
  step: +18 % on the 0.1 m gear block). Without wing items the deck is
  unchanged (fuel BALL only).
* **Landing gear**: the item position is the retracted (flight)
  position. The ground cases of the load generator (nose wheel 23.499 and
  23.479(a)(2)(i), landing inertia 23.473(g), main gear on the fuselage) take the segment masses with every item at its
  `extended_position` where it has one. The wheel contact points of these
  cases (reference points `nose_wheel`, `main_gear`) are a different
  quantity (ground reaction, not the mass centre of leg and wheel) and
  stay separate inputs. Legacy: 499 resultant x 3.808 → 3.917 m (nose
  gear at 1.30 instead of 1.50 m; F_V and RF unchanged). The
  landing cases of the wing (23.479–23.493, gear reactions into the wing)
  use the same points.

Run JSON `mass_breakdown` (rows per case with category, carrying
component, mass, CG, note; sums, difference, CG in % MAC, entered CG and
deviation), listing block "Mass breakdown", GUI *PROJEKT →
Massenaufstellung* (table per mass case, sums, CG bar against the
limits, diagnostics; *Bearbeiten*: "Input tables").

### The Legacy breakdown

Source: Lancair Legacy POH (RG), Feb. 2008 (SOURCES.md). The project x
is the POH datum: x = FS · 0.0254 m. Check: POH p. VI-4/5 gives forward
limit = wing leading edge at BL 27 + 5.98", aft limit + 12", MAC leading
edge + 1.96"; with the forward limit FS 87.8 the leading edge at BL 27 is
FS 81.82 and the MAC leading edge FS 83.78; the project wing gives
x(LE, y = 0.686 m) = 2.088 m = FS 82.22 and the MAC leading edge
2.1284 m = FS 83.80, so the CG range FS 87.8 … 93.81 is 10.00 … 25.0 %
MAC within 0.5 mm (the leading edge at BL 27 differs by 0.4 in, from
the generic planform). Estimates are marked in the JSON (`note`).

| item | kg | x [m] | basis |
|---|---|---|---|
| empty mass | 657.7 | 2.2337 = 10.3 % MAC (entered `empty_cg`) | POH p. II-6 standard empty weight 1450 lb; empty CG correlated to the POH p. VI-11 sample weight and balance sheet IO-550 (1553 lb at FS 87.94) |
| wing (incl. flap 2 × 1.8, aileron 2 × 1.0) | 90.0 | 2.467 structure | component mass (contains its paint 4.73 kg); CG 33 % chord = the computed sections |
| aileron mass balances | 2 × 0.4 | 2.795 | control surfaces |
| horizontal tail (incl. elevator 2 × 1.2) | 7.0 | 6.091 structure | component mass (contains its paint 0.74 kg); CG 32 % chord = the computed sections |
| elevator mass balances | 2 × 0.5 | 6.185 | control surfaces |
| engine group (engine, mount, oil/exhaust/accessories, cowling/baffles) | 227.0 | 1.016 | estimate 195 + 8 + 15 + 9 at `engine_cg` (FS 40); inertia cuboid 0.90 × 0.85 × 0.60 m (engine envelope with mount) |
| propeller (3 blades, hub, spinner) | 25.0 | 0.304 | estimate, on the thrust line 5 cm aft of the disc at the fuselage nose; I_xx 3.49 (blades as rods n m_b R²/3 + hub), I_yy = I_zz 1.75 kg m² |
| nose gear, retracted (fuselage) | 12.0 | 1.500 | estimate (extended: x 1.30, z −0.80; POH nose wheel FS 50) |
| main gear, retracted (wing, y ±0.65) | 2 × 17.5 | 2.550 | estimate (extended: y ±1.15; POH main wheels FS 104.625) |
| vertical tail (incl. rudder 2.0 at 6.751) | 5.0 | 6.462 structure | component mass (estimate, contains its paint 0.43 kg); CG 42 % of the fin MAC |
| tail cone, tail attachments | 5.0 | 6.060 | estimate at the HT neutral point |
| firewall (sheet, insulation, fittings) | 6.0 | 1.641 | assumption, at the firewall frame FS 64.6 (engine mount in the engine group) |
| battery | 12.0 | 1.700 | assumption: 24 V battery just aft of the firewall (location not from the POH) |
| instrument panel, avionics, panel wiring | 22.0 | 2.000 | assumption (FS 78.7) |
| seats (pan, cushions, belts) | 2 × 4.0 | 2.761 | assumption, at the seat arm |
| flight controls (sticks, pedals, push rods) | 10.0 | 2.500 | assumption, centroid between pedals and aft push-rod runs |
| canopy with frame (windshield, transparency, frame, hinges) | 12.0 | 2.650 | assumption; over the cockpit 2.05 … 3.25 m, z 0.60; inertia cuboid 1.2 × 1.0 × 0.4 m |
| interior (side panels, carpets, headliner, insulation, baggage lining) | 9.0 | 2.950 | assumption; spread 2.00 … 3.90 m (`inertia_box` x 1.9 m) |
| wiring harness (outside the panel) | 7.0 | 2.600 | assumption; spread 1.65 … 3.55 m (`inertia_box` x 1.9 m) |
| fuel system in the fuselage (lines, boost pump, selector, filter) | 5.0 | 2.200 | assumption; firewall to centre console, z −0.30 |
| gear retraction (hydraulic power pack, fluid, lines, nose-gear actuator) | 7.0 | 3.300 | assumption; below the baggage floor aft of the rear spar |
| fuselage paint (non-structural, 0.30 kg/m² × 11.55 m²) | 3.5 | 3.577 | estimate; `finish`, spread like the shell aft of the firewall |
| **fuselage structure (derived)** | **148.4** | **3.636** | 657.7 − 509.3; shell ∝ perimeter aft of the firewall (1.641 m), linear ramp to the entered empty CG |
| occupants (FS 108.71, y ±0.30) | A 2 × 85.05, B 2 × 77.0 | 2.761 | POH p. VI-10/11; A: (1900 − 1450 − 75 lb)/2 = 187.5 lb |
| baggage (FS 141) | A 34.0, B 11.9 | 3.581 | POH p. II-6 (max 75 lb), p. VI-10/11 |
| wing fuel | B 174.4 | 2.513 | BALL tank at 37.6 % chord (POH fuel arm FS 100.45 = 2.551 m) |
| **A (MZFW)** | **861.8** | **2.391 = 25.8 % MAC** | sum exact; 9.6 mm aft of the 25 % limit (note) |
| **B (MTOW)** | **998.0** | **2.380 = 24.7 % MAC** | sum exact |

Paint and larger fuselage items (2026-12-13, user decision: paint as a
non-structural layer, only the larger items ≥ about 5 kg discretized;
nothing fitted to a CG): the paint (`finish` 0.30 kg/m², estimate) is
9.36 kg — wing 4.73 (15.76 m²), HT 0.74 (2.46 m²), fin 0.43 (1.42 m²),
all inside their component masses, fuselage 3.46 kg (11.55 m² aft of the
firewall), a modelled row. Canopy 12, interior 9, wiring 7, fuel system
5 and gear hydraulics 7 kg are items (40 kg, positions from the outline
and the cockpit layout, SOURCES.md). Small parts (ELT, ventilation,
pitot-static, antennas, sealant) stay in the derived structure: 191.9 →
148.4 kg (CG 3.577 m, unchanged: shell distribution). Empty CG 2.270 m =
13.9 % → 2.220 m = 9.0 % MAC; case A 28.5 → 24.8 % MAC, case B 27.0 →
23.8 % MAC, both inside 10 … 25 % MAC now. Fuselage RF forward 6.562 →
6.562, rear 1.723 → 1.724 (rear RULA −6463 → −6380 N); wing, tails and
control surfaces unchanged (the paint never enters a deck).

Shell aft of the firewall (2026-12-13, user decision: ahead of the
firewall there is only the engine group with its attachments and
cowling): the 38.0 kg of shell the perimeter weighting had put into the
cowling region (0.254 … 1.641 m) now lie aft of the firewall; structure
CG 3.074 → 3.577 m, empty CG 2.139 m = 1.0 % MAC → 2.283 m = 15.2 %
MAC, case A 18.7 → 29.5 % MAC, case B 18.6 → 27.9 % MAC — both now aft
of the 25 % MAC limit (`cg_in_limits` note). Open: the estimates of the
breakdown (structure share, equipment positions) need revisiting; no
input was refitted to a CG.

Propeller as an item (2026-12-13): the former engine group of 255 kg
contained the nose wheel (12 kg), which is also the item `nose_gear`
(counted twice). Now engine group 227 kg (engine 195, mount 8,
oil/exhaust/accessories 15, cowling/baffles 9) at FS 40 and propeller
25 kg at the hub (x = 0.304 m) with its own inertia; the battery moved
from 1.60 m (ahead of the firewall) to 1.70 m. Modelled parts 468.8 →
465.8 kg, fuselage structure 188.9 → 191.9 kg; empty CG 15.2 → 13.9 %
MAC, cases A/B 29.5/27.9 → 28.5/27.0 % MAC. Forward fuselage RULA
masses (at or ahead of the firewall) 285.0 kg at 1.074 m → 270.0 kg at
0.985 m (−3 kg double count, −12 kg battery now aft of the free end):
333/361 n = +4.4 F_V −12298 → −11650 N; forward RF 6.244 → 6.562.

Empty CG correlated to the POH (2026-12-13, user decision): the POH
p. VI-11 sample weight and balance sheet for the IO-550 (the engine of
this example) gives the empty aircraft 1553 lb at FS 87.94 = 2.2337 m;
it is entered as `empty_cg` (x_m), the empty mass stays the standard
empty weight 1450 lb (p. II-6). Only the derived fuselage structure is
placed (linear ramp on its shell distribution, "Rules" above); no item
is moved. After the paint and the larger items the remainder must move
from 3.577 to 3.636 m (6 cm aft, between the firewall 1.641 m and the
tail 7.1 m: plausible for shell, frames and small parts); the check
`empty_cg` reports it (info; a target beyond the ramp limit would be a
warning). Empty CG 9.0 → 10.3 % MAC, case A 24.8 → 25.8 % MAC (aft of
the limit by 9.6 mm, note), case B 23.8 → 24.7 % MAC. The IO-540 example
p. VI-7/13 (1473 lb at FS 85.32) is a different engine and is not used.

POH check of the reference values (p. VI-5, VI-11): MAC 40.16 in =
1.0201 m, project 1.0194 m (−0.7 mm). The CG limits FS 87.8 … 93.81
(LE at BL 27 + 5.98 / + 12 in) and LEMAC = LE + 1.96 in give LEMAC
FS 83.78; the project wing has FS 83.80 (2.1284 m). The % MAC printed on
the sample sheet (FS 93.17 = 21.38 %, FS 87.94 ≈ 8.4 %) imply LEMAC
FS 84.58, 0.8 in (2.0 % MAC) aft: the POH is not self-consistent here;
the project keeps the geometry and the limits (FS 87.94 = 10.3 % MAC,
FS 93.17 = 23.3 % MAC in the project frame). Payload arms: seats
FS 108.71 (POH sheet 108.72, −0.01 in), baggage FS 141 (equal), wing
fuel FS 98.9 from the tank (POH 100.45, −1.55 in; see "Tank fuel CG"),
which moves a loaded CG forward by 1.55 in × W_fuel / W. The sample
total (2163 lb at FS 93.17) cannot be re-computed without its loading
split; with the same empty CG and the POH arms it is reproduced up to
that fuel-arm difference.

Equipment items (2026-12-13): with the fuselage structure as a plain
shell (246.9 kg at 3.074 m) the empty CG came out at 2.227 m = 9.7 %
MAC, case A at 25.25 % MAC (2.6 mm aft of the aft limit, a note) and
case B at 23.4 % MAC: the shell put firewall, panel, avionics and
cockpit equipment too far aft. Firewall, battery, panel/avionics, seats
and controls (58 kg, all assumptions, `note` in the JSON; masses and
positions chosen as typical values, not fitted to a CG) are now items;
the shell keeps 188.9 kg. Result: empty CG 2.138 m = 1.0 % MAC
(FS 84.2; for comparison only, the POH weighing example of a different
aircraft: FS 85.32), case A 18.6 % MAC, case B 17.7 % MAC, both inside
10 … 25 % MAC. The entered case CGs (both 10 % MAC = the forward limit,
a load assumption) were removed earlier; the derived CG changes no
governing wing, tail or rear-fuselage case (the tail cases run at the
CG limits).

Tank fuel CG: the project tank put the fuel at 2.466 m = FS 97.1, 8.5 cm
ahead of the POH fuel arm FS 100.45 = 2.551 m. The span limits are not
the cause (at a fixed chord fraction the fuel x changes by only about
2 cm per metre of span: the leading-edge sweep and the chord taper nearly
cancel). The chord position was: the tank is assumed to fill the box
ahead of the rear web (SOURCES.md), whose area centroid in the
NLF(1)-0215F section is at 37.6 % chord, but 33 % was entered.
Corrected to `cg_chord_fraction` 0.376 (an assumption of the example,
derived from the airfoil, not fitted to the POH): fuel at 2.513 m =
FS 98.9, still 3.8 cm ahead of the POH arm, case B 17.7 → 18.5 % MAC.
The rest is not resolved without manufacturer data: a tank between the
spars only (30 … 72 %, centroid 49 % chord) would lie 3.8 cm aft of the
POH arm; the generic planform and the assumed airfoil differ from the
real wing. No wing, tail or fuselage RF changes (the wing is governed by
case A without fuel).

Effect on the loads: the forward fuselage segment carries the retracted
nose gear (12 kg ahead of its first section) besides the engine group,
and since the equipment items also the battery (12 kg) and the firewall
(6 kg): 333/361 n = +4.4 F_V −11003 (engine only) → −11521 (nose gear)
→ −12298 N, RF 6.919 → 6.635 → 6.250 (buckling RF 21.11 → 20.58 →
19.96). Wing (1.355), HT (1.318), rear fuselage (2.364) and the control
surfaces are unchanged.

Main-gear inertia relief (wing items in the wing deck): the retracted
main gear (2 × 17.5 kg at y = ±0.65 m, x = 2.55 m) now relieves the wing
instead of counting as non-lifting mass: root shear of the governing
gust case A Boe VC +15.2 m/s 17364 → 16576 N (= 4.59 g · 17.5 kg),
root MB 28339 → 27827 N m; wing RF 1.355 → 1.375 (A Rollen VD 1/3),
box-skin buckling RF 1.441 → 1.470, tip deflection 0.0876 → 0.0873 m.

## Load generation

Loads are resolved through the trait `project::loads::LoadGenerator`:

```rust
pub trait LoadGenerator {
    fn generate(&self, project: &Project, derived: &Derived)
        -> Result<ResolvedLoads, Vec<InputError>>;
}
```

`load_cases.source` selects the generator:

* `"explicit"`: `ExplicitLoads` resolves the listed `load_cases`. Names
  become numbers, and point names become x.
* `"regulation"`: `regulation::RegulationLoads` generates every case from
  the airworthiness code. The three case lists must then be empty.

Deck generation and the checks only consume `ResolvedLoads`. Generated
loads also carry a `report`: the code, the coefficients taken from the
wing, and one row per case with its paragraph. The GUI shows the report
in the Flugzeug view, under *Erzeugte Lastfälle*.

All generated loads are **LIMIT** loads. The formulas are pure functions
of numbers in `crates/core/src/project/regulation/cs23.rs`. Each constant
of the code is a named `const` with its paragraph. Sources: 14 CFR Part
23, 2016 edition (before Amdt. 23-64); CS-23 Amdt. 4 has the same
paragraphs and gives the gust formulas in SI units.

### Input (`load_cases.regulation`)

Geometry, masses, CG limits, speeds and load factors come from the
project. The generator input holds only what the code needs beyond them. In the
GUI it is edited on the page *V-n-Diagramm* ("Input tables"):

| field | meaning (Legacy value) |
|---|---|
| `code`, `category` | `cs23`; `normal`, `utility` or `acrobatic` (`utility`) |
| `wing.base_distributions` | distributions of every wing case (`washout`) |
| `wing.flap_distribution` | flaps-extended case, 23.345 (`flap_30`) |
| `wing.high_speed_flap` | optional: flap turned up (reflex) above `above_speed_kmh` (not below the largest VA; Legacy 314.8 = VA at MTOW): `distribution` is added to every wing case with retracted flaps above that speed; its moment (`cm_slope_per_deg` of the flap) relieves the tail, its angle moves lift to the outer wing. `profile_cm_half` is then the value at 0°. The flap itself gets cases at VC and VD with `deflection_limits_deg.trailing_edge_up_deg`; their angle of attack is that of the wing without the flap, which overestimates the download on the flap. Absent: flap at 0° |
| `wing.aileron_va_distribution`, `wing.aileron_vd_distribution` | full aileron at VA, one third at VD (23.349/23.455) |
| `elevator_full_effective_deg` | τ·η·δ at full elevator deflection (0.69 · 0.6 · 20° = 8.28°) |
| `max_operating_altitude_m` | optional: altitude of the gusts with flaps retracted, used up to 20 000 ft (section "Gusts at altitude"); absent: sea level, incompressible, with an info diagnostic `gust_altitude` |
| `pitch_gyration_ratio`, `yaw_gyration_ratio` | R̄_y = k_y/(L/2), R̄_z = k_z/((b+L)/4) (Raymer, ch. 16) (0.38, 0.39) |
| `fin_aspect_ratio_factor` | effective VT aspect ratio / (h²/S_V): end plates formed by fuselage and HT (1.55) |
| `downwash_factor` | optional override of the wash factor at the horizontal surface (gust increments, elevator angles): aft tail 1 − dε/dα in (0, 1], canard 1 + dε_u/dα ≥ 1; absent: from the vortex lattice (Legacy 0.756), for a canard `aerodynamics.canard_upwash_factor` if entered |
| `vertical_tail_center_of_pressure_height_m` | optional override of the VT centre-of-pressure height above the fuselage axis [m] (torsion lever of 441/443); absent: from the VT geometry (0.523 m) |
| `concentrated_masses` | masses carried by the fuselage segments: name, kg, point. Only without `mass_breakdown` (an error with it): then the concentrated masses are the `empty` items attached to the fuselage or the vertical tail and the fin with rudder and mass balances (Legacy: engine group 227 kg, propeller 25 kg, nose gear 12 kg, firewall 6 kg, fin/rudder/tail cone 10 kg) |
| `engine` | concentrated mass (with a breakdown: an empty item on the fuselage, or a mirrored one on the wing = one engine per side), maximum continuous power `power_kw` and its propeller rpm, cylinders (231.167 kW = 310 hp, 2700 1/min, 6); optional `takeoff_power_kw` / `takeoff_propeller_rpm` (absent: the maximum continuous values; the power must not be lower): torque of 23.361(a)(1) and slipstream of 23.345(d)(2). Legacy: IO-550-N, take-off = maximum continuous, not entered. Optional `stoppage_torque_n_m` (23.361(b), turbine) and `axis_toe_deg` (engines on the wing, aft end inboard positive). Section "Engine loads" |
| `engine.propeller` | optional: `diameter_m`, `blades` (for `performance.propeller`), `efficiency` η (absent: ideal actuator disc, conservative), `disc_x_m` (absent: fuselage nose), `axis_z_m` (absent: fuselage axis at the disc), `mass` (mass item of the propeller: polar inertia for 23.371), `windmilling_drag_thrust_ratio` (23.367, engines on the wing). Single tractor engine with the thrust line at y = 0: flap slipstream cases 23.345(d) (Legacy: MTV-9-D/183-109, 3 blades, 1.829 m) |
| `nose_gear` | points of the nose-wheel ground contact and of the main gear (`wheel`, `main_gear`; the main-gear point gives the ground z of the wing landing cases) and optionally `main_gear_mass`, the mass item of the main gear: needed when that item is attached to the fuselage, its landing loads then enter the fuselage at the item ("Main gear on the fuselage"). Absent: the main gear is on the wing |
| `landing_inertia_load_factor` | optional limit inertia load factor of the landing cases of wing, fuselage and nose wheel, ≥ 2.67 (23.473(g)); absent: 2.67 |
| `landing_mass_kg` | optional design landing mass: 23.479, 23.481 and 23.483 only for the mass cases up to it ("Wing landing cases"); a mass case within 1 % below it is required; absent: every mass case lands |

The two overrides allow a deliberately conservative calculation: they
replace the derived value after stage 1 (the stage-1 wing deck is not
affected). An override must be visible: each one used produces an info
diagnostic (`load_cases/regulation_override`),
„Vorgabe verwendet (load_cases.regulation.downwash_factor): 1 − dε/dα =
0.605 statt abgeleitet 0.529“. `downwash_factor` must lie in (0, 1]
(canard: ≥ 1); the VT override needs a vertical tail.

Speeds: VA (per mass case), VC, VD and VF (needed with flaps). VC, VD, VF,
VB and VMC hold for the whole aircraft: entered in a mass case they are an
error (`mass_cases[i].speeds_kmh.VC`). A speed that falls with the mass would
need its own V-n corner per mass case, which the generator does not have; enter
the largest one.
Load factors: `maneuver_positive`, `maneuver_negative` and
`flaps_positive`. The generator checks them against the minima of 23.337
(utility n+ ≥ 4.4; n− ≤ −0.4 n+) and 23.345 (2.0). A value below a
minimum is an error naming the field.

### Two stages

1. **Wing first.** The wing cases without gusts are generated, written
   into the wing deck and computed (see below). These are the manoeuvre
   corners, flaps, rolling, and two n = 1 cases with tail correction for
   the heaviest mass case (elevator angles in the listing, LSTB).
   The vortex lattice of the airplane and the run give:
   * from the lattice the lift slopes of wing and horizontal surface and the
     wash factor 1 − dε/dα (canard 1 + dε_u/dα);
   * from the lattice the place of the wing lift. The wing-body aerodynamic
     centre is x_ac = this place − the fuselage shift (section "Fuselage and
     neutral point");
   * the zero-lift moment of the wing,
     CM0 = ∫ c_m c² dy / ∫ c² dy (S·MAC = 2 ∫ c² dy). The integral runs
     over the strip moments of a clean case and of the flap case, so the
     flap moment (−dc_m/dα · τηδ on the flap span) is included.
2. **Everything else** with these coefficients: the wing gust cases, the
   horizontal tail, the vertical tail and the fuselage.

The VT slope (generator) comes from Helmbold,
a = 2πA/(2 + √(A² + 4)), with A = factor · h²/S_V. The sweep of every surface
then changes the slopes, x_ac and CM0 (section "Sweep in the lift
distribution").

### Wing (LAST)

For each mass case, using the mass case's VA:

| case | n | V | § |
|---|---|---|---|
| manoeuvre | n+ | VA, VD | 23.333(d), 23.337 |
| manoeuvre | n− | VC | 23.333(d), 23.337 |
| gust ±U_de | 1 ± Δn | VC (50 ft/s), VD (25 ft/s) | 23.333(c), 23.341 |
| flaps | n_flaps | VF | 23.345(a)(1) |
| gust with flaps ±U_de | 1 ± Δn, sea level | VF (25 ft/s) | 23.345(a)(2), 23.341 |
| rolling | 2/3 n+ | VA full aileron, VD 1/3 | 23.349, 23.455(a) |
| trim n = 1 (heaviest mass, tail correction) | 1 | VC, VA | LSTB |

The gust formula (23.341(c)):

* Δn = K_g ρ₀ U_de V a / (2 W/S);
* K_g = 0.88 μ/(5.3 + μ);
* μ = 2 (W/S)/(ρ c̄ a g), with c̄ = S/b and ρ at the altitude of the gust;
* a is the computed wing slope.

**Gusts at altitude** (23.321(b)(1), (c), 23.333(c)(1)). The full gust
velocities apply from sea level to 20 000 ft. With `max_operating_altitude_m`
the gusts with flaps retracted (wing 23.341, horizontal surface 23.425, fin
23.443, V-tail) act at min(altitude, 20 000 ft), which is critical at constant
equivalent air speed: thinner air raises μ and K_g, and the higher Mach number
raises the lift slopes. Above 20 000 ft the velocities fall faster than both
grow. The slopes of wing, horizontal surface and fin are multiplied by the
ratio of a = 2πA/(2 + √(4 + A²(β² + tan²Λ₁/₂))), β² = 1 − M², to its value at
M = 0 (Lowry and Polhamus, NACA TN 3911), M at most 0.8. The factor is
typically +8 to +16 % on the load factor. Limits: VC and VD stay constant
equivalent air speeds, so a Mach limit (MMO) below 20 000 ft is not used
(conservative); the spanwise distribution, the zero-lift moment and the
manoeuvre cases stay incompressible; gusts with flaps extended act at sea
level.

All four gust cases are generated for every mass case; this is a superset
of the hand selection. Load factors on the card have 2 decimals.

### Wing landing cases (23.473–23.493)

For a tricycle airplane with a retractable main gear on the wing: the
wing items of the mass breakdown with an `extended_position` are the main
gear. Without such items there are no landing cases of the wing; a main
gear on the fuselage loads the fuselage ("Main gear on the fuselage"), and
with neither the check `landing_gear_loads` warns. Per mass case
(weight W = M g, M the mass case mass), per side:

| case | n | wing lift | ground reaction per side | § |
|---|---|---|---|---|
| `479 eben L=2/3`, `479 eben L=0` | n_L | λ W, λ = 2/3 and 0 | V = (n_L − λ) W/2 up, D = K n_L W/2 aft | 23.479(a)(2)(ii), App. C |
| `481 Heck L=2/3`, `481 Heck L=0` | n_L | λ W | V = (n_L − λ) W/2, D = 0 | 23.481 |
| `485 Seite innen`, `485 Seite aussen` | 1.33 | 0 | V = 1.33 W/2, S = 0.5 W inboard / 0.33 W outboard | 23.485 |
| `493 Bremsen` | 1.33 | 0 | V = 1.33 W/2, D = 0.8 V aft | 23.493(b) |

* n_L = `landing_inertia_load_factor` (optional input; at least 2.67,
  23.473(g); absent: 2.67; also the factor of the fuselage cases
  23.473(g) and 23.479).
  The one-wheel landing 23.483 is the level
  landing on one side (same per-side loads on the symmetric deck).
* **Design landing mass** (`landing_mass_kg`, optional): 23.473(a) allows a
  landing mass below the largest mass for 23.479, 23.481 and 23.483. Mass cases
  above it get none of these three (wing, main gear on the fuselage,
  nose-wheel share); 23.485, 23.493 and 23.499 stay for every mass case. Nothing
  is scaled: enter a mass case with the loading at the landing mass (an error
  without one within 1 % below it). The fuselage case 23.473(g) keeps the
  largest loading of all mass cases (conservative). Paragraphs (b), (c) limit how low the
  mass may be; the program does not check the conditions, only an info
  (`landing_gear_loads`) appears below 95 % of the largest mass. Which
  paragraphs belong to (a) and the 95 % are from memory, not checked against
  the text of the regulation. Absent: every mass case lands (conservative).
* K = 0.25 for W ≤ 3000 lb, 0.33 for W ≥ 6000 lb, linear between (App. C).
* All main-gear reaction acts on the main wheels: the level landing
  with the nose wheel just clear of the ground (14 CFR 23.479(a)(2)(ii),
  App. C). The other nose-wheel attitude, the level landing with inclined
  reactions (23.479(a)(2)(i)), shares V and D between main and nose
  wheels by the same factor a′/d′ ≤ 1 for the mains (App. C: V_r =
  (n − L) W a′/d′, D_r = K n W a′/d′), so it never exceeds the nose-clear
  case on the wing and is not generated there; its nose-wheel share loads
  the fuselage ("Nose wheel" under "Fuselage segments").
* Wing lift ≤ 2/3 W (23.473): the deck's lift-shaped net load is
  λ W − n m_wing g. The LADA of the ground cases carries
  G = M − B_ground and G_ntr = λ M / n − m_wing − B_ground (negative
  values are allowed); B_ground (BALL) is the fuel plus the wing items
  without `extended_position`. The gear items act as PKTL inertia loads
  −n m g at their extended position.
* Ground contact (PKTL): x and y the mass-weighted extended position of
  the gear items, z the `nose_gear.main_gear` point (else the extended z).
  The drag D below the chord plane gives the torsion
  M_y = (z_ground − z_wing) D, the side load the bending moment
  M_x = −(z_ground − z_wing) S. Chordwise bending (D) and the lateral
  inertia are not in the deck.
* Speed: VS0 (cl_max_flaps, else VS1 with cl_max_clean, else VA/√n₊ as in the
  V-n diagram, with the info `landing_gear_loads`) for the profile
  moments; the CA in the listing of these cases has no physical meaning.
  No tail correction. The deck is symmetric: both sides carry the loads
  of the case (the side-load cases conservatively on both sides).

Legacy (main gear 17.5 kg per side at y = 1.15 m, contact 0.87 m below
the chord plane): the braked roll `B 493 Bremsen` governs the wing
(RF 1.374 → 1.306 at y = 1.0 m, rear web), through the torsion of the
gear drag (M_y = −4533 N m); the root loads of the flight cases stay
the largest. The ground cases are not points of the V-n diagram.

### Canard (`components.horizontal_tail.role = "canard"`)

The horizontal surface can be an aft tail (`role` absent or `"tail"`)
or a canard ahead of the wing (`"canard"`); it is still entered as
`components.horizontal_tail` and generates the same deck. The role
changes only what depends on the side of the wing:

* **Arm.** L_H = N_H − wing shear centre is negative for a canard
  (check `tail_arm`: error if its sign does not match the role).
* **Trim.** The balancing load below needs no case distinction: with
  x_H < x_ac and the CG ahead of the wing-body a.c. it is an upload (the
  canard lifts), test `core/tests/canard.rs`.
* **Wash.** An aft tail sits in the wing downwash, a canard in the wing
  upwash; both factors come from the vortex lattice of the airplane. A value
  entered for the canard, `aerodynamics.canard_upwash_factor` (≥ 1, with its
  source in `canard_upwash_note`), keeps precedence. 1 + dε_u/dα replaces
  1 − dε/dα in the gust increment of 23.425(d) and in the elevator
  angle (α_H = (1 + dε_u/dα) α_W − Δα_H). The check `canard_upwash`
  compares the input with the lattice of the wing (warning beyond 0.05).
  The trim cases of a canard have no tail correction in the deck (that of
  the LSTB block is for an aft tail); the LSTB block in the listing of the
  wing deck is not meaningful for a canard.
  `derived.aircraft_neutral_point_x_m` uses the upwash and the wash on the
  wing.
* **Gust slope.** 23.341(c) uses the slope of the airplane normal-force
  curve, a = a_w + a_c (S_c/S)(1 + dε_u/dα)(1 − k) with a canard (μ_g, K_g
  and Δn of the wing gust cases, the gust lines of the V-n diagram); k is
  the part of the canard lift that its downwash takes from the wing (next
  section). An aft tail is not included (a = a_w): 23.341(c) allows the
  wing slope when the gust load of the tail is a separate condition.
* **Loads on the fuselage** go by position (below), not by role.
* **Labels.** Diagnostics, generated case titles of the fuselage
  („Canard 421 …“) and the GUI say „Canard“ / „Höhenruder am Canard“.

### Horizontal surface and wing

14 CFR 23.331(a) asks for the balancing load of the horizontal surface in
the wing loads, 23.331(c) for the mutual influence of the surfaces,
23.301(b) for equilibrium with the inertia forces. The wing of every
generated flight case carries **n W − L_H** (`Aircraft::wing_case_balance`):

* manoeuvre, flap and rolling cases and the 1 g of the lateral cases:
  L_H = balancing load at n;
* gust cases: balancing load of level flight; of the increment Δn W a canard
  takes its share of the airplane slope a, an aft tail nothing;
* of the CG limits the one with the larger wing load (aft tail: usually the
  forward limit with its download, so the wing carries more than n W; canard:
  the limit with the smaller canard lift);
* ground cases: the wing lift is prescribed (23.473(e)); trim cases of an aft
  tail: the deck has its own tail correction.

The deck itself keeps n W; −L_H/2 is in the point loads of the sweep
correction. The case list names L_H and the CG.

**Wash of a canard** (`project::canard`, the lattice of "Sweep in the lift
distribution"): the canard carries its lift in the distribution of its own
lattice; bound vortices and wake, straight back along x, induce an angle at
every wing strip: downwash inboard, upwash outboard of the canard tips. The
wing answers with three things, all proportional to the canard lift L_c:

| effect | use |
|---|---|
| lift lost at constant incidence, k L_c | gust slope, elevator angle, neutral point |
| pitching moment at constant lift, c_w L_c (nose down on a swept wing) | balancing load: arm l_c − c_w, **raises the canard load** |
| changed spanwise distribution | point loads of the wing deck |

| | k | c_w | dε_u/dα | separate lattice, 4 rows |
|---|---|---|---|---|
| `examples/varieze` | 0.339 | −0.136 m | 0.060 | 0.357, −0.144 m, 0.059 |
| `examples/starship` (with strake) | 0.624 | −1.110 m | 0.084 | 0.637, −1.181 m, 0.080 |

(Both with the section lift slope 0.95 · 2π for every surface; with the slopes
from the contour: 0.329, −0.135 m, 0.059 and 0.638, −1.129 m, 0.087.)

Tests: `core/tests/canard_wing.rs` (these numbers; downwash far behind an
elliptic load; sum of wing and horizontal surface).

**Limits.** Rigid straight wake (its height above the wing changes with the
angle of attack), no fuselage, no propeller, incompressible. Gust on canard
and wing at the same time, without the pitching of the aircraft. 23.301(b)
asks for a **flight test** of the load distribution of canard and tandem
configurations unless the method is shown to be reliable or conservative for
the configuration; the program cannot show that (info `canard_flight_test`).

**Requirements of a wing for the canard (23.302).**

| wing requirement | canard |
|---|---|
| 23.333, 23.337 manoeuvre, 23.345 flaps | 23.421 at the same corners |
| 23.341 gust | 23.425, elevator fixed |
| 23.349 rolling, unsymmetrical loads | 23.427(b) loads the fuselage; the canard deck has no case of its own, in the examples the symmetric manoeuvre covers it (below) |
| 23.473 landing, inertia of the surface | no case of its own, in the examples the download cases cover it (below) |
| subpart D, 23.573 damage tolerance | not part of the program |

Estimate for the two cases without a deck case (2026-12-16, hand calculation,
**not** checked by the program for other projects):

* Rolling: 2/3 n₊ plus the roll damping on the down-going half. Steady roll
  rate by strip theory from the aileron alone (effectiveness 0.61 for 25 %
  chord, no damping by canard and fins, no loss: too high), canard slope
  2πA/(2 + √(4 + A²)). Root bending moment of the half against the
  symmetric case 421 VA n₊: VariEze 0.67 + 0.11 = 0.78, Starship
  0.67 + 0.14 = 0.80 at VA. The roll part grows with V at VC (reduced
  deflection, 23.455(a)(2)): 0.79 and 0.87; VD with one third: 0.76 and 0.82.
* Landing: 2.67 m_c g is 0.24 kN (VariEze, 9 kg) and 2.6 kN (Starship,
  100 kg) down, against downloads of 2.1 and 25 kN in 421 VC n₋.

### Horizontal tail (deck LAST, unit-load convention)

Every condition is evaluated for each mass case × CG limit (forward,
aft). Two cases are kept: the **largest download** (if any value is
negative) and the **largest upload** (if any is positive). Title:
`<condition> <mass case> vorn|hinten`. The deck load is the net load
L_H − n m_H g. m_H is everything on the horizontal surface, both sides
(`masses::horizontal_tail_mass_kg`): structure with the control surfaces, their
mass balances and the empty items attached to `horizontal_tail`; without a
breakdown `mass_kg` plus the mass balances. The deck spreads all of it like the
structure, a concentrated mass (trim drive, balance) too; the transfer set of
the elevator then moves the balance to its station (self-equilibrated, no mass
is counted twice). Payload or fuel items attached to the horizontal surface are
in no tail load and not in the fuselage loads (warning
`item_on_horizontal_tail`).

The quantities used:

* l_T = x_H − x_ac, the arm from the wing-body a.c. to the tail neutral
  point;
* q = ρ₀V²/2.

| condition | tail load L_H | § |
|---|---|---|
| balancing at the corners n+ VA, n+ VD, n− VC, 0 VD, n_flaps VF (with CM0 flaps) | L_bal = [n W (x_cg − x_ac) + q S c̄ CM0] / l_T (exact for wing lift nW − L_H at x_ac) | 23.421 |
| sudden full elevator at VA from n = 1, up and down | L_bal(1) ∓ q S_H a_H τηδ_max | 23.423(a) |
| checked manoeuvre at VA and VD: nose up at n = 1, nose down at n+ | L_bal ∓ I_y θ̈ / l_T, θ̈ = 39 n+ (n+ − 1.5)/V [V in kt], I_y = m (R̄_y L/2)² | 23.423(b) |
| gust ±U_de at VC, VD; at VF with flaps (25 ft/s) | L_bal(1) ± ρ₀/2 K_g U_de V a_H S_H (1 − dε/dα); inertia of the tail and of the fuselage with the load factor of the same gust, 1 ± Δn (23.341) | 23.425(d), 23.345(a)(2) |

The elevator angle of each case (one ALS per case) is

τδ = L_H/(q S_H a_H) − [(1 − dε/dα) α_W − Δα_H],

with α_W = (nW − L_H)/(q S a). Gusts change α_H, not δ: for 23.425 the angle
is that of the level flight before the gust (n = 1, L_H = L_bal(1)), the same for the up and the down gust.

**Slipstream** (checked against 14 CFR 23.421–23.427 before Amdt. 23-64
= CS 23.421–23.427): the HT and elevator cases are evaluated without
propeller slipstream and no dynamic-pressure increase is applied.
23.421 (balancing), 23.423 (manoeuvring) and 23.425 (gusts) contain no
power, thrust or slipstream term, and 23.345(c) lets thrust and
slipstream be zero for the external loads on the airplane as a whole.
The only HT paragraph naming slipstream is 23.427(a) (unsymmetrical
loads "arising from yawing and slipstream effects"); for a conventional
airplane 23.427(b) gives the substitute in the absence of more rational
data, 100 % of the largest symmetric load on one side and
p = 100 − 10 (n − 1) % (at most 80 %) on the other. That is the
generated 23.427(b) fuselage case; on the HT deck the 100 % side equals
the symmetric case. A rational slipstream analysis would replace the
23.427(b) split, not raise the symmetric cases.

### V-tail (`components.horizontal_tail.role = "v_tail"`)

Two panels with the dihedral Γ take the loads of the horizontal and of the
vertical tail. Sources: FAA Advisory Circular 23-9 (1988), means of
compliance with 23.427(c) [AC]; P. E. Purser, J. P. Campbell, NACA Report
823 (1945) [N]. **AC 23-9 (par. 5a) recommends validating V-tail loads by
wind-tunnel or flight tests**; the checks repeat this
(`v_tail_validation`). [N] verifies the theory up to about 40° dihedral;
above that the measured side-force slope was lower than the theory and the
checks warn (`v_tail_dihedral`). Code:
`regulation/v_tail.rs`, `aero/antisymmetric.rs`.

**Input.** The planform is the panel in its own plane (true lengths),
`placement.dihedral_deg` = Γ. One control surface (ruddervator):

```json
"horizontal_tail": {
  "role": "v_tail",
  "placement": {"root_leading_edge_x_m": 5.9, "root_leading_edge_z_m": 0.2,
                "incidence_deg": -3.5, "dihedral_deg": 35.0},
  "control_surfaces": [{
    "name": "ruddervator", "y_start_m": 0.12, "y_end_m": 1.23, "chord_pct": 33.0,
    "deflection_limits_deg": {"trailing_edge_down_deg": 30.0, "trailing_edge_up_deg": 30.0},
    "ruddervator": {
      "elevator_limits_deg": {"trailing_edge_down_deg": 20.0, "trailing_edge_up_deg": 20.0},
      "rudder_limit_deg": 20.0,
      "rudder_pilot_control": {"kind": "pedals", "hinge_moment_per_pilot_force_m": 0.18}},
    "pilot_control": {"kind": "stick", "hinge_moment_per_pilot_force_m": 0.29}
  }]
}
```

`deflection_limits_deg` is the combined travel,
`regulation.elevator_full_effective_deg` the effective angle τηδ of full
elevator input alone. Rejected: a `vertical_tail` beside it, a missing
dihedral or one outside (0°, 90°), a missing ruddervator or travel, axis
limits above the combined travel, `fin_aspect_ratio_factor`, listed tail
loads (`load_cases.horizontal_tail`), `ruddervator` on another surface.

**Aerodynamics** [N, eq. 1–8]. S = area of both panels, a_N = lift slope
of the panels in their own plane (LSTB with the true aspect ratio):

* α_N = α cos Γ ± β sin Γ;
* vertical force L = q S a_N (cos²Γ α + cos Γ τδ_e);
* side force Y = q S K a_N (sin²Γ β + sin Γ τδ_r).

K = panel lift with opposite angles / panel lift with equal angles, from
the lifting-line solution of the panels (Multhopp, 31 stations, the centre
jump split off in closed form; 0.5 % from the Fourier series of the
elliptic planform). Against [N, fig. 2], which is for round tips (the
check planforms are trapezoids with straight tips); not tuned:

| A | taper | K program | K fig. 2 | deviation |
|---|---|---|---|---|
| 5.55 | 0.39 | 0.679 | 0.70 | −3.0 % |
| 3.70 | 0.56 | 0.638 | 0.67 | −4.8 % |

A lower K gives lower side loads at a given β or δ_r.

**Panel load.** A vertical load L gives L/(2 cos Γ) and a side force Y
gives ±Y/(2 sin Γ) normal to the panels ([AC] par. 5d). The inertia enters
with its components normal to the panel: (m/2)(n g cos Γ ± (Y/M) sin Γ)
(m tail mass, M aircraft mass).

| condition | load | § |
|---|---|---|
| all symmetric conditions of "Horizontal tail" | L by the formulas there with a_H = a_N cos²Γ, S_H = S | 23.421, 23.423, 23.425 |
| 443± Boe VC | Y = ρ₀/2 K_gt U V a_Y S, a_Y = K a_N sin²Γ, K_gt with a_Y, S, the mean panel chord and the tail arm | 23.443 |
| 441± Schieben VA | β = 15° | 23.441(a)(3) |
| 441± Ruder VA | full rudder input, τ thin airfoil (as the rudder) | 23.441(a)(1) |
| 441± Rud+Sch VA | full rudder input against β = 22.5° | 23.441(a)(2) |
| 5d± Boe normal VC | ±50 ft/s normal to the shown panel = U cos Γ vertical (K_g, downwash) and U sin Γ lateral (K_gt) | [AC] 5d |
| 5f± HR auf/ab+SR VA | full elevator and full rudder input together, each panel limited to the combined travel | [AC] 5f |

Every lateral case contains the 1 g balancing load of the same speed, mass
case and CG ([AC] par. 5d). The sign ± is the direction of the opposite
part on the shown panel: both panels are cases of their own. Each case is
the most loaded of all mass cases × CG limits (VA per mass case). The
100/80 % split of 23.427(b) is for conventional tails and is not used.

**Deck.** It shows one panel in its own plane; N is twice the net load
normal to it (G = 1 kN/g counts both halves). The card for antisymmetric
distributions (ALA) cannot be used: the program balances its rolling
moment with the distribution of a steady roll, but a V-tail is held by the
fuselage. Since the deck shows one panel only, the opposite part is
entered as the symmetric distribution with **the same circulation on this
panel** (inverse of the lifting-line solution, exact at all 16 stations):
one ALS for the ruddervator angle of the panel (equal + opposite part, with
its c_m slope) and two ALS for the rest, because 16 stations exceed the 15
corner points of one card. The outboard shift of the opposite load is kept;
the base distribution takes the remainder (equal part and inertia), as in
the HT deck.

**Rear fuselage.** Vertical force, side force and torsion of one case act
together: F_V = L − n m g, F_H = Y (1 − m/M), and about the fuselage axis
M_D = 2 (A y_a − I y_s) + h F_H, with A = Y/(2 sin Γ), I the lateral
inertia normal to the panel, y_a and y_s the spanwise centres of the
opposite and equal loads and h the panel root above the axis. F_H, the
root moments and M_D of deck and fuselage agree within the strip
integration (0.5 %). The lateral inertia of the other fuselage masses is
neglected (conservative).

**Ruddervator.** One case per deck case with the angle of attack and the
deflection of the panel, combined with it as a transfer set; the surface
mass acts with n cos Γ + (Y/(M g)) sin Γ. 23.393(b) with K = 24. Control
system: 1.25 |H|, limited by the sum of both axes' pilot forces times
their gearings, unreduced ([AC] par. 5f); no pilot limit when only one axis
is given. 23.399 (dual controls) is not evaluated (warning).

**LSTB of the wing deck**: F_H = S cos²Γ with the true aspect ratio, tail
height at the panel's mean chord; its elevator angle times cos Γ is the
ruddervator angle.

**Views.** The three-view shows both panels with their dihedral in all
views, the planform page one panel in its own plane, the control-surface
page the limits and pilot forces of both ruddervator axes. Tip deflection
and stations of the panel are normal to and along the panel plane, also for
`stiffness_targets`.

Limits: symmetric equal trim (no yaw damping, no sidewash of the
fuselage), lift slopes linear up to full deflection, no interference of the
panels beyond K. The stick model has both panels with their dihedral
(docs/MODES.md "Surfaces with dihedral"); in the mass breakdown structure,
ruddervators and mass balances lie in the inclined panels (z of their
centres of gravity).

### Vertical tail

The fin loads act on the fin deck (with a fin structure model, section
"Vertical tail (fin deck)") and, as F_H with M_D, on the rear fuselage.

* **Gust (23.443(c))**, at VC with 50 ft/s:
  * L_vt = ρ₀/2 K_gt U V a_vt S_vt;
  * K_gt = 0.88 μ_gt/(5.3 + μ_gt);
  * μ_gt = 2m/(ρ₀ c_t a_vt S_vt) · (k_z/l_vt)², with k_z = R̄_z (b+L)/4,
    l_vt = x_cp(VT) − x_cg and c_t = S_vt/h;
  * the largest load over mass cases and CGs is kept.
* **Manoeuvre (23.441)**, rudder neutral at 15° sideslip, at the largest
  VA: L = q_A S_vt a_vt · 15°.
* **Overswing (23.441(a)(2))**: the rudder deflected as in (a)(1) and the
  airplane yawed to the overswing angle 1.5 × 15° = 22.5°
  (`FIN_OVERSWING_FACTOR`, "in lieu of a rational analysis"), same VA,
  mass case and CG; the yaw loads the fin against the rudder:
  L = q_A S_vt a_vt (τ δ_max − 22.5°) (Legacy −654 N: smaller than the
  other cases, it loads the fin with the rudder distribution against the
  basic one, hence mainly torsion and the rudder hinge).
* **Full rudder (23.441(a)(1))**, zero sideslip, same VA, mass case and
  CG: L = q_A S_vt a_vt τ δ_max, τ the thin-airfoil effectiveness of the
  rudder chord (the τ of the rudder cases), δ_max the larger deflection
  limit (Legacy: τ(0.35) = 0.707, τδ = 17.67° > 15°, so this case governs
  the fin and the rear fuselage). Only with a rudder with deflection
  limits.

### Fuselage: one structure, derived segments

The fuselage is entered as **one structure over its whole length**;
the two cantilever decks and the carry-through deck are derived from it
(`project::fuselage_segments`). Manual `segments` stay valid; giving
both is an error.

| key | meaning |
|---|---|
| `structure.ranges[]` | x ranges forward to aft: `x_start_m`, `x_end_m`, `upper_shape_factor`, `lower_shape_factor`, `longerons` ("Control-surface and fuselage sections") or `structure` (`shell`, `webs`, `partition`), `layup_zones` — the format of a manual segment; each derived segment takes the range containing all its sections (else an error); a range from the front to the rear spar frame gives the carry-through lay-ups of its own (otherwise it shares those of the forward fuselage, which its loads then size) |
| `structure.section_spacing_m` | largest distance between generated sections (absent: 0.5 m, `DEFAULT_SECTION_SPACING_M`) |
| `structure.sections[]` | additional stations (`x_m`, print options `torsion_detail`, `straight_contour`, `contour_points`); at a generated station they only set the options. Stations outside both cantilevers are ignored |
| `structure.deck_name_stem` | deck names: rear `<stem>`, forward `<stem>_VORN`, carry-through `<stem>_MITTE`; absent: `<wing deck>_RUMPF` (Legacy: `LEGACY_RUMPF`, `LEGACY_RUMPF_VORN`, `LEGACY_RUMPF_MITTE`) |

Derivation from the frames with `purpose: "spar_attachment"`:

* **exactly two** spar frames: the forward one clamps the forward
  segment, the aft one the rear segment. One spar frame: both segments
  are clamped at it. None or more than two: an input error naming what
  is missing.
* **Forward segment** `forward`: from the aftmost `firewall` /
  `engine_mount` frame ahead of the forward spar (without one: the first
  outline station with a width) to the forward spar frame. Decision: the
  engine mount ahead of the firewall is not a fuselage beam (a tube
  mount or cowling); it introduces the engine and nose-gear loads at the
  firewall, so the forward cantilever is free at the firewall.
* **Rear segment** `rear`: from the aft spar frame to the fuselage end
  (deck a(x) table); its sections end at the first `tail_attachment`
  frame behind the clamp (without one: the last outline station with a
  width). Behind that frame the tail loads are introduced; RULA applies
  one resultant per case, which is exact for every cut ahead of all its
  forces.
* **Sections**: both ends, the clamp station, every frame in between,
  the explicit stations, and equal subdivisions of at most
  `section_spacing_m` between them (rounded to 1 mm). The clamp sections
  are always computed.
* **Carry-through segment** `carry_through` (deck `<stem>_MITTE`, with
  two spar frames): from the forward to the aft spar frame, the fuselage
  on the wing box (section "Wing carry-through"). Info
  `wing_carry_through`.
* **Loads**: the generator classifies a derived segment by its end
  (forward / rear / carry-through), not by its centre; the concentrated
  masses of the RULA resultant are those on the free side of the
  free-end section, a mass at that station (e.g. on the firewall)
  included; all other fuselage masses on the free side of a section
  enter as RUPL loads (section "Fuselage line mass").
* Derived segments are not written back when the project is saved; the
  optimizer writes its zone changes into the structure range.
* **Canopy cutout** (`components.fuselage.cutouts`, section "Canopy
  cutout"): derived sections inside a cutout are open above its sill;
  optional sill longerons along its lower edge (section "Sill
  longerons").

### Wing carry-through

Between the two spar frames the wing box runs through the fuselage. The
fuselage shell sits on the box upper skin "on contact"; the box is a beam
of its own, attached to the frames by fittings.

**Fuselage section** (segment `carry_through`, `project::carry_through`):
the RUMP outline clipped at the box upper surface (RUMP 7th word, floor
depth below the axis; docs/CARDS.md "Extension: RUMP floor, EINT
opening") and closed at the bottom by the box upper skin as a floor
shell. The box top is the wing upper surface (first profile step,
planform, dihedral) at the section x and at the floor corner, where the
fuselage side meets it (fixed point: the dihedral raises the box top
towards the side). The partition of each station keeps the entries of
the structure range above the floor (walls, longerons) and inserts the
floor between the corners; the bottom longeron below the box is not part
of this section.

**The box skin counts once** (decision, split by direction):

| property of the box upper skin | in the box beam (wing deck) | in the fuselage floor |
|---|---|---|
| mass | yes | no (floor materials with density 0) |
| E along the span | yes | no |
| E along the fuselage axis (the wing chord direction) | no (the wing section has no stiffness across the span) | yes: the floor stack turned by 90° (ply groups recomputed by CLT at 90° − θ) |
| G | yes (box torsion, shear) | yes (closes the fuselage cell) |

The shear stiffness is used in both: the box torsion and the fuselage
torsion/shear are different shear states of the same skin; superposing
them is the usual thin-wall approximation. The floor materials are
appended after the deck's own SCHI list (the other decks keep their
numbering), the floor shell is the next free shell number.

| key | meaning |
|---|---|
| `components.wing.carry_through.floor_stack` | stack of the floor; absent: the stack of the wing lay-up zone on the upper side midway between the first two webs (Legacy: `box_skin` → `wing_box_skin`); a name that a wing zone uses follows that zone in the optimizer |
| `components.wing.carry_through.main_fitting_stiffness_n_per_m` | spring per direction of each main spar fitting; absent: rigid |
| `components.wing.carry_through.rear_fitting_stiffness_n_per_m` | the same for the rear spar fittings |
| `components.wing.carry_through.side_load_frame` | `main` or `rear`: the spar frame whose fittings react the side load (y); absent: `DEFAULT_SIDE_LOAD_FRAME` = `main` (the usual statically determinate two-frame arrangement) |
| `components.wing.carry_through.main_fitting_directions` | directions the main spar fittings transfer, a list of `x`, `y`, `z`; absent: x, y, z (`DEFAULT_MAIN_FITTING_DIRECTIONS`) when the main spar frame takes the side load, else x, z (stick model, torque split; must contain z, and y exactly at the side-load frame) |
| `components.wing.carry_through.rear_fitting_directions` | the same for the rear spar fittings; absent: x, z (`DEFAULT_REAR_FITTING_DIRECTIONS`), x, y, z with `side_load_frame: rear` |
| `components.wing.carry_through.fitting_note` | source of the fitting arrangement (estimates labelled) |
| `components.wing.carry_through.outer_wings_take_fitting_torque` | the outer wings take part in reacting the fitting torque of the box (the static unit torque of the split holds the wing tips instead of the box centre); absent: `DEFAULT_OUTER_WINGS_TAKE_FITTING_TORQUE` = false (their reactions act on the elastic axis) |
| `components.wing.carry_through.bay_torque_fraction_main` | share 0…1 of the fuselage torque arriving at the main spar frame (forward cases) that passes the bay to the rear spar frame; absent: computed on the stick model (section "Torque between the spar frames"); an input overrides it (info, warning if smaller) |
| `components.wing.carry_through.bay_torque_fraction_rear` | the same for the torque arriving at the rear spar frame (rear cases) |
| `components.wing.carry_through.bay_torque_note` | source of input shares (estimates labelled) |
| `components.fuselage.frames[].bounds_cutout_bays` | the frame bounds the bays of a canopy cutout (rigid in its plane, guides the side walls; section "Torsion in the cutout bay"); absent: `DEFAULT_FRAME_BOUNDS_CUTOUT_BAYS` = true, also for the spar-attachment frames; false: the walls pass it (a partial frame under the opening) |

**Fittings** (stick model, docs/MODES.md "Wing carry-through"): at each
spar frame and fuselage side, at the floor corner on the box top. Main
spar: x, y, z; rear spar: x, z (y free); no moments. Rigid arms from the
beam axes (wing elastic axis, fuselage neutral axis) to the fitting
point.

**Loads of the carry-through deck**: every forward and every rear case
once more, supported on the two frames (statically determinate):

* forward case: the RULA resultant as in the forward deck, the fuselage
  masses from the free end up to the aft spar frame as RUPL loads, and the
  main spar frame reaction as a RUPL load at its station, from the moment
  about the aft spar frame (the cut moment vanishes there). F_H is
  reacted at the side-load frame (`side_load_frame`, default the main
  spar frame with the x, y, z fittings): F_H = 0 in this deck; with
  `side_load_frame: rear` it passes the bay and acts at x_FH = main spar
  frame. M_D = f_main × the case's torsion moment (the share that passes
  the bay; the rest is the z couple of the main spar fittings).
* rear case: mirrored, the reaction at the aft spar frame from the moment
  about the main spar frame. F_H passes to the main spar fitting (the
  only y fitting by default): it acts at x_FH = aft spar frame (its
  moment about z is reacted there by the x couple of the rear fittings);
  F_H = 0 with `side_load_frame: rear`. M_D = f_rear × the case's torsion
  moment.
* the torsion of the RUPL lumps (lateral mass offsets) is dropped.

#### Torque between the spar frames

The fuselage torque T arriving at a spar frame (forward cases: the main
spar frame, rear cases: the rear spar frame) is split: the fittings of
that frame take T − T_B as a vertical couple, the bay between the spar
frames (open under a canopy: the side-wall couple, section "Torsion in
the cutout bay") carries T_B = f T to the other frame, whose fittings
take it.

**f from the stick model** (default; `project::carry_through::
stick_bay_torque_split`): the build runs the decks once, builds the stick
model (docs/MODES.md, control surfaces rigid) with the actual fitting
arrangement (directions, springs), holds the wing at the box centre (all
six DOFs; the outer wings are free and take no fitting torque) or, with
`outer_wings_take_fitting_torque`, at both wing tips, and applies a
static unit moment about x on the fuselage node of the main (then the
rear) spar frame. f is the torque in the fuselage beam element of the bay
nearest its middle (no loads between the frames: every bay element
carries the same torque), at its end towards the loaded frame. The loads
use f clamped to 0…1 and rounded to 0.001 (`BAY_TORQUE_DECIMALS`), then
the loads and decks are generated once more (the section stiffnesses do
not depend on the loads). If the model cannot be built or solved, a
warning names the reason and f = `DEFAULT_BAY_TORQUE_FRACTION` = 1 (the
whole torque through the bay, conservative for the bay). An input
`bay_torque_fraction_main` / `_rear` overrides f (info with the computed
share; warning if the input is smaller). The run reports (info
`bay_torque`) the shares used with their source, the stick-model shares,
the one-term formula below for comparison and the fitting couple forces.

Assumptions (inputs with generic defaults): the side load is reacted at
the main spar frame (`side_load_frame`); the outer wings take no fitting
torque (`outer_wings_take_fitting_torque`); the bay is bounded by the
spar-attachment frames, which guide the side walls like every frame
(`frames[].bounds_cutout_bays`).

**Formula** (comparison, `project::summary::bay_torque_split`): both
fitting pairs on the box at y = ±y_f, only their z couples enter:

* the couples load the box with opposite torques about its axis x_ea
  (shear centre of the wing root section) at y = ±y_f; the centre box
  (GJ_box of the root section) twists; the outer wings carry no torque
  of the fittings (their reactions act on the elastic axis);
* the frames rotate with the fitting points (plus the fitting springs);
  the bay twists by the difference: T_B = (GJ_eq/L) (φ_e − φ_o);
* f = K (c_e − a_e D/(2 y_f GJ_box)) / (1 + K D²/(2 y_f GJ_box) +
  K (c_e + c_o)), K = GJ_eq/L, a = x − x_ea, D = x_o − x_e,
  c = 1/(2 y_f² k) per fitting pair (0 when rigid); GJ_eq: the stations
  of the carry-through deck in series.

Legacy (2026-12-15): x_ea = 2.442 m lies at the main spar (2.447 m), so a
torque arriving at the main spar frame stays there; a torque arriving at
the rear spar frame twists the box and passes mostly to the main spar.
Stick model −0.017 / 0.765 (used 0 / 0.765), formula −0.007 / 0.712
(GJ_eq 1.65 × 10⁶, GJ_box 3.57 × 10⁵ N m²); until 2026-12-14 the input
estimate 0.05 / 0.75. Largest cantilever torque at the frames 5074 N m
(engine, main) / 1198 N m (rudder, rear); fitting couples ±4887 N (main)
/ ±271 N (rear); the bay 2.447 … 2.985 m gets F = 812 N (441 rudder [h],
wall moment 218 N m; 797 N with 0.75). RF changes against the input
estimate: carry-through RF 0.298 unchanged (a vertical case), its sill
cap 0.622 → 0.623 (column buckling), the forward and rear cantilevers
unchanged (their decks do not carry the bay share).

The segment is a checked fuselage segment: RF, governing case and
buckling like the cantilevers (case titles: the source case, cut to the
RULA title field, with the tag "[v]" from a forward or "[h]" from a rear
case).

### Canopy cutout

`components.fuselage.cutouts[]`: `name`, `label` (optional),
`x_start_m`, `x_end_m`, `z_above_m` (global z of the sill),
`sill_longeron` (optional, below). Every derived section (forward and
rear cantilever, carry-through) with x_start ≤ x ≤ x_end whose top lies
above the sill is open there: the partition carries an opening (EINT
shell 0) between the two contour points at the sill height. The canopy
carries nothing (its mass is a mass item). The open section carries
bending and shear (no closed cell: zero shear flow at the edges); its
torsion is carried by the side walls as a couple (below, "Torsion in the
cutout bay"), not by Saint-Venant shear. Only single-cell sections can
be open. The shell mass (line mass) is unchanged (the outline
perimeter). Info `canopy_cutout` per cutout (the open carry-through and
cantilever stations, the sill longerons); info `cutout_bay` per bay (the
frame loads, after the run).

* **Sill below the axis**: the sill may lie below the local fuselage
  axis (the outline's half height), but above the bottom and the floor
  (else an input error). The edges then lie on the lower contour half and
  the opening runs over the contour start (x = +50 %, the right end of
  the axis). The edges and cap ends on the side walls are EINT searches
  in y (modes 4 right, rising; 3 left, falling): a search in x is
  ill-conditioned on the nearly vertical wall. An edge closer than
  `MIN_EDGE_AXIS_DISTANCE_M` (0.1 mm) to the axis is moved below it. The
  contour walk accepts a boundary inside its last contour piece (the
  rest of the piece belongs to the next sections; extension of the port,
  docs/CARDS.md).
* **Cantilever sections** (decision 2026-12-14, with the sill
  longerons): opened as well, as an open U (bottom and side walls up to
  the sill). A cabin floor, seat or panel bulkheads that would close the
  cockpit cell are not modelled.

#### Torsion in the cutout bay

Method (user decision 2026-12-14) after the classical treatment of
cutouts in semi-monocoque shells (Bruhn 1973; Niu 1988; background Kuhn
1956; docs/REFERENCES.md): the closed shell ahead of and behind the
cutout introduces the torque through the **frames bounding the bay**;
inside the bay the torque T is carried by **differential bending of the
two side walls** as a couple.

* **Bays**: the frames of `components.fuselage.frames` (those with
  `bounds_cutout_bays`, default all) around and inside a cutout: the last frame at or ahead of x_start, the frames inside, the
  first frame at or behind x_end (the cutout end itself if there is no
  such frame). Legacy: 1.641 (firewall) – 2.447 (main spar) – 2.985 (rear
  spar) – 3.581 m (baggage frame): bays of 0.806, 0.538 and 0.596 m. A
  station on a frame belongs to the bay on its segment's side
  (`carry_through::cutout_bay`); the RUMP card carries the lever arm from
  the bay middle and the bay length (words 8 and 9, docs/CARDS.md).
* **Walls**: the contour halves left and right of the section middle,
  each with its share of the bottom (or floor) and its sill longeron —
  a channel beam in its own vertical plane. Per wall: E-weighted centroid
  height z_c, bending stiffness EI = Σ E t s (z − z_c)² (linear in z over
  a segment) and shear stiffness G A = Σ G t Δz²/s (uniform shear strain
  over the vertical projection).
* **Couple**: F = T/b on each wall, opposite on the two (b = section
  width wall to wall, the outline 2a). Walls guided at both bounding
  frames (antisymmetric): wall moment M = F (x − x_mid), zero in the bay
  middle, ±F L/2 at the frames. Normal stress σ = ± E M (z − z_c)/EI
  (axial "kick" loads in the sill longeron and the bottom/floor edge,
  opposite on the two sides); wall shear τ = ± G γ Δz/s with γ = F/(G A).
  Per load case these replace the Saint-Venant torsion terms of the
  utilization (σ joins the bending stress, τ the shear stress, with the
  load case's T); the buckling panels get the same normal and shear flows
  with the torsion factor of the load case.
* **Frame loads**: at each bounding frame the walls react ±F (vertical,
  opposite on the two sides: the couple T = F b) and the wall moment F
  L/2; info `cutout_bay` lists per bay the largest F with its load case.
* **Stick model** (docs/MODES.md): the open sections in a bay get the
  equivalent torsional stiffness of the couple instead of Saint-Venant's:
  a twist φ over L moves the walls by ±φ b/2 at the far frame; a wall
  guided at both frames needs F = Δ / c with c = L³/(12 EI) + L/(G A), so
  T = F b and **GJ_eq = T L / φ = b² L / (c_l + c_r)** (constant over the
  bay; the stations of the bay all carry it).
* **Limits**: walls as beams (plane sections in the wall plane; no shear
  lag in the wide sill flange), the shear distribution uniform over the
  wall height (the parabolic peak is not captured), the frames rigid in
  their plane (their own bending and the frame-to-shell attachment are
  not checked), the bay length from frame to frame (the stiffer closed
  shell just outside a cutout end without a frame is ignored). Legacy
  (2026-12-14): GJ_eq 1.5 … 2.7 × 10⁶ N m² against 8 × 10⁶ N m² closed;
  RF forward 2.375 (2.447 m, 333/361 engine moment), rear 1.494 (2.985 m,
  HLW 425) — with Saint-Venant 0.078 / 0.104; the carry-through stays
  0.298 (a vertical case, not torsion). Frame loads (info `cutout_bay`):
  bay 1.641 … 2.447 m F = 4541 N (nose-gear case 499, wall moment
  1830 N m), bay 2.985 … 3.581 m F = 1062 N (rudder case 441, 316 N m);
  the bay 2.447 … 2.985 m F = 812 N (441 [h], 218 N m) with the torque
  share of section "Torque between the spar frames" (2026-12-15, computed;
  797 N with the input estimate 0.75; before 2026-12-14: 0, the
  carry-through deck had M_D = 0).

### Side openings with a carrying roof

A cutout with an upper edge is a side opening (window, door): the side
wall is open between the two heights and the **roof above it carries**.

    "cutouts": [
      { "name": "windshield", "x_start_m": 1.45, "x_end_m": 2.0, "z_above_m": 0.22 },
      { "name": "window", "x_start_m": 2.08, "x_end_m": 3.0, "z_above_m": 0.22,
        "z_below_m": 0.6, "side": "left" }
    ],
    "window_posts": { "stack": "post", "note": "source" }

`cutouts[].z_below_m`: upper edge (global z, below the top of the section);
`cutouts[].side`: `left`, `right` or `both` (default);
`fuselage.window_posts`: the `laminates` stack of the posts, 0° along the
post. Absent: the posts transfer nothing. The rules of the canopy cutout
(without `z_below_m`) are unchanged; where both cover a station the canopy
governs.

**Row and posts.** Neighbouring openings of a side form a row; the strip
between them is a post if it is not wider than the openings beside it are
high (`POST_MAX_WIDTH_PER_HEIGHT` = 1), else a piece of closed shell ends
the row. The strip between a side opening and a canopy cutout (windshield)
is a post as well and the roof ends there (free end, no axial force). At
any other end the roof joins the closed shell. Every station of the row,
also on a post, is computed with the openings beside it. Stations are added
at the row ends and 10 mm on both sides of every post.

**Method** (`section::window_bay`): lower U section and roof strip are the
chords of a framed (Vierendeel) girder (Bruhn 1973, Niu 1988). They bend
with the same curvature and carry an axial couple N h, h = distance of the
centroids: M = M_s + N h. The couple changes only through the posts. Smeared
over the row (stiffness K_s of both sides) this is the partial-interaction
equation of two-part beams (Newmark, Siess, Viest 1951):

    N'' = α² (N − c M),  α² = K_s (1/EA_l + 1/EA_r + h²/EI_s),  c = EA* h/EI_f
    EI_s = EI_l + EI_r,  EI_f = EI_s + EA* h²,  EA* = EA_l EA_r/(EA_l + EA_r)
    K_s = Σ k/L,  k = 1/(H³/(12 E I) + 1.2 H/(G t w)),  I = t w³/12

(post of height H and width w guided at both ends). It is solved with the
section of the station over the whole row of length L. The degree of
composite action η = N/(c M) at constant moment is 1 − cosh(α(x − L/2))/
cosh(αL/2) for two free ends, 1 − cosh(α x_c)/cosh(αL) for one closed end at
the distance x_c, and 1 for two closed ends (the closed shell holds the
slip there). Between two posts N is constant, N = c η M(post-bay middle) plus
the lag of a varying moment beside a closed end; the rest of the moment, Q
times the lever arm from the bay middle, bends the two parts themselves.
Limits (tests): rigid posts = full section; no posts with a free end = the
sum of both parts side by side.

| Quantity | In the section |
|---|---|
| normal stress, per M and per Q | σ = E (∓N/EA_i − M_s (z − z_i)/EI_s) in each part; the part that follows Q enters the utilization, the panel buckling, the column buckling of the sill caps and the per-ply check with the load case's Q (`sigma_shear_n_per_cm2`) |
| vertical and side shear | in both parts in proportion to their EI, zero flow at the openings |
| lateral bending | the full section (both parts bend about the plane of symmetry) |
| torsion | the side walls of the **lower part alone** as a couple between the frames (section "Torsion in the cutout bay") |
| stick model | EI = EI_s/(1 − η c h); 1/GA = 1/GA_walls + (η c h p)²/(12 EI_s) + (η c)²/K_s, p = post bay; GJ_eq of the lower part |

Output: `solution.window_bay`; deck: RUMP words 10 to 15 (docs/CARDS.md).
Info `side_opening` per opening. The fuselage longerons of the structure
range keep their place in roof and bottom; the sill caps run along the lower
edge of the opening (at a door along its edge).

**Posts.** Warning `window_posts` per post: the largest x force per side
(half the jump of the roof force between the stations on both sides), the
end moment X H/2, the line load 6 M/w² and the strain at the post edge.
They are **not part of any reserve factor**; posts, their connections and
the corners of the openings need a check of their own.

**Assumptions and their side**

* Conservative: openings that differ between left and right (a door on one
  side) are computed on both sides with the lower sill, the higher upper
  edge, the longer post bay and the weaker posts (info). The twist and the
  lateral bending that the asymmetry couples with vertical loads are not
  computed.
* Conservative for the lower part and the stiffness: the roof takes no
  torsion. **Not conservative for the roof and the posts**: the share that
  the frames force into them is not computed.
* Conservative: window panes and door carry nothing.
* Not conservative: rigid frames and joints of the posts, plane sections
  in each part (no shear lag at the ends of the roof), no stress
  concentration at the corners of the openings. Free edges of the roof and of a sill without cap count as
  simply supported in the panel buckling (note there).
* The moment is continued linearly over the post bay with the shear force
  of the station. A spar frame inside a bay changes the shear force: the
  stations on both sides of it use different continuations.
* For one closed end the lag beside it is approximate (exact for no and
  for rigid posts).

### Sill longerons

`cutouts[].sill_longeron`: `zone` (a lay-up zone name), `width_m`,
`x_start_m`, `x_end_m`, `wall_lower_edge` (`clamped` or
`simply_supported`: the support of the side wall's lower edge in the
column buckling of the cap; absent: `clamped`), `profile` (cross-section
of the cap: `shape` `rectangle`/`angle`/`hat`, `flange_width_m`,
`crown_width_m`, `flange_stack`, `effective_wall_height_m`,
`crippling_curve`; docs/BUCKLING.md "Sill longerons") or instead of it
`profile_name` (a named profile, below), `note` (source of
the cap geometry and the edge support; estimates labelled).
`laminates.crippling_curves[]`: `name`, `source`, `one_edge_free` /
`no_edge_free` {`alpha`, `beta`, `x_min`, `x_max`} (MIL-HDBK-17-3F
§5.7.2 non-dimensional form), `note`. A cap of the zone's shell on each side wall,
from the sill height down by `width_m` (measured vertically: the wall is
nearly vertical there), in every derived section with x_start ≤ x ≤
x_end (open or closed). The zone must exist in every structure range (or
explicit segment) with a section in the range (else an input error); its
stack may differ per range and is sized by the optimizer like any zone.

A profile that several sill longerons share stands once in
`laminates.profiles[]` with the same fields under `profile`:

```json
"laminates": { "profiles": [
  { "name": "sill_angle", "profile":
    { "shape": "angle", "flange_width_m": 0.025, "crippling_curve": "mil_hdbk_17_3f" } } ] }
...
"sill_longeron": { "zone": "sill", "width_m": 0.04, "profile_name": "sill_angle", ... }
```

`width_m` and the zone, so the lay-up of the element in the wall, stay at the
sill longeron. The results are those of the same `profile` entered there.
`profile` and `profile_name` together, an unknown name and, in a named profile,
an unknown stack or crippling curve or an `angle` or `hat` without
`flange_width_m` are input errors. Without `flange_stack` the outside elements
have the stack of the zone they are used in. A named profile is changed for all
its places or, with a copy, for one (`project::profile_edit`).

In the GUI, page *Rumpf* with a cutout with a sill longeron selected: sketch and
values of its profile. The drop-down *Gurtprofil* assigns a named profile or
writes its values back to the sill longeron; *Als Gurtprofil anlegen …* makes a
named one from the values there. That button is locked, with the reason, while
the values would be input errors in a named profile. A value of a named profile
that other sill longerons use too asks as for a shared stack ("Named
definitions"). The page *Definitionen* edits the profile for all its places
without a question. Creating a sill longeron is not possible in the GUI.

* **Sections**: the caps enter the partition before the floor and the
  opening (they keep the shells around them), so the stiffness of the
  stick model takes them from the sections.
* **Profile in the sections** (2026-12-15): the profile elements outside
  the wall (`angle`: the flange; `hat`: both legs and the crown) are
  smeared into the cap's shell: in every fuselage deck the zone's SCHA
  references copies of its materials (SCHI "… (sill profile)") with the
  spanwise modulus and the normal allowable times f_E = 1 + Σ (E_xc t)_fl
  b / ((E_xc t)_cap h) and the density times f_m = 1 + Σ m_fl b / (m_cap h)
  (E_xc t = 1/a11 of the stack, m its areal mass, h = `width_m`, b the
  element widths; `layup::sill_profile_factors`). Thickness, shear and
  chordwise moduli stay (the contour, the wall shear and the torsion are
  unchanged; the outside elements carry no wall shear), the allowable
  strain stays. So the section's EA, EI and neutral axis contain the
  profile (its area at the cap's height: the flange of an L sits at the
  sill, i.e. up to h/2 higher than smeared; lateral offset of the
  flange ignored), the cap run's force is the profile's force (the
  stresses printed for the cap shell are force / cap area), the per-ply
  check takes the cap plies' share N_x / f_E. The zone of a profiled
  sill must serve the caps only (input error if its shell also lies in
  the partition of a range). A `rectangle` profile changes nothing.
  Legacy (L, 25 mm flange of the cap stack: f_E = f_m = 1.625): sill row
  1.33 → 2.17 kg (fuselage structure 147.1 → 146.3 kg); section RF rear
  1.494 → 1.553, forward 2.375 → 2.867, carry-through 0.298 → 0.307 (with
  the computed bay torque split); cap column buckling forward 0.557 →
  0.828, rear 2.58 → 4.01, carry-through 0.623 → 0.990; crippling
  carry-through 0.995 → 1.58; first fuselage vertical bending 12.906 →
  13.543 Hz (docs/MODES.md).
* **Mass**: a row `<cutout>_sill_longerons` (kind `sill_longeron`, both
  sides) from the stack's areal mass × f_m × 2 × width × length per
  range (the profile elements included; the wall under the cap counts
  once: the cap's stack is the wall there); it is a modelled part of the
  empty mass and reduces the derived fuselage structure (empty mass and
  empty CG unchanged). Line mass: constant per
  range along the x range; stick model: one mirrored point mass per
  range with the inertia of a slender cuboid.
* **Buckling** (docs/BUCKLING.md "Sill longerons"): the cap is the edge
  of the side-wall panel at the opening (simply supported there) and is
  checked for column buckling of its profile on the wall below
  ("Gurtknicken") and for crippling of the profile's plate elements
  (MIL-HDBK-17-3F §5.7.2).

### Fuselage segments (RULA)

Each load goes to the cantilever whose **free side** contains its point
of action: forward cantilever x ≤ clamp frame, rear cantilever x ≥ clamp
frame (derived segment: the spar frame; manual segment: its end on the
clamp side; forward/rear as before, a manual segment by its centre
relative to the wing root leading edge). The points: the horizontal
surface at its neutral point (tail cases, 23.427), the fin at its centre
of pressure (fin cases; their n = 1 balancing load of the horizontal
surface only when it is on the same cantilever), the engine at its mass
item (23.361, 23.363), the nose wheel (23.499, 23.479(a)(2)(i)), a main
gear on the fuselage at its mass item. **Every** cantilever gets the
landing inertia 23.473(g) (with the horizontal-surface mass where it is),
and every cantilever without the horizontal surface the flight load
factors of its masses. A conventional aft-tail tractor gets the tail cases
rear, engine and nose gear forward; a canard pusher the canard cases and
the nose gear forward, the engine cases rear. Each case also carries the inertia of the masses
beyond the free end (`cs23::cantilever_fuselage_loads`); through the
carry-through every cantilever case is reacted at the spar frames as
described there. A load point **inside** the cantilever (a canard
between the nose sections and the spar frame; the nose wheel when there
is no firewall and the sections begin ahead of it) is not part of the
RULA resultant, which acts on every cut: its net load (and the 23.427
torsion, the reaction of a wheel) becomes a RUPL point load at the
neutral point or at the wheel, which loads
only the cuts between it and the clamp; the RULA resultant keeps the
masses beyond the free end. An engine inside the rear cantilever (pusher):
its mass is a RUPL lump with the flight load factor, its 23.363 side load
(with the masses beyond the free end) a RUPL load at their common centre
of gravity; the 23.361 torque acts on every cut (conservative for the cuts
behind the engine).

The concentrated masses of the RULA resultant are those outside the
computed sections: behind the last section for an aft segment, ahead of
the first for a forward segment; with a mass breakdown all other
fuselage masses on the free side of a section are RUPL loads (section
"Fuselage line mass"). The vertical-tail `mass_kg` (with the rudder) is one more mass
of this kind, at 42 % of the fin MAC (`VERTICAL_TAIL_MASS_CENTER_CHORD_FRACTION`)
and the height of the MAC. Each mass group acts at its centre of gravity, and forces at
different x are combined into a resultant that keeps the moment.

**Selection.** The tail cases, 23.427, the lateral conditions of a V-tail,
the flight load factors and the wheel reactions exist for every mass case
and centre of gravity. Which one is critical depends on the masses of its
own loading (baggage, passengers), so each candidate is evaluated at every
section with the line mass of its mass case and only those that are extreme
at some section enter the deck: the largest and the smallest shear force
and bending moment; with side load or torsion the largest resultant shear
force, resultant bending moment and torsion (V-tail: per condition).
The tail deck keeps its own selection by the net tail load, so the fuselage
can show a mass case that the tail deck does not have.

Rear segment:

| case | F_V | F_H, M_D | § |
|---|---|---|---|
| tail cases (selection above) | L_H,net − n Σm g | – | 23.421–425 |
| unsymmetrical | (1+p)/2 L_H − n m_H g − n Σm g of the tail cases (selection above); p = min(0.8, 1 − 0.1(n+ − 1)) | M_D = (1−p)/2 · \|L_H\| · 4/(3π) · b_H/2 | 23.427(b) |
| fin gust | n = 1 balancing load of that mass case/CG − Σm g | F_H = L_vt at the VT centre of pressure; M_D = F_H · (z_cp − axis z at x_cp), z_cp from the fin deck if there is one | 23.443 |
| fin manoeuvre | n = 1 balancing load (VA, CG of the largest download) | as above | 23.441 |
| full rudder | as the fin manoeuvre | as above (same centre of pressure) | 23.441(a)(1) |
| full rudder + overswing | as the fin manoeuvre | as above | 23.441(a)(2) |

Forward segment:

| case | loads | § |
|---|---|---|
| n+ and n− with engine torque | F_V = −n m_eng g; M_D = f_c · P/ω of the maximum continuous power, f_c = 1.33 (≥ 5 cylinders; 1.25 turboprop, 2/3/4 for 4/3/2 cylinders) | 23.333, 23.361(a)(2), (c) |
| 0.75 n+ and 0.75 n− with take-off torque (only when its torque exceeds the maximum continuous one; else covered by (a)(2)) | F_V = −0.75 n m_eng g; M_D = f_c · P_TO/ω_TO | 23.333, 23.361(a)(1), (c) |
| engine side load | F_H = k m_eng g, k = max(1.33, n+/3), with 1 g vertical (assumption) | 23.363 |
| gyroscopic loads, thrust, propeller control, stoppage | section "Engine loads" | 23.371, 23.361(a)(3), (b) |
| nose gear | "Nose wheel" below | 23.499, 23.479(a)(2)(i) |

Both segments:

| case | loads | § |
|---|---|---|
| `341 Boe n=…`, `337 Abfang n=…`: flight load factors, on a cantilever without the horizontal surface, per mass case | −n Σm g with the largest and the smallest of n+, n− and the gust factors 1 ± Δn at VC and VD (with the altitude and, for a canard, the airplane lift slope, as the wing cases); loading of the mass case. Also beside the engine cases: 23.361(a)(2) combines the torque with n+ and n− only | 23.333, 23.337, 23.341 |
| `473 Landung`: landing inertia | −n_L (m_H + Σm) g, gear extended, largest loading; no ground reaction and no lift of a canard on this cantilever (its landing lift would relieve the nose masses) | 23.473(g) |

Limit of all ground cases: the masses get the load factor of the centre of
gravity. In a landing on the main wheels alone the reaction behind and below
the centre of gravity (lever e = b + K h) also turns the airplane nose down;
with the radius of gyration i this changes the load factor at the distance l
by about n_L e l/i²: less load ahead of the centre of gravity (left out, on
the safe side for the nose-down moment), **more behind it** (left out, not on
the safe side for the masses of a long rear fuselage).

**Nose wheel** (forward cantilever; ground cases, gear extended). All
moments are taken about the fuselage axis at the wheel; a = lever of the
wheel ahead of the section, h_a = axis z − ground z.

| case | reaction at the wheel | n of the masses | § |
|---|---|---|---|
| `479 Bugrad L=2/3`, `L=0`: level landing with inclined reactions, every mass case at its forward centre of gravity | V = (n_L − λ) W s up, D = K n_L W s aft, s = (x_main − x_cg + h K n_L/(n_L − λ))/(x_main − x_nose), h = z_cg − z_ground from the mass breakdown (without one the wing root z, info) | n_L | 23.479(a)(2)(i), App. C |
| `499 … hinten` | V = 2.25 R_stat, 0.8 V aft | 2.25 | 23.499(a) |
| `499 … vorn` | V, 0.4 V forward | 2.25 | 23.499(b) |
| `499 … seitl.` | V, F_H = 0.7 V, M_D = F_H h_a | 2.25 | 23.499(c) |

R_stat = m g (x_main − x_cg,fwd)/(x_main − x_nose), the largest over the
mass cases. A horizontal force F adds the moment F h_a: forward nose up (same
sense as V a), aft nose down. s follows from the moments about the centre of
gravity with both contacts at the same height. λ = 0 gives more bending than
λ = 2/3 as long as the lift does not act on this cantilever; the lift of a
canard does, so with a canard the case λ = 2/3 carries its balancing load at
2/3 W and the stalling speed. The factors 0.8 and 0.4 are from memory of the
paragraph and still to be checked against its text. **Limits**: the axial
force itself is not in the deck, only its moment; 23.499(a) and (b) act at
the axle, whose height is not an input: the ground contact makes the moment
too large, which is on the safe side for (b) and for the nose-down moment
of (a); no springback or spin-up loads. The masses get 2.25 g in 23.499
(the whole static state times 2.25), which relieves the nose-up moment more
than 1 g would. A main gear on the same cantilever ("Main gear on the
fuselage") carries the rest of the reactions in these cases: 479
V = (n_L − λ) W (1 − s) with its drag, 499 V = 2.25 (W − R_stat).

**Main gear on the fuselage** (`nose_gear.main_gear_mass` names an item
attached to the fuselage; the cantilever whose free side contains it). The
conditions of "Wing landing cases" with both wheels together: V, D and S of
both sides at the x of the item, the moments −D h_a and that of V about the
item (contact point ahead or behind) as a couple, the masses with n; 23.485
with 0.5 W + 0.33 W to one side and the torsion S h_a; in addition `483
Hauptrad einseitig`: V and D of one side only (λ = 0), n = n_L/2, torsion
V y and yawing moment D y with y of the item (extended position, if it has
one) as the half track: enter the wheel there, the mass centre of a gear leg
lies further inboard. Limits: no relief of the
torsion by the rolling inertia; no lift of a canard in these cases; the
local introduction into frames and gear attachment is not checked; the
inertia of the wing in this landing has no wing case (info
`landing_gear_loads`). A main gear between the spar frames is on no
cantilever: warning, not calculated.

### Engine loads

`project/regulation/engine.rs`. One engine description serves engines on
the fuselage (cases of the cantilever that carries the engine) and on the
wing (mirrored mass item: one engine per side; point loads of the wing deck
at the span station of the engine). Power, speed and torque are per engine.

| case | n | loads beside the inertia | § |
|---|---|---|---|
| maximum continuous torque | n+ (fuselage also n−) | Q = f_c P/ω, thrust | 23.361(a)(2) |
| take-off torque, only when larger | 0.75 n+ (fuselage also 0.75 n−) | Q = f_c P_TO/ω_TO, thrust | 23.361(a)(1) |
| malfunction of the propeller control, turboprop | 1 | 1.6 f_c P_TO/ω_TO, thrust | 23.361(a)(3) |
| sudden stoppage, when entered | 1 | `stoppage_torque_n_m` | 23.361(b) |
| side load | 1 | max(1.33, n+/3) m g | 23.363 |
| gyroscopic loads, both yaw directions | 2.5 | I_p ω · 2.5 rad/s about y, I_p ω · 1.0 rad/s about z, Q, thrust | 23.371(a)(2) |
| engine failure (fin) | 1 | see below | 23.367(a)(1) |

* **Thrust** at VA from the maximum continuous power: η P/V, at most the
  ideal thrust of the actuator disc. It acts at `axis_z_m`; its moment is
  taken about the fuselage axis or the chord plane of the wing.
* **Moments**: on the wing M_x and M_y of a PKTL card. In the fuselage
  decks a couple of two RUPL forces at the engine and at most 0.1 m beyond
  it (closer when a section follows there: none lies between them), which
  gives every cut behind it the exact moment and no shear force.
* **Torque and side load** have one sign, the one that adds to the
  bending; the sections are symmetric.
* **Wing**: all cases at VA of the mass case with the largest mass carried
  through the wing root (aircraft without the items on the wing).
* **Engine failure** (engines on the wing, fin on fuselage or wing tips):
  yawing motion with one degree of freedom after a sudden loss of thrust,
  I_zz ψ'' = N − l F, F = q S a (ψ + l ψ'/V + τδ). N = thrust of the running
  engine and drag of the windmilling propeller
  (`windmilling_drag_thrust_ratio` × thrust) at their levers. The pilot
  trims the moment with the rudder at the largest yawing velocity, not
  before 2 s (23.367(b)). The largest F over VMC (`speeds_kmh.VMC`), VC, VD,
  mass cases and CGs is a fin case, with fins on the wing tips also a wing
  case. The ultimate loads of 23.367(a)(2) have the same thrust loss and are
  covered by the limit loads. The moment of wing and fuselage is left out.

Not computed: axial force in the fuselage; in-plane bending of the wing
from thrust and pitch velocity; slipstream of engines on the wing; engine
mount and nacelle; engine failure with a V-tail. Missing input is reported
(`engine_loads`).

Effect on the examples (smallest RF): VariEze rear fuselage strength
3.554 → 3.231 (23.371), wrinkling 6.980 → 6.286; V-tail four-seater carry-through
0.353 → 0.351 (thrust above the fuselage axis); Legacy and Starship
unchanged: their smallest values lie in other cases.

### Fuselage line mass

The cantilever cases of the regulation generator load every computed
fuselage section with the inertia of **all** fuselage masses on its free
side, not only those beyond the free-end section
(`project/fuselage_mass.rs`, needs a `mass_breakdown`).

* **Line mass m'(x)**: the rows of the mass breakdown carried by the
  fuselage or the vertical tail. The derived fuselage structure is spread
  like the shell of the stick model (perimeter of the elliptic section on
  the 1 cm grid of the breakdown, aft of the firewall frame — the whole
  length without one —, ramp-weighted to an entered empty CG);
  items sit at their position, spread uniformly over the x length of an
  `inertia_box` (a homogeneous cuboid), else as points; payload and fuel
  items with their loading; mirrored items as a pair at y = 0. It sums to
  the fuselage and fin rows of the breakdown per mass case (check
  `fuselage_line_mass`).
* **Loading of a case**: the cases with a mass case (tail, 427, fin, 337/341,
  479) take its loading; the cases without (engine 333/361/363, 473(g) landing)
  take per payload/fuel item the largest loading of all mass cases
  (conservative); 499 takes the mass case of the largest static reaction. The
  ground cases (473(g), 479, 499) put items at their `extended_position`.
* **Inertia load factor**: the vertical factor of the case's resultant
  masses: the tail case's n (23.421–425, 427), 1 (fin cases, 363), n+ /
  n− (333/361(a)(2)), 0.75 n (361(a)(1)), n_L (473(g), 479), 2.25 (499).
  Inertia F = −n g m (down for n > 0). Lateral inertia of the fuselage
  masses is not applied (fin cases: the side load is reacted at the
  clamp without inertia relief, conservative; 363 is the engine-mount
  side load of the engine alone).
* **Lumping**: per interval between two neighbouring sections (and beyond
  the free-end section) the masses on the free side are lumped into one
  load at their centre of gravity, written as RUPL cards
  (docs/CARDS.md) with the clamp station as x_E. Q, M and T are then
  exact at every computed section (a uniform m' gives Q = n g m' L,
  M = n g m' L²/2); between the sections the deck computes nothing. A
  point mass at a section belongs to that section's cut (free side). The
  torsion of off-centre masses (not mirrored, y ≠ 0) is the moment about
  the x axis −n g Σ m y, added to the horizontal case of the pair.
* **Resultant**: the concentrated masses at or beyond the
  free-end section (empty fuselage/fin items, structure, rudder and rudder
  mass balances of a fin on the fuselage) are in the RULA resultant, taken
  from the same parts as the lumps (`FuselageLineMass::concentrated`), so none
  is lost between the two; the horizontal surface with its balances and items
  is in its net load; the RUPL loads carry everything
  else on the free side: the fuselage structure (also beyond the free
  end: the tail-cone shell behind the tail frame; ahead of the firewall
  there is none), the items inside the segment and payload/fuel items.
  Masses on the clamp side of every section (between the clamp section
  and the clamp frame) load no section.
* **Wing carry-through**: the masses between the clamp stations (seats,
  occupants, controls between the spar frames) are on neither cantilever.
  They are carried by the wing: the wing deck's non-lifting mass
  G_ntr = case mass − fuel − wing component mass − wing items contains
  every fuselage, fin, tail and payload mass, so no fuselage mass is lost
  or counted twice in the wing; the fuselage cantilevers only deliver
  their part of it to the spar frames. The check `fuselage_line_mass`
  reports the split forward / carry-through / rear per mass case.
* Explicit fuselage cases (`source: "explicit"`) are unchanged (no RUPL).

Legacy (`LEGACY_PROJECT.json`, estimates of the breakdown): fuselage line
mass A 728.0 kg = forward cantilever 346.4 (engine group, propeller,
nose gear, firewall at or ahead of the firewall 270.0, battery 12.0,
panel 22.0, structure 42.4) + carry-through 219.7 (seats, controls,
occupants, structure) + rear 161.9 (baggage 34.0, tail items,
structure); B 689.8 = 346.4 + 203.6 + 139.8. RUPL mass per case:
forward 76.4 kg (battery, panel and structure between the sections; no
structure ahead of the firewall), rear 129.8 kg (the tail and fin
cases, all mass case B: baggage 11.9 kg) or 151.9 kg (473(g) landing,
largest loading: baggage 34 kg). With the shell aft of the firewall but
before the propeller item (engine group 255 kg incl. a second nose
wheel, battery ahead of the firewall): forward 348.7 / RUPL 63.7 kg,
rear 160.1 / RUPL 128.0 and 150.1 kg, RF forward 6.244, rear 1.723; with the propeller item and the battery aft
of the firewall forward 6.562, rear 1.723. Before (shell from the nose, 38.0 kg of structure ahead of the
firewall in the cowling region): forward 378.4 / RUPL 93.4 kg, rear
136.7 / RUPL 104.6 and 126.7 kg; RF forward 5.562 → 6.244 (1.641 m,
333/361 n = +4.4, the value without the line mass), rear 1.724 → 1.723
(6.053 m, 441 full rudder). With the paint and the larger fuselage items
(canopy, interior, wiring, fuel system, gear hydraulics): A forward
350.6 + carry-through 224.0 + rear 153.4 kg, B 350.6 + 207.9 + 131.3 kg;
RF forward 6.562, rear 1.724. With the structure correlated to the POH
empty CG: A 348.8 + 223.2 + 156.0 kg, B 348.8 + 207.1 + 133.9 kg; RF
forward 6.562, rear 1.724.
Strength RF before → after: forward 6.244 → 5.562 (1.641 m, firewall,
333/361 n = +4.4), forward clamp 2.447 m 10.02 → 7.69; rear 1.730 →
1.724 (6.053 m, 441 full rudder, tail-cone structure behind the tail
frame), rear clamp 2.985 m 4.33 → 4.00 (425 VD gust, baggage and
structure). Wing, tails and control surfaces unchanged.

### The Legacy: generated vs. explicit (loads.py)

`crates/core/tests/regulation_loads.rs` checks the generator against the
hand calculation (`loads.py`, `gen_rumpf.py`):

* **Formula level.** `cs23` is fed the numbers of loads.py. It reproduces
  all 68 tail loads (mass × CG × condition) within 0.05 N, and the gust
  cases within the 0.1 % of the SI form. It also reproduces the elevator
  angles (with loads.py's wing lift nW) and all RULA forces and moments of
  gen_rumpf.py. The one exception is 23.427, which loads.py had wrong
  (see below).
* **Project level.** `LEGACY_PROJECT.json` generates 22 wing, 18 HT and
  6 + 4 RULA cases. Their deviations from `LEGACY_PROJECT_EXPLICIT.json`
  are bounded in the test.

Corrections of loads.py:

| item | loads.py | generator | effect |
|---|---|---|---|
| gust formulas | imperial, 1/498 | SI, ρ₀/2 (498.6 unrounded) | −0.10 % on gust increments |
| 23.427 unsymmetrical | net load (incl. HT inertia) made unsymmetric | only the aerodynamic load is unsymmetric; the inertia is symmetric | F_V −4515 → −4527 N, M_D 491 → 485 N m (formula level) |
| elevator angle | wing lift nW | wing lift nW − L_H | τδ differs by < 1.1° (HT torsion via −dc_m/dα only) |

Different inputs (all derived now instead of estimated):

| quantity | loads.py | generator (from) | effect |
|---|---|---|---|
| 1 − dε/dα | 0.605 (elliptic, 2a/(πA)) | 0.529 (LSTB, β_L = 1.9) | HT gust increment −12.5 % (less conservative; same downwash as the aircraft neutral point 45.3 % MAC) |
| wing slope a | 4.888 (Helmbold, 2π) | 4.840 (computed wing) | gust Δn −1 %: A VC +4.59/−2.59 (4.62/−2.62) |
| CM0 flaps | −0.21 (estimate "45 % of the area") | −0.234 (strip moments, flap span 54 % of ∫c²) | 421 VF Kl −1700 → −1817 N |
| VT centre of pressure above the fuselage axis | 0.60 m (measured) | 0.523 m (VT geometry: z_cp 0.705 m − axis 0.182 m) | M_D of 441/443 −13 % |
| fuselage length (k_y) | 270.25 in = 6.864 m | outline 6.846 m | 423b −0.3 % |
| nose gear | main gear FS 104.625, CG FS 87.8 | points 2.657 m, CG limit 2.2303 m | F_V 1156 → 1147 N |

With the overrides `downwash_factor: 0.605` and
`vertical_tail_center_of_pressure_height_m: 0.60` (the loads.py inputs) the
HT gust loads 425 VC/VD and the rear-fuselage envelope (−5420 N) agree
with the explicit cards within 5 N, 425 VF within 120 N (flap moment), and
M_D of 441/443 within 1 N m (1218/895 N m); the test
`legacy_project_overrides_reproduce_the_hand_script` checks this.

Case selection: loads.py hand-picked 17 HT and 8 rear RULA cases. The
generator keeps the extremes per condition instead:

* "423b VA ab n4.4" appears twice, aft +632 N and forward −1134 N;
* "425 VD/VF +7.6" become the forward (larger) download;
* the rear fuselage gets the envelope of all tail cases. Its download
  extreme −5190 N (425 VD −7.6, forward CG) and upload extreme +2561 N
  cover loads.py's separate "423a hoch" and "421 VD +4.4" cards.

Results (`mulabit project run`, j = 1.5):

| component | explicit RF | generated RF | governing case (generated) |
|---|---|---|---|
| wing | 1.354 | 1.354 | A Rollen VD 1/3 (unchanged) |
| horizontal tail | 1.271 | 1.328 | 423a VA hoch B vorn (the gust download is smaller with the LSTB downwash) |
| rear fuselage | 2.655 | 2.756 | 441 SLW 15° (torsion lever 0.523 m instead of 0.60 m) |
| forward fuselage | 6.912 | 6.912 | 333/361 n = +4.4 + engine torque |

### Vertical tail (fin deck)

With `deck_name` and `structure` the fin gets a deck of its own
(`build::fin_document`), computed, summarised and checked like the
horizontal tail:

* **Planform**: the trapezoid (root/tip chord, height, tip LE offset) in
  local axes, span y = height above the root, origin the root leading
  edge (`VerticalTail::structural_surface`). The wing-deck model mirrors
  it at the root: the fuselage acts as a reflection plane (deck area
  2 S_V, aspect ratio 2 h²/S_V). Global points come from
  `VerticalTail::global_point_normal` (span → z, profile normal → −y:
  a positive fin lift is a side force to the left).
* **Loads**: unit-mass convention as the HT deck with G = 2 kN/g
  (`FIN_UNIT_LOAD_N`): N of a LAST card is the fin side force in kN and
  each half carries it. One ALS per case with the rudder's effective
  angle τδ (0 for gust and sideslip), so the rudder cases have the
  flap-type distribution. The four cases: 23.443 gust, 23.441(a)(3) 15°
  sideslip, 23.441(a)(1) full rudder, 23.441(a)(2) full rudder with the
  overswing sideslip; their deck titles are shortened to 26 characters
  by dropping trailing words ("441 SLW 15 Grad Schieben").
* **Fin inertia relief**: the side force accelerates the aircraft
  laterally by F/M, so the fin's own mass relieves it by F m_fin/M. One
  LADA per mass case with G_ntr = G (1 − m_fin/M): the deck spreads
  G − G_ntr like a wing mass. m_fin = the mass-breakdown rows carried by
  the vertical tail (Legacy 5.0 kg incl. the rudder; without a breakdown
  the component mass plus the rudder mass balances,
  `masses::fin_mass_kg`); M = mass of the case. No yaw-acceleration
  relief: 14 CFR 23.441 (pre-Amdt. 64 = CS 23.441) defines no yaw
  acceleration (only "the yawing velocity may be assumed to be zero",
  23.441(a)) and 23.443 gives the gust load alone, so there is no
  prescribed angular acceleration to relieve with; omitting it is
  conservative.
* **Totals**: the root shear of the fin deck equals the F_H of the rear
  fuselage case of the same title less the inertia relief (Legacy, mass
  case B, m_fin/M = 0.50 %: F_H 1490.5 / 2029.7 / 2390.5 / −654.0 N, deck
  1480.7 / 2016.4 / 2374.8 / −649.7 N; without relief the deck gave
  −0.15 % from the Multhopp integration, as in the HT deck). The fuselage
  itself takes the full F_H (its own inertia is not modelled).
* **Fuselage torsion lever**: with a fin deck the generator runs it once
  more (after the fin cases are known) and takes the centre of pressure
  of each fin case from its root, MB/Q above the fin root, instead of the
  MAC height (0.405 m above the root); the fuselage axis z stays that at
  the geometric centre of pressure. Without a deck, or with the
  `vertical_tail_center_of_pressure_height_m` override, the geometric /
  entered height is used. Legacy: lever 0.523 → 0.501 m (15° sideslip,
  M_D 1062 → 1017 N m), full rudder M_D 1251 → 1198 N m; rear fuselage
  RF 2.364 → 2.388, skin wrinkling RF 5.119 → 5.157.
* **Structure**: as the HT (PROF, LIVT, SCHA, STEG, EINT, STRT, BIEG;
  `layup_zones` with the same stacks, owner `vertical_tail`); buckling,
  optimizer, stiffness targets (`component: "vertical_tail"`), ribs and the
  frame check of the fin spar attachments use it.
* **Rudder**: the fin's `structure` gives the hinge-line check
  (`hinge_behind_web`) and its shear-centre line the torsion of the hinge
  loads on the fin (`parent_torsion_n_m`).
* **Stick model**: a fin beam from the fin sections (docs/MODES.md).

Without these fields the VT stays geometry only; its loads go to the
fuselage as before.

### Fins on the wing tips

`components.vertical_tail.attachment` (absent: `"fuselage"`) places a
symmetric pair of fins on the wing tips:

```json
"attachment": {"wing_tips": {"leading_edge_offset_m": 0.1, "cant_deg": 10,
                              "toe_in_deg": 0, "rudder_motion": "together"}}
```

Area, mass (required), structure and rudder are those of **one** fin. The
root leading edge follows from the wing tip, so `placement` must be absent.
`cant_deg` is positive outboard, `toe_in_deg` positive with the leading edge
inboard. `rudder_motion`: `together` or `outward_only` (then
`trailing_edge_up_deg` must be 0; down = outboard). Rejected: elliptic wing
tips, a V-tail beside the fins, `rudder_chord_pct`, mass items on the fins,
`fin_aspect_ratio_factor` and the override of the centre-of-pressure height.

**Aerodynamics** (`aero::nonplanar`, `project::tip_fins`): one-row vortex
lattice of wing and fins, mirrored; bound vortices on the quarter-chord
line, control points a₀/(4π) chords behind it (three-quarter-chord line for
a₀ = 2π); NACA TM 1120 (Weissinger), NASA TN D-5335 (Blackwell),
Katz/Plotkin ch. 12. No fuselage, no forward wing, incompressible. The wing
deck keeps its lifting line and its lift n W; it gets the **difference** of
the lattices with and without fins at the same lift as point loads without a
resultant. The end-plate effect also raises the wing slope of the gust
formula. Verification (tests): Warren-12 wing 2.743/rad within 3 %; span
efficiency of optimally loaded winglets h/b = 0.2 against 1.41 (Kroo,
McMasters, Smith, NTRS 19960023622, p. 346) within 2 %;
left and right halves solved separately are mirror images, side forces
cancel; unswept wing without fins within 4.8 % of the mean lift of the
deck's distribution. The sweep, which the deck does not see, is a second
difference on top (section "Sweep in the lift distribution").

In the rolling cases the lattice with fins and the one without get the
aileron angles and the steady roll that makes their rolling moment zero
(roll axis: wing root), as the deck does; the fins are then loaded to the
same side. Their side force acts on wing and fin deck, not on the fuselage
cases.

**Signs.** The fin normal points inboard (and up with cant): N > 0 is an
inboard load and bends the wing tip up. At the tip the wing deck gets
F_z − F_y tan Γ, the moment about the x axis Σ[(y−y_t)F_z − (z−z_t)F_y] = N h
(air load) and the torsion of F_z; the weight n g m is in the BALL card, its
lever outboard of the tip and the lateral inertia m Y/M in the moment. The
axial force and the in-plane moment of the side force are not carried by the
deck; the vertical part of N comes on top of n W.

**Regulation** (14 CFR 23.445, Amdt. 23-42, checked in the 2011 edition of
the CFR on govinfo.gov; CS 23.445 of CS-23 Amdt. 4 has the same
paragraphs):

* (a) wing designed with the loads induced by the fins: every wing case,
  symmetric and landing cases included;
* (b) fins above **and** below the surface, 80 % rule: does not apply, the
  fin stands on one side;
* (c) end-plate effect in 23.441/23.443: slopes from the lattice, area of
  both fins;
* (d) 23.441 together with the 1 g wing load and the induced loads: a wing
  case per condition (23.443 likewise) with the side that gives the larger
  moment at the tip.

The fin deck gets each condition in both directions ("+" inboard, "−"
outboard) and the largest inboard and outboard load of the wing cases
("FL ..."). With `outward_only` one rudder deflects and "Gegenfl." is the
other fin in the overswing sideslip with its rudder neutral. The side
force of both fins enters the fuselage through the wing at the spar frames
and does not load the rear fuselage; the lateral inertia of the fuselage
masses and the side force at the spar frame are not modelled (info
`tip_fin_fuselage`).
The stick model joins a fin beam to each wing-tip node; the fin mass is on
the wing in the mass tables, the wing deck and the stick model.

### Vortex lattice

`airplane_lattice.rs` puts wing, horizontal surface and fins on the wing tips
into one lattice of horseshoe vortices with several rows along the chord
(`aero/lattice.rs`; literature in REFERENCES.md). The limits of the panels
follow the planform (kinks), the ends of the control surfaces and the hinge
lines; across the span they get narrower towards the tips. Entered is only how
many there are, `aerodynamics.lattice` (absent: the defaults):

| Field | Meaning | Default, limits |
|---|---|---|
| `wing_strips` | strips across one half of the wing | 30, 4 to 60 |
| `horizontal_strips` | strips across one half of tail, canard or V-tail | 16, 4 to 60 |
| `tip_fin_strips` | strips of a fin on the wing tip | 10, 4 to 60 |
| `chord_rows` | rows along the chord of every surface | 8, 3 to 16 |

With 1.5 times as many panels the loads change by less than 1 %, the wash
factor by less than 1.5 % and the place of the loads by less than 0.5 % of MAC
and half span on every example
(`core/tests/airplane_lattice.rs`). The time grows with the third power of the
number. The GUI page "Aero panels" shows the lattice and its loads per degree.

### Airfoils

Every contour stands once in `airfoils`: `name`, `source` and the `points`
with the chord 1, from the trailing edge over the upper side to the nose and
back. A surface (wing, horizontal surface, fin) names them in
`airfoil_stations`: `y_m`, `airfoil` and, if it differs from the drawn one,
`thickness_ratio`, the largest thickness in parts of the chord. The contour is
scaled about its camber line, which stays. Between two stations the thickness
runs linearly, between two airfoils the ordinates; outside of the stations the
nearest one counts. MULABIT makes the PROF cards from them, one for every
cross-section station whose contour differs from the one before.

`profile` steps in `structure` still work, but not together with
`airfoil_stations`. Control surfaces name their contour in `section` (below).
The GUI page "Airfoils" shows the contour at a station, with a deflected
plain flap if one is set (turned about the camber line at the hinge, for
display). There the airfoil of the station, its thickness and place are
changed, and stations are added or removed. The airfoils of the project are
copied and deleted there or on the page "Definitionen", which also renames them
("Named definitions"). New airfoils come from

* the NACA four-digit formula (NACA Report 824), with the
  closed trailing edge (coefficient −0.1036);
* a coordinate file in the Selig format (round from the trailing edge) or the
  Lednicer format (point counts, both sides from the nose), as the UIUC
  airfoil database and XFOIL write them. The foremost point goes to the
  origin, the chord is scaled to 1, the upper side comes first and an open
  trailing edge is closed at the middle of its gap (noted in `source`).

A polar (lift, moment, drag) is computed with the button "Polare rechnen" at
the Reynolds number and flap setting shown, never by itself. Every computed
polar of the project's contours is listed on the right; the ticked ones are
drawn together. Angles of attack without a reliable result are crosses. The
drag is for display only. Code: `core/src/project/airfoils.rs`,
`core/src/project/airfoil_files.rs`.

### Split airfoils

An airfoil with `fowler_flap` instead of `points` is another airfoil of the
list split into a main element and an extended Fowler flap:

| Field | Meaning |
|---|---|
| `airfoil` | the split airfoil (one with `points`) |
| `flap_chord_pct` | chord of the flap on the retracted airfoil: the part behind 100 − `flap_chord_pct` |
| `lip_pct` | trailing edge of the shroud, the upper skin of the main element over the flap |
| `deflection_deg` | trailing edge down |
| `gap_pct` | shortest distance from the shroud trailing edge to the flap |
| `overlap_pct` | length by which the flap nose lies ahead of the shroud trailing edge |

All lengths are in % of the retracted chord, gap and overlap as defined in
NASA CR-2443. The split follows the flaps of the NACA and NASA wind tunnel
reports (`core/src/aero/polar/fowler.rs`):

* the sides of the clean airfoil are cubic splines through its points, so
  the flap cut from them has no corners;
* the flap leading edge lies at 100 − `flap_chord_pct`; behind 0.1 flap
  chords the flap lower side is the clean lower side, as on the GA(W)-1
  Fowler flaps of Wentz et al. (NASA CR-2443, 1974; CR-3687, 1983);
* the flap thickness follows the NACA four-digit law (NACA Report 460) to
  0.3 flap chords, where the flap has 0.6 of the local airfoil thickness
  (GA(W)-1: about half; the rear of a laminar airfoil is thinner), as the
  flap noses of NACA Report 664 (NACA sections faired into the contour);
* the nose is round, half the thickness on each side of a mean line. Ahead
  of 0.1 flap chords the mean line is the quadratic Taylor polynomial of the
  half thickness there, raised at the leading edge by 0.1 of the flap
  thickness, the raise fading out as (1 − s)³. Without the raise, or with
  0.2, the coupled solution of the example fails at several angles;
* behind the thickest point the flap upper side is a quintic into the clean
  upper side at the lip; at both ends value, slope and curvature are equal,
  so the flap has no kink and no jump in curvature. Behind the lip the flap
  forms the upper surface;
* the main element keeps the clean upper side to the lip and the clean
  lower side to the cove lip; the shroud under the upper skin is the flap
  upper side, so the retracted flap fills it.

The real cove is a region of dead, separated air. A coupled attached
boundary layer cannot run into it (no converged point at 240 to 480 panels),
so for the polar the cove is closed by the "effective cove" of the Lockheed
multi-element program (NASA CR-2833): a quadratic curve from the cove lip at
the flap leading edge on the clean lower side to the shroud above the
thickest point of the flap, tangent to the shroud there, its corner at the
cove lip rounded over 0.005 c. CR-3687 measured
little influence of the cove shape on maximum lift as long as the flow
reattaches ahead of the slot. The real cove (the flap front offset by
0.003 c) is only drawn.

The coupled solution is sensitive to small changes of the contour: for the
example at 20°, 240 panels and Re 4.5 · 10⁶ all 9 angles from −4° to 4°
converge, at Re 2.5 · 10⁶ only 2 of 5; a change of the contour by
0.0001 c can move the failing angles.
A station with a split airfoil holds up
to the next station. Its structure and the PROF cards keep the contour of the
split airfoil, with the thickness of the station: the cross-section is the
one with the flap retracted.

The polar of main element and flap is computed together (RustFoil,
coupled boundary layers and wakes of both elements; the wake of the main
element does not merge with the boundary layer of the flap). Coefficients
belong to the retracted chord and its quarter point. The GUI page
"Airfoils" draws both elements over the dashed retracted position (main
element with the real cove, flap nested in it).

Where the middle of a wing flap's span has a split airfoil,
`mulabit project sections` computes the distribution of the flap cases
(`load_cases.regulation.wing.flap_distribution`), at VF with the local chord.
Other distributions of the same flap (reflex) keep their entered values:
the split airfoil is the extended position only. The two values:

* `effective_angle_deg` = (c_l of main element and flap at α = 0 − c_l of the
  retracted section at α = 0) / lift slope of the retracted section;
* `flap_cm_slope_per_deg` = −Δc_m at α = 0 per degree of that angle, the
  sign of `cm_slope_per_deg`. In a control-surface distribution it replaces
  the `cm_slope_per_deg` of the surface.

Lines through −4° to 4°; angles without a converged solution are left out, and
the values are marked when fewer than five remain. `--apply` enters both.
The chord grows with a Fowler flap. The two values carry the extension
into the wing loads: the coefficients of the split section belong to the
retracted chord, so the lift of the larger chord is in the effective angle
and the aft position of the flap load in the moment. The lattice keeps the
retracted planform.

**Fowler travel.** A wing flap with a split airfoil in the middle of its
span is a Fowler flap. In its cases with the flap extended (deflection
down) the flap load leaves the flap at its leading edge in the extended
position, x/c = lip − overlap of the split airfoil, where the carriages of
the tracks hold it, and not at the hinge line: the transfer set to the
wing deck and the feedback points lie there (see "Feedback to the
parent"). The travel is the distance from the hinge line to that point;
for the example 0.90 − 0.02 − 0.75 = 0.13 of the chord. The flap itself
is computed about its own hinge line as before. Cases with the flap
turned up stay on the hinge line. Not modelled: the drop of the flap
below the wing, the kinematics between retracted and extended (every
deflection down takes the position of the split airfoil), and the
extended flap in the stick model (normal modes are a cruise
configuration). Info `fowler_travel`. Example:
`examples/legacy/LEGACY_PROJECT_FOWLER.json` (flap on two tracks).

### Spar lines

`box_layout` on a surface (wing, horizontal surface, fin) says where the spars
run and which shells lie between them. Every line stands once:

* `lines[]`: `name` and `points` (`y_m`, `chord_pct`: % of the local chord
  behind the leading edge). One point: the same share of the chord over the
  whole span. Several points: the line is **straight in the planform** between
  them, like a real spar, so it needs a point only at its kinks; outside of the
  points the share at the nearest one stays, so lead a spar to the tip. Lines without a web are borders of
  the skin.
* `ranges[]`, from the root to the tip: from `y_start_m` on hold
  * `webs[]`: `line` and `shell`; web 1 is the first one, the main spar;
  * `upper[]`: the skin of the upper side from the trailing edge to the leading
    edge, `lower[]`: the lower side from the leading edge back. Every piece has
    its `shell` and ends at `to_line`, moved by `offset_pct` (% of the chord) or
    `offset_cm`, positive aft: the cap of a spar 8 cm wide is the piece from
    −4 cm to +4 cm. The last piece of a side has no `to_line`; it ends at the
    edge.

MULABIT makes the STEG and EINT cards from it, for every cross-section station
where they change. Moving a spar, by hand in the GUI or by the optimizer,
changes its line; the borders on the line follow. `webs` and `partition` steps
in `structure` still work, but not together with `box_layout`. The order of
`webs` gives each web its number, not its place: a web over a part of the span
stands last, so that the others keep their number. Both ends of a web lie at the
same share of the chord. Code: `core/src/project/box_layout.rs`.

### Control-surface and fuselage sections

Two short forms take the place of the `profile`, `webs` and `partition` steps
(`core/src/project/simple_sections.rs`):

* `section` of a control surface: `airfoil` (a name in `airfoils`, chord 1 from
  the nose at the hinge line), `thickness_ratio` if it differs from the drawn
  one, and `hinge_spar_pct`, the place of the hinge spar in % of the chord of
  the control surface. **Shell 1 is the skin all round, shell 2 the hinge
  spar.**
* `longerons` of a fuselage range: the widths `upper_cm` and `lower_cm` of the
  longerons at the top and bottom centre, 0 for none. **Shell 1 is the skin,
  shell 2 the longerons**; there are no webs.

Other arrangements are still entered by the steps in `structure`; a step and its
short form together are an error.

### Section values from the contour

`mulabit project sections` computes the aerodynamic values of the sections from
the contours of wing, horizontal surface and fin
(`project/section_values.rs`, section solver `aero/polar/`, RustFoil: panel
method with boundary layer). The load calculation only reads what is entered;
`--apply` enters the computed values and notes solver, Reynolds number and
reliability in `section_values` of the surface. The GUI page "Airfoils" has the
same as a button (*Werte aus der Kontur …*): computed in the background, entered
and computed values side by side, taken over after a confirmation as one step of
the undo. For agents: the MCP tool `section_values` (docs/MCP.md).

An entered value can be an estimate made on purpose, e.g. the wing moment of the
Starship. So each value can stay as entered: a tick per row in the GUI (not set
where a value is unreliable or far from the entered one: more than 0.03 for a
moment coefficient, 25 % otherwise), `--keep wing/profile_cm_half` on the command
line, which warns of such differences, `keep` in the MCP tool. The surface lists
them in `section_values.kept`.

| Input | Computed from |
|---|---|
| `lift_slope_fraction_of_2pi` | straight line of c_l from −4° to 8°, incompressible; root, middle and tip section weighted with the chord |
| `planform.profile_cm_half` | c_m at c_l = 0, one number or a table over y; below 0.001 counted as 0 |
| `control_surfaces[].cm_slope_per_deg` | deflection ±10°, −Δc_m over the change of the zero-lift angle: per degree of **effective** angle, not of deflection. Only where a value was entered |
| `alpha_distributions[].effective_angle_deg`, `flap_cm_slope_per_deg` | flap with a split airfoil, at VF ("Split airfoils") |

Reynolds number: VC at sea level with the local chord; a single contour takes
the chord at half span. Angles the solver does not solve reliably are left out
of the lines; if more than half of them are missing the value is marked, and so
is a control surface that is over 10 % more effective than on the thin airfoil.

Limits: plain control surfaces without a gap; a flap on tracks (`nested`:
Fowler or slotted flap) is left out and keeps its entered value. Smooth
surface, free transition, no stall. Against measurements (NACA
Report 824, ARR L5F06) the lift slopes come out about 5 % high and the lift of a
deflected flap about 14 % high. The contour must be good enough for
aerodynamics: a contour read from a small drawing can serve the cross-section
and still give a wrong moment. The zero-lift angle is printed only;
aerodynamic twist is entered as an alpha distribution.

### Kept polars

Every angle of attack of a contour is solved once per program run and kept:
the GUI page "Airfoils", the section values, the maximum lift and the drag
polar take the kept values (`aero/polar/cache.rs`). The key is the solver with
its version, the contour (all elements of a split airfoil), Reynolds and
Mach number; a changed contour or
another solver version is a new polar. Saving the project writes the kept
polars of its contours to `polar_cache`, opening it reads them again, so the
next session starts without solving. RustFoil solves every angle on its own:
a kept value is the value a new solution gives (test `kept_equals_solved`).

`polar_cache` is not input. It can be deleted at any time; two projects that
differ only there are equal. Control-surface polars (`--apply`) are solved
each time, they need the pressure distribution.

### Maximum lift

`mulabit project stall` computes the maximum lift without flaps and the place
of the first stall, for the wing and for the horizontal surface, each without
the other one, upright and inverted (`project/maximum_lift.rs`,
`aero/strip_polars.rs`). It stands beside the entered `cl_max_clean` and
`cl_min`; the loads use the entered values only.

Every strip of the lattice gets an additional angle until the lattice and the
lift curve of its section give the same lift (alpha coupling, van Dam 2001 and
2002). The wing reaches its maximum where the first strip reaches the maximum of
its section (critical section, NACA Report 572). The lift curves are computed
at root, middle and tip with the Reynolds number of the stalling speed, in steps
of 2°, and end where the lift no longer rises. The twist is that of
`load_cases.regulation.wing.base_distributions`.

Limits:

* The result is an estimate, not a design value, and may be too high or too low.
  RustFoil (057aff5) was aligned to measured lift curves: on sections kept out
  of the fit the maximum lift is off by -0.7 % on average and 4.6 % RMS, at most
  11 %. From Re 6 million NACA 23012, 23015 and GA(W)-1 come out 5 to 9 % too low.
* The minimum lift of cambered sections is still 17 to 63 % too large in magnitude.
* The section of the VariEze canard, GU25-5(11)8, loses its lift in the solver at
  about 6° at Re 0.8 million; with the former constants of RustFoil it does not.
  Not held against measurements; the result is marked as uncertain.
* If the solver has no reliable state before the maximum, the curve ends there
  and the result is marked as uncertain.
* Inverted, strongly cambered sections (Legacy wing, VariEze canard) separate in
  RustFoil shortly above zero lift. This is not held against measurements; a
  section maximum below 0.5 counts as not found and gives a warning.
* No flow along the span, which moves the first stall of a swept wing to the
  tip, no nacelles, no trimming, no flaps.

| Example | CL_max entered | computed | CL_min entered | computed | first stall upright |
|---|---|---|---|---|---|
| Legacy wing | 1.50 | 1.46 | −0.90 | not found | 18 % of the half span |
| V-tail example, wing | 1.40 | 1.29 | −0.85 | −1.16 | 24 % |
| VariEze wing | 1.33 | 1.49 | −0.80 | −0.67, uncertain | 15 % |
| VariEze canard | – | 0.65, uncertain | – | not found | 15 % |
| Starship wing | 1.07 | 0.77 | −0.80 | −1.07 | 54 % |
| Starship forward wing | – | 1.26 | – | −1.15 | 26 % |

The VariEze canard stalls long before the wing and limits the lift of the
airplane; the entered 1.33 is therefore no contradiction to 1.71.

### Stability derivatives

`mulabit project stability` gives the derivatives of the rigid airplane from
the lattice (`project/stability.rs`): of angle of attack, sideslip, the rates
of roll, pitch and yaw and of every control surface, as lift, side force and
the moments of roll, pitch and yaw, per radian, about the centre of gravity
of a mass case (the first one, or `--mass-case`), at the height of the
fuselage axis. The state is level flight at VC. The loads do not use them yet.

* A motion turns the flow at the control points; the lattice gives the new
  circulation. The force on a bound vortex is that of Kutta-Joukowski with the
  velocity of the motion and the circulation of the state as well (Etkin and
  Reid 1996, ch. 5; Katz and Plotkin, ch. 12): it gives the rolling moment of
  swept wings in sideslip and the cross terms of roll and yaw.
* A fin on the centre line is half of a fin in each half of the lattice; in
  antisymmetric flow its image is the other half, in symmetric flow it carries
  nothing. Rudders on fins at the wing tips are taken both the same way round.
* Axes and signs of flight mechanics: roll right wing down, pitch nose up, yaw
  nose right positive; sideslip with the wind from the right; rates per
  p b/2V, q c/2V, r b/2V; S, b and the mean chord c of the wing.

Checks: on an elliptical wing the roll damping of the lifting line,
−πA/(4(A+4)), is reached at large aspect ratio (A = 40: within 1 %); at A = 8
the lifting surface gives 10 % less, its lift slope is 2 % below Helmbold's.
On a long wing pitching about the quarter chord C_Lq equals C_Lα.

Limits: linear, low Mach number, no friction, no separation, no propeller. The
fuselage is the slender body of potential flow, without separation at the
rear; the result also gives the derivatives of sideslip without the fuselage,
the difference is its share. Held against two empirical methods for the
fuselage alone, C_nβ = −0.96 K_B (S_s/S)(l_f/b)(h₁/h₂)^½(w₂/w₁)^⅓ (Perkins and
Hage, as given by Lutze, AOE 3134 notes, Virginia Tech) and
C_nβ = −1.3 V_f/(S b)(D_f/W_f) (Raymer, 6th ed., cited after the FAST-GA code;
the book was not consulted):

| Example | lattice (with − without fuselage) | Perkins and Hage | Raymer |
|---|---|---|---|
| Legacy | −0.078 | −0.055 | −0.065 |
| V-tail example | −0.025 | −0.041 | −0.045 |
| VariEze | −0.089 | −0.069 | −0.055 |
| Starship | −0.068 | −0.060 | −0.042 |

The lattice lies between 0.6 and 1.6 times the empirical values, within their
scatter between each other; it contains the wash of the fuselage on wing and
fin as well. No correction is applied.
The fin is not mirrored in the fuselage under it (end plate). A V-tail has one
motion per control surface: the ruddervator is either elevator or rudder.

| Example | C_Lα | C_mα | static margin | C_Yβ | C_lβ | C_nβ | C_nβ without fuselage | C_lp | C_mq | C_nr |
|---|---|---|---|---|---|---|---|---|---|---|
| V-tail example | 4.65 | −0.47 | 10 % | −0.23 | −0.070 | 0.019 | 0.044 | −0.43 | −11.8 | −0.025 |
| Legacy | 5.17 | −0.82 | 16 % | −0.23 | −0.042 | 0.000 | 0.078 | −0.49 | −17.3 | −0.086 |
| VariEze | 5.46 | −1.93 | 35 % | −0.37 | −0.093 | −0.009 | 0.080 | −0.58 | −33.5 | −0.067 |
| Starship | 3.93 | −0.48 | 12 % | −0.37 | −0.055 | 0.037 | 0.105 | −0.37 | −6.8 | −0.086 |

Mass case A, VC. The VariEze with its long nose ahead of the centre of gravity
shows the effect of the fuselage most. (The table is about the centre of
gravity of the mass case at the height of the fuselage axis; the command takes
that of the stick model, which moves the values a little.)

The rate of the angle of attack (C_L alpha-dot, C_m alpha-dot) is the lag of the
downwash at an aft tail: it sees the angle of the wing later by its distance
behind the aerodynamic centre of the wing, times d eps/d alpha from the lattice
(Etkin and Reid 1996, 5.5). Zero for a canard.

### Flight modes

`mulabit project stability` also gives the modes of the rigid airplane: short
period and phugoid, Dutch roll, roll and spiral, as roots s = Re + i Im with
natural frequency, damping ratio, period and time to half or double amplitude
(`project/flight_modes.rs`). Small motions about level flight at VC, the
equations of Etkin and Reid (1996, 4.9) in body axes equal to the stability
axes; mass, centre of gravity and inertia (with Ixz) from the stick model of
the mass case. The roots of the characteristic polynomial of each 4 × 4 matrix
(Faddeev-LeVerrier, Durand-Kerner) keep the numbers the same on every platform.

The drag enters as the parabola C_D = C_D0 + C_L²/(π A e). An entered
`aerodynamics.drag {zero_lift, oswald_factor}` takes precedence; else the polar
is computed from the parts ("Drag polar" below) and replaced by the parabola
with its value and slope at the C_L of the flight state.

The lateral modes are given twice: with the derivatives of sideslip of the
lattice and with those without the fuselage, to show the share of the
fuselage. With the fuselage the VariEze has no
Dutch roll but two real roots, one of them growing.

| Example | short period ω0 / ζ | phugoid period / ζ | Dutch roll ω0 / ζ without fuselage | roll T½ | spiral without fuselage T½ |
|---|---|---|---|---|---|
| Legacy | 6.4 1/s / 0.51 | 64 s / 0.11 | 4.6 1/s / 0.06 | 0.04 s | 83 s |
| V-tail example | 5.9 1/s / 0.76 | 53 s / 0.09 | 3.0 1/s / 0.00 | 0.09 s | 1100 s |
| VariEze | 7.7 1/s / 0.41 | 43 s / 0.08 | 3.8 1/s / 0.07 | 0.05 s | neutral |
| Starship | 3.6 1/s / 0.39 | 99 s / 0.05 | 3.0 1/s / 0.07 | 0.17 s | 700 s |

(Mass case A, VC at the assumed cruise altitude of `performance`: 2400 m,
Starship 7600 m; drag from the parts with the assumed drag penalty.)

The damping of the phugoid comes from the computed drag, a lower bound; with
the real drag it is higher.

Limits besides those of the derivatives: the damping of the Dutch roll is too
low, as the lattice has no friction and no cross-flow drag of fin and fuselage;
no change of thrust with speed (the phugoid of a propeller airplane is damped
by it); stability axes equal to body axes.

### Drag polar

Without an entered `aerodynamics.drag` the drag at the C_L of the flight state
is computed from the parts (`project/drag.rs`), listed part by part:

| Part | Method |
|---|---|
| induced | lattice with the twist of the wing, in the Trefftz plane: the circulation of every strip leaves its edges as vortices along the flow, D/q = −2 Σ (Γ/V)(w_n/V) b (Katz and Plotkin 2001, 8.3); the elliptical wing gives C_L²/(π A) within 2 %. The circulation of a surface at the fuselage goes on through it to the plane of symmetry at the value of its root strip, as in lifting-line theory; ending at the skin would shed a strong vortex there and gave e ≈ 0.5 instead of 0.85 on the Legacy at C_L 0.5 |
| wing, horizontal surface, tip fins | section drag of the section solver at the local c_l of every strip of the lattice and the Reynolds number of its chord at VC, free transition; sections at root, middle and tip, linear between |
| centre-line fin | section drag at c_l = 0 |
| fuselage | turbulent flat plate on the wetted area, c_f = 0.455/(log₁₀ Re)^2.58 (Schlichting), form factor 1 + 1.5 (d/l)^1.5 + 7 (d/l)³ (Hoerner 1965, ch. 6) |

Not computed: landing gear, cooling, nacelles and propellers, gaps, antennas,
roughness, interference. They enter as the empirical penalty
`aerodynamics.drag_penalty`, editable on the page "Flugleistungen":

| Field | Meaning |
|---|---|
| `fraction` | share of the computed parasite drag (sections, fins, fuselage) at every C_L added for interference, cooling, gaps, leakage, protuberances and turbulent flow (the sections are computed with free transition on a smooth surface) |
| `induced_fraction` | optional: share of the computed induced drag added for what grows with the lift: trim, interference between wing and fuselage, separation |
| `landing_gear_area_m2` | drag area D/q of the landing gear in flight, 0 when retracted. Complete fixed gears of a 1360 kg (3000 lb) airplane had 13 to 98 lb at 100 mph, D/q 0.05 to 0.36 m², fittings and interference about 44 % of it (NACA Report 485, abstract) |
| `other_area_m2` | drag area of anything else |

#### Penalty from measured points

`mulabit project drag-fit [--apply] p.json`, or the section "Zuschlag aus
Messpunkten" of the page "Flugleistungen", finds both shares from measured
points (`project/drag_fit.rs`). The points are entered in
`aerodynamics.drag_measurements`, of the airplane itself or of a similar one:

| Field | Meaning |
|---|---|
| `polar` | points C_L, C_D of a measured polar, with `reference_area_m2` (absent: wing area) |
| `flights` | steady level flights: pressure altitude, true airspeed, mass, shaft power of all engines, optional temperature; C_L = 2 m g/(ρ V² S), C_D = 2 η P/(ρ V³ S) with `propeller_efficiency` (absent: that of `performance`) |
| `known_area_m2` | drag area measured too but known by itself, such as a fixed gear: taken off first |
| `speed_kmh` | speed for the Reynolds numbers of the computed drag (wind tunnel); absent: VC |

Least squares of C_D = (1 + `fraction`) C_D,parasite + (1 + `induced_fraction`)
C_D,induced + known area / S. Two shares need three points and a largest C_L of
at least 1.5 times the smallest one; otherwise the induced share stays as
entered. A negative share is set to zero. The program changes the penalty only
with `--apply` or the button; landing gear and other areas stay.

| Example | Points | `fraction` | `induced_fraction` | Mean deviation |
|---|---|---|---|---|
| Legacy | 44 cruise points of the handbook in 11 means | 0.544 | 0.789 | 1.6 % (4.4 % of the single points) |
| VariEze | NASA wind tunnel, full-scale airplane | 0.379 | 0.469 | 3.4 % |
| Starship | 10 values of the cruise tables | 1.415 | 0 | 1.3 % |
| V-tail example | 9 cruise points of the Bonanza E33A | 1.100 | 0.485 | 2.7 % |

**For a new design without measured points** 40 to 110 % on the parasite and
50 to 80 % on the induced drag is the range of these single-engine airplanes;
the wind-tunnel model at the lower end had neither propeller nor cooling air.
The Starship lies above it because its nacelles are not computed. The shares
are no physical split: they also take up errors of the computed drag, of the
assumed propeller efficiency and of the power.

Without the penalty the result is a lower bound. The horizontal surface
carries the load of the angle of attack and the twist, not that of the trim.

| Example | C_L at VC | wing | horizontal / canard | fin | fuselage | induced (e) | total |
|---|---|---|---|---|---|---|---|
| Legacy | 0.141 | 0.0058 | 0.0008 | 0.0004 | 0.0050 | 0.0012 (0.65) | 0.0133 |
| V-tail example | 0.204 | 0.0049 | 0.0011 | – | 0.0032 | 0.0031 (0.69) | 0.0123 |
| VariEze | 0.248 | 0.0045 | 0.0021 | 0.0005 | 0.0044 | 0.0023 (0.94) | 0.0138 |
| Starship | 0.143 | 0.0033 | 0.0006 | 0.0006 | 0.0032 | 0.0016 (0.61) | 0.0091 |

The Oswald factor is lower at the small C_L of VC: the washout of the wing
gives induced drag of its own. The Legacy has L/D 10.5 at VC (C_L 0.14) and
21 at C_L 0.5 (e 0.85), both without the penalty: at VC the drag of profiles and fuselage dominates. The V-tail is counted as horizontal surface.
Run time 8 to 28 s.

### Performance

`mulabit project performance [--mass-case A]` and the page "Flugleistungen" of
the GUI give the performance of a propeller airplane in steady flight, ISA
(`project/performance.rs`). The drag is that of "Drag polar" plus
the drag penalty, tabulated over C_L up to `cl_max_clean`; the input
`performance` gives propeller efficiency η, specific fuel consumption c,
power lapse and cruise altitude. The engine is the maximum continuous power of
`load_cases.regulation.engine`, twice for engines on the wing.

| Quantity | Method |
|---|---|
| power required | P_r = q S C_D(C_L) V at the true speed V, C_L = m g/(q S) |
| power available | P_a = η P n f(σ), η constant or from the blades ("Propeller" below); f = 1.132 σ − 0.132 for a naturally aspirated piston engine (Gagg and Farrar 1934), else σ^n |
| per altitude (steps of 1000 m) | largest level speed P_a = P_r, speeds of least power and of best glide, stall speed with `cl_max_clean`, largest rate of climb (P_a − P_r)/(m g) |
| service ceiling | rate of climb 0.508 m/s (100 ft/min); up to 11 km (ISA troposphere) |
| range, endurance | Breguet for a propeller airplane at the cruise altitude: R = η/(c g) (L/D) ln(m₀/m₁), E = η/c (C_L^1.5/C_D) √(ρS/2) 2/g^1.5 (m₁^−½ − m₀^−½), at best glide, at least power and with the L/D at V max; the fuel of the mass case (wing tanks and fuel items) less the reserve; no climb and descent |
| reserve | `reserve_min` minutes at the maximum continuous power at the cruise altitude (the power of V max); none if absent |

The flight modes (`project stability`) are computed at VC (EAS) at the cruise
altitude.

**Propeller** (`performance.propeller`, `project/performance/propeller.rs`):
thrust, efficiency and blade angle over the speed instead of the constant
`propeller_efficiency`. Needs diameter and number of blades of
`load_cases.regulation.engine.propeller` and the propeller speed of the engine.

| Part | Method |
|---|---|
| flow | blade elements and momentum theory with swirl and Prandtl's tip factor, one unknown (inflow angle) per element, valid at rest |
| section | Clark Y: c_lα = 5.7, zero-lift angle −5.5° at 11.7 % thickness against the flat lower side, proportional to the thickness; c_l,max 1.4; c_d = 0.008 + 0.010 (c_l − 0.4)², more on thick sections |
| beyond the stall | continuation of Viterna and Corrigan to the plate across the flow; on the inner blade raised by the rotation (Snel, 3 (c/r)²) |
| blade | `blade_stations` (r/R, chord/D, thickness, pitch/D), else the blade 5868-9 of NACA Report 640; `chord_diameter_ratio` scales the chord |
| constant speed | the governor turns the blade between `least_deg` and `largest_deg` so that the propeller takes the engine power at its speed; at the low-pitch stop the engine slows down with constant torque, at the high-pitch stop it is throttled |
| fixed | the same with one angle |
| range, endurance | efficiency at the thrust needed (part load, engine speed of the maximum continuous power), for the mean mass |
| installation | thrust times `installation_factor` |

Check against NACA Report 640 (propeller 5868-9, 2 blades, 10 ft; unit test):

| Set 25° at 0.75 R, V/(nD) | C_T computed/measured − 1 | C_P computed/measured − 1 |
|---|---|---|
| 0.6 to 1.0 (attached) | +2 to +7 % | −2 to +1 % |
| 0.3 to 0.5 (beginning stall) | +1 to +10 % | −22 to +1 % |
| 0.1 to 0.2 (blade stalled) | −12 to −6 % | −37 to −30 % |

The advance ratio without thrust agrees within 3 % for 15° to 45° (figure 8 of the
report). The computed efficiency is about 4 % above the measured one (0.895 against
0.862 at V/(nD) = 1.0): the measurement has the nacelle behind the propeller, the
examples therefore use the factor 0.96.

Limits: incompressible (a note appears above a helical tip Mach number of
0.85, where the thrust is too high); a fixed propeller of coarse pitch takes
too little power at low speed, its engine would slow down more than computed;
the slipstream and engine **loads** (CS 23.345(d), 23.361 ff.) do not use this model,
they keep the ideal actuator disc.

**Take-off and landing** (`performance.runway`, `project/performance/runway.rs`):
level dry runway, ISA, no wind, mass of the mass case for both. Needs the
propeller diameter of `load_cases.regulation.engine.propeller`.

| Part | Method |
|---|---|
| thrust | from the blade data if given, else actuator disc with the shaft power η P at take-off power (`takeoff_power_kw`, else the maximum continuous one), P = T (V/2 + √(V²/4 + T/(2ρA))), times the power lapse |
| take-off roll | ∫ m V dV/(T − D − μ m g) from rest to 1.1 V_S with `cl_max_clean`; full weight on the wheels, no drag due to lift |
| climb to 15 m | (½ m (V₂² − V₁²) + m g h)/(T − D), V₁ = 1.1 V_S, V₂ = 1.2 V_S (CS 23.53) |
| approach from 15 m | 3° path at 1.3 V_S0 with `cl_max_flaps` (CS 23.73), slowed down to 1.15 V_S0 by the drag alone, no thrust |
| landing roll | 1 s without brakes, then ∫ m V dV/(D + μ_b m g) |

Inputs: airfield altitude, rolling and braking friction, D/q of the extended
landing gear and flaps. The examples assume 0.04 and 0.3 (dry paved runway,
moderate braking) and a reserve of 45 min.

Limits: without blade data the actuator disc has no stalled blades at rest and
the take-off roll is rather too short; take-off flaps are not modelled
(`cl_max_clean`); no safety factors of operational rules, no slope, wind or
wet runway. Not values for a flight manual.

Limits: section drag at the Reynolds numbers of VC for every speed; η constant
without blade data; no compressibility (the Starship flies at Mach 0.6); horizontal surface
untrimmed.

Examples, with the penalties of "Penalty from measured points" and assumed
engine and propeller data (`performance.note`). Values not used for the fit:

| | published | computed |
|---|---|---|
| **Legacy**, 998 kg: best L/D | about 12 (handbook, glide 2 NM per 1000 ft) | 12.8 |
| speed at 2400 m | 444 km/h "typical cruise" (data sheet) | 446 km/h with full throttle |
| largest speed | 475 km/h (altitude not stated) | 459 km/h at sea level |
| climb at sea level | 10.2 to 11.2 m/s (data sheets) | 13.6 m/s |
| take-off roll / landing roll | 244 to 259 m / 274 m | 240 m / 217 m |
| service ceiling | 5490 m | 7730 m |
| **VariEze**, 476 kg: climb at sea level | 8.1 m/s (designer's data sheet) | 8.8 m/s |
| speed at 2400 m, 75 % power, or full throttle at 900 m | 313 / 320 km/h (designer's newsletter) | 288 km/h full throttle with the chosen 30° blade, 324 km/h with 34° |
| **Starship**, 6758 kg: climb at sea level | 14.0 m/s (flight manual) | 15.5 m/s |
| largest speed | 620 km/h at 6700 m (5670 kg, 9 % less power) | 657 km/h at 7000 m |
| service ceiling | 10 900 m | above 11 000 m |
| best glide | 10.3 at 240 km/h, propellers feathered | 14.3 without the propellers |
| **V-tail example** beside the Bonanza (retracted gear): climb at sea level | 6.1 m/s (E33A, 1497 kg) | 5.8 m/s (fixed gear, 1542 kg) |
| best glide | 10.6 (E33A, propeller windmilling) | 10.5 (fixed gear, without propeller) |
| service ceiling | 5330 to 5440 m (V35B) | 4750 m |

The climb of the Legacy is still 20 to 35 % too good: the computed propeller
and the engine have no losses for the installation at low speed (cooling air
in the climb).

| Example (mass case) | best L/D | V max at cruise altitude | service ceiling | range at best L/D, 45 min reserve | take-off to 15 m (roll) | landing from 15 m (roll) | constant η: V max, take-off to 15 m | without drag penalty: V max, best L/D |
|---|---|---|---|---|---|---|---|---|
| Legacy (B, 998 kg) | 12.8 | 446 km/h at 2400 m | 7730 m | 2140 km | 370 m (240) | 600 m (220) | 433 km/h, 370 m | 526 km/h, 21.4 |
| V-tail example (A, 1542 kg) | 10.5 | 290 km/h at 2400 m | 4750 m | 1330 km | 480 m (270) | 600 m (210) | 283 km/h, 505 m | 415 km/h, 20.4 |
| VariEze (A, 476 kg) | 15.2 | 288 km/h at 2400 m | 7560 m | 2050 km | 610 m (440) | 870 m (290) | 324 km/h, 395 m | 317 km/h, 26.0 |
| Starship (A, 6758 kg) | 14.3 | 653 km/h at 7600 m | above 11 km | 2790 km | 740 m (560) | 1090 m (430) | 635 km/h, 655 m | 879 km/h, 23.0 |

A fixed propeller is a compromise between take-off and cruise. For it the
performance also lists eight neighbouring blade angles in steps of 2°. VariEze example:

| Blade angle | V max at 2400 m | climb at sea level | take-off to 15 m |
|---|---|---|---|
| 26° | 250 km/h | 6.6 m/s | 560 m |
| 28° | 269 km/h | 7.9 m/s | 560 m |
| **30°** (chosen) | 288 km/h | 8.8 m/s | 610 m |
| 32° | 306 km/h | 8.0 m/s | 650 m |
| 34° | 324 km/h | 7.2 m/s | 690 m |

At 30° the speed limit of the propeller, not the drag, sets the speed of the
VariEze. Run time 8 to 26 s.

### Fuselage in the lattice

The fuselage is part of the lattice as a slender body with an interference
tube and images after Giesing, Kalman and Rodden (AFFDL-TR-71-5), steady part
(`aero/slender_body.rs`, ported from `rust-fea`). It is defined like a body of
the aeroelastic cards CAERO2 and PAERO2:

* **Slender body:** straight, along x, with similar ellipses as sections. Its
  elements carry the lift of the fuselage (Munk, NACA Report 184).
* **Interference tube:** has the width of the fuselage at the root of a
  surface, one width per surface. The flow through its skin is taken away at
  the control points. The panels of the surface begin at this skin.
* **Images:** the vortices of wing and horizontal surface are mirrored in
  the tube of their own section.

Everything follows from the outline `components.fuselage`. Entered is only
what shall be different, `aerodynamics.slender_body`:

| Field | Meaning (card) | Default, limits |
|---|---|---|
| `active` | fuselage in the lattice | `true` |
| `axis_z_m` | height of the axis [m] (CAERO2 Z1) | mean of the outline |
| `height_to_width` | height / width of all sections (PAERO2 AR) | mean of the outline |
| `slender_elements` | elements of the body (CAERO2 NSB) | 40, 2 to 80 |
| `slender_stations` | instead: `x_m`, `half_width_m` at the limits of the elements (LSB, LRSB) | – |
| `tube_elements` | interference elements (CAERO2 NINT) | as long as half the width of the tube, 1 to 80 |
| `tube_stations` | instead: `x_m`, `half_width_m` at the limits (LINT, LRIB) | – |
| `skin_points` | control points around the tube | 24, 8 to 72 |
| `skin_angles_deg` | instead: their angles from +y upward (LTH1); none at the root of a surface | – |
| `surfaces` | surfaces mirrored in the tube (PAERO1) | `wing`, `horizontal_tail` |

Two additions to the method, for fuselages whose width changes much between
wing and tail: in the section of another surface a vortex through the body with
the same lift takes the place of the images, and the doublets of a tube act in a
narrower section with the ratio of the cross sections only.

Check: wing and cylinder after NACA Report 1307, lift of the wing beside the
body within 1 % and lift of both within 2 % (unit test). Effect on the examples
(1/rad; wash factor; shift of the wing-body aerodynamic centre in % MAC):

| | wing slope without → with | wash without → with | shift | after Multhopp |
|---|---|---|---|---|
| Legacy | 4.60 → 4.53 | 0.628 → 0.756 | 19.8 | 12.3 |
| V-tail | 4.22 → 4.11 | 0.604 → 0.684 | 9.2 | 3.5 |
| VariEze | 4.72 → 4.74 | 1.055 → 1.051 | 10.5 | 5.3 |
| Starship | 3.77 → 3.55 | 1.075 → 1.056 | 5.3 | 2.7 |

The lift that the fuselage takes over moves the lift of the wing outboard;
the decks get it as forces without a resultant, like the sweep.

Limits: no thickness and no separation at the afterbody, one shape for all
sections, straight axis, steady; nacelles and propellers are not contained. The
GUI page "Aero panels" draws both kinds of elements.

### Fuselage and neutral point

The fuselage moves the neutral point forward. Without an entered
`aerodynamics.fuselage_neutral_point_shift_mac_pct` the shift of the wing-body
aerodynamic centre comes from the lattice with the fuselage (above). Without
the fuselage in the lattice (`active: false`) it follows from
the outline after Multhopp (NACA TM 1036): free moment per dynamic pressure
and angle of attack M' = π/2 ∫ w² (dβ/dα) dx with the width w; the local flow
angle dβ/dα is 1 plus the wash of all lifting surfaces from the vortex
lattice, in the plane of the wing root, and 0 over the root chords. The
shift is M' split by the lift slope of the wing [m²/rad]. For the whole
airplane the same moment counts with the total lift.

Limits: no flow separation; the lift of the fuselage, its effect on wing
lift and downwash, nacelles and propellers are not contained. A measured or
handbook value can be entered and has precedence.

### Sweep in the lift distribution

The lifting line of a deck is straight across the flow. The sweep is added
at the project level (`project::sweep`), for the wing, the horizontal tail
or canard, the panel of a V-tail and the fin. Plain decks (.dat) are not
changed.

**Method.** Two lattices of the surface (`aero::nonplanar`, the same as for
the tip fins, 60 strips per half, mirrored at the root): one with the real
quarter-chord line, kinks included, one with the same chords on a
quarter-chord line straight across the flow. The deck gets

*lattice(real planform) − lattice(straight)*, both with the same total load

as point loads (PKTL). With tip fins the difference *with − without fins* on
the real planform comes on top; the sum is *real planform with fins −
straight without fins*. A straight surface has two equal lattices and gets
nothing; no threshold of the angle exists.

| Quantity | Treatment |
|---|---|
| total load | unchanged: n W of the wing less the horizontal surface (section "Horizontal surface and wing"; ground cases λ W), air load of the tail without its inertia, side force of the fin. Trim cases with tail correction (n = 1): n W, not the corrected lift. The deck spreads the inertia like the unswept lift; that is not changed |
| twist, flaps, elevator, rudder | their angles are in both lattices |
| ailerons | antisymmetric, each lattice with the steady roll that makes its rolling moment zero, like the deck; no rolling moment is added |
| V-tail, opposite part | antisymmetric with the same panel load; K and the load centre of the rear-fuselage torsion follow |
| torsion | the deck already puts its strip lift on the real neutral-point line. The point loads act on the same line, so the sweep is not counted twice: only load that moves along the line changes the torsion |
| aerodynamic centre | the stage-1 value (neutral-point case) already has the real line with the unswept distribution; added is Σ ΔF x / L of the distribution of 1 rad (and that of the tip fins) |
| zero-lift moment | twist and flaps shift lift along the swept line at constant total lift: ΔCM0 = −2 Σ F_b x / (S MAC), F_b at zero lift. Before, CM0 held the section moments only. Washout on a wing swept aft gives a nose-up moment |
| lift slopes | a(real)/a(straight) multiplies the slope of the wing deck, of the LSTB tail formula and of Helmbold's formula for the fin; used for gusts, tail loads and elevator angles. Fins on the wing tips have their slope from their own lattice |
| `sweep_deg` | not used any more (hint `sweep_angle_unused`): the correction of the MLTH card only lowers the section slope outboard of the centre, and the angle is known from the planform |

The check `sweep` states slope ratio and shift per surface.

**Limits.** Linear, incompressible (as the rest of the lift calculation), no
fuselage, one vortex row, the surface flat
in its own plane (no dihedral). The LSTB block in
the listing of the wing deck (aircraft neutral point, trim elevator angles)
stays that of the straight wing; `derived.aircraft_neutral_point_x_m` has the
sweep. The arm of tail, canard and fin still ends at the quarter point of
their MAC.

**Verification** (`core/tests/sweep.rs`):

* NACA TM 1120 (Weissinger 1947), tables V and VI, A = 5, rectangle / taper
  2:1, slope in 1/rad:

  | sweep | rectangle: reference, program | taper 2:1: reference, program |
  |---|---|---|
  | 0° | 3.92, 3.94 | 4.06, 4.06 |
  | 15° | 3.79, 3.87 | 3.98, 4.02 |
  | 30° | 3.49, 3.63 | 3.72, 3.82 |
  | 45° | 2.99, 3.19 | 3.22, 3.37 |

  Outboard shift of the lift centre in half spans (graphical integration of
  the reference): rectangle 45° 0.034, program 0.030; taper 2:1, 30° 0.017,
  program 0.015; 45° 0.027, program 0.025.
* NACA Report 921 (DeYoung, Harper 1948), figure 3, A = 8, taper 0.5, 30°:
  c_l c/(C_L c_av) at 0, 0.383, 0.707, 0.924 of the half span, read off the
  charts to about ±0.01: 1.12, 1.155, 0.98, 0.63; program 1.15, 1.14, 0.95,
  0.62.
* Both references use 7 stations over the span, which round off the kink at
  the centre. A separate lattice with 8 rows (not part of the program) gives
  3.21 and 3.39 for the two 45° wings and 1.14, 1.13, 0.96, 0.64 for the last
  wing: the single row is within 1 % of it.
* Strip count 15, 30, 60, 120, 240: with 60 strips the change of the lift
  centre by sweep is within 0.02 % of the half span of that with 240, the
  centre itself within 0.15 %, the slope within 0.5 %.

### Control surfaces

A control surface belongs to its parent:
`components.wing.control_surfaces` (flap, aileron),
`components.horizontal_tail.control_surfaces` (elevator) and
`components.vertical_tail.control_surfaces` (rudder; `y` is the height
above the fin root). The kind follows from parent and `motion`: wing
symmetric = flap, wing antisymmetric = aileron.

| key | meaning |
|---|---|
| `name`, `label`, `y_start_m`, `y_end_m`, `chord_pct` | span range in the parent's frame; the hinge line lies at `1 − chord_pct/100` of the local parent chord |
| `chord_m` | instead of `chord_pct`: `{"inner", "outer"}`, the chord at both ends [m], linear in between; for surfaces that do not taper with the wing. Formulas with one chord ratio for the whole surface (effectiveness, normal force) take surface area / parent area in its span |
| `nested` | wing flap only (default false): the retracted flap lies under the wing ahead of the rear web (Fowler or slotted flap on tracks). Its leading edge takes the place of the hinge line, `hinge_behind_web` does not apply. The travel aft is taken from a split airfoil in the middle of the flap span ("Split airfoils", info `fowler_travel`); without one it is not modelled (info `nested_flap`) |
| `motion`, `cm_slope` | symmetric/antisymmetric; moment slope (wing deck, as before) |
| `hinges` | two or more supports `{"y_m", "support", "stiffness_n_per_m", "rotation_stiffness_n_m_per_rad"}`, overhangs on both sides allowed. `support`: `"hinge"` (default, forces only) or `"track"` (front and rear roller of a flap on tracks: force normal to the surface and moment about the span axis); one kind per surface. The stiffnesses are those of the fitting (bracket, rib, bearing); **absent: rigid**. Two hinges are statically determinate, everything else see "More than two supports" |
| `ribs` | ribs of the surface besides those at its hinges (`y_m`, `label`), for the panels of its skin; absent: ribs at the hinges and at both ends only ("Panel boundaries") |
| `actuator` | optional `{"y_m", "horn_arm_m"}`; `y_m` defaults to the **inner support**; without `horn_arm_m` the actuator load is reported as a moment. On tracks only the station of the drive: the tracks take the moment, the force along the track is not computed |
| `deflection_limits_deg` | `trailing_edge_down_deg`, `trailing_edge_up_deg` (flap: down = landing position) |
| `mass` | `mass_kg`, `cg_chord_fraction` (of the surface chord aft of the hinge line) |
| `mass_balance` | `mass_kg`, `y_m`, `ahead_of_hinge_m` (point mass ahead of the hinge line) |
| `actuator_stiffness_n_m_per_rad` | optional: rotational stiffness of actuator and control circuit about the hinge line at the actuator station [N m/rad], used by the stick model (hinged surfaces, docs/MODES.md); **absent: rigid** (hinge rotation locked at the actuator station) |
| `pilot_control` | `kind` (stick, wheel, pedals) and `hinge_moment_per_pilot_force_m` (gearing): pilot forces of CS 23.397(b); `dual` (default false): dual controls, loads of CS 23.399 |
| `structure` | optional PROF, SCHA, LIVT, STEG, EINT of the surface section (profile in % of the surface chord, hinge line at x = 0) |

Stick-model setting (top level, optional): `"modes": {"control_surfaces":
"hinged" | "rigid"}` — hinged beams on their hinges and actuator
(default) or rigid point masses on the parent (the model before
2026-12-13); docs/MODES.md "Hinged control surfaces".

Global positions come from the parent's placement
(`SurfaceGeometry::global_point`, for the fin `VerticalTail::global_point`
and `global_point_normal`).

**Load cases** (generated with `source: "regulation"`; LIMIT loads; c_n
from thin-airfoil flap theory with the surface chord ratio E, without a
viscous reduction):

| surface | cases |
|---|---|
| aileron | 23.455(a)(1) neutral at VA, VD (n_max) and VC (n_min), per mass case; 23.455(a)(2)(i) full deflection at VA, (ii) δ·VA/VC at VC, (iii) δ/3 at VD (conservative), each up and down, with 2/3 n_max (23.349) |
| flap | 23.345(a) at VF with n_flaps (`flap_load_factor`) and full deflection; ±25 ft/s gust at VF (23.345(a)(2)); head-on gust 25 ft/s without slipstream (reference); with `engine.propeller` the slipstream cases 23.345(d)(1) head-on gust + slipstream of 75 % maximum continuous power and 23.345(d)(2) slipstream of the take-off power (see "Propeller slipstream on the flaps"); 23.457 designs the flaps for these |
| elevator | every generated HT case (23.421–23.425): the tail angle from the tail lift, the deflection from the elevator angle of the case |
| rudder | 23.441(a)(1) full deflection at VA both sides; 23.441(a)(2) the same with the 22.5° overswing sideslip against it (in the thin-airfoil c_n it lowers the rudder load, so (a)(1) governs the rudder); 23.441(a)(3) 15° sideslip with the rudder neutral; 23.443 fin gust at VC (the fin deck carries the same fin loads); 23.367 engine failure (engines on the wing): the state at the largest fin load, sideslip (with the yawing velocity) and trimming rudder in the same direction. Only that state: a slower speed with a larger rudder angle but a smaller fin load is no case of its own |
| all with `mass` | 23.393(b): K·W parallel to the hinge line (K = 24 vertical, 12 horizontal surfaces) |

Distribution: chordwise the parabola of App. A A23.11(c)(1)(v) (3w̄ at
the hinge line, 0 at the trailing edge, centre of pressure at c_f/4);
spanwise proportional to the surface chord. App. A itself is not
applicable to the Legacy (A23.1: aspect ratio > 7, HT > 4); only its
chordwise shape is used. The inertia (n·g·m, chord-proportional) acts at
`cg_chord_fraction`, the mass balance as a point load.

**Propeller slipstream on the flaps** (14 CFR 23.345(d) before Amdt.
23-64 = CS 23.345(d); 23.345(c) lets the airplane as a whole ignore
slipstream, so only the flaps, their mechanism and supports get these
cases). With the flaps fully extended at VF, taken separately:
(d)(1) a head-on gust of 25 ft/s EAS combined with the slipstream of 75 %
of the maximum continuous power (V = VF + 25 ft/s), (d)(2) the slipstream
of the maximum take-off power (V = VF; `engine.takeoff_power_kw`,
absent: `power_kw`). Angle of attack: level flight at VF, n = 1. Actuator-disc momentum theory (ρ₀, EAS; `control/slipstream.rs`):

* T = η P / V, at most the ideal thrust of the disc, P = T (V + v_i)
  (default without η: the ideal disc, the largest thrust);
* T = 2 ρ A v_i (V + v_i) → v_i = (√(V² + 2T/(ρA)) − V)/2;
* axial velocity increase at the distance d behind the disc
  v(d) = v_i (1 + d/√(d² + R²)) (2 v_i far downstream);
* contracted radius from continuity R_d = R √((V + v_i)/(V + v(d)));
* dynamic-pressure ratio in the slipstream q_s/q = ((V + v(d))/V)²
  (far wake 1 + T/(q A)).

The flap sees the **partially contracted** stream at its own distance d
from the disc (centre of pressure, hinge line + c_f/4, at the inner flap
end): the load acts there, and at 2–3 radii behind the disc v(d) is
already within a few per cent of the far wake. The slipstream is a
circle of radius R_d about the thrust line (y = 0, z = axis); a flap
station is inside when its hinge-line point (y, z) is inside, so the
vertical offset of a low wing and the dihedral shorten the overlap. Inside
the overlap the pressure is q_s c_n, outside q c_n (piecewise, the overlap
ends are strip boundaries) → Q, M, T, hinge and actuator reactions as for
every case. Not modelled: swirl, the fuselage blockage, the slipstream
deflection by the flap. Without `engine.propeller` the slipstream cases
are omitted, the results are unchanged and an info diagnostic
(`flap_slipstream`) says so; with it the info gives T, η, V_s/V, q_s/q,
the radius and the overlap. Ailerons are not in 23.345(d). The
horizontal tail and elevator stay slipstream-free on purpose (section
"Horizontal tail", "Slipstream").

Legacy (MTV-9-D/183-109, 1.829 m, 310 hp, ideal disc, disc at the
spinner tip x = 0.254 m, thrust line z = 0; flap 2.80 m behind the disc):

| case | P [kW] | T [N] | η | V_s/V | q_s/q | R_d [m] | overlap y [m] | R1 / R2 [N] | H [N m] |
|---|---|---|---|---|---|---|---|---|---|
| B head-on gust, no slipstream (reference) | – | – | – | 1 | 1 | – | – | −1146 / −1004 | 143.3 |
| B 23.345(d)(1) gust + 75 % MCP | 173.4 | 2336 | 0.934 | 1.137 | 1.294 | 0.887 | 0.600–0.858 | −1274 / −982 | 151.1 |
| B 23.345(d)(2) take-off power | 231.2 | 3340 | 0.892 | 1.237 | 1.530 | 0.871 | 0.600–0.841 | −1078 / −763 | 123.6 |

(d)(1) governs the inner hinge and the hinge moment; the outer hinge
stays with the slipstream-free head-on gust (the load moves inboard).
With the Legacy flap structure (aileron section and lay-up, zones `skin`
and `hinge_spar`; an assumption, SOURCES.md) B (d)(1) also governs the
flap: strength RF 1.712 at the inner hinge (outer hinge 2.610, B head-on
gust without slipstream), skin buckling RF 1.081 against ultimate (panel
between the hinge ribs 0.94 … 1.96 m), hinge spar 5.467 (wrinkling).
Flap mass 1.8 kg per flap (structure estimate 1.77 kg; values with the
former 1.5 kg: R 1276/1006 N, H 151.4 N m, RF 1.709, buckling 1.079).

**Beam on two hinges.** Shear Q and bending M from the free ends; the
hinge reactions follow from equilibrium. The hinge moment H (about the
hinge line, + = trailing edge up) is reacted by the actuator. Torsion
accumulates from both free ends towards the actuator (piecewise:
the inner overhang carries its own torsion with the opposite sense); with
the default actuator at the inner hinge the whole surface outboard of it
carries torque, the maximum is at the inner hinge. The optimum overhang of
a uniformly loaded beam is 0.207·L at both ends (support moment = span
moment); in practice 0.15–0.22·L.

**More than two supports** (and every surface on tracks). The reactions
depend on the stiffnesses. Force method (`control/supports.rs`): unknown are
the reactions r (per support a force, on tracks also a moment about the
hinge line) and the rigid-body motion of the surface. At every support the
surface and its parent move together, apart from the give of the fitting:

    w_load + C_surface r + rigid-body motion + C_fitting r = w_parent − C_parent r

together with the equilibrium of the surface.

* C_surface, w_load: the surface as a beam on the hinge line with EI and GJ
  of its own sections at the supports and the ends, linear between them.
* C_fitting = 1 / the entered stiffness.
* C_parent: unit reactions at every support on the stick model
  (docs/MODES.md), held at the wing centre; the motions at all supports are
  the columns. The stick model has rigid cross sections, so the local give
  of bracket and rib belongs into the fitting stiffness. The control
  surfaces add no stiffness to this model.
* w_parent: motion of the supports in the parent load case the surface case
  is combined with (table below), from the cut loads of the parent deck on
  the same stick model. It forces the surface into the bending line of the
  wing: reactions and bending without any load on the surface. Cases without
  a parent case contain C_parent only.

The loads are computed twice: the first pass takes the parent at rest; its
decks give w_parent. They already contain the reactions of the first pass,
which are taken out with C_parent, so the second pass is exact for the
surface itself; the reactions of neighbouring surfaces stay those of the
first pass. Rigid fittings overrate the reactions from the wing bending.

Without `structure` the surface is a uniform beam on rigid supports at rest
(warning `indeterminate_supports`). On tracks the moment of the load goes
into the tracks in proportion to the torsion stiffness and the twist of the
parent; 23.395 does not apply, `control_system` is null. Not modelled: the
surface stays in the chord plane of the parent (a deflected surface is also
bent in its own stiff plane by the wing), bending about its inclined
principal axes, play.

Checks: two hinges give the determinate reactions; three rigid hinges the
continuous beam (3/8, 10/8, 3/8); lifted or elastic middle support and twisted
tracks by hand; on very soft fittings the middle of three hinges carries one
third; the forced curve of the Legacy aileron on three hinges agrees with the
BIEG deflection of the wing deck plus shear within 0.015 mm
(`tests/control_supports.rs`).

**Control system.** H_design = 1.25·max|H| (23.395(a)), limited to the
maximum pilot force times the gearing and at least the minimum pilot force
(23.397(b)); the actuator force is H/`horn_arm_m`.

**Dual controls** (`pilot_control.dual`, 14 CFR 23.399 before Amdt.
23-64 = CS 23.399), with F_395 = H_design/gearing the pilot force of
23.395: (a) pilots acting against each other, each with
max(0.75 F_395, 23.397(b) minimum) — this loads each pilot's control and
the interconnection only (reported per pilot and as the moment at the
gearing; the surface carries nothing); (b) pilots acting together, each
0.75 F_395, i.e. 1.5 H_design on the common part of the system and the
surface drive (with its actuator force). The values are reported (run
JSON `control_system.dual_controls`, listing, GUI); like the single-pilot
H_design they do not enter the surface beam, whose actuator reacts the
hinge moment of each case. Legacy (assumption: dual sticks and pedals):

| surface | H_design N m | (a) per pilot N | (a) N m | (b) 2 × N | (b) H N m | (b) F act N |
|---|---|---|---|---|---|---|
| aileron | 86.4 | 224 (0.75 F_395) | 64.8 | 224 | 129.6 | 3704 |
| elevator | 129.0 | 445 (23.397(b) min.) | 129.0 | 334 | 193.5 | 4837 |
| rudder | 128.7 | 667 (23.397(b) min.) | 120.1 | 536 | 193.0 | 3860 |

**Strength.** With `structure` the surface section is analysed at the
supports, the actuator and the largest moment in every bay between two
supports (section tables from the cards, `section::solve_station`,
`strength::evaluate`): loads LIMIT, j only in the RF/MoS. The beam counts its
torsion T about the hinge line, the section analysis lets the shear force act
at the shear centre of the section. The torsion of the section is therefore
T_sc = T − Q x_sc (T positive for an upward force behind the axis, Q positive
up, x_sc behind the hinge line), on both sides of a support with the Q of that
side; the larger amount counts. x_sc comes from a solution of the same section
under a unit shear force (`control_surfaces[].stations[].shear_centre_x_m`).
Hinge reactions act on the hinge line, so they are moved in the same way.
Limit: the beam on more than two supports keeps its elastic axis on the hinge
line.

**Feedback to the parent.** Per case and hinge the surface beam gives
the reactions R1, R2 (normal to the surface) and the hinge moment H,
reacted by the actuator. The parent receives −R at the hinge points and
H at the actuator station (run JSON `control_surfaces[].feedback`, GUI).

The surface's air load and inertia are already part of the parent deck:
the Multhopp lift of the parent covers the whole chord (lift + c_m), and
the surface mass is part of the component mass. So adding the hinge
reactions would count the surface load twice. Where the regulation
combines a surface case with a parent case (table below), the parent deck
gets the **transfer set** of the surface case as PKTL point loads
(docs/CARDS.md) on that parent LAST card: the negated beam of the
surface, i.e. −R at the hinges, the hinge moment at the actuator and
minus the surface's own load elements (air load and inertia, mass
balance). The set is self-equilibrated (zero resultant force and moment),
so the parent keeps its total load and root loads; it moves the surface
load from the parent strips to the hinges and the actuator, i.e. Q, MB
and MD between the surface ends change. The surface's distributed load
is lumped per interval between the parent's output stations and the
hinge/actuator/balance stations (at the load centroid inside the
interval, or two points when the interval's load changes sign), so Q, MB
and MD at every output station are exact. All points lie on the hinge
line (x = hinge chord fraction of the parent chord, deck axes), for the
cases of an extended Fowler flap on its leading edge in the extended
position ("Split airfoils", Fowler travel); the
moments about the hinge line enter as concentrated M_y (a moment raising
the trailing edge is nose-down, M_y = −H). Forces to 0.1 N, moments to
0.01 N m, positions to 1 mm on the card.

| surface case | parent case (same mass case) |
|---|---|
| aileron 23.455(a)(1) neutral VA, VD (n_max), VC (n_min) | wing `Manoever VA/VD/VC` (same n, V, clean) |
| aileron 23.455(a)(2)(i) full deflection at VA, up or down | wing `Rollen VA voll` (23.349): the direction whose sign equals the effective angle of `aileron_va_distribution` (the right aileron of the deck half) |
| aileron 23.455(a)(2)(iii) one third at VD | wing `Rollen VD 1/3`, likewise with `aileron_vd_distribution` |
| flap 23.345(a)(1) at VF, n_flaps; 23.345(a)(2) gusts at VF | wing `Klappen VF`; wing `Klappen VF Boe`, same sign |
| elevator, every HT case | the HT case of the same title |
| rudder 23.441(a)(1) full deflection, (a)(2) with overswing | fin deck `441 SLW Ruder voll VA` / `441 SLW Ruder+Schieben VA`: the deflection whose sign equals the fin case's τδ |
| rudder 23.441(a)(3) sideslip, 23.443 gust, 23.367 engine failure | fin deck `441 SLW 15 Grad Schieben VA`, `443 SLW-Boe VC …`, `367 …` (same title) |

Not combined (the parent has no case with these conditions; their
reactions stay reported only): aileron rolling at VC (23.455(a)(2)(ii))
and the opposite deflection of each rolling case, the head-on gust and slipstream cases (23.345(d)) and the
23.393 load parallel to the hinge line. The surface case shows its
parent case in `parent_case` (run JSON).

The run document lists every surface with cases, reactions,
control-system load, stations and feedback; `project run` prints a table
of the largest reactions, hinge moments and margins.

### Another code

`AirworthinessCode` has one variant per code, and each code gets its own
module next to `cs23.rs`. CS-22 (sailplanes) would take its load factors,
speeds and gust rules from the LFS/LFSM profiles in
`crate::aero::regulation`.

## Fuel tanks

`components.wing.fuel_tanks` lists the tanks of one side in the order in which
they are filled. The fuel of a mass case goes into the first tank up to its
capacity, the rest into the next one. More fuel than the tanks hold is an error.

A bay of the wing between two lines becomes a **wet zone** with its walls and its
span alone; volume, capacity, ballast and centre of gravity follow:

    capacity = volume between the walls within the outer contour
               × volume_use × fuel_density_kg_per_m3

The volume is that of the outer contour, so `volume_use` covers skins, ribs,
expansion space and unusable fuel (0.8 unless entered; the Starship tanks use 84
and 91 % with the fuel of the flight manual). The density stands once for all
tanks in `components.wing.fuel_density_kg_per_m3`. A known `capacity_kg` takes
precedence; the run then reports its share of the volume and warns above 100 %.
The run document lists the tanks under `derived.fuel_tanks`.

In the GUI (page planform): click a web, "wet zone ahead" or "behind" makes the
bay up to the next web (or the leading edge) a tank; a click on the tank shows its
ends, volume use and fuel density.

| Field | Content |
|---|---|
| `y_start_m`, `y_end_m` | span of the tank |
| `front_line`, `rear_line` | walls: lines of `box_layout`; absent: leading or trailing edge |
| `volume_use` | used share of the volume, default 0.8; only with walls |
| `capacity_kg` | known fuel in the full tank of one side, in place of `volume_use`; without walls needed for every tank but the last one |
| `cg_chord_fraction` | place of the fuel in the chord; needed only without walls |
| `shape` | without walls: mass per length with chord² (default) or uniform |

Between walls the mass per length follows the area of the airfoil between them,
and the centre of gravity is the centre of that area. Limits: the fuel level,
baffles and the thickness of the walls are not modelled, a partly filled tank
has the distribution of the full one. A tank is mass only; the walls carry load
where they are webs or shells of the section. Code:
`core/src/project/fuel.rs`.
