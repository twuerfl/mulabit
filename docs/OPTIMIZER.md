# Lay-up optimizer (`mulabit project optimize`)

The optimizer sizes the lay-up zones of a project (docs/PROJECT.md,
"Lay-up") for **minimum mass**. It *proposes*: the project file is changed
only on request (`--apply`, GUI button *Übernehmen*), validated and with
the previous file kept as `<file>.bak` (`project::save`). Library:
`mulabit_core::project::optimizer`.

    mulabit project optimize [--apply] [--json] [--list-variables] [--output <file>] p.json
    mulabit schema --project-optimization

## Design variables

Per zone, from the zone's own stack:

| variable | values | bounds |
|---|---|---|
| ply count of every `count` layer (a ply group: one ply material at one angle) | whole plies | 0 (group removed, `change_topology`) or 1 … `max_plies_per_group` (default 20) |
| added ply group: every ply material **of the project** at 0°, ±45°, 90° not yet in the face (balanced fabric E1 = E2: 0° and 45° only) | whole plies, starts at 0 | admitted by the screening (below), at most `max_added_groups_per_zone` (2) per zone |
| thickness of every core layer | multiples of `core_thickness_step_mm` (default 1 mm) | `core_thickness_min_mm` (2) … `core_thickness_max_mm` (30), or 0: no core, a solid laminate (`change_topology`, discrete stage) |
| core material of every core layer | the **project's** core materials, ordered by density | categorical (discrete stage only) |
| layer with `fixed: true` | none: it stays as entered | – |
| tapered ply group (layer with a LIVT thickness distribution) | whole plies at every computed station | 1 … max(`max_plies_per_group`, input maximum) |

Per lifting surface (wing, horizontal and vertical tail):

| variable | values | bounds |
|---|---|---|
| main spar position (first web of the STEG list) | multiples of `web_position_step_pct` (0.5 % chord) | input ± `spar_position_range_pct` (5 % chord) |
| auxiliary web position (every further web) | same | main spar range + `min_web_spacing_pct` (10 %) … most forward hinge line of the component's control surfaces − `web_control_surface_clearance_pct` (3 % chord; without control surfaces 97 %) |

* **User decisions** (fixed by design, tested): angles of added groups only
  0/±45/90°; only ply and core materials already in the project, never
  from the library; every face keeps at least one ply; a core has at least
  its smallest thickness or goes altogether, a solid laminate gets no core;
  fixed plies stay (docs/PROJECT.md "Fixed plies"); control-surface hinge spars
  stay where they are (control surfaces get no web variables); empty mass
  fixed (below).
* Added groups are inserted next to the core (outer face before the first
  core, inner face mirrored after the last) or in the middle of a solid
  laminate (mirrored with `rules.symmetric`). The stacking sequence of the
  input groups stays; a removed group disappears from the stack.
  Where a face has two or more fixed layers, the added plies go between them.
* **Solid or sandwich.** Core and adhesive weigh as much as one or two plies,
  so a lightly loaded panel can be lighter without them. The gradient does
  not show this: a thinner core is worse until it is gone. The discrete stage
  therefore tries every sandwich zone without its core, alone or with up to
  `MAX_PLIES_FOR_CORE` = 4 plies of one group or one ply each of two groups
  in place of it, as long as that is lighter (a tapered group: at every
  station). The lightest design that holds is taken. Concentrated loads of
  hinges and fittings are not in this check: give such a web its core with
  `fixed: true`.
* **Web positions** move the STEG entry (upper and lower end by the same
  amount) and every EINT boundary on the upper/lower side within
  `ATTACHED_BOUNDARY_PCT` = 2 % chord of the web whose shells on both
  sides are lay-up zones (the cap strip 30 % ± 4 cm moves with the main
  spar). A boundary next to a shell without a zone stays (in the Legacy
  wing the end of the box skin at 73 %, behind it the trailing-edge
  shell 1 without a zone): moving it would shift wall length into a shell
  whose mass the optimizer does not count. The proposal writes the new positions into the line
  of the web in `box_layout` (docs/PROJECT.md "Spar lines"), without it into
  the `webs`/`partition` steps. A spar with several points on its line keeps
  its place. The auxiliary-web default of
  3 % is the gap the Legacy example keeps between rear web (72 %) and flap
  hinge (75 %): hinge fittings and the control-surface nose. A web whose
  zone is in `fixed_zones` keeps its position; `move_webs: false` keeps
  all.
* **Tapered ply groups** (the spar caps, LIVT): the ply count at every
  computed section station is a variable. A drop of k plies ends at its
  station (the section there carries the outboard count) and starts
  k × `ply_drop_spacing_plies` (20) ply thicknesses inboard; the stations
  between keep the inboard count, so every computed section sees its own
  count and the uncomputed span between two stations is covered by the
  inboard section. Rules (linear rows): thinner outboard (n_s ≤ n_s−1), at
  most `max_plies_dropped_per_station` (4) plies per station (also limited
  by the ramp room: k × 20 t ≤ station spacing), at least one
  ply. Drops are only at computed stations; a rib that is not a
  section station is no drop station (it would leave an uncomputed span
  with the outboard count). A distribution used by several zones, by an
  explicit shell or by different ply materials stays as entered; control
  surfaces and fuselage segments have no tapers.
* With `rules.symmetric` mirrored groups (layer i and n+1−i) share one
  variable; with `rules.balanced` every +θ group shares one variable with a
  −θ group of the same ply (added groups pair among themselves). A ply
  that is balanced by itself (0°, 90°, a fabric with E1 = E2 at 45°)
  needs no partner. A stack that cannot meet a rule by ply counts is
  reported, the zone is then not feasible.
* Zones listed in `fixed_zones` ("wing/spar_web", "wing/aileron/skin",
  "fuselage/rear/skin") keep their lay-up; their constraints and masses
  still count. A component alone ("wing", "wing/aileron", "fuselage/rear")
  stands for all its zones ("wing" without its control surfaces); it costs one
  evaluation instead of a search.

## Selection of the design variables

Single design variables are switched off with
`optimizer.inactive_variables`, a list of ids. An inactive variable keeps
its input value; its zone still counts in the constraints and in the
mass. Absent or empty: every variable is active (exactly the behaviour
before the selection existed). Id grammar (`<zone>` =
`<component>/<zone name>` as in `fixed_zones`; `<layer>` = 1-based layer
number in the zone's input stack; `<number>` = web number of the STEG
list):

| id | variable |
|---|---|
| `<zone>/plies/<layer>` | ply count of a ply group (layer with `count`) |
| `<zone>/taper/<layer>` | tapered ply group (layer with a LIVT distribution; wing and tails only) |
| `<zone>/core_thickness/<layer>` | thickness of a core layer |
| `<zone>/core_material/<layer>` | material of a core layer |
| `<zone>/topology` | ply groups added or removed in the zone (inactive: no candidates, every group keeps ≥ 1 ply, a sandwich keeps its core) |
| `<zone>/construction` | zones with a core: the core may go, a solid laminate in place of the sandwich (inactive: the zone stays a sandwich, the rest of its topology is free) |
| `<surface>/web/<number>` | web position of `wing`, `horizontal_tail`, `vertical_tail` |

Examples: `"wing/spar_cap/plies/1"`, `"wing/spar_cap/taper/3"`,
`"fuselage/rear/skin/core_thickness/3"`, `"wing/box_skin/topology"`,
`"wing/web/2"`.

* The global switches stay master switches: `move_webs: false` keeps
  every web, `change_topology: false` every topology, construction and core material,
  `taper: false` every taper, whatever the list says. A core material is
  only a variable with at least two project cores.
* `fixed_zones` stays valid and means "every variable of the zone
  inactive" (including the position of the zone's web). The GUI writes
  ids: when one variable of a fixed zone or component is switched on there, it
  leaves `fixed_zones` and its other variables are written as ids.
* With `rules.symmetric`/`rules.balanced` a variable shared by several
  layers is inactive when one of its layers is; likewise a taper whose
  LIVT distribution is used by several layers (e.g. both faces of the
  spar web, `wing/spar_web/taper/1` and `/3`).
* Control-surface hinge spars: the **position** is never a variable (it
  is the hinge axis); `<surface>/<control surface>/web/<n>` is rejected.
  The lay-up of the hinge-spar zone is selectable like any other zone.
* Unknown ids are errors of the project validation
  (`optimizer.inactive_variables[k]`, German message).
* A component without an active variable is not optimized, only
  recomputed (remark in the report). The report lists per component the
  active and total selectable variables (`selection_active`,
  `selection_total`; listing column `active`).
* `mulabit project optimize --list-variables p.json` prints every id with
  `[x]` active / `[ ]` inactive (and why) and does not optimize. The GUI
  optimizer page shows the same as a tree component → zone → variable
  with checkboxes ("aktiv n/m", all/none per component and zone, the
  three master switches); a change marks the project modified, it is
  saved with *Datei → Projekt speichern*, and a run uses the current
  selection.

## Objective and constraints

**Mass** of the zones: areal mass of the stack × wall length of the
zone's shell, integrated over the component (wing and tails 0 … b/2, i.e.
one half span; control surfaces their span; fuselage segments their x
range). Component and zone masses are those of one such part, `count` says
how many the aircraft has; the total is that of the whole aircraft, both
halves included. The wall length of every computed section of the design itself
is used (web positions change it), linear between the stations and
constant to the ends; the areal mass follows the stack and the LIVT
distributions; Simpson's rule on every interval between the stations and
the LIVT points is exact for this piecewise linear data.

**Loads and masses** (user decision): the **empty mass is fixed** (mass
breakdown). The component masses are entered, so the loads do not depend
on the lay-up and the components are independent. A lighter wing or tail
would, with the empty mass fixed, make the derived fuselage structure
heavier by the same amount (docs/PROJECT.md, "Mass breakdown"): the total
mass and the mass cases stay, only the inertia relief of the component
changes. The optimizer leaves the entered component masses as they are
and reports the implied shift as a remark; it does not iterate the loads.

**Constraints** (LIMIT loads; j only in the evaluation, exactly as
`project run`):

**Wing carry-through** (2026-12-14): the derived carry-through segment
takes the zones and stacks of the structure range of its forward frame
and is no owner of its own. The owner of that range (the forward
cantilever segment) evaluates the carry-through deck with every design:
its strength points and buckling panels join the owner's zone
constraints, its sections the wall lengths (mass over the joint x range
of both segments), its deck run the stiffness and frequency
evaluations. No zone is kept as input any more.

Legacy optimize with the canopy cutout (2026-12-14, 5111 evaluations,
701 s): feasible (initially not: carry-through 0.298, sill caps); zone
mass 58.40 → 59.97 kg. Fuselage zones (kg, before → after): forward skin
9.36 → 18.61 (buckling of the sill caps, 19 mm core, +16 carbon UD),
forward sill caps 0.93 → 3.21, rear sill caps 0.53 → 1.88, rear skin
16.19 → 12.39, rear longeron 1.28 → 0.85, forward longeron 0.84 → 0.20.
Verification run: section RF wing 1.003, HT 1.114, VT 2.051, rear 1.015,
forward 4.037, carry-through 0.748 (2.447 m, 333/361 [v]); ply RF of the
carry-through zones skin 1.620 / sill caps 1.253 (before 0.565); buckling
of all fuselage zones ≥ 1.52; empty mass and empty CG (2.2337 m) held,
derived fuselage structure 147.10 → 143.73 kg. That report was
inconsistent: it called every zone feasible while the carry-through
section RF stayed 0.748. Root cause: the governing shell was the
carry-through **floor** (the wing box upper skin turned by 90°, shell 4
of the carry-through deck), which belongs to no zone of the forward
fuselage, so neither a constraint nor a zone margin contained it; the
per-ply check of the run (carry-through skin 0.565 before) was no
constraint either, and every owner evaluated the other owners' initial
designs.

**Consistency (2026-12-14)**: the constraints are exactly the margins
the run evaluates:

* strength of every zone (section J) and **per-ply** first-ply failure of
  every zone (RF = λ/j as docs/PROJECT.md "Per-ply strength"; the zone
  margin of the report is the smaller of both);
* **foreign shells**: the loaded shells of the owner's decks outside its
  zones (the carry-through floor) as one constraint of the owner (its
  zones change their stresses); the component margin of the report
  (all shells) enters `feasible`;
* the **carry-through floor in its wing zone**: the wing evaluates the
  carry-through deck as well, its floor points join the zone whose stack
  is the floor stack (`box_skin`), the zone margin of the report
  includes them;
* every owner sees the final designs of the owners before it (the
  working project is updated after each owner); the forward fuselage
  (with the carry-through) comes last, so its constraints are exactly
  the margins of the verification run (`constraint_margin_optimized`
  of the component, smallest RF of its responses). The wing evaluates the
  floor with the initial fuselage; the forward fuselage then holds the
  floor margin with its own zones.

Test: the Legacy optimization re-runs the proposal independently; the
smallest margin of that run equals the smallest margin of the report,
`feasible` equals "that margin ≥ 1", and the forward owner's
`constraint_margin_optimized` equals its re-evaluated margins up to the
load change of the sill-longeron mass row (relative 1e-3; Legacy 1.9e-4):
the optimizer keeps the loads of the initial design, while the mass row
follows the sill stack and shifts fuselage line mass between the row and
the derived structure in the run of the proposal.

Legacy optimize with the cutout, final model (2026-12-15: sill caps
with profile, column buckling and MIL-HDBK-17 crippling, torque between
the spar frames as input; 4886 evaluations, **496 s**, before the
stiffness-factor cache of docs/BUCKLING.md 774 s with the identical
report): initially infeasible, optimized **feasible**; zone mass
58.40 → 58.43 kg. The carry-through drives the mass up where it is
carried: wing box skin 6.31 → 12.46 kg (floor shear, +carbon UD ±45°;
wing 20.78 → 23.26 kg), forward skin 9.36 → 12.94 kg, forward sill
caps 0.93 → 1.92 kg; every other component gets lighter (horizontal
tail 2.00 → 1.57, vertical tail 2.05 → 1.70, rear fuselage
18.00 → 13.54 kg, forward longeron 0.84 → 0.20 kg). Carry-through RF
(forward fuselage constraint, 333/361 n = +4.4 + engine moment, 2.447 m)
0.298 → 1.021; sill cap buckling (column buckling of the profile and
crippling) forward 0.557 → 1.001 at 2.447 m, rear 2.58 → 1.54. Smallest
re-evaluated RF 1.000: buckling of the vertical-tail spar cap
(441 rudder full deflection VA, y = 0.300 m), then the forward sill caps,
the horizontal-tail spar cap and the wing rear web (1.001).

Legacy optimize with the sill profile in the sections and the computed
bay torque split (2026-12-15, 4156 evaluations, twice the identical
design): initially infeasible, optimized **feasible**; zone mass
58.40 → **55.83 kg** (58.43 kg before this change): wing 20.78 → 22.03 kg
(box skin 6.31 → 11.51 kg for the carry-through floor), forward fuselage
11.12 → 13.68 kg (skin 9.36 → 12.79, sill caps 0.93 → 0.69), horizontal
tail 2.00 → 1.57, vertical tail 2.05 → 1.70, rear fuselage 18.00 → 13.54
kg. The cap flange is stiffness and mass in the decks and the mass row,
but not in the zone masses (wall lengths only: the objective sees the cap
run without its 25 mm flange). Smallest RF 1.0002 (vertical-tail spar
cap, 441, y = 0.300 m), horizontal-tail spar cap 1.001, carry-through
0.307 → 1.003 (2.447 m, 333/361 [v]); sill caps: column buckling forward
0.828 → 1.52, crippling 4.24 → 7.02. Run time 682 and 685 s with another
build running on the same machine (load average 13 … 32 on 8 threads, 3546
CPU seconds): not comparable with the 496 s above; no undisturbed timing
of this state.

**Bay torque split and frozen loads**: the optimizer keeps the loads of
the initial design, so also the computed split (0 / 0.765). The optimized
wing box moves its shear centre; the run of the proposal computes 0.261 /
0.358. The forward owner's constraint margin is 1.015 with the frozen
split, the proposal has 1.003. `feasible` comes from the run of the
proposal (the actual split), so it stays correct, but a design whose
constraints are met may be reported infeasible for this reason. The test
compares the owner's constraints with the split held at the initial value.

| constraint | definition |
|---|---|
| strength | per zone the p-norm aggregate of u = j J over all wall points (segment ends) of the zone at all stations and load cases (the section analysis smears every ply group as ±θ); per station for a zone with a tapered group |
| ply strength | per zone the p-norm aggregate of u = j/λ of the governing ply of the zone per station (first-ply failure, docs/PROJECT.md "Per-ply strength") |
| foreign shells | u = j J of the loaded shells of the owner's decks outside its zones (carry-through floor); the wing also takes the floor points into the zone of the floor stack |
| buckling | per zone the p-norm aggregate of u = 1/RF over all panels of docs/BUCKLING.md (sandwich λ/j, solid λ; SP-8007 knock-down, cap crippling if switched on); per station for a zone with a tapered group |
| stiffness targets | the targets of the component (tip deflection, GJ), ratio ≥ 1 |
| frequency limits (optional) | `frequency_limits`: smallest wing torsion/bending frequency ratio and smallest first wing torsion frequency (smaller of the symmetric and antisymmetric pair) of the stick model (docs/MODES.md), value/limit ≥ 1; off when absent |
| construction | every face of a sandwich and every solid laminate keeps ≥ 1 ply; web spacing ≥ `min_web_spacing_pct` |
| taper | n thinner outboard, ≤ `max_plies_dropped_per_station` per station |
| manufacturing (optional) | `rules.symmetric`, `rules.balanced`, `rules.max_consecutive_plies` (equal plies in a row, also over adjacent equal layers), `rules.max_ply_drop` (total ply count between zones whose walls meet in a section; tapered groups not counted), `rules.min_thickness_mm` |

**Constraint aggregation.** A constraint over many points (all wall
points of a zone, all panels) is the corrected p-norm of Le et al. (2010,
Struct. Multidisc. Optim. 41: 605–620; rust-fea `aggregate.rs`, copied as
`optimizer/aggregate.rs`): A = c · (Σ u_i^p)^(1/p) with c = max u / PN held
at the current design, p = `AGGREGATION_EXPONENT` = 8. At the design the
constraint is the true maximum (RF exactly as `project run`); the
finite-difference sensitivities see the smooth p-norm, so every point
near the maximum contributes and the governing station/load case can
switch without a kink. p = 8 as the MSC dialect of rust-fea: larger
values approach the plain maximum, smaller ones spread the gradient over
lightly loaded points.

Unsymmetric and unbalanced stacks are allowed (all rules default off).

**Environments** (docs/PROJECT.md "Material data per condition"). With
`environments` every strength, buckling and stiffness constraint has to
hold in all of them. The search (continuous and discrete) of a component
works in one environment, the governing one of its initial design (noted in
the report). The verification and the load update then evaluate the result
in every environment -- the points of a constraint are joined, the smallest
RF counts -- and repair it on the grid where another environment violates.
The frequency limits belong to
the first environment, as the modes of the run. A ply or core material is
offered as a new group or core only if it has the sets the zone needs.

### Checks left out

`optimizer.excluded_checks` lists checks that are no constraints of the
optimization (default: none). GUI: "Berücksichtigte Nachweise", one checkbox
each.

| Name | Check |
|---|---|
| `section_strength` | strength of the section analysis, shells outside the zones included |
| `ply_strength` | first-ply failure |
| `panel_buckling` | plate buckling (Ritz) |
| `wrinkling`, `dimpling` | face sheets of a sandwich |
| `crimping` | faces shifting against each other, core shear stiffness of a sandwich |
| `column_buckling` | caps as columns on the elastic foundation of web or wall, spar caps (`buckling.cap_crippling_zones`) included |
| `crippling` | plate elements of a cap profile; without it the column check also omits the interaction with the crippling stress, whose load is never above the crippling load |
| `damage_tolerance` | no-growth strain of the PSE zones |

* A check left out is not evaluated in the search, so every panel is judged
  at the governing load case of the remaining modes.
* Only the optimization changes: `project run` evaluates every check, and the
  margins of the zones in the report cover every check.
* `feasible` refers to the checks considered. `excluded_checks` of the report
  gives the smallest margin of every check left out per component, before and
  after; a proposal can be applied although such a margin is below 1.
* The list holds for the whole project, not per component or zone.
* Stiffness targets, frequency limits and manufacturing rules
  have their own inputs and are not affected.

## Algorithm

Every component (wing, horizontal tail, vertical tail, each control
surface, each fuselage segment) is optimized on its own, with the loads of
the initial build. One design evaluation runs the component deck (or the
control-surface section analysis) and its buckling panels, with frequency
limits also the stick model (the other components with their current
design).

1. **Continuous relaxation.** Ply counts are real numbers (a fractional
   count gives the layer thickness; never written to a file; a group below
   0.01 ply is left out). Each iteration computes the sensitivities of
   ln RF of every response constraint and of the mass from one step per
   variable (evaluated in parallel; a perturbed lay-up design is a
   *linearized* evaluation, with `sensitivities: "finite_difference"` a
   full one, see "Sensitivities"); **all stations of a
   taper share one joint step**: the sections of the statically
   determinate beam under given loads are independent, so the change of
   the points of station s is the derivative with respect to n_s; a global
   response (stiffness, frequency) is shared over the stations in
   proportion to their mass. Then one step of the **method of moving
   asymptotes** (MMA, Svanberg 1987; code shared with rust-fea, see below)
   with the linear rows as exact rows. A trust region (move limit 2 steps,
   ×1.5 after an accepted step up to 4, ×0.5 after a rejected one) and a
   merit function (mass + 1000 × heaviest step mass × violation) decide
   acceptance; after a rejected step the design is the same and its
   sensitivities are used again (one evaluation instead of one per
   variable). Stop: steps below 0.02 or move limit below 0.05 steps
   (converged if the constraints hold within 1 %, otherwise *stalled*), or
   a limit, see "Convergence and limits". The subproblem of the step is
   solved as `subproblem` says, see "Subproblem".
2. **Admission of added ply groups.** At the continuous optimum every
   candidate group of a zone with a response constraint below RF
   `SCREENING_ACTIVE_RF` = 1.25 is evaluated with one ply. It is admitted
   when its gain of ln RF per kg for such a constraint exceeds that of the
   best existing variable of the zone by `ADMISSION_MARGIN` = 10 % (best
   first, at most `max_added_groups_per_zone`); then the continuous stage
   runs again with the admitted groups. Groups that are not admitted stay
   at 0.
3. **Discrete stage.** Round up to whole plies / core steps (web
   positions to the nearest step), repair the taper rules by raising
   counts, then a deterministic local search on the grid: all single ±1
   moves (ply groups, cores, core materials, web positions); per taper one
   station-wise move down (the stations whose points all stay at RF ≥ 1 in
   the joint step down; as well its
   outboard and inboard halves and quarters, in case a global constraint
   fails on the full move) and one up where a station is
   violated; all improving single moves together; the best one is taken
   (feasibility, then mass). The single moves are evaluated in the order
   their (violation, mass) is predicted to first order from the last
   sensitivities of the continuous stage (no evaluation), eight at a time
   (`RANK_CHUNK`), until one of a chunk improves; the best of the
   evaluated ones is taken. A local minimum is still confirmed on all
   neighbours. The prediction only sets the order, never a decision. When none improves, swaps of one step of a
   heavy ply/core variable for one step of a lighter one; then *trades*: one
   step less of such a variable together with the next heavier core material
   of a zone or one ply more of a tapered group (all stations or the inboard
   half). Before the swaps the solid laminate is tried ("Solid or sandwich"). A web that buckles as soon as any skin loses a ply holds all skins;
   only both changes together help. At a feasible design heavier neighbours
   and those against a linear row are not evaluated, the others only up to
   the first violated constraint, starting at the station that failed last;
   this changes the run time, not the choice. The search is
   repeated from the initial design if that one is feasible and lighter.
   Evaluations are cached. If the continuous stage had stalled outside the
   constraints (a start that is far too thin), it starts again from the
   feasible design found here with the strongest core material everywhere,
   at most `MAX_RESTARTS` = 2 times.
4. **Governing constraint** per zone (after the load update of step 5,
   under the final loads; first in the environment the search ran in, a
   design that holds there once more in all environments): for
   every variable the design with one step less (web positions: one step
   either way; tapers: one ply less at every station) is evaluated; what it violates (strength,
   buckling, stiffness, frequency, manufacturing rule,
   bounds/construction) is listed, the zone's governing constraint is the
   first of strength > buckling > stiffness > frequency >
   manufacturing > bounds.
5. **Verification and load update.** The optimized project is built and
   run completely (`project run`); the report takes every margin from this
   run. The search holds the loads of the *initial* project, but the mass
   distribution of the fuselage, and with it the inertia loads, follows
   the lay-up: a design on a thin margin can violate a constraint under
   its own loads. Every component that was feasible is therefore evaluated
   once more with the loads of the optimized project; if it violates a
   constraint, the discrete search repairs it from there, one step at a
   time, each the one with the largest decrease of the violation per added
   mass (among the eight predicted best, as in step 3; then the next
   eight), and stops at the first feasible design (at most
   `LOAD_UPDATE_EVALUATIONS` = 600 evaluations beyond `max_evaluations`,
   remark in the report). The earlier repair took every improving step at
   once and left a wing of 32.6 kg where 22.0 kg had been feasible. The
   project is run again (at most `LOAD_UPDATE_PASSES` = 3 times).

### Starting design

`optimizer.start`:

* `"input"` (default): the lay-up of the project. Right for a design that is
  nearly sufficient.
* `"generic"`: independent of the entered ply counts and core thicknesses. From a
  design that is far too thin in one zone the search thickens its neighbours
  instead, and a zone of fixed plies alone cannot become thicker at all.

The generic start:

1. Every face of a zone gets a free ply group of each material and angle that the
   zone has anywhere, also where it has only a fixed ply of it.
2. All zones get the same level: 1 to 20 plies in every free group
   (`GENERIC_PLIES`), cores of 5 mm + 3 mm per ply of the strongest material,
   webs where they are. The lightest level that holds every constraint counts.
3. Every zone goes alone to the lowest level at which the component still holds.
   If the zones do not hold together, all go up again level by level.

Fixed plies, deselected variables and the limits of the settings hold as usual. If
no level holds, the one closest to the constraints is the start. Steps 2 and 3 cost
about ten evaluations plus a few per zone.

Measured 2026-12-20:

| Component, entered lay-up | Start | Result | Evaluations |
|---|---|---|---|
| Starship wing, one zone far too thin (RF 0.154) | input | 253.9 kg per half, not feasible | limit |
| the same | generic | 149.9 kg, RF 1.003 | limit (3000 and the load update) |
| the same | by hand (RF 0.987) | 131.2 kg, RF 1.001 | limit |
| VariEze, sized already (28.10 kg) | input | 28.10 kg | 388 |
| the same | generic | 27.99 kg | 1567 |

A good start by hand is still lighter where the evaluation limit ends the search.

A design with a section that cannot be computed counts as not feasible (before
2026-12-20 a control surface with a core too thick for its contour had no margins
and passed as a design without mass).

### Convergence and limits

A component has **converged** when its design holds every constraint and no
single step, no combination of them and no swap of two steps makes it
lighter. Two limits end the search before that, both per component:
`max_iterations` (25, continuous stage), `max_search_iterations` (100,
discrete search; the Starship canard needs more than 25) and
`max_evaluations` (1500, both together). The examples need at most
15 iterations and 390 evaluations.

At a limit the design reached is reported and checked like any other, and the
report says which component did not converge and at which limit
(`converged`, `notes`):

* GUI: the question "Go on?" with a button. It continues with these components
  only, from the design reached and with the full limits again. Cancelling
  brings the previous result back.
* Command line: a warning (exit code 4 with `--strict`). Raise the limit, or
  apply the design and start again.
* Library: `optimizer::resume`.

"Not converged" does not mean "not allowed": a feasible design can be applied,
it may only be heavier than necessary.

**Converged is a local optimum; the start decides.** From the example
lay-up the Legacy wing ends at 11.5 kg, from a start with one ply everywhere
and 3 mm of core at 18.7 kg with the default solver and at 11.3 kg with
`"subproblem": "interior_point"`. The V-tail wing ends at 22.9 kg from its
example lay-up and at 20.4 kg from the thin start, with either solver
(all before the changes under "Difference step"). Try a second start when a
mass looks high.

**Subproblem** (`optimizer.subproblem`). Each MMA step solves a convex
separable subproblem.

* `"dual"`: the dual Newton method of the copied MMA. With many linear rows
  at their limit (the taper rules of a spar cap) it can give up early and
  return a step that is not allowed even in the linear model; such a step
  is rejected. A rounding error on a row used to cut the whole step down to
  nothing; now the step is moved back onto the rows (`onto_rows`).
* `"interior_point"` (default since 2026-12-19): a primal-dual interior-point method
  (`optimizer/interior.rs`; Wright 1997, Svanberg 2002), the linear rows as
  constraints without curvature, elastic like the responses.

With both a ply group that is not in the design yet stays out of a step when
it would violate a constraint that holds without it (a ply has to hold
however thin it is, so the margin jumps when it appears).

**Difference step.** The sensitivities of plies and cores take a tenth of a
ply or core step (`FINITE_DIFFERENCE_STEPS`), web positions a whole step.
With a whole ply the secant differs so much from the tangent that even the
smallest step violated the constraints and the stage stopped early. Legacy
wing with the flap turned up, from a spar cap that is too thin (RF 0.927),
mass of one half:

| State | Continuous | Result |
|---|---|---|
| before (dual, whole ply) | 15.71 kg | 15.30 kg |
| step moved back onto the rows, failing ply groups out | 11.87 kg | 12.24 kg |
| and a tenth of a ply | 10.63 kg, 5 % violated | 11.09 kg |
| and interior point | 10.70 kg | 11.05 kg |

Comparison before these changes (zone mass of the aircraft; run time):

| Case | dual | interior point |
|---|---|---|
| Legacy, VariEze, V-tail examples | 43.58 / 23.94 / 84.41 kg | the same, 5–15 % longer |
| Legacy, thin start | 58.07 kg, 217 s | 43.81 kg, 140 s |
| V-tail, thin start | 81.15 kg | 81.14 kg |
| Starship model, webs fixed, 3000 evaluations | 481.9 kg feasible, 2138 s | 491.0 kg, canard not feasible at 25 search iterations (before `max_search_iterations`), 1885 s |

Details: `docs/internal/optimizer-mma-subproblem.md`.

**Threads.** Eight designs at a time, the buckling stations of each on all
cores. Measured with the earlier search and four designs at a time: wing of the Legacy on a laptop with 4 cores and 8 threads, before
the shortcuts of the discrete search: 287 s on one thread, 152 s on two,
90 s on four, 70 s on eight (680 % load), 44 s on eight with them.

Deterministic: no random numbers, parallel results in input order, ties
broken by the variable order; two runs give the same document (except
`runtime_s`). The continuous step sits behind the trait
`optimizer::step::ContinuousStep`, so the method can be exchanged.

**MMA code.** `crates/core/src/project/optimizer/mma.rs` is a copy of
rust-fea `crates/fea-opt/src/mma.rs` (MIT OR Apache-2.0) at commit
bf49d5aa98bd001afb49e71531eab4009ae1b53e with its unit tests; the option
`interior_point` solves the subproblem by `interior.rs` instead. A pinned git
dependency was not used because the fea-opt crate depends on fea-core,
fea-bulk, fea-cards, fea-bulk-derive (proc macros), fea-model and
fea-linalg — about 50 000 lines of the Nastran bulk-data stack and the
`inventory` crate — while `mma.rs` needs only serde. Once rust-fea splits
`mma.rs`/`aggregate.rs` into a standalone crate, the copy is replaced by a
dependency; fixes go into rust-fea first. `optimizer/aggregate.rs` (the
p-norm) is copied the same way from rust-fea `crates/fea-opt/src/aggregate.rs`
(MIT OR Apache-2.0) at commit e889a4cbcf2055d9d1749d0bfda4db8f0ab3f014.

## Sensitivities

**Panels that do not change** (2026-12-20). 80 to 95 % of an evaluation are the
Ritz solutions of the panels. A step of one zone changes the lay-up of that zone
only; the panels of all other zones, fixed ones included, only get slightly other
loads. `PanelSolve::Redistributed` therefore solves the panels of the changed zone
and predicts the others from their recorded buckling modes (load term λ qᵀ dG q
below). It is used

* for the steps of `"finite_difference"` and the screening of added ply groups;
* in the discrete search from a feasible design, only to reject: the design is
  evaluated once with its panels recorded, a neighbour whose predicted reserve
  factor falls below 1/1.005 (`REJECTED_PREDICTION`) is out, every other one is
  evaluated completely. A mode kept gives an upper bound of the buckling load, so
  that a prediction rather lets a design pass than rejects it wrongly.

No design is accepted on a prediction. Measured on an idle machine:

| Case | before | after |
|---|---|---|
| Starship wing, three zones free: sensitivities of one iteration | 5.2 s | 0.7 s |
| the same: swaps of one search pass (33 designs) | 11.3 s | 4.9 s |
| the same: complete run | not finished in 100 s | 96 s, 0.3 kg per half lighter |
| Legacy wing from the applied design | 45 s | 32 s, same design |
| whole Starship wing (3000 evaluations, the limit) | about 1100 s | 640 s |

`optimizer.sensitivities`: `"finite_difference"` (default: the panels of the
changed zone solved, the reference) or `"analytic"` (faster, but it may
end at a heavier design, see the comparison below). One evaluation of a design
spends ~95 % of its time in the Ritz buckling solves (Legacy wing:
0.82 s of 0.86 s, the decks and section analysis 0.03 s), so the
analytic mode removes the eigenvalue solves from the perturbed designs:

* **Base.** The current design of the continuous stage is evaluated with
  `PanelSolve::Record`: per panel with a plate factor the mode(s) of the
  governing load case are kept as a `ritz::ModeSensitivity` (of the
  curved panel and, with the SP-8007 knock-down, of its flat twin).
* **Eigenvalue sensitivity** (Haftka and Gürdal, *Elements of Structural
  Optimization*, eigenvalue sensitivity): (K* + λG) q = 0 with the mode
  normalized to qᵀK*q = 1 (q = L⁻ᵀy, y the unit eigenvector of the
  reduced problem L⁻¹GL⁻ᵀ, K* = LLᵀ) gives qᵀGq = −1/λ and
  d ln λ = Qᵀ dK Q + λ qᵀ dG q, Q = (q, −K_rr⁻¹K_rw q) the full mode with
  the condensed u, v, ψ (the derivative of the condensation drops out).
  K is linear in the 8 × 8 constitutive matrix C (A, B, D, transverse
  shear), so Qᵀ dK Q = Σ dC_rs W_rs with the mode energies W_rs; G is
  linear in the membrane loads, a density per quadrature point. For a
  long panel the half-wavelength of the minimum is held (its derivative
  vanishes at the minimum). **Nearly repeated eigenvalues**: the modes
  within `NEAR_MODE_RATIO` = 1.25 λ₁ (at most 4) are aggregated as the
  p-norm of 1/λᵢ (p = `MODE_AGGREGATION_EXPONENT` = 32): the gradient is
  Σ wᵢ d ln λᵢ, wᵢ = λᵢ⁻ᵖ/Σλⱼ⁻ᵖ — the mean over the eigenspace for an
  exact multiple root, independent of the arbitrary eigenvector basis;
  the value stays the true λ₁. A mode 10 % above the first weighs 0.05,
  so the gradient is the one of λ₁ unless a switch is imminent (with
  p = 8, as the constraint aggregate, the clustered modes of the curved
  Legacy skins moved the gradient by up to 40 % away from λ₁'s).
* **Geometry**: the section contour follows the wall thickness, so the
  curvature 1/R of a panel changes with the lay-up (Legacy wing skin:
  −0.2 % of R per 0.1 ply). ε_y = v,y + w/R gives
  d ln λ/d(1/R) = 2 Σ_s C_ys ∫ w ε_s dA, part of the prediction; the
  knock-down γ uses the new radius. The width change (~1e-5) is not
  predicted.
* **Stiffness derivative**: dA, dB, dD from `laminate::abd_derivative`
  (A linear, B quadratic, D cubic in the ply z-coordinates; a thicker
  ply moves every interface, the stack stays centred) times the layer
  thickness changes of the perturbed design; the sandwich shear stiffness
  G d²/c by its derivative in d and c. (A perturbed stack whose layers no
  longer correspond one to one — a group appearing — uses the difference
  of the stiffnesses.)
* **Perturbed design** of a ply count, core thickness or taper:
  `PanelSolve::Linearized` re-runs the decks and the section analysis
  (strength, per-ply strength, stiffness targets exactly, and the
  membrane loads of the panels: **dN/dp is included**, the load term
  λ qᵀ dG q from the change of the governing case's load), predicts every
  plate factor as λ · exp(d ln λ) at the base's governing load case and
  shear direction (knock-down γ from the new A, D) and evaluates the
  closed-form modes (wrinkling, dimpling, cap crippling, column buckling
  of the caps) exactly at that case. A panel without a record is solved.
  The difference quotient over the one-ply step is then the analytic
  derivative of the plate factors and the secant of the closed-form
  responses (no hand-coded derivatives of wrinkling, crippling or
  Tsai-Hill: their exact re-evaluation is cheap and carries the load
  redistribution with it).
* **Web positions** move the section geometry and the panel widths:
  they keep a full evaluation per step.
* The candidate designs of the continuous stage are recorded (the next
  base); in the discrete stage see above. Linearized
  evaluations count as evaluations (`max_evaluations`).
* When `max_evaluations` leaves no room for the discrete stage, the
  reported design (the rounded continuous optimum) is still evaluated,
  once beyond the limit (before: optimized mass 0.000 kg).

Complete optimization (2026-12-15, 8 threads, idle machine: load average
below 1.5 before each run, one run after the other; both projects with the
default settings; every result feasible):

| project, sensitivities | zone mass | min RF | evaluations | runtime | continuous | discrete |
|---|---|---|---|---|---|---|
| Legacy, `analytic` | 58.402 → 57.981 kg | 1.0002 | 4790 | 350 s | 45 s (1780) | 300 s (2989) |
| Legacy, `finite_difference` | 58.402 → 58.432 kg | 1.0002 | 4895 | 471 s | 120 s (1684) | 346 s (3190) |
| VariEze, `analytic` | 41.600 → 37.550 kg | 1.0011 | 3300 | 313 s | 39 s (1138) | 271 s (2148) |
| VariEze, `finite_difference` | 41.600 → 37.550 kg | 1.0011 | 3092 | 370 s | 114 s (1031) | 253 s (2047) |

(Continuous and discrete stage summed over the components, in brackets
their evaluations; the rest is the initial and the verification run.) The
continuous stage is 2.7 … 2.9 times faster; the discrete stage keeps full
evaluations and takes about 86 % of the runtime. The mass difference of the Legacy
example is the wing (22.758 against 23.259 kg): the two continuous stages
end at different designs, and the local search at different local minima.

The same comparison with the sill profile in the sections and the computed
bay torque split (2026-12-15, one run after the other; both feasible):

| project, sensitivities | zone mass | wing: continuous → final | evaluations | runtime |
|---|---|---|---|---|
| Legacy, `analytic` | 58.402 → 57.588 kg | 27.19 → 23.82 kg | 4064 | 356 s |
| Legacy, `finite_difference` | 58.402 → **55.779 kg** | 23.17 → 22.03 kg | 4167 | 460 s |
| VariEze, `analytic` | 24.745 → 24.347 kg | 10.19 → 10.16 kg | 1402 | 152 s |

Here the continuous stage of the wing stops much earlier with `analytic`
(main web at 30.5 % instead of 35 % chord), and the local search does not
recover it: 1.8 kg heavier. The cause is not investigated. Both modes stay
below 10 minutes, so the lighter and more reliable one,
`finite_difference`, is the default.

**Time per component** (2026-12-16, 8 threads, default settings, after the
buckling solver was made faster; limit: 5 minutes per component, the total
grows with the number of components). Field `runtime_s` of every component
in the report:

| project | before | after | longest components after |
|---|---|---|---|
| Legacy | 630 s | 308 s | wing 187 s, horizontal tail 62 s |
| VariEze | 254 s | 111 s | wing 52 s, canard 42 s |
| V-tail four-seater | 918 s | 521 s | wing 281 s, V-tail 118 s |
| Starship | not finished in 40 min | 2150 s | **wing 1455 s, canard 409 s**, fins 161 s |

Open: the Starship wing (695 variables) and canard are above the limit and
stop at the evaluation limit; the wing proposal is heavier than the input
and not feasible.

**Faster search** (2026-12-23, 8 threads, default settings). Three
changes: the continuous stage reuses the sensitivities after a rejected
step; the discrete stage and the repair of the load update evaluate the
single moves in predicted order, eight at a time (see "Algorithm",
step 3); the governing constraints are evaluated once after the load
update; 8 designs in parallel instead of 4.

| project | before | after | longest component after |
|---|---|---|---|
| Starship (input lay-up) | 2150 s, wing 640 s | **645 s**, 421.2 → 430.1 kg, feasible | wing 327 s, canard 152 s |
| Starship wing alone (other components fixed) | 200 s, 139.4 kg per half, not converged | 392 s, 123.6 kg per half | — |
| Legacy (already optimized) | 52 s, 51.57 kg | 44 s, 51.57 kg | wing 19 s |
| VariEze (already optimized) | 32 s, 28.10 kg | 29 s, 28.10 kg | wing 12 s |
| V-tail four-seater (already optimized) | 104 s, 94.01 kg | 89 s, 94.01 kg | wing 39 s |

The Starship wing alone shows what changed: before, the evaluation limit
stopped the discrete stage after one iteration (about 120 evaluations per
iteration); now an iteration costs about 18, and the search goes on for
over twenty iterations, down to 117.4 kg before the load update (the
lighter wing changes the loads; the repair adds 6 kg). The masses of the
three already optimized examples are the same to the gram. Measured before
the shear-centre line took its knots from the geometry (2026-12-26); that
changes the loads of the Starship only. With knots that depended on the
lay-up, one ply could move them from section to section: the load update of
the Legacy test project added and removed the same ply in every pass and
ended infeasible.

**What made the analytic mode fail at first.** The reduced test
`legacy_forward_fuselage_optimization_meets_every_constraint` ended
infeasible with `analytic` (buckling RF 0.999994). The gradients were not
the cause: both modes stop their continuous stage at the same jump
(see "Open points", appearing panels) and admit the same groups, and the
analytic mode found the lighter design (32.60 against 32.72 kg). That design had RF
1.000108 under the loads of the initial project, which the search holds,
and 0.999994 under its own loads. The load update (step 5) removes this
for both modes; the finite-difference result had passed with a margin of
2e-4 by chance.

Tests: `buckling::ritz` (gradient against central differences of the
full solve, 1e-4, flat/curved/sandwich/long; scaling identities; the
aggregate at a double root), `laminate` (ABD derivative), `sandwich`,
`core/tests/buckling_sensitivity.rs` (Legacy wing box skin, ply count
and core thickness: predicted against solved central differences through
the whole project pipeline, median 1.3 % / 0.4 %, test bound 3 %; single
panels next to a mode switch up to 18 %) and `core/tests/optimizer.rs` (both modes reach the same ply count
on the hand-checked case).

## Settings (`optimizer` in the project)

```json
"optimizer": {
  "rules": { "symmetric": false, "balanced": false,
             "max_consecutive_plies": 4, "max_ply_drop": 3,
             "min_thickness_mm": 1.0 },
  "core_thickness_step_mm": 1.0, "core_thickness_min_mm": 2.0,
  "core_thickness_max_mm": 30.0, "max_plies_per_group": 20,
  "max_iterations": 25, "max_search_iterations": 100, "max_evaluations": 1500,
  "fixed_zones": ["wing/spar_web"],
  "inactive_variables": ["wing/spar_cap/plies/1", "wing/web/2"],
  "excluded_checks": ["crippling"],
  "move_webs": true, "spar_position_range_pct": 5.0,
  "web_position_step_pct": 0.5, "web_control_surface_clearance_pct": 3.0,
  "min_web_spacing_pct": 10.0,
  "change_topology": true, "max_added_groups_per_zone": 2,
  "taper": true, "ply_drop_spacing_plies": 20.0,
  "max_plies_dropped_per_station": 4,
  "frequency_limits": { "min_wing_torsion_bending_ratio": 2.0,
                        "min_wing_torsion_frequency_hz": 25.0,
                        "mass_case": "A" },
  "start": "generic",
  "sensitivities": "analytic", "subproblem": "interior_point"
}
```

Every field is optional (defaults above; the rules and the frequency
limits are off unless given). Defaults of the new geometry/taper
settings: 20 ply thicknesses per dropped ply is the usual stagger of ply
drops in composite design guides (MIL-HDBK-17-3F, 10–20 t per ply; the
upper end, as the drops of a spar cap carry the full bending load);
4 plies per station keeps a drop within one station interval of the
Legacy wing (4 × 20 × 0.25 mm = 20 mm « 200 mm) and at the drop rate of the
input cap distributions (up to 3.5 plies per 0.2 m inboard).

## Report

Listing (default) or JSON (`--json`, schema
`docs/schema/mulabit-project-optimization.schema.json`):

* total zone mass before/after, feasible (initial: strength, buckling,
  stiffness; optimized: also the rules), evaluations,
  runtime;
* per component: active/total selectable variables, variables, iterations
  (continuous + discrete), evaluations, stop reasons of both stages, converged, mass before / continuous optimum / after, the smallest strength
  margin of the whole component (also shells without zone);
* per zone: lay-up before → after (text and ply tables), thickness, area,
  mass, strength and buckling margin (RF or MoS as `strength.margin`)
  before → after with the load case and station, **governing** constraint
  and per variable what stops one step less, feasible, remarks;
* the stiffness targets and frequency limits before → after;
* `webs`: per web position before → after, range, what stops a step
  either way; `tapers`: per tapered group the plies per station before →
  after and the proposed LIVT distribution; per component the added ply
  groups;
* `stacks`: the changed or added stacks of the proposal.

**Apply.** A zone whose stack is used only by itself gets the new stack in place; otherwise a new stack
`<component>_<zone>` (label "… (optimiert)") is added and the zone points
to it. Web positions go into the component's spar lines
(`box_layout`) or its `webs` and `partition` steps, the tapers into its `linear_distributions` (the deck geometry
changes accordingly). `--apply` writes only a feasible proposal; otherwise the project
stays unchanged and the exit code is 3.

**Exit codes** (docs/USAGE.md): 0 also when a margin is below 1 (a
result); 1 unreadable/invalid project; 2 wrong command line; 3 `--apply`
of an infeasible proposal.

## The examples with tested materials (2026-12-16)

Two environments (room temperature dry, 80 °C wet), default settings, all
results feasible. Lay-ups and margins: SOURCES.md of the examples.

| Example | Zone mass, glass → carbon | Evaluations | Run time |
|---|---|---|---|
| Legacy | 67.86 → 43.71 kg (43.89 kg) | 4051 | 289 s |
| VariEze | 39.92 → 23.95 kg (24.24 kg) | 3722 | 248 s |
| V-tail four-seater | 141.04 → 84.44 kg (78.90 kg) | 6089 | 865 s |

In brackets: after the sizing for the loads of the vortex lattice with the fuselage
and with the check against shear crimping (2026-12-20). With the adhesive
(150 g/m² on each side of every core, assumption), fixed plies and the choice
between sandwich and solid laminate (2026-12-20): Legacy 51.58 kg, VariEze 28.09 kg,
V-tail four-seater 94.05 kg, in 85, 52 and 120 s; the former lay-ups weigh 52.71,
29.38 and 95.52 kg with the adhesive. Rear webs, hinge spars and other lightly
loaded zones became solid, the large skins stayed sandwich with cores of 3 to 8 mm.

Carbon fabric, carbon UD and two honeycombs (48 and 32 kg/m³) with minimum
face thicknesses of 0.4 mm outside and 0.2 mm inside (decision of the user).
"Glass" is the earlier sizing with glass fabric, the Legacy with the same
honeycombs, the other two with PVC foam. The runs started from designs that
met every constraint; evaluations and times are the sums of the runs.

The Starship has a variant in the same materials
(`examples/starship/STARSHIP_OPTIMIZED_PROJECT.json`, 422 kg with both halves and adhesive, feasible; its
wing stopped at the evaluation limit). With 18 wing zones the start decides:
from a heavy feasible start the wing ended at 168.5 kg, from a start trimmed
to the zone margins at 130.8 kg.

**One lay-up, one range.** A lay-up zone has the same plies over its whole
structure range, so its worst station sizes all of it. In the Legacy the
carry-through beside the cockpit cutout needs 17 plies of skin, the fuselage
ahead of it three. A range of its own between the spar frames
(`fuselage.structure.ranges[]`, docs/PROJECT.md) removed most of the forward
fuselage: Legacy 37.53 → 28.87 kg, four-seater 56.43 → 52.65 kg, VariEze
15.43 → 15.41 kg (minimum lay-ups govern there).

## The Legacy example

Earlier run with one environment, generic materials and PVC foam; it explains
how the search proceeds. The present result is in the section above.

`examples/legacy/LEGACY_PROJECT.json`, default settings, no rules, no
frequency limits: zone mass **51.490 → 35.824 kg (−30.4 %)**, initial and
optimized design feasible, 3411 evaluations, **573 s** (release build,
WSL; run 2026-12-13 with the flap zones `wing/flap/skin`,
`wing/flap/hinge_spar` and the fin-deck centre of pressure in the rear
fuselage torsion; before the flap structure: 49.729 → 34.464 kg, 2795
evaluations, 354 s; the version without webs, tapers and topology:
49.73 → 43.65 kg, 735 evaluations, 107 s). The hinge spars
of aileron, elevator and rudder have a minimum lay-up (assumption of the
example: 2 plies glass_fabric ±45°, core 4 mm), otherwise their cores
went to 2 mm.

| component | mass before → after [kg] | changes (governing) |
|---|---|---|
| wing | 20.784 → 16.259 | main spar 30 → 29 %, rear web stays at 72 %; spar cap: the glass plies over the UD removed, UD taper 30/26/22/18/15/12/10/10/9 … 2 plies (root … tip, every 0.2 m; root 36 before; strength, buckling, tip deflection ratio 1.719 → 1.039, torsion 1.329 → 1.223); spar-web ±45 faces 6 → 2 plies at the root, 1 from 0.6 m, core 10 → 9 mm (buckling); box skin ±45 2/2 → 1/3 (buckling); nose skin ±45 2/2 → 1/3, core 6 → 5 mm; rear web core 6 → 5 mm (minimum lay-up) |
| horizontal tail | 2.000 → 1.573 | main spar 30 → 25 % (range bound; the light box skin grows, the heavier nose skin shrinks); cap 0° glass and one 45° glass ply removed, UD 5 … 1 ply; skins 0°×1/45°×1/45°×1 → 0°×1/core/45°×2 (buckling); spar web 8 → 2 mm (bounds), rear web 5 → 2 mm |
| vertical tail | 2.045 → 1.704 | main spar 25 → 22.5 %; cap 0° glass removed, UD 2/1 plies; skins as the stabilizer; spar web 8 → 6 mm (minimum lay-up) |
| flap (`wing/flap`) | 1.761 → 1.355 | skin 0°×1/45°×1/3 mm/45°×1 → 45°×1/4 mm/45°×1 (buckling RF 1.079 → 1.209, strength 1.709 → 1.229, B 23.345(d)(1) gust + slipstream); hinge spar core 5 → 4 mm (minimum lay-up) |
| aileron / elevator / rudder | 2.684 → 1.949 | skins 0° glass ply removed (buckling), hinge spars core 5 → 4 mm (minimum lay-up of the example) |
| fuselage/rear | 12.364 → 9.204 | outer 0° ply removed, core 6 → 5 mm (strength); longeron UD 4 plies removed (minimum lay-up) |
| fuselage/forward | 9.852 → 3.781 | skin 0°×2/45°×2/10 mm/45°×2/0°×2 → 45°×1/5 mm/45°×1/0°×1 (buckling); longeron UD removed (minimum lay-up) |

Added groups: the screening admitted carbon_ud 0° in the horizontal-tail
box and nose skins and the rear fuselage skin, the discrete stage removed
them again (no zone keeps an added group).
No core material change (the example has one core). Empty mass fixed:
the wing's entered mass is 9.05 kg (both halves) above the optimized zone
mass, the tailplane's 0.87 kg; with a fixed empty mass that difference
belongs to the derived fuselage structure; the loads stay (listed as a
remark).

## Open points

* Ply-drop adjacency across components (wing skin ↔ control surface):
  the components are optimized one after the other and share no section;
  a common row would need a joint design vector.
* Ribs as drop stations: drops are only at computed section stations.
* A load iteration with the lay-up mass (decision: empty mass fixed, not
  iterated; the load update only repairs what the loads of the result
  violate).
* **Appearing panels.** A wall run counts as a plate from a width of 10
  stack thicknesses (`MIN_PANEL_WIDTH_PER_THICKNESS`, docs/BUCKLING.md).
  When a skin gets thinner, a run crosses this limit and its buckling
  constraint appears at once, possibly violated: in the Legacy forward
  fuselage two carry-through skin runs (station 2.447 m, 156.5 mm) at
  15.65 mm thickness with RF 0.97. No sensitivity can foresee the jump;
  the trust region shrinks until the continuous stage stops there
  (44.2 kg analytic, 44.3 kg finite differences), and the discrete stage
  has to walk the rest (to 32.6 kg, up to the evaluation limit). A
  continuous transition of the plate criterion would shorten the search
  in both modes.
* The continuous stage stops early on the wing (19.30 kg; the discrete
  local search with pattern moves goes on to 16.26 kg): the finite
  differences of a whole web move and of the joint taper step are coarse;
  analytic section sensitivities would help.
* The discrete stage evaluates the single moves in predicted order, a
  chunk of eight at a time (see "Algorithm", step 3); the rest of a
  lifting surface's runtime is the continuous stage (every second step
  rejected on the Starship wing) and the load update, whose evaluations
  check every environment.
