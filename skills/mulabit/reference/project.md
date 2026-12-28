# Aircraft project

One JSON file describes the whole aircraft; all decks, loads and checks are
derived from it. Prose: `docs/PROJECT.md`; schema: `mulabit schema --project`
(every field has a description with unit). Unknown fields are errors.

Axes: x aft from the datum, y right, z up, in m. Everything is entered once:
`reference_points`, `speeds_kmh` (EAS), `load_factors`, `cg_limits`,
`mass_cases`, `mass_breakdown`, `aerodynamics`, `laminates`, `environments`,
`stiffness_targets`, `strength` (j, RF or MoS), `optimizer`, `components`,
`load_cases`.

Never enter MAC, tail arm, deck masses, fuel distribution cards or the
shear-centre line (computed from the sections): they are derived.

## Examples to copy from

| file | shows |
|---|---|
| `examples/legacy/LEGACY_PROJECT.json` | conventional tail, canopy cutout, carry-through, flaps |
| `examples/legacy/LEGACY_PROJECT_EXPLICIT.json` | explicit instead of generated load cases |
| `examples/varieze/VARIEZE_PROJECT.json` | canard, fins on the wing tips, pusher engine |
| `examples/vtail4/VTAIL4_PROJECT.json` | V-tail, side openings with a carrying roof |
| `examples/starship/STARSHIP_PROJECT.json` | swept cranked wing, canard, two environments, PSE zones, surfaces on three hinges and on tracks |
| `examples/starship/STARSHIP_OPTIMIZED_PROJECT.json` | the same aircraft with lay-ups of the optimizer, fixed plies, tapered UD in a box skin |

Every example has a `SOURCES.md` next to it: what is sourced and what is an
assumption. Do the same for a new aircraft; do not invent values silently.

## Components

| key | notes |
|---|---|
| `wing` | planform, `sweep_deg`, twist/flap/aileron distributions, `fuel_tanks` (in filling order, walls = `box_layout` lines, `volume_use` or `capacity_kg` per side), `fuel_density_kg_per_m3`, `structure`, `layup_zones`, `ribs`, `carry_through` |
| `horizontal_tail` | `role`: `tail` (default), `canard` or `v_tail`. Canard: needs `aerodynamics.canard_upwash_factor` (>= 1, with source). V-tail: planform in the panel's own plane, `placement.dihedral_deg`, one control surface with a `ruddervator` block; no vertical tail |
| `vertical_tail` | on the fuselage with `placement`, or `attachment.wing_tips` (pair of fins: `cant_deg`, `toe_in_deg`, `rudder_motion`; data of ONE fin). Gets its own strength deck only with `deck_name`, `title`, `lift_slope_fraction_of_2pi`, `output_station_step_m` and `structure` together |
| `fuselage` | one outline and one `structure` over the whole length; the segments forward / carry-through / rear are derived. `frames` (optional `profile_name`: a profile of `laminates.profiles` with `width_m` and `stack` gives the ring a mass and a stiffness hint; take such a frame out of the mass items), `cutouts` (canopy: `z_above_m`, optional `sill_longeron`; window or door: also `z_below_m` and `side`), `window_posts`, `pressurization` (cabin pressure between two bulkheads: `max_differential_kpa`, `forward_bulkhead`, `aft_bulkhead`; superposed on every fuselage case and 1.33 times alone) |

**Control surfaces** sit in `control_surfaces` of their parent (wing: flap and
aileron by `motion`; horizontal tail: elevator; vertical tail: rudder):

- `chord_pct`, or `chord_m` {inner, outer} for a surface that does not taper
  with the wing; `nested: true` for a flap that retracts under the wing.
- `hinges`: two or more supports at different stations, all of one kind.
  `support`: `hinge` (default) or `track`. Two hinges are statically
  determinate; with more, or on tracks, the reactions depend on the
  stiffnesses: give `stiffness_n_per_m` (tracks also
  `rotation_stiffness_n_m_per_rad`). Absent = rigid, which overrates the
  reactions forced by the bending of the wing.
- An inboard and an outboard flap are two surfaces, each with its supports.
- `actuator` (default: at the inner support), `deflection_limits_deg`,
  `mass`, `mass_balance`, `pilot_control`, and `structure` for margins.

## Load cases

Prefer `load_cases.source: "regulation"` (CS/FAR 23): wing envelope with
gusts, landing and ground cases, tail, fin, engine and gear cases are
generated; the explicit lists stay empty. Case titles start with the
paragraph; inspect them in `generated_load_cases` of the run document.
Explicit cases refer to names (`"speed": "VD"`).

## Masses

`mass_breakdown`: empty mass once, items with position, inertia and carrying
component, `loading_kg` per mass case. Empty + payload + fuel must equal the
mass case (else an error); the CG follows from the items.

## Cross sections

- Airfoils once in `airfoils`; surfaces name them in `airfoil_stations`, spar
  lines in `box_layout`. Control surfaces: `section` (airfoil, thickness, hinge
  spar; shell 1 skin, 2 spar). Fuselage ranges: `longerons` (two widths; shell 1
  skin, 2 longerons). Steps in `structure` only for other arrangements.

## Lay-up and materials

- `laminates`: `ply_materials`, `core_materials`, `stacks` (layers from the
  outside to the inside). `layup_zones[]` of a component give a shell its
  stack and an optional `pse`. Plies with `fixed: true` are left alone by the
  optimizer (the minimum lay-up).
- A stack can serve several zones and also window posts, bulkheads, sill
  flanges or the carry-through floor: before changing its layers read
  `used_by` of the MCP tool `definitions` (`kind: "stack"`). For one zone only,
  copy the stack, assign the copy to the zone, change the copy. Rename
  anything others refer to by name (stacks, materials, airfoils, cross
  sections, profiles, mass cases and items, points, speeds) only with that
  tool; without it change every reference as well.
- Before typing material data look in the library: `mulabit library list`,
  `library show <name>` (values, source, data sets), `library import p.json
  <name>...`. Strengths are design values without j; the basis (tested
  B-basis or estimate) is in the entry's source.
- **Environment = data set, not a factor.** The base values are `rt_dry`;
  `conditions[]` adds complete sets such as `hot_wet` and `hot_dry`.
  Top-level `environments[]` says which set is checked, optionally per zone
  and for selected load cases. A missing set is an input error; without
  `environments` only `rt_dry` is checked. Never multiply strengths by a
  knock-down on top of a `hot_wet` set.

## Damage tolerance

Separate from strength, only for principal structural elements: zones with
`"pse": true`, whose ply material has `no_growth_strain` (tension and
compression, microstrain). The strain at LIMIT load must stay below it, j is
not applied. Which zones are PSE is the engineer's decision: ask, do not
guess. Report it separately from the strength and stability margins.

## Reading a run (`project run --format json`)

| path | content |
|---|---|
| `critical_margins[]` | **start here**: per component `strength`, `stability`, `damage_tolerance` and `critical` (smaller of the first two), each with `check`, `margin`, `sufficient`, `zone`, `station_m`, `load_case_title`, `environment` |
| `environments[]` | margins per environment; all other tables and the modes belong to the FIRST environment |
| `components[]` | governing station, `root_loads` |
| `control_surfaces[]` | cases, support reactions, hinge moment, control-system load, `stations`, point loads on the parent |
| `buckling`, `ply_strength`, `damage_tolerance`, `stiffness_targets[]` | per zone or target; `null` = not evaluated |
| `modes` | stick model of the first mass case: frequencies, classification, torsion/bending ratio (near 1: check flutter) |
| `mass_breakdown`, `derived` | masses, CG, geometry the decks used |
| `diagnostics[]` | German messages with severity, component and check |

Names of `check`: `section_strength`, `ply_strength`, `panel_buckling`,
`wrinkling`, `dimpling`, `column_buckling`, `crippling`,
`damage_tolerance`. Buckling of sandwich panels and wrinkling are judged at
ultimate load, thin solid skins at limit load.

When you report margins, give per component the smallest over strength AND
stability first, and name the check, the load case and the environment.

## Optimizer

`project optimize --json p.json` proposes ply counts and core thicknesses for
minimum mass; `--apply` writes a feasible proposal and keeps `p.json.bak`.
Each component is optimized on its own and can take some minutes.

- `converged: false`: a limit (`optimizer.max_iterations`,
  `max_evaluations`) ended the search, or no feasible design was found; the
  `notes` say which. Tell the user and ask whether to go on (raise the limit,
  or apply and start again).

- `optimizer.start`: "input" (default) or "generic": a uniform lay-up instead of
  the entered one, for a design that is far from holding its constraints.
- Scope: `optimizer.fixed_zones` (a component such as "wing/aileron" or one zone
  "wing/rear_web"), `optimizer.inactive_variables` (ids from `--list-variables`;
  "<zone>/construction" keeps a sandwich a sandwich). Fix what need not change:
  it shortens the run.
- `optimizer.excluded_checks`: checks that are no constraints of the
  optimization (names above; default none). The result lists each of them
  with its margin in `excluded_checks`; `feasible` then means "except the
  checks left out", and a proposal can be applied although such a margin is
  insufficient. Say so when you report it. `project run` always evaluates
  every check.
- Cap height and flange width are fixed inputs, not design variables.
- Details: `docs/OPTIMIZER.md`.
