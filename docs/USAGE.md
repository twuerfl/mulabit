# Usage: command line, JSON, exit codes

Overview and quick start: [README](../README.md).

## Build & use

    cargo build --release
    ./target/release/mulabit examples/legacy/LEGACY.DAT
    ./target/release/mulabit --config my.toml x.dat
    ./target/release/mulabit run --format json --output x.json x.dat
    ./target/release/mulabit convert x.dat x.json && ./target/release/mulabit run x.json
    ./target/release/mulabit-gui

Windows (cross build): `cargo zigbuild --release --target x86_64-pc-windows-gnu -p mulabit-cli -p mulabit-gui`.

## JSON output

    mulabit [run] [--config <file.toml>] [--format listing|json] [--output <file>] [--strict] <deck.dat>
    mulabit schema [--output <file>]

`--format json` writes the complete result of a deck as one JSON document
(load cases with Q/MB/MD per station, V-n envelope, LSTB, section loads,
cross sections with stresses, stiffnesses and utilization, strength margins
RF **or** MoS, deflections, summaries, fuselage) -- a stable interface for
other programs, scripts and AI agents. The default stays the listing; the
old invocation `mulabit [--config f.toml] deck.dat` is unchanged. All loads
in the document are LIMIT loads (`load_basis: "limit"`); field names carry
their units (`_m`, `_n`, `_n_m`, `_n_per_cm2`, `_deg`, ...); non-finite
numbers (e.g. an infinite RF) are `null`. JSON Schema (draft 2020-12):
`docs/schema/mulabit-output.schema.json` (= `mulabit schema`), field
overview and example: [JSON_OUTPUT.md](JSON_OUTPUT.md). Library:
`mulabit_core::output::json`.

## JSON input

    mulabit run deck.json
    mulabit convert [--to dat|json] [--no-dat-lines] <input> [<output>]
    mulabit schema --input

A deck can also be a JSON input document: an ordered list of typed steps
(`planform`, `alpha_distribution`, `mass_case`, `load_case`, `profile`,
`material`, `shell`, ...) with units in the field names and optional
comments -- a domain model, not a copy of the card columns. It runs through
the `.dat` deck written from it (identical computation); `convert` converts
in both directions, byte-identical for every test deck. Unknown fields are
errors; messages name the field path and its unit. Schema:
`docs/schema/mulabit-input.schema.json` (= `mulabit schema --input`),
overview and example: [JSON_INPUT.md](JSON_INPUT.md), examples
`examples/legacy/*.json`. Library: `mulabit_core::input::json`.

## Aircraft project

    mulabit project new --template legacy|vtail4|varieze --name <airplane> --span <m> --mass <kg> [options] new.json   # scaled example (PROJECT.md, "New project")
    mulabit project build p.json --out dir/
    mulabit project run [--format listing|json] [--strict] p.json
    mulabit project check [--strict] p.json
    mulabit project optimize [--apply] [--json] [--allow-core <zone>] [--list-variables] [--output f] p.json
    mulabit project modes [--json] [--count N] [--mass-case A] [--half symmetric|antisymmetric] [--lumped] [--bdf m.bdf] p.json
    mulabit project sections [--apply [--keep value]] [--output f] p.json   # lift slope and moments from the contours
    mulabit project stall [--output f] p.json                # maximum lift and first stall
    mulabit project drag-fit [--apply] p.json               # drag penalty from measured points
    mulabit project stability [--mass-case A] p.json         # derivatives, drag polar and flight modes of the rigid airplane
    mulabit project performance [--mass-case A] p.json       # speeds, climb, ceiling, range and endurance
    mulabit schema --project | --project-run | --project-optimization

One JSON file describes the whole aircraft: shared data (speeds, load
factors, mass cases, CG limits, material library, strength settings) is
entered once, and the components (wing, horizontal tail, vertical tail,
fuselage with segments) carry their placement in global axes (x aft from
the datum, y right, z up). Derived quantities such as the MAC, CG in % MAC,
the tail arm, z_L, LADA masses, the fuel BALL distribution and the
alpha distributions of flaps and ailerons are computed, not entered.
`build` writes the component decks (marked "generated, do not edit"), and
`run` computes them and prints one aircraft summary: min RF, governing load
case and root loads per component. It also runs consistency checks: CG
within limits, tails on the fuselage, wing root inside the fuselage
height, flaps outside the fuselage, fuel vs BALL. The GUI shows a project
as a three-view ("Flugzeug") and edits it: geometry, lay-up, named
definitions, masses, speeds and load cases (PROJECT.md, "Named definitions",
"Input tables"). `modes` builds a stick model (beams along
the elastic axes with the computed section stiffnesses, masses of a mass
case) and prints the normal modes: frequencies, generalized masses,
classification (e.g. 1st wing bending symmetric), wing torsion/bending
ratio; `--bdf` also writes a NASTRAN SOL 103 deck of the model. Details:
[PROJECT.md](PROJECT.md), [MODES.md](MODES.md).

    mulabit library list [--library f.json]...
    mulabit library show [--format text|json] <name>
    mulabit library import [--on-clash rename|skip] p.json <name>...
    mulabit schema --library

The material and lay-up library: ply materials, cores and standard stacks
from public data sheets (`library/composites.json`, sources and
knock-downs in `library/README.md`), aircraft woods and plywood after
H. Winter (`library/wood.json`; `library show` prints species, reference
moisture, value basis, page reference and the transcribed values), plus
user libraries (`--library`).
`import` copies the entries and their dependencies into the project
(`source = library:<file>#<name>`) and keeps the previous file as
`p.json.bak`. `project check|run --library f.json` reports copies whose
library entry changed. See PROJECT.md, "Material library".
The load cases can be generated from CS/FAR 23 (`"source": "regulation"`:
wing envelope, tail balancing/manoeuvre/gust, fin, fuselage RULA; two
stages, the computed wing first). Example:
`examples/legacy/LEGACY_PROJECT.json` (generated loads);
`LEGACY_PROJECT_EXPLICIT.json` (explicit loads, regenerates the four Legacy
decks).

### Lay-up optimizer

`project optimize` sizes the ply groups and cores of the lay-up zones for
minimum mass under strength, buckling, stiffness and
optional manufacturing constraints (docs/OPTIMIZER.md). It prints a
proposal (listing, or `--json`); `--apply` writes it into the project
(`p.json.bak` kept) and only if every constraint is met (otherwise exit
code 3, the file stays unchanged). A component that reaches its iteration or
evaluation limit before it converges gives a warning. `optimizer.inactive_variables` switches
single design variables off (ids such as `wing/spar_cap/plies/1`,
`wing/web/2`); `--allow-core wing/rear_web` (repeatable) lets a solid zone
get a core, as `optimizer.core_allowed_zones` does; `--list-variables` prints all ids with their state and
does not optimize.

## Exit codes

One scheme for every subcommand (`run`, `convert`, `schema`, `project
new|build|run|check`); scripts and agents can rely on it:

| code | meaning |
|------|---------|
| 0 | success: no error diagnostics (warnings and infos allowed) |
| 1 | input could not be read or is invalid: file missing, invalid JSON/TOML, schema violation of a JSON input or project (also: output file not writable; `project new`: the file exists). Nothing or only the error line is written. |
| 2 | wrong command line (unknown option, missing argument, option not valid for the subcommand) |
| 3 | the computation ran but produced ERROR diagnostics (rejected cards/sets; project: a consistency check or a component run reports an error). The output is written completely. |
| 4 | only with `--strict`: warnings present (no errors) |

If several apply, the smallest code wins (1 before 3 before 4).
An insufficient strength (RF < 1, MoS < 0) is a computed result, not a
program failure: it is shown in the output and the exit code stays 0.
For codes 3 and 4 the offending diagnostics (at most 10, with line
numbers) and one summary line go to stderr, e.g.
` mulabit: Exit-Code 3: 2 Fehler, 1 Warnungen, 0 Hinweise`; stdout (listing
or JSON) is the same for every exit code and option. `--strict` is accepted
by `run` and `project`.
Exception: `mulabit` without arguments
prints the short usage and exits with 0. The details are always in the
output: `diagnostics[]` in JSON (`severity` `error`/`warning`/`info`),
`strength.governing.sufficient` for the margin.

## Parameters

Constants (`core::consts`) are exact values (pi, g_n = 9.80665, ISA).
Model and numerical parameters (`core::params::Params`: air density or
flight altitude, g, xi_NP, cm in the neutral-point case, step size,
tolerances) have documented defaults; the air
density is ISA sea level (1.225 kg/m^3). A TOML file overrides
individual values. List with units and origin: [PARAMETERS.md](PARAMETERS.md). The
load assumptions of the LFS envelope are not parameters but airworthiness
code profiles (LFS 1966, LFSM 1973; `core::aero::regulation`), selected via
the LAKO end mark or `[regulation] profile`.

### Strength: limit loads, design allowables, RF or MoS

All loads -- LAST and LFS/LAKO cases, Q/MB/MD, section loads of the cross
section -- are **limit loads**. The SCHI values SIGMA/TAU are **design
allowables without factor of safety**. The cross-section part computes the
utilization J = sqrt(JN^2 + JT^2) (JN = sigma/sigma_allow,
JT = tau/tau_allow) under limit load; the listing prints it as
`MAXIMUM SAFETY FACTOR`. The factor of safety j only enters the evaluation
(`core::strength`):

    [strength]
    j = 1.5          # default
    margin = "rf"    # "rf" (default): RF = 1/(j J); "mos": MoS = RF - 1

Only RF **or** MoS is ever shown: in `Results::margins`, in the JSON
(`strength`), in the CLI as a separate block `Strength evaluation` at the
end (after the listing: per station line, y, J, load
case, RF/MoS and the smallest value), in the GUI in the overview and the
cross section. Old decks with the factor of safety built into the SCHI
values: `j = 1.0`.
