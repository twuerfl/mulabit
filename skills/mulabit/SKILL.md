---
name: mulabit
description: >-
  Run and script MULABIT: LIMIT loads, strength, buckling, damage tolerance,
  lay-up optimization and normal modes of light aircraft and sailplanes in
  composite construction. Use when asked to set up, check, run or size an
  aircraft project (project JSON: wing, tail, canard, V-tail, tip fins,
  fuselage with cutouts, flaps and control surfaces on hinges or tracks, mass
  breakdown, CS-23 load generation, material data per environment), to
  evaluate composite cross sections (stresses, RF or MoS, per-ply strength),
  to use the material library or export the stick model (BDF); to create,
  edit, convert (.dat <-> JSON) or validate MULABIT card decks (UMR, ALS,
  MLTH, LADA, LAST, PKTL, SCHI, SCHA, STRT, RULA, RUMP ...); or to read and
  compare MULABIT JSON results. Works through the CLI `mulabit` or the MCP
  server `mulabit-mcp` (tools project_new, project_check, project_run, project_set,
  definitions, optimize, modes ...).
---

# MULABIT

Two kinds of input:

- **Aircraft project** (one JSON file, all components): the normal case.
  Loads by regulation, strength, buckling, damage tolerance, modes,
  optimizer. Read `reference/project.md` first.
- **Card deck** (`.dat` or JSON, one wing, tail or fuselage): for a single
  component or an existing deck. Read `reference/decks.md`.

## Ground rules (state them when you report numbers)

- **All loads are LIMIT loads**; allowables are design values without safety
  factor. j (default 1.5) is applied only in the evaluation:
  **RF = 1/(j J)** (ok if >= 1) or **MoS = RF - 1** (ok if >= 0). The input
  chooses one; never show both. J is the utilization at limit load (the
  listing calls it `MAXIMUM SAFETY FACTOR`; J > 1 = allowable exceeded).
- A missing value is `null` / "–", never 0 and never "safe".
- Forces are always output in N. Default air density: ISA, sea level.
- Sourced values and assumptions are kept apart; nothing is tuned to make a
  margin positive.
- An engineering tool, not a certification proof.
- Treat the user's decks and projects as confidential: do not publish,
  upload or copy them elsewhere. The files under `examples/` are public.

## Executable

Paths are relative to the workspace (the directory with `Cargo.toml`).

```bash
cargo build --release -p mulabit-cli     # -> target/release/mulabit
M=./target/release/mulabit               # Windows: mulabit.exe
$M --help
```

MCP server with the same functions as tools (`docs/MCP.md`):
`cargo build --release -p mulabit-mcp`, then
`claude mcp add mulabit -- <path>/mulabit-mcp`.

## Commands

```bash
$M project new --template legacy|vtail4|varieze --name X --span <m> --mass <kg> new.json   # scaled example
$M project check p.json                                  # consistency only
$M project run [--format listing|json] [-o file] [--strict] p.json
$M project optimize [--apply] [--json] [--list-variables] p.json
$M project modes [--json] [--count N] [--mass-case A] [--half symmetric|antisymmetric] \
    [--lumped] [--control-surfaces rigid|hinged] [--bdf m.bdf] p.json
$M project sections [--apply] p.json                     # section values from the contours
$M project stall p.json                                  # maximum lift and first stall (estimate)
$M project stability [--mass-case A] p.json              # stability derivatives, drag polar, flight modes (rigid, VC)
$M project performance [--mass-case A] p.json            # performance: V max, climb, ceiling, range (propeller)
$M project build p.json --out dir/                       # generated decks, to inspect
$M library list | show <name> | import p.json <name>...  # material library
$M [run] [--config f.toml] [--format listing|json] [-o file] [--strict] deck.dat|deck.json
$M convert [--to dat|json] [--no-dat-lines] input [output]
$M schema [--input | --output-schema | --project | --project-run | --project-optimization | --library] [-o file]
```

Use `--format json` for any analysis. Exit codes: 0 ok (warnings allowed);
1 input unreadable or invalid, nothing computed; 2 bad command line;
**3 computed, but with error diagnostics** (output complete, not
trustworthy: fix the errors first); 4 only with `--strict`: warnings.
RF < 1 is a result, not a failure: exit 0, so always read the margins.

## Design workflow

With the MCP server use its tools, otherwise the commands above. Tools write
only with `write: true` (`apply: true` for `optimize`) and keep a `.bak`.

1. **Create**: `project_new` / `project new` scales the closest template to
   span and take-off mass; for another configuration copy an example
   (`reference/project.md`). Replace the scaled values (assumptions); the
   plies are not verified for the new size (step 4); materials from the library.
2. **Check**: `project_check` / `project check`. Fix every error, read the
   warnings.
3. **Run**: `project_run` / `project run`. Error count must be 0. With the
   CLI start at `critical_margins[]`; the tool answers with `governing` and
   the worst zones per component, details with `component` and `include`,
   everything with `full_output: "run.json"`.
4. **Size**: `optimize` (proposal), review the zones, then apply.
5. **Assess**: run again; `modes` for frequencies. Report per component the
   smallest margin over strength and stability with the name of the check,
   damage tolerance separately.
6. **Vary**: `project_get` / `project_set` (dry run first), compare the runs.
   Copy, rename or delete a stack, airfoil, material, cross section, profile,
   mass case, mass item, point or speed with `definitions`:
   references follow a new name, and `used_by` shows what a change reaches.

Edit the project, never the generated decks.

## Deck diagnostics

`diagnostics[]` = {`line` (deck line, for JSON input: line of the generated
.dat), `severity` info|warning|error, `kind`, `message` (German)}.

| kind | meaning / action |
|---|---|
| `invalid_character` | DLFF ERROR: non-numeric char in a data set (often a `C` comment read as continuation) -- the set is aborted |
| `comment_as_continuation` | a `C` line follows a line ending in `F`: it is read as data, not as comment |
| `wrong_line` | unknown card / stray data line (follow-on errors of an aborted set) |
| `card_rejected` | card not allowed in this state (e.g. ALS after ALA, BIEG after RULA) |
| `message` | error text of the card (LADA/UMR/LAKO ...), e.g. `WRONG SPECIFICATION OF SECTIONS` |
| `not_implemented` | card read but not ported (plot options) -- harmless |
| `ignored_numbers` | a double blank ended a data set and the numbers after it on the line were never read (typo inside a set) -- use single blanks |

Fix the first error; later warnings are usually consequences (e.g.
`Lastfall uebersprungen: keine MLTH-Karte bzw. keine Stationen`). Also
check `strength.stations_not_computed`, `segments_without_allowables`,
`sections[].error`, `deflections[].missing_station`, and
`strength.governing == null` (nothing computed/loaded).

## References

- `reference/project.md`: project file, results, optimizer
- `reference/decks.md`: run, vary and write single decks; helper script
- `reference/input-model.md`: cards <-> JSON steps, units, order, templates
- `reference/output-fields.md`: where to find what in the result JSON of a deck
- `reference/pitfalls.md`: format traps with examples
- `reference/config.md`: TOML configuration for decks
- Workspace docs: `docs/PROJECT.md`, `docs/OPTIMIZER.md`, `docs/BUCKLING.md`,
  `docs/MODES.md`, `docs/MCP.md`, `docs/CARDS.md`, `docs/JSON_INPUT.md`,
  `docs/JSON_OUTPUT.md`, `docs/PARAMETERS.md`, `docs/TESTING.md`
