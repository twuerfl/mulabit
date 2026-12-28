# Testing

    cargo test --release
    MULABIT_REQUIRE_FIXTURES=1 cargo test --workspace --release   # full checkout: nothing may skip

## Quick and full run

Slow tests (whole optimizations of the Legacy example) are marked
`#[ignore = "slow: ..."]`; the default run checks the same properties on
a reduced variant (a sub-model, one free component or zone). The full
variants run before a push to GitHub and at every merge:

    # (a) quick default run (during development)
    MULABIT_REQUIRE_FIXTURES=1 cargo test --workspace --release
    # (b) full run (before a push, at merges): the ignored tests included
    MULABIT_REQUIRE_FIXTURES=1 cargo test --workspace --release -- --include-ignored
    # only the slow tests
    cargo test --workspace --release -- --ignored

| Full (ignored) | Reduced (default) |
|---|---|
| `core/tests/optimizer.rs` `legacy_optimization_meets_every_constraint`: every zone of the Legacy example free (~ 8 min) | `legacy_forward_fuselage_optimization_meets_every_constraint`: only the forward fuselage free (the infeasible owner of the initial design and the last owner), same checks (~ 40 s) |

Rules for new tests: a test over ~ 30 s gets a reduced default variant
that checks the same property, the full variant goes behind
`#[ignore = "slow: ..."]` and into the table above. The CLI and MCP
tests check the command-line / protocol behaviour with a quick
optimization (every zone but one fixed, webs and topology fixed, few
iterations); the optimizer itself is tested in `core/tests/optimizer.rs`.
The optimizer evaluates on every core: the tests of
`core/tests/optimizer.rs` run their optimizations one at a time (a lock
in `run`), which is several times faster in wall time than all at once.

Wall times on the development machine (8 threads, `-j 2`, tests already
compiled, 2026-12-15): quick run 4 min 17 s (before the split 15 min
20 s), full run 13 min (the full Legacy optimization alone ~ 8 min).

The tests run on the public examples and on synthetic inputs. Some compare
with additional fixtures that are not in this repository; without them they
run their public part and print `skipped: ...`, or are not compiled.
`MULABIT_REQUIRE_FIXTURES=1` makes a missing fixture a test failure.

| Test | Contents |
|---|---|
| `core/tests/example_legacy.rs` | example `examples/legacy/LEGACY.DAT`: no diagnostics; plausibility (root MB, smallest RF, mass); with the additional fixtures also all load cases (Q, MB, MD), cross-section part line by line (SCHALE, 20 stations, `*T`, summaries, BIEG) to print rounding |
| `core/tests/example_legacy_tail_fuselage.rs` | tail and fuselage examples (`LEGACY_HLW`, `LEGACY_RUMPF`, `LEGACY_RUMPF_VORN`): diagnostics, plausibility; with the additional fixtures also load cases, section part and input echo |
| `core/tests/tail_and_speed_cases.rs` | elevator angle of the gust cases, masses on the tails in the tail and fuselage loads, engine failure at the rudder, speeds per mass case, landing cases without a lift limit and at the landing mass; values by hand |
| `core/tests/fuselage_load_cases.rs` | fuselage cases beside the surface and engine loads: gust and manoeuvre load factors, landing inertia, nose wheel 23.479/23.499, main gear on the fuselage; bending moment at the clamp by hand (formula level) and from the masses of the project (Starship, VariEze decks) |
| `core/tests/json_output.rs` | JSON output: schema file up to date (`MULABIT_UPDATE_SCHEMA=1` regenerates it), all example (and available fixture) decks validate against the schema (RF and MoS), round trip LEGACY (root Q/MB/MD of all load cases, RF, smallest RF, EA, J), infinite RF -> `null`, fuselage (RULA/RUMP), deterministic key order |
| `core/tests/json_input.rs` | JSON input: all decks (examples; with the fixtures also the regression list) .dat -> JSON -> .dat byte-identical, identical listing, same computation and strength without `dat_lines`; schema file and `examples/legacy/*.json` up to date (`MULABIT_UPDATE_SCHEMA=1`), error messages with path and unit |
| `core/tests/project.rs` | aircraft project: regenerates the Legacy decks (documented differences only), computes like them, derived values follow the placement, checks find misplaced components, run summary vs its schema, schemas and example in sync |
| `core/tests/run_document_schema.rs` | run document of every project in `examples/` (found by name) against the committed schema; the Starship in a test of its own (time) |
| `core/tests/sill_longeron.rs` | sill caps of a cutout with a profile: force = strain x EA from the section output with the governing case, rectangle without flange and wall = integrated cap force, pinned column on the wall's foundation in closed form |
| `core/tests/regulation_loads.rs` | CS-23 load generation: tail and fuselage loads against the hand scripts, Legacy project cases, reserve factors, checks, V-n diagrams |
| `core/tests/modes.rs` | stick model of the Legacy project: 6 rigid-body modes, mass and CG = mass case, symmetric + antisymmetric half models = full spectrum, classification of the first mode, lumped vs consistent mass, BDF cards; the element against closed forms in `src/modal/validation.rs` (docs/MODES.md) |
| `core/tests/control_surfaces.rs` | control surfaces: CS-23 loads, hinge reactions and equilibrium, hand calculation, section analysis margins, checks |
| `core/tests/sweep.rs` | sweep in the lift distribution: NACA TM 1120 and Report 921, strip count, no resultant and no rolling moment, nothing for a straight surface, wing deck of the VariEze |
| `core/tests/v_tail_modes.rs` | V-tail in the stick model: flexibility of an inclined, swept beam by hand, panel bending on a held fuselage = cantilever, mass, CG and inertia of two inclined bars, inertia against the mass matrix, breakdown CG of the panels, half models = full model, names by role, horizontal tail with dihedral |
| `core/tests/v_tail_structure.rs` | V-tail: buckling and ply strength of panel and ruddervator, stiffness targets (GJ = stick model), optimizer on the ruddervator |
| `core/tests/v_tail.rs` | V-tail: every condition by hand (AC 23-9, NACA 823), vanishing dihedral = horizontal tail, balance of both panels in the deck against the rear fuselage (side force, torsion), ruddervator and control system, rejected contradictions |
| `cli/tests/cli_json.rs` | command line: `run`/`schema`/`convert`, `--format`, `--output`, JSON input = .dat deck (listing and JSON), old invocations unchanged, usage/input exit codes |
| `cli/tests/cli_project.rs` | `project new`: start values, wrong entries, an existing file stays; `project build/run/check`: all decks written and runnable, listing/JSON summary, exit code 3 for a misplaced tail, schemas = committed files |
| `cli/tests/cli_exit_codes.rs` | exit codes 0..4 on every path (public example deck with one synthetic line, `--strict`, RF < 1 stays 0, project), stderr summary line, stdout unchanged |
| `cli/tests/e2e.rs` | usage/open error; strength block after the listing (RF or MoS) on the example |
| `core/tests/definition_edit.rs` | named definitions: every text field of the project schema classified as reference or not, the walk over the references visits all of them, rename, copy, delete, assign |
| `core/tests/cross_sections.rs` | named fuselage cross sections: same decks as with own numbers, scales, readers, every input error, examples written as they were read |
| `core/tests/cross_section_edit.rs` | cross sections by hand: from a station and back, assign with the size of either, change for all stations or only here |
| `core/tests/profile_edit.rs` | named cap profiles: same run as the profile at the sill longeron, input errors, change for all places or only here |
| `core/tests/table_edit.rs` | input tables: every field of the covered schema types is there, values written back give the same project, refused values change nothing, rows, forms, load source |
| `core/tests/new_project.rs` | new project: at the size of the template the decks of the example, scaled sizes build without errors, every number has a quantity, occupants keep their masses |
| `core/tests/example_starship.rs` | Starship: masses and CG by hand, wing bending against condition 4A, the named cabin changes no result, the optimized variant is the same aircraft with every margin at least 1 |
| `mcp/tests/protocol.rs` | MCP server in-process (docs/MCP.md) |
| `gui/tests/definitions.rs` | page of the definitions, question for the scope of a change to a shared stack (dragging, typing, another zone, another stack), a shared cross section and a shared cap profile |
| `gui/tests/display.rs` | texts and drop-downs of the pages at two window sizes, among them the section "Zuweisungen", the purpose of a frame, flange stack and control-surface airfoil by mouse clicks |
| `gui/tests/input_tables.rs`, `gui/tests/vn_inputs.rs` | input tables of the mass and the V-n page by mouse and keyboard: numbers after a click, messages at the field, undo, change of the load source |
| `gui/tests/new_project.rs` | start form of a new project (template, size, problems at the fields, unsaved changes, file), name and description of the project |
| `gui/tests/smoke.rs` | headless GUI: every view of the example decks (both themes, hover/click), fuselage decks, project views |
| unit tests | Fw.d, DLFF, card model (lossless), encoding, ISA, TOML, GUI logic |

## Dependencies and offline builds

The eigen solver comes from the rust-fea repository (`fea-linalg`,
`fea-linalg-faer`; private GitHub repository over SSH, pinned `rev`,
docs/BUCKLING.md "Dependency"), the section polars from `rustfoil` (public
repository <https://github.com/twuerfl/rustfoil>, over HTTPS, pinned `rev`). The first build needs network access and a
working SSH key (`.cargo/config.toml`: `git-fetch-with-cli`). For an
offline machine:

    cargo fetch                       # once, with network: fills ~/.cargo/git and the registry cache
    cargo test --workspace --release --offline

or vendor everything into the source tree:

    cargo vendor vendor > .cargo/vendor.toml   # then append its [source] entries to .cargo/config.toml

## Workspace structure

Cargo workspace with three crates:

| Crate | Contents |
|---|---|
| `crates/core` (`mulabit-core`) | card reader (DLFF), input model with line references, Multhopp lifting line, load cases Q/MB/MD, LFS/LAKO, geometry, cross section/strength (`section`: cross-section cards, contour walk, Bredt shear flow, stresses, utilization per STRT station), strength evaluation (`strength`: RF or MoS), listing parser, constants (`consts`) and parameters (`params`) |
| `crates/cli` (`mulabit`) | command line: `mulabit [--config <file.toml>] <input.dat>` |
| `crates/mcp` (`mulabit-mcp`) | MCP server (JSON-RPC 2.0 over stdio) with the agent tools, docs/MCP.md; in-process protocol tests in `tests/protocol.rs` |
| `crates/gui` (`mulabit-gui`) | desktop GUI (egui/eframe): raw text, planform, cross section (segment flow with stress/utilization overlays), materials, distributions, section loads, load cases, comparison with a listing, parameters |
