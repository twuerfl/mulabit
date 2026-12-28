# MCP server (agent interface)

`mulabit-mcp` is a [Model Context Protocol](https://modelcontextprotocol.io)
server: AI agents (Claude Code, Claude Desktop, other MCP clients) create,
check, run, change and size MULABIT projects through tools instead of parsing
command-line output. It runs in-process over `mulabit-core` (crate
`crates/mcp`); the results are the same as `mulabit project run|check|
optimize|modes|sections` and `mulabit run`.

- Transport: **stdio**, JSON-RPC 2.0, one message per line (protocol
  revisions 2025-06-18, 2025-03-26, 2024-11-05). Nothing but protocol
  messages is written to stdout. The server ends when stdin closes.
- The **project JSON stays the single source of truth**: every tool reads
  the file again; nothing is cached between calls. Edit the project, not
  the generated decks.
- **All loads are LIMIT loads**; j is applied only in the evaluation.
  Margins are RF = 1/(j J) **or** MoS = RF - 1, as the project's
  `strength.margin` says (`margin_kind` in every answer), never both.
- Diagnostic messages, notes and labels of the core are **German** and
  passed through unchanged; tool descriptions and the server's own
  messages are English.

## Setup

Build (Linux, or the Windows cross build):

    cargo build --release -p mulabit-mcp            # -> target/release/mulabit-mcp
    cargo zigbuild --release --target x86_64-pc-windows-gnu -p mulabit-mcp   # -> mulabit-mcp.exe

Claude Code (stdio server; `--scope project` writes `.mcp.json` into the
project directory instead of the user configuration):

    claude mcp add mulabit -- /path/to/mulabit/target/release/mulabit-mcp

`.mcp.json` / Claude Desktop (`claude_desktop_config.json`):

```json
{
  "mcpServers": {
    "mulabit": {
      "command": "/path/to/mulabit/target/release/mulabit-mcp",
      "args": []
    }
  }
}
```

On Windows use the full path of `mulabit-mcp.exe` (JSON-escaped
backslashes, e.g. `"C:\\tools\\mulabit-mcp.exe"`).

Relative paths in tool arguments are relative to the **server's working
directory** (Claude Code: usually the directory it was started in; Claude
Desktop: not defined -- use absolute paths there).

`mulabit-mcp --help` and `--version` work without a client.

## Answers

Every tool answer is a `CallToolResult` with

- `content[0].text`: **one summary line**, a newline, then the compact JSON;
- `structuredContent`: the same JSON;
- `isError`: false, or true for a tool error.

Answers are small by default (governing values, counts, errors and
warnings); details on request (`component`, `include`, `full_output`,
`pointer`). `full_output` writes the complete result document (the same
as the CLI's `--format json`, schemas in [docs/schema/](schema/)) to a
file.

Tool errors are structured:

```json
{ "error": { "code": "invalid_value", "message": "the changed project is invalid: 1 error(s), first: strength.safety_factor: \"high\" is not of type \"number\"",
             "path": "strength.safety_factor",
             "details": { "errors": [ { "path": "strength.safety_factor", "message": "\"high\" is not of type \"number\"" } ], "diff": [ ... ] } } }
```

| code | meaning |
|---|---|
| `invalid_arguments` | unknown/missing/wrong-type argument (`path` = `arguments.<name>`), bad JSON pointer |
| `io_error` | file not readable/writable (`path` = file) |
| `invalid_project` | the project file fails the schema or the rules (`path` = first field path, `details.errors` = all) |
| `invalid_value` | a `project_set` / `definitions` / `set_inactive_variables` change makes the project invalid, or the project scaled by `project_new` is (nothing written) |
| `build_failed` | the project cannot be built (load generation, decks); `definitions`: it could before the change (nothing written) |
| `already_exists` | `project_new`: the file exists (it is never replaced) |
| `invalid_deck` | a JSON input deck is invalid |
| `invalid_library` | a user library file is invalid |
| `not_found` | unknown component, mass case, definition, library entry, variable id or pointer |
| `in_use` | `definitions` with `action: "delete"`: something refers to the definition (`details.used_by` = field paths; nothing written) |
| `infeasible` | `optimize` with `apply: true`, but the design misses a constraint (nothing written) |
| `modes_failed` | the stick model could not be built |
| `sections_failed` | the section values could not be computed (no speed VC, contour not solvable) |

Protocol errors (JSON-RPC `error`): -32700 parse error, -32600 invalid
request, -32601 unknown method, -32602 unknown tool.

A result with error **diagnostics** (computed, but not trustworthy -- CLI
exit code 3) is not a tool error: read `diagnostics.counts.error` /
`deck_errors` / `counts.error`. RF < 1 or MoS < 0 is a result, not an
error.

## Write safety

Only these calls write a project file, and only when asked:

| tool | writes when |
|---|---|
| `project_set` | `write: true` and the changed project is valid |
| `project_new` | `write: true` and the file does not exist yet |
| `definitions` | `write: true` and copy, rename or delete changed something |
| `library_import` | `write: true` and an entry was added |
| `set_inactive_variables` | `write: true` and the list changed |
| `optimize` | `apply: true` and the design is feasible |
| `section_values` | `apply: true` and a surface has a contour |

Without the flag the call is a dry run that returns the same diff/report.
Saving validates the project, writes `<file>.tmp`, copies the existing
file to `<file>.bak` (one level; the next write replaces it) and renames
the temporary file -- the same as `project optimize --apply` and
`library import`. The file is written in the canonical form
(`mulabit-core::project::to_json`: key order of the project model,
innermost objects on one line). Other outputs (`project_build` decks,
`modes` BDF, `full_output`, `schema` output) are written only to the
paths given.

## Tools

Common arguments: `project` (project file path), `libraries` (array of
user library files, in addition to the shipped library).

| tool | arguments | answer |
|---|---|---|
| `project_check` | `project`, `libraries`, `include_info` | `valid`, `stage` (validation/build) and `errors[]` {path, message} if invalid; `counts` {error, warning, info}; `diagnostics[]` {severity, component, check, message} (errors and warnings; infos with `include_info`) |
| `project_run` | `project`, `libraries`, `component`, `include`, `full_output` | summary (below); with `component` the detail of one component |
| `project_build` | `project`, `out_dir` | written `files[]`, `decks[]`, check counts and diagnostics |
| `project_get` | `project`, `pointer` (RFC 6901, default whole document), `max_chars` (default 20000) | `value`, or `truncated: true` and an `outline` (keys with type and size) |
| `project_set` | `project`, `pointer` + `value` (add or replace), or `patch` [{op: add/remove/replace, path, value}], `write` | `valid`, `diff[]` {op, path, old, new}, check `counts`/`diagnostics`, `written`, `backup` |
| `project_new` | `project` (path of the new file), `template` (legacy/vtail4/varieze), `name`, `span_m`, `take_off_mass_kg`; optional `power_kw`, `vc_kmh`, `vd_kmh`, `vf_kmh`, `n_positive`, `n_negative`; `write` | `name`, `template` {key, span_m, take_off_mass_kg}, `values` (all start values, also the scaled ones), check `counts`/`diagnostics`, `written` (below) |
| `definitions` | `project`, `action` (list/copy/rename/delete, default list), `kind` (below), `name`, `new_name`, `write` | list: `definitions[]` {kind, name, `used_by[]` (field paths), `fixed` (only if true)}, narrowed by `kind` and `name`; else `action`, `kind`, `name`, `new_name` (null after delete), `fixed`, `used_by[]` of the result, `changed`, `written`, `backup` (below) |
| `library_list` | `libraries`, `kind` (ply/core/stack/wood_data), `filter` | `libraries[]`, `entries[]` {library, kind, name, label, ...} |
| `library_show` | `name` (or `<file>#<name>`), `libraries` | the entry (ply material + wood record, core, stack with `standard` and `preview`: thickness, areal mass, ABD-derived moduli, suggested minimum) |
| `library_import` | `project`, `names[]`, `on_clash` (rename/skip), `libraries`, `write` | `entries[]` {kind, library_name, project_name, action, requested}, `changed`, `written`, `backup` |
| `section_values` | `project`, `apply`, `keep[]` (ids that stay as entered) | `values[]` {id, component, part (control surface or distribution), field, entered, computed, reliable, differs_strongly, entered_by_apply}, `sections[]` {component, airfoil, y_m, reynolds, reliable}, `applied`, `backup`; the same as `mulabit project sections` (docs/PROJECT.md "Section values from the contour") |
| `optimize` | `project`, `core_allowed_zones[]` (solid zones that may get a core in this run), `apply`, `full_output` | `feasible`, `converged`, masses, `components[]`, `zones[]` {component, zone, layup_initial/optimized, masses, margins, governing, governing_detail, feasible}, `moved_webs[]`, `added_cores[]` {component, zone, core, thickness_mm}, `notes`, `applied`, `backup` |
| `optimize_list_variables` | `project`, `component` | `variables[]` {id, component, zone, kind, label, active, deselected, zone_fixed, blocked}, `active` |
| `set_inactive_variables` | `project`, `ids[]`, `mode` (set/add/remove), `write` | `old`, `new`, `written`, `backup`; unknown ids: `not_found` at `arguments.ids[i]` |
| `modes` | `project`, `count`, `mass_case`, `half` (full/symmetric/antisymmetric), `lumped`, `include_rigid`, `bdf` | `modes[]` {number, frequency_hz, label, classification, generalized_mass_kg}, torsion/bending ratios, `notes`, `bdf` path |
| `schema` | `kind` (project/run/optimization/library/input/output), `pointer`, `output` | outline (properties with their first description sentence, definition names); `pointer` → that part; `output` → whole schema written |
| `run_deck` | `deck` (.dat or .json input), `config` (TOML), `include` (stations/load_cases/section_loads/diagnostics), `full_output` | `counts`, `errors[]`, `load_case_count`, `root_loads` (first envelope station), `governing` {position_m, utilization, margin, load_case}, `margin_kind` |

`optimize` can take minutes on a full project. With a `progressToken` in
`_meta` the server sends `notifications/progress` (one per component);
restrict the run with `optimizer.fixed_zones` / `inactive_variables` /
`max_iterations` (docs/OPTIMIZER.md) when only one zone matters.

### Example: `project_run` (summary)

Request:

```json
{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"project_run","arguments":{"project":"examples/legacy/LEGACY_PROJECT.json"}}}
```

Summary line and an excerpt of the JSON (values of the example at the time
of writing):

```
Legacy generisch: 5 components; governing rf 1.2194 (buckling wing); 0 check error(s), 0 warning(s), 0 deck error(s)
```

```json
{
  "project": "Legacy generisch", "load_basis": "limit", "safety_factor": 1.5, "margin_kind": "rf",
  "governing": { "source": "buckling", "component": "wing", "zone": "box_skin", "margin": 1.2194,
                 "station_m": 0.0, "load_case_title": "A Manoever VD +4.4" },
  "components": [
    { "component": "wing", "kind": "wing", "deck_name": "LEGACY", "load_case_count": 36,
      "governing": { "position_m": 1.0, "utilization": 0.5106, "margin": 1.3058, "sufficient": true,
                     "load_case": 37, "load_case_title": "B 493 Bremsen" },
      "root_loads": { "position_m": 0.0,
                      "shear_force_n": { "value": 16575.9, "load_case": 5, "load_case_title": "A Boe VC +15.2 m/s" },
                      "bending_moment_n_m": { "value": 27827.2, "load_case": 5, "load_case_title": "A Boe VC +15.2 m/s" },
                      "torsion_moment_n_m": { "value": -6291.2, "load_case": 25, "load_case_title": "B Boe VD -7.6 m/s" } },
      "worst_buckling_zone": { "zone": "box_skin", "margin": 1.2194, "sufficient": true, "mode": "panel",
                               "station_m": 0.0, "load_case_title": "A Manoever VD +4.4" },
      "worst_ply_strength_zone": { "zone": "box_skin", "margin": 1.3058, "ply_material": "glass_fabric", ... },
      "run_errors": 0, "run_warnings": 0 },
    ...
  ],
  "control_surfaces": [ { "component": "wing/flap", "margin": 1.7117, "utilization": 0.3895, "y_m": 0.94,
                          "load_case_title": "B Klappen VF Gegenboe + Strahl 75% MCP", "errors": 0 }, ... ],
  "stiffness_targets": [ { "name": "wing_tip_deflection", "component": "wing", "kind": "tip_deflection",
                           "value": 0.0873, "limit": 0.15, "ratio": 1.719, "margin": 1.719, "note": null } ],
  "modes": { "mass_case": "A", "first_elastic_modes": [ { "number": 7, "frequency_hz": 13.80,
             "label": "1. Flügelbiegung symmetrisch" }, ... ],
             "wing_torsion_bending_ratio_symmetric": 3.23, "wing_torsion_bending_ratio_antisymmetric": 1.80 },
  "diagnostics": { "counts": { "error": 0, "warning": 0, "info": 48 }, "errors": [], "deck_errors": [] },
  "full_output": null
}
```

`governing` is the smallest margin over the component strength stations,
the buckling and ply-strength zones and the control-surface stations
(`source`: strength, buckling, ply_strength, control_surface).

With `environments` in the project (docs/PROJECT.md "Material data per
condition") `governing` is the smallest margin of all environments with its
`environment`. The answer also has `critical_margins` of the run document
(the envelope per component) and `environments` (name, condition, components
not evaluated, stiffness targets); the margins per environment are in
`full_output`. The other tables belong to the first environment.

### `project_run` with `component`

`component`: `wing`, `horizontal_tail`, `vertical_tail` or
`fuselage/<segment>` (the segment name alone works too). `include` picks
parts (default all): `stations` (per strength station position_m,
utilization, margin, sufficient, load_case; `stations_not_computed`),
`load_cases` (LAST cases: number, kind, title, n, V, mass; fuselage: the
RULA cases), `section_loads` (envelope per station with load cases),
`buckling` (every zone of the component and its control surfaces),
`ply_strength`, `diagnostics` (deck-run errors and warnings).

```
wing: governing rf 1.3058 (J 0.5106) at 1 m, LC 37 B 493 Bremsen
```

### `project_set`

```json
{"name":"project_set","arguments":{"project":"p.json","pointer":"/strength/margin","value":"mos"}}
```

```
1 change(s) valid; 0 check error(s), 0 warning(s); not written (write: true to save)
{"valid":true,"written":false,"backup":null,"diff":[{"op":"replace","path":"/strength/margin","old":"rf","new":"mos"}],"counts":{...},"diagnostics":[]}
```

The same call with `"write": true` saves `p.json` and keeps `p.json.bak`.
Paths in `diff` are JSON pointers (as given); paths of validation errors
use the project's dotted field paths (`components.wing.placement.x_m`).

### `project_new`

A project file from an example scaled to the span and take-off mass of the new
airplane (docs/PROJECT.md "New project"; the same as `mulabit project new`).
Start values that are not given follow from the scale and stand in `values`.

```json
{"name":"project_new","arguments":{"project":"tourer.json","template":"vtail4","name":"Tourer","span_m":11.0,"take_off_mass_kg":1600,"write":true}}
```

A wrong start value is `invalid_arguments` at its argument. All dimensions,
masses and stiffnesses are then assumptions: replace them with `project_set`.
Occupants keep the masses of the template. The plies are those of the template
and not verified for the new size: size the lay-up with `optimize`.

### `definitions`

Stacks, airfoils, materials, cross sections, masses, speeds and more are
referred to by name (docs/PROJECT.md "Named definitions"). Rename them with
this tool: `project_set` changes one field and leaves the references behind.

| `kind` | actions |
|---|---|
| `stack`, `airfoil`, `ply`, `core`, `cross_section` (fuselage), `section_profile` (cap or frame profile), `mass_case`, `mass_item`, `point`, `speed`, `load_factor` | all |
| `load_case` (title of entered load cases) | list, rename |
| `frame`, `crippling_curve`, `alpha_distribution`, `fuselage_segment` | list |

```json
{"name":"definitions","arguments":{"project":"p.json","action":"rename","kind":"stack","name":"wing_box_skin","new_name":"outer_skin"}}
```

```
rename stack wing_box_skin -> outer_skin: used by 1 field(s); not written (write: true to save)
{"action":"rename","backup":null,"changed":true,"fixed":false,"kind":"stack","name":"wing_box_skin","new_name":"outer_skin","used_by":["components.wing.layup_zones[0].stack"],"written":false}
```

`copy` takes `new_name` or the next free name (`<name>_2`). To change a stack
for one zone only: copy it, name the copy in `layup_zones[].stack` of the zone
with `project_set`, then change the layers of the copy. The use of a fuselage
zone is listed at its structure range.

An empty `used_by` does not always mean that the definition is not needed:

* `fixed: true`: the program reads the name itself (speeds such as VC, the
  load factors of the load generator). It cannot be renamed. Deleting one that
  the loads need is refused with `build_failed`; without VB or VMC, which are
  optional, their load cases are missing.
* The load generator uses every mass case, and every mass item counts in the
  mass breakdown.
* Only pressure bulkheads name frames.

The titles of generated load cases contain the name of the mass case; an
environment or stiffness target with such a title does not follow a new name.

### `run_deck`

```
examples/legacy/LEGACY.DAT: 21 load case(s); governing rf 1.3543 (J 0.4923) at 0 m, LC 11; 0 error(s), 0 warning(s)
```

## Implementation and dependency choice

Hand-written JSON-RPC over `serde_json` (`crates/mcp/src/lib.rs`, about
200 lines) instead of the official Rust SDK `rmcp`. Reasons: `rmcp` is
async (tokio, futures, its own schemars major version, proc macros) and
would roughly double the dependency tree and build time of the workspace
for a server that handles one request at a time; the stdio transport is
line-delimited JSON, and the server needs only `initialize`, `ping`,
`tools/list`, `tools/call` and progress notifications. No new dependency
(only `serde`/`serde_json`, already used by the core, MIT OR Apache-2.0);
the Windows cross build needs nothing extra. Not implemented: resources,
prompts, sampling, cancellation of a running call (`notifications/
cancelled` is accepted and ignored), the HTTP transport.

Tests: `crates/mcp/tests/protocol.rs` (in-process: initialize, tools/list,
protocol and argument errors, the stdio loop, `project_run` summary and
detail on `examples/legacy/LEGACY_PROJECT.json`, set/validate round trip
and `.bak` on a temporary copy, a new project from a template, copy, rename and
delete of definitions, an
optimizer proposal on a copy with one free zone that must not write,
`run_deck` against the reference values of the example, schema and library tools).
