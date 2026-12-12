# JSON input

A MULABIT run can be described by a JSON **input document** instead of a
`.dat` card deck. The document is a domain model of the deck: an ordered
list of typed steps (planform, alpha distributions, mass case, load cases,
profile, materials, shells, ...) with named fields and units, not a copy of
the card columns. The `.dat` deck stays the reference format: a JSON input
runs through the deck written from it, so both give the same computation.

```
mulabit run deck.json                            # listing, as for deck.dat
mulabit run --format json deck.json              # JSON result document
mulabit convert deck.dat deck.json               # .dat -> JSON
mulabit convert deck.json deck.dat               # JSON -> .dat
mulabit convert deck.dat                         # to stdout (the other format)
mulabit convert --to dat deck.json               # target format explicitly
mulabit convert --no-dat-lines deck.dat x.json   # without formatting hints
mulabit schema --input                           # input JSON Schema on stdout
mulabit schema --output-schema                   # result schema (= mulabit schema)
```

A deck is read as JSON input when its name ends in `.json`; `convert`
takes the target format from `--to` or the extension of the output file.
Errors in a JSON input go to stderr with exit code 1, before anything is
computed (`run` and `convert`; card errors of the computed deck give exit
code 3, see docs/USAGE.md, section "Exit codes"). Library: `mulabit_core::input::json` (`from_dat`, `to_dat`,
`from_json`, `to_json`, `schema`); `mulabit_core::aero::cards::run_data` runs a
deck held in memory.

## Contract

* **Schema:** [`schema/mulabit-input.schema.json`](schema/mulabit-input.schema.json)
  (JSON Schema draft 2020-12, generated from the input types with
  `schemars`; `mulabit schema --input` prints the same file;
  `$id` `urn:mulabit:input-schema`). A test keeps the committed file equal
  to the generated one (`MULABIT_UPDATE_SCHEMA=1 cargo test --release -p
  mulabit-core --test json_input` regenerates it and the example JSON files)
  and validates the converted documents of all decks against it.
* **Identification:** `format` = `"mulabit-input"`, `schema_version`
  (semantic versioning, currently `1.0.0`).
* **Order is meaning.** The steps run in the order given, exactly as the
  cards of a deck: a load case uses the mass case and alpha distributions
  defined before it, a `planform` step starts a new wing, the `end` step
  stops the run.
* **Units in names**, as in the [JSON output](JSON_OUTPUT.md): `_m`, `_m2`,
  `_kg`, `_kg_per_m`, `_kmh` (equivalent air speed), `_deg`, `_per_rad`,
  `_pct` (percent of the chord), `_cm`, `_mm`, `_g_per_cm3`. Material values
  `_per_cm2` are force per cm^2 in the force unit of the material
  (`forces_in_newton`: N, otherwise kgf). Load factors
  are LIMIT load factors.
* **Strict:** unknown fields and unknown step types are errors; optional
  fields may be omitted (or `null`) and take the program's default.
* **Comments:** every step has an optional `comment` (list of lines),
  written as comment lines (`C ...`) before its card. Lines that do not
  start with `C` get a `C ` prefix.

## Document

| field | meaning |
| --- | --- |
| `format`, `schema_version` | `"mulabit-input"`, `"1.0.0"` |
| `encoding` | character set of the written deck: `cp850` (default, original) or `utf-8` |
| `line_ending` | `crlf` (default, original) or `lf` |
| `steps` | the steps in processing order (below) |
| `trailing_lines` | lines after the end card (not read by the program), optional |

## Steps

Every step has `type`, optional `comment` and optional `dat_lines`.

| `type` | card | content |
| --- | --- | --- |
| `planform` | UMR | `title`; `geometry`: `chord` [{`y_m`, `chord_m`}], `tip_ellipse_length_m`, `leading_edge` [{`y_m`, `x_m`}], `tip_ellipse_leading_edge_offset_m`, `profile_cm_half` (number or [{`y_m`, `value`}]); without `geometry` only the title is set and the neutral-point case restarts |
| `planform_change` | UMRA | as `planform`; load-case and layer numbering continue |
| `alpha_distribution` | ALS / ALA | `symmetry` (`symmetric` / `antisymmetric`), `points` [{`y_m`, `alpha_deg`}], `flap_cm_slope_per_deg` |
| `multhopp` | MLTH | `half_lift_slope_per_rad`, `neutral_point_chord_fraction`, `sweep_deg` |
| `alpha_deviation` | ABW | `base_distribution_factor`, `distribution_2_deg` [{`y_m`, `value`}] |
| `mass_case` | LADA | `total_mass_kg`, `non_lifting_mass_kg`, `stations` [{`y_m`, `step_m`}], `shear_center` [{`y_m`, `x_m`}], `tail` (`cg_offset_m`, `tail_arm_m`, `tail_cm0`, `tail_chord_m`, `tail_area_m2`, `fuselage_neutral_point_shift_m`, `delta_alpha_h_deg`), `summary` |
| `ballast` | BALL | `mass_per_length_kg_per_m`, `center_of_gravity` [{`y_m`, `x_m`}] |
| `load_case` | LAST | `title`, `load_factor`, `speed_kmh`, `distributions` (alpha distribution numbers), `ballast_marker`, `tail_correction` |
| `point_load` | PKTL | `y_m`, `force_n`, `x_m`, `torsion_moment_n_m`, `bending_moment_n_m`: point load of the next `load_case` (extension of the card format, [CARDS.md](CARDS.md#extension-point-loads-pktl)) |
| `load_case_collective` | LAKO | `codes`, `end_mark`, `tables` (`utility`, `acrobatic`), `text` |
| `regulation_envelope` | LFS | `ca_max`, `cw_min`, `v1_kmh`, `v2_kmh`, `v3_kmh`, `acrobatic`, `ballast_marker`, `flap_ca_max` |
| `longitudinal_stability` | LSTB | `tail_area_m2`, `elevator_chord_pct`, `tail_aspect_ratio`, `delta_alpha_h_deg`, `downwash_factor`, `tail_height_m` |
| `profile` | PROF | `name`, `line_label`, `number`, `normal_angles` (`computed` / `given`), `points` [{`x_pct`, `y_pct`, `normal_angle_rad`}] |
| `material` | SCHI | `name`, `restart_numbering`, `e_spanwise_per_cm2`, `e_chordwise_per_cm2`, `shear_modulus_per_cm2`, `density_g_per_cm3`, `sigma_allowable_per_cm2`, `tau_allowable_per_cm2`, `forces_in_newton` |
| `linear_distributions` | LIVT | `distributions`: tables [{`y_m`, `value`}] (e.g. layer thickness [mm]) |
| `shell` | SCHA | `number`, `layers` [{`material`, `thickness_mm` or `thickness_distribution`}] |
| `webs` | STEG | `webs` [{`number`, `shell`, `upper_chord_pct`, `upper_offset_cm`, `lower_chord_pct`, `lower_offset_cm`, `last`}], `zero_web_count` |
| `partition` | EINT | `sections` [{`number`, `shell`, `search_mode`, `chord_pct`, `offset_cm`}] |
| `wing_sections` | STRT | `stations_m`, `summary`, `straight_contour`, `torsion_detail` |
| `deflection` | BIEG | `load_cases` (load-case numbers; empty: all design load cases) |
| `fuselage_load_case` | RULA | `title`, `vertical_force`, `horizontal_force`, `torsion_moment`, `vertical_force_x_m`, `horizontal_force_x_m`; `geometry` (`half_width` [{`x_m`, `half_width_m`}], `cut_positions_m`, `forces_in_newton`) on the first one after a planform or wing sections |
| `fuselage_point_load` | RUPL | `x_m`, `vertical_force_n`, `horizontal_force_n`, `torsion_moment_n_m`, `clamp_x_m`: point load of the next `fuselage_load_case` (extension of the card format, [CARDS.md](CARDS.md#extension-fuselage-point-loads-rupl)) |
| `fuselage_section` | RUMP | `x_m`, `half_width_m`, `upper_height_m`, `upper_shape_m`, `lower_height_m`, `lower_shape_m`, `summary`, `straight_contour`, `torsion_detail`, `contour_points`, `floor_depth_m` (7th word, extension: docs/CARDS.md "Extension: RUMP floor, EINT opening") |
| `end` | ENDE | `echo_input` (input echo "DATA OF THIS RUN", default true) |
| `raw` | - | `lines`: deck lines written verbatim, `reason` (why they are raw) |

Field meanings, ranges and defaults are in the schema descriptions; the
card semantics behind them in [CARDS.md](CARDS.md) and the manual.

### Formatting hints (`dat_lines`)

The listing echoes the whole deck text ("DATA OF THIS RUN"). To reproduce a
deck byte for byte, `mulabit convert` stores the card lines of a
step in `dat_lines` when they differ from the canonical card text the
converter would write (other number formats, continuation lines, extra
words the program ignores). The hint is used only while it still reads
back to the step's content: after an edit of a field the card is written
in canonical form. `--no-dat-lines` (library: `strip_dat_lines`) drops all
hints; the computation is the same, only the input echo and the line
numbers in diagnostics and in the strength block differ.

### Raw steps

Lines the converter cannot represent as a step are kept as `raw` steps with
a `reason`: unknown cards (printer control codes), data lines the program
rejects with WRONG LINE, cards the program rejects in that state (e.g. a
symmetric alpha distribution after an antisymmetric one), and cards whose
meaning depends on stale values of an earlier card (e.g. a load case
without load factor and speed). They are written back verbatim, so the
run stays identical.

## Validation

`from_json` checks in this order and reports every error with its path in
the document and, for numbers, the unit expected:

1. JSON syntax;
2. the schema, per step type (unknown fields, wrong types, missing fields);
3. card rules (title lengths, number of points, value ranges, rules of the
   card reader such as "an `end` step must be the last step", "a symmetric
   alpha distribution after an antisymmetric one is rejected", "the first
   fuselage load case needs `geometry`");
4. that every card can be written (every number fits its card field).

```
steps[0].geometry.chord[1].chord_m: "0.7" is not of type "number" [unit: m]
steps[1]: Additional properties are not allowed ('foo' was unexpected)
steps[2].type: unknown step type "alpha_distrib"; known: alpha_deviation, ...
steps[8].speed_kmh: "fast" is not of type "number" [unit: km/h (equivalent air speed)]
steps[8].title: longer than 26 characters
```

## Example

`examples/legacy/LEGACY.json` is `mulabit convert` of the public example
deck `examples/legacy/LEGACY.DAT` (a generic composite low-wing aircraft,
see `examples/legacy/SOURCES.md`). Excerpt (comments and hints omitted,
profile points shortened):

```json
{
  "format": "mulabit-input",
  "schema_version": "1.0.0",
  "encoding": "cp850",
  "line_ending": "crlf",
  "steps": [
    {
      "type": "planform",
      "title": "Legacy generisch",
      "geometry": {
        "chord": [
          { "y_m": 0.0, "chord_m": 1.28 },
          { "y_m": 3.886, "chord_m": 0.704 }
        ],
        "tip_ellipse_length_m": 0.15,
        "leading_edge": [
          { "y_m": 0.0, "x_m": 0.0 },
          { "y_m": 3.886, "x_m": 0.144 }
        ],
        "tip_ellipse_leading_edge_offset_m": 0.25,
        "profile_cm_half": -0.1
      }
    },
    {
      "type": "alpha_distribution",
      "symmetry": "symmetric",
      "points": [ { "y_m": 0.0, "alpha_deg": 0.0 }, { "y_m": 3.886, "alpha_deg": -2.0 } ]
    },
    { "type": "multhopp", "half_lift_slope_per_rad": 3.047, "neutral_point_chord_fraction": 0.25 },
    {
      "type": "mass_case",
      "total_mass_kg": 861.8,
      "non_lifting_mass_kg": 771.8,
      "stations": [ { "y_m": 0.0, "step_m": 0.2 } ],
      "shear_center": [ { "y_m": 0.0, "x_m": 0.384 }, { "y_m": 3.886, "x_m": 0.355 } ],
      "tail": {
        "cg_offset_m": 0.217, "tail_arm_m": 3.613, "tail_cm0": 0.0, "tail_chord_m": 0.479,
        "tail_area_m2": 1.206, "fuselage_neutral_point_shift_m": 0.051, "delta_alpha_h_deg": 3.52
      }
    },
    {
      "type": "load_case",
      "title": " A Manoever VA  +4.4",
      "load_factor": 4.4,
      "speed_kmh": 292.6,
      "distributions": [2],
      "ballast_marker": 0,
      "tail_correction": false
    },
    {
      "type": "profile",
      "name": "NLF(1)-0215F",
      "line_label": "NLF",
      "number": -1,
      "normal_angles": "computed",
      "points": [ { "x_pct": 100.0, "y_pct": 0.0 }, { "x_pct": 99.658, "y_pct": 0.126 } ]
    },
    {
      "type": "material",
      "name": "01 GFK-Gewebe 0/90",
      "restart_numbering": false,
      "e_spanwise_per_cm2": 2500000.0,
      "e_chordwise_per_cm2": 2500000.0,
      "shear_modulus_per_cm2": 400000.0,
      "density_g_per_cm3": 1.9,
      "sigma_allowable_per_cm2": 29600.0,
      "tau_allowable_per_cm2": 2780.0,
      "forces_in_newton": true
    },
    { "type": "shell", "number": 1, "layers": [ { "material": 5, "thickness_mm": 0.5 } ] },
    {
      "type": "partition",
      "sections": [
        { "number": 1, "shell": 1, "search_mode": 1, "chord_pct": 73.0, "offset_cm": 0.0 },
        { "number": 4, "shell": 4, "search_mode": 3, "chord_pct": 0.0, "offset_cm": 0.0 }
      ]
    },
    { "type": "wing_sections", "stations_m": [0.001, 0.201, 0.401], "summary": false, "straight_contour": false },
    { "type": "deflection", "load_cases": [] },
    { "type": "end" }
  ]
}
```

## Equivalence

Tested over every deck of the e2e list, the fixtures and the examples
(`core/tests/json_input.rs`, `cli/tests/cli_json.rs`):

* `.dat` -> JSON -> `.dat` gives the same bytes; the listing (input
  echo included) and the JSON result document are identical;
* without `dat_lines` the listing up to the input echo and the strength
  margins are identical;
* every converted document validates against the committed schema.
