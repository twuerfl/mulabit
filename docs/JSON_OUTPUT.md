# JSON output

`mulabit run --format json` writes the complete result of a card deck as one
JSON document: a stable, documented, machine-readable interface for other
programs, scripts and AI agents. The listing output (`--format listing`, the
default) is unchanged.

```
mulabit run --format json deck.dat                  # document on stdout
mulabit run --format json --output deck.json deck.dat
mulabit run --config my.toml --format json deck.dat # parameters as for the listing
mulabit schema                                      # JSON Schema on stdout (= --output-schema)
mulabit schema --output mulabit-output.schema.json
```

`run` may be omitted (`mulabit --format json deck.dat`); a deck file
literally named `run` or `schema` is given as `./run`. In JSON mode errors
go to stderr: exit code 1 if the deck or the configuration cannot be read,
2 for a wrong command line. Messages about the deck itself (unknown cards,
rejected sets, ...) are listed in `diagnostics`; the document is always
written completely, and the exit code is 3 if one of them has severity
`error` (4 with `--strict` for warnings). An insufficient margin
(`strength.governing.sufficient` false) is a result, not a failure: exit 0. Full table: docs/USAGE.md, section
"Exit codes".

## Contract

* **Schema:** [`schema/mulabit-output.schema.json`](schema/mulabit-output.schema.json)
  (JSON Schema draft 2020-12, generated from the output types with
  `schemars`; `mulabit schema` prints the same file). Every property is
  required: the document always contains every field, optional values as
  `null`. A test keeps the committed file equal to the generated one and
  validates the documents of all example and fixture decks against it.
* **Version:** `schema_version` (semantic versioning, currently `1.0.0`).
  New fields raise the minor version; renamed or removed fields or a changed
  meaning raise the major version.
* **LIMIT loads:** all forces, moments, stresses and shear flows are limit
  loads (`load_basis` is always `"limit"`). The SCHI allowables are design
  allowables without a safety factor. The safety factor j is applied only
  in `strength`: RF = 1 / (j J), MoS = RF - 1, J = utilization at limit load.
* **Units in the names:** `_m`, `_cm`, `_mm`, `_m2`, `_kg`, `_kg_per_m`,
  `_n` (newton), `_n_m`, `_n_per_cm`, `_n_per_cm2`, `_n_cm2` (stiffness),
  `_pa`, `_kmh`, `_m_per_s`, `_deg`, `_per_rad`, `_pct`. Names without a
  unit suffix are dimensionless (coefficients, ratios, factors, indices).
* **Coordinates:** span stations y from the root (right wing); fuselage
  stations x; cross-section coordinates in cm with the origin at the
  profile nose, x aft along the chord, y up.
* **Numbering:** `card_line` is the 1-based line of the deck. Load-case
  numbers are those of the listing (`LASTFALL k`); a new UMR card restarts
  them at 1. Station indices `station` are 1-based; `section_index` /
  `index` point into the `sections` array (0-based).
* **Non-finite numbers** are written as `null`. Where this can happen the
  schema says what `null` means (e.g. `rf: null` = infinite reserve factor
  at J = 0, unloaded).
* **Not evaluated** is `null`, never a fake 0: `utilization` /
  `max_utilization` / `utilization_start/end`, `rf`/`mos` and `sufficient`
  of segments or stations without allowable stresses (SCHI without
  SIGMA/TAU), `shear_centre_x_cm`/`_y_cm` when the reference shear force is
  0, `mass_centre_x_cm`/`_y_cm` and `radius_of_gyration_cm` of a completely
  massless section (every shell of density 0; mass 0). A degenerate
  section (bending-stiffness determinant <= 0, singular
  Bredt cell system, GJ <= 0) is a station error (`computed: false`), not a
  solution with NaN.
* **Deterministic:** objects keep a fixed key order, arrays keep the listing
  order; the same deck and parameters give byte-identical output.
* Texts (titles, diagnostics) are decoded from the deck's character set
  (CP850 or UTF-8). Diagnostic messages are German.

## Top level

| Field | Content |
|---|---|
| `schema_version` | version of this format |
| `program` | `name` ("mulabit"), `version`, `description` |
| `input` | `file`, `encoding` (`cp850`/`utf-8`), `line_ending`, `line_count`, `parameters` (air density used, altitude, g, xi_NP, regulation profile, `safety_factor`, `margin_kind`, connector laminate and numerics by their TOML keys) |
| `load_basis` | always `"limit"` |
| `diagnostics[]` | `line`, `severity` (`info`/`warning`/`error`), `kind`, `message` |
| `geometry` | wing title, b/2, S, aspect ratio, `planform` (chord and leading-edge polygons, elliptic tip), shear-centre line, neutral point, output stations, ballast; `null` without UMR |
| `distributions[]` | per MLTH card: distributions with `number`, `symmetry`, `lift_coefficient`, and per Multhopp station `y_m`, `chord_m`, `alpha_deg`, `gamma`, `induced_alpha_deg`, `local_lift_coefficient` |
| `load_cases[]` | per load case: `number`, `card_line`, `kind` (`last`, `neutral_point`, `lfs`, `lako`), `title`, `load_factor`, `speed_kmh`, `dynamic_pressure_pa`, `mass_kg`, CA values, CG, and `stations[]` with `y_m`, `shear_force_n`, `bending_moment_n_m`, `torsion_moment_n_m`, chord, local CA |
| `regulation_envelopes[]` | per LFS card: regulation, V_S, V_S0, V_F, V_A, V_D, mass ratio, gust factors, `speeds[]` (`v_index`, `name`, `speed_kmh`) and `gust_load_factors[]` (`case_code`, `name`, `gust_speed_m_per_s`, `load_factor`) |
| `lstb[]` | per LSTB card: tail data, neutral points [% T(ERS)], `rows[]` with the elevator deflection per n = 1 load case |
| `section_loads` | wing cut loads handed to the cross section: `stations[]` (envelope = signed value of largest magnitude with its load case) and `load_cases[]` (cut loads per load case) |
| `sections[]` | per STRT station (RUMP: vertical and horizontal run): position, chord, envelope `loads`, `load_case_loads[]`, homogenized `shells[]` with layers, `computed`, `error`, and `solution` |
| `strength` | `safety_factor`, `margin_kind`, `formula`, `stations[]`, `governing` (smallest margin), `stations_not_computed`, `segments_without_allowables` |
| `deflections[]` | per BIEG card: design load cases, `missing_station`, per load case `stations[]` with `slope`, `deflection_cm`, `twist_deg` |
| `summaries[]` | per summary (STRT/RUMP with negative last value): total mass, `envelope_rows[]` (OLD SUMMARY), `stations[]` (CROSS SECTION SUMMARY) |
| `fuselage` | `load_cases[]` (RULA cards), `section_loads` (axis `fuselage`), `stations[]` (RUMP cards with contour and the indices of their two section runs) |

### `sections[].solution`

Stiffnesses and properties: `axial_stiffness_n` (EA), `centroid_x_cm`,
`centroid_y_cm`, `bending_stiffness_chord_axis_n_cm2` (flap-wise EI),
`bending_stiffness_vertical_axis_n_cm2` (chord-wise EI),
`bending_stiffness_product_n_cm2`, `principal_axis_angle_deg`,
`principal_bending_stiffness_1_n_cm2`/`_2_n_cm2`,
`torsional_stiffness_n_cm2` (GJ), `shear_stiffness_vertical_n` /
`shear_stiffness_horizontal_n` (transverse shear stiffness kGA [N] of a
unit shear force through the shear centre, 1/∫q² ds/(Gt); null = not
evaluable; docs/MODES.md), `mass_kg_per_m`, mass centre, radius of
gyration, `shear_centre_x_cm`/`_y_cm`, neutral axis.

Stresses: `segments[]` (cell, zone, laminate, end points in cm, thickness,
normal stress `sigma_start/end_n_per_cm2`, shear stresses, shear flows
`shear_flow_start/end_n_per_cm`, `torsion_flow_n_per_cm`, utilization at
start and end with its load case, `utilization_between` with
`load_case_between` at the contour points between them where it exceeds both
ends), `cells[]` (area, torsion and closing
flow), extreme-fibre stresses, `design_load_cases[]` (J, JN, JT per load
case), `max_utilization` and `governing_load_case`. The segment stresses
belong to the envelope loads of the station (`loads`); the utilizations are
the largest over all load cases.

### `strength.stations[]`

`section_index`, `card_line`, `axis` (`span` or `fuselage`), `position_m`,
`utilization` (J), `governing_load_case`, `sufficient`, and **either** `rf`
**or** `mos` according to `margin_kind` (`[strength] margin` in the TOML
configuration) -- never both. A RUMP card's two runs give one entry (the
larger J).

## Example

Excerpts from `examples/legacy/LEGACY.DAT` (public example deck, default
parameters; numbers shortened here to 6 digits, arrays cut):

```json
{
  "schema_version": "1.0.0",
  "program": {
    "name": "mulabit",
    "version": "0.1.0",
    "description": "MULABIT: wing loads and cross-section strength"
  },
  "input": {
    "file": "examples/legacy/LEGACY.DAT",
    "encoding": "cp850",
    "line_ending": "crlf",
    "line_count": 217,
    "parameters": {
      "air_density_kg_per_m3": 1.225,
      "altitude_m": 0.0,
      "air_density_override_kg_per_m3": null,
      "gravity_m_per_s2": 9.80665,
      "neutral_point_chord_fraction": 0.26,
      "neutral_point_case_cm": -0.1,
      "regulation_profile": "auto",
      "safety_factor": 1.5,
      "margin_kind": "rf",
      "connector": { "...": "..." },
      "numerics": { "strip_step": 0.02, "...": "..." }
    }
  },
  "load_basis": "limit",
  "diagnostics": [],
  "...": "..."
}
```

A load case (`load_cases[1]`):

```json
{
  "number": 2,
  "card_line": 90,
  "kind": "last",
  "title": "A Manoever VA  +4.4",
  "load_factor": 4.4,
  "card_load_factor": 4.4,
  "speed_kmh": 292.6,
  "dynamic_pressure_pa": 4046.22,
  "mass_kg": 861.8,
  "non_lifting_mass_kg": 771.8,
  "ballast_kg": 0.0,
  "lift_coefficient_wing": 1.19907,
  "lift_coefficient_total": 1.19907,
  "flap_alpha_deg": -0.868962,
  "cg_pct_ref_chord": 9.97729,
  "root_torsion_moment_first_pass_n_m": -517.102,
  "distribution_numbers": [2],
  "stations": [
    {
      "y_m": 0.0,
      "shear_force_n": 16645.6,
      "bending_moment_n_m": 27629.3,
      "torsion_moment_n_m": -517.102,
      "chord_m": 1.28,
      "cg_chord_fraction": 0.3,
      "pitching_moment_coefficient": -0.1,
      "local_lift_coefficient": 1.21397,
      "x_factor": 1.0
    }
  ]
}
```

Strength (`strength`, first station):

```json
{
  "safety_factor": 1.5,
  "margin_kind": "rf",
  "formula": "RF = allowable / (j * limit stress) = 1 / (j * J)",
  "stations": [
    {
      "section_index": 0,
      "card_line": 209,
      "axis": "span",
      "position_m": 0.0,
      "utilization": 0.492267,
      "governing_load_case": 11,
      "sufficient": true,
      "rf": 1.35428
    }
  ],
  "governing": { "section_index": 0, "...": "...", "rf": 1.35428 },
  "stations_not_computed": 0,
  "segments_without_allowables": 0
}
```

Root section properties (`sections[0].solution`, scalar fields):

```json
{
  "axial_stiffness_n": 233181000.0,
  "centroid_x_cm": 39.1475,
  "centroid_y_cm": 4.6757,
  "bending_stiffness_chord_axis_n_cm2": 16957900000.0,
  "bending_stiffness_vertical_axis_n_cm2": 27744700000.0,
  "bending_stiffness_product_n_cm2": 666464000.0,
  "principal_axis_angle_deg": 3.52216,
  "torsional_stiffness_n_cm2": 3563630000.0,
  "mass_kg_per_m": 8.06616,
  "shear_centre_x_cm": 37.8529,
  "shear_centre_y_cm": 4.6446,
  "max_utilization": 0.492267,
  "governing_load_case": 11,
  "...": "..."
}
```

## Reading the document

Python:

```python
import json, subprocess
doc = json.loads(subprocess.run(
    ["mulabit", "run", "--format", "json", "deck.dat"],
    capture_output=True, check=True).stdout)
root_mb = max(case["stations"][0]["bending_moment_n_m"] for case in doc["load_cases"])
kind = doc["strength"]["margin_kind"]            # "rf" or "mos"
worst = doc["strength"]["governing"]             # None if nothing is loaded
print(root_mb, kind, worst and worst[kind])
```

Rust: `mulabit_core::output::json::build(&results, &context)` gives the same
document as typed values (`Output`), `json::to_string` the text and
`json::schema()` the schema.
