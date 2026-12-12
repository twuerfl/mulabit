# Result JSON (`mulabit run --format json`)

Schema: `docs/schema/mulabit-output.schema.json` (`mulabit schema`), prose:
`docs/JSON_OUTPUT.md`. Every property is always present; missing values are
`null` (also non-finite numbers, e.g. `rf: null` = infinite RF, J = 0).
Units are in the names (`_n`, `_n_m`, `_n_per_cm2`, `_n_cm2` stiffness,
`_m`, `_cm`, `_kmh`, `_deg`, ...); forces are always N, even for kgf decks.
Key order and array order are deterministic (diff-friendly).

## Top level

| path | content |
|---|---|
| `input.file`, `input.encoding`, `input.line_ending` | deck read |
| `input.parameters` | effective parameters: `air_density_kg_per_m3`, `altitude_m`, `neutral_point_chord_fraction`, `regulation_profile`, `safety_factor`, `margin_kind`, `numerics` ... |
| `load_basis` | always `"limit"` |
| `diagnostics[]` | `line`, `severity`, `kind`, `message` (German) |
| `geometry` | wing title, `half_span_m`, `area_m2`, `aspect_ratio`, planform polygons, shear-centre line; `null` without UMR |
| `distributions[]` | per MLTH: per distribution and Multhopp station `gamma`, `local_lift_coefficient`, `induced_alpha_deg` |
| `load_cases[]` | wing load cases (below) |
| `regulation_envelopes[]` | LFS: V_S, V_A, V_D ..., gust load factors |
| `lstb[]` | neutral points, `rows[]` elevator deflection per n = 1 case |
| `section_loads.stations[]` | envelope per LADA station: signed extreme `shear_force_n`, `bending_moment_n_m`, `torsion_moment_n_m` each with its `*_load_case` |
| `section_loads.load_cases[]` | `load_case`, `stations[]` (`position_m`, Q, MB, MD) |
| `sections[]` | cross sections (one per STRT station; RUMP gives two runs) |
| `strength` | margins (below) |
| `deflections[]` | BIEG: `design_load_cases`, `missing_station`, `load_cases[].stations[]` (`y_m`, `slope`, `deflection_cm`, `twist_deg`) |
| `summaries[]` | `total_mass_kg` (structure of one side), `envelope_rows[]`, `stations[]` |
| `fuselage` | `load_cases[]` (RULA: `force_vertical_n`, `force_horizontal_n`, `torsion_moment_n_m`, `load_case_vertical/_horizontal`), `section_loads` (axis fuselage), `stations[]` (RUMP contour) |

## `load_cases[i]`

`number` (listing numbering, restarts at 1 after UMR), `card_line`, `kind`
(`neutral_point`, `last`, `lfs`, `lako`), `title` (may start with a blank),
`load_factor` (effective n; with tail correction it differs from
`card_load_factor`), `speed_kmh`, `dynamic_pressure_pa`, `mass_kg` (incl.
ballast), `non_lifting_mass_kg`, `ballast_kg`, `lift_coefficient_wing`,
`cg_pct_ref_chord`, `distribution_numbers`, and `stations[]`:
`y_m` (0 = root), `shear_force_n`, `bending_moment_n_m`,
`torsion_moment_n_m`, `chord_m`, `local_lift_coefficient`, `x_factor`.

## `sections[i]`

`index`, `card_line`, `axis` (`span`/`fuselage`), `position_m` (LADA
station actually used), `card_value_m`, `chord_m`, `computed`, `error`,
`loads` (envelope used for the printed stresses; torsion sign follows the
section convention -- compare magnitudes with `section_loads`),
`load_case_loads[]`, `shells[]`, and `solution`:
`axial_stiffness_n` (EA), `bending_stiffness_chord_axis_n_cm2` (flap-wise
EI), `bending_stiffness_vertical_axis_n_cm2` (chord-wise EI),
`torsional_stiffness_n_cm2` (GJ), `mass_kg_per_m`, `shear_centre_x_cm`,
`centroid_x_cm`, extreme-fibre stresses, `segments[]` (sigma, tau, shear
flows, utilization at start/end), `cells[]`, `design_load_cases[]` (J, JN,
JT per case), `max_utilization` (J), `governing_load_case`,
`limit_exceeded`. Cross-section coordinates in cm from the profile nose.

## `strength`

`safety_factor`, `margin_kind` (`rf`|`mos`), `formula`,
`stations[]` {`section_index`, `card_line`, `axis`, `position_m`,
`utilization` (J), `governing_load_case`, `sufficient`, and `rf` **or**
`mos`}, `governing` (station with the smallest margin, or `null`),
`stations_not_computed`, `segments_without_allowables`.
Read the margin generically: `g[d["strength"]["margin_kind"]]`.

## Snippets (Python; jq may be missing)

```python
import json; d = json.load(open("result.json"))
errs = [x for x in d["diagnostics"] if x["severity"] == "error"]
# root loads of every case
for c in d["load_cases"]:
    r = c["stations"][0]; print(c["number"], c["title"].strip(), r["bending_moment_n_m"])
# envelope at the root with governing cases
e = d["section_loads"]["stations"][0]
print(e["bending_moment_n_m"], e["bending_moment_load_case"])
# MB distribution of one case
lc5 = next(c for c in d["load_cases"] if c["number"] == 5)
print([(s["y_m"], s["bending_moment_n_m"]) for s in lc5["stations"]])
# margins per station
k = d["strength"]["margin_kind"]
print([(s["position_m"], s[k], s["governing_load_case"]) for s in d["strength"]["stations"]])
# root stiffness
sol = d["sections"][0]["solution"]; print(sol["bending_stiffness_chord_axis_n_cm2"], sol["torsional_stiffness_n_cm2"])
```

Load-case title lookup for a number: `{c["number"]: c["title"].strip() for c in d["load_cases"]}`
(fuselage: `fuselage.load_cases[]` with `load_case_vertical` /
`load_case_horizontal`).
