# Input model: cards and JSON steps

A deck is a sequence of cards (`.dat`) or steps (JSON input, `"format":
"mulabit-input"`). One step = one card; the order is the processing order.
Authoritative details: `docs/JSON_INPUT.md`, `docs/CARDS.md` (manual page
per card), the schema (`mulabit schema --input`, every field has a
description with unit), and the commented example decks in
`examples/legacy/*.DAT` (every card is explained in `C` comments).

## Order (state machine)

Wing / tail deck:

```
UMR  planform                 starts a wing; resets load-case numbers, distributions, envelopes
ALS* symmetric alpha distr.   numbers 2, 3, ... (no. 1 = program's own basic distribution)
ALA* antisymmetric distr.     the roll distribution is inserted automatically before the first ALA
                              (LEGACY: ALS 2, ALS 3, roll 4, ALA 5, ALA 6); ALS after ALA is rejected
[ABW]                         alpha deviation (rare)
MLTH                          solves Multhopp for all distributions defined so far
LADA                          first one: masses, output stations, shear-centre line, tail data;
                              computes the neutral-point case (= load case 1)
[BALL]                        ballast (e.g. fuel) mass/length; used by LAST with ballast marker 1
LAST*                         explicit load case, computed immediately
[LADA LAST* ...]              later LADA: only masses (+ tail data) change; stations/SMP stay
[LAKO LFS]                    regulation envelope (sailplanes only)
[LSTB]                        longitudinal stability (needs LAST cases with tail correction)
[UMRA ...]                    planform change: numbering continues, envelopes kept (e.g. > 14 ALS)
PROF SCHI* LIVT* SCHA* STEG* EINT*   cross-section definition
STRT*                         sections to compute (uses the envelopes of all cases so far)
[BIEG]                        deflection / twist
ENDE
```

Fuselage deck (`examples/legacy/LEGACY_RUMPF.DAT`): `SCHI* SCHA* STEG
EINT RULA* RUMP* ENDE` -- no UMR needed; the first RULA carries the
half-width table a(x) and the cut positions; each RULA = 2 load cases
(vertical, horizontal); RUMP = one section (egg/ellipse contour). No BIEG.

## `.dat` card syntax

- Card name in columns 1-4 (`C` + anything = comment; `LAST`, `UMR `,
  ...). Text fields are fixed columns; numeric data are DLFF free format.
- DLFF: words separated by one blank or comma; **two blanks (or `, `) end
  a set**; a word containing `F` continues the set on the next line
  (column 1). The next set of the same card starts after the double blank
  or on the next line.
- Columns per card (1-based):

| card | fixed part | DLFF sets |
|---|---|---|
| `UMR`/`UMRA` | title 5-20 | from 21: (1) chord polygon y,t ... [+ tip-ellipse length]; (2) leading edge y,x ... [+ ellipse LE share]; (3) cm (number or y,cm pairs). Column 21 blank = title only |
| `ALS`/`ALA` | - | from 5: y,alpha[deg] pairs ..., optional odd last word = -(dcm/dalpha) per deg |
| `MLTH` | sweep [deg] from col 21 | from 5: c = (dca/dalpha)/2 [1/rad], xi_NP |
| `LADA` | - | from 5: (1) G_ges G_ntr [kg] y0 step [m] ...; (2) shear-centre y,x ...; (3) tail data dx_S L_H c_mL t_mL F_L dx_NR dalpha_H |
| `BALL` | - | from 5: (1) y, mass/length [kg/m] ...; (2) ballast CG y,x ... |
| `LAST` | title 5-30 | from 31: n V[km/h EAS] distribution numbers ... ballast marker; non-empty 2nd set (`  1`) = tail correction (n = total load factor) |
| `PROF` | name 6-..., data lines: label 1-6, line no. 7-8 (-1 on the 1st line = compute normals) | 4 x,y [% chord] pairs per line from col 9, TE -> upper -> nose -> lower -> TE |
| `SCHI` | name 6-40, `1` in col 5 restarts numbering | from 41: E_span E_chord G rho[g/cm3] sigma_allow tau_allow; `  N` after the values (first SCHI only) = N/cm^2, else kgf/cm^2 |
| `LIVT` | - | y, value pairs (e.g. thickness in mm); referenced as negative thickness in SCHA |
| `SCHA` | - | shell no., then material,thickness[mm] pairs outside -> inside (thickness < 0 = LIVT number) |
| `STEG` | - | web no. (last one negative), shell, x_upper [% chord], offset [cm], x_lower, offset; `STEG 0` = no webs |
| `EINT` | - | groups: section no., shell, search mode (1 upper, 2 lower, 3 LE), x [% chord], offset [cm] |
| `STRT` | options `*T`/`*TN`, `*Q` | span positions [m]; each maps to the next lower LADA station (use 0.001, 0.201 ... to hit 0, 0.2 safely); a negative last value prints summaries |
| `BIEG` | - | load-case numbers; empty = all design load cases |
| `RULA` | title 6-40 | from 41: F_V F_H M_D x_FV [x_FH] (kgf, kgf m, m); first card also a(x) pairs and cut positions; `  N` = newton |
| `RUMP` | options `*T`, `*Q`, `*P` | from 7: x a b s b' s' [m]; s' < 0 = fuselage summary |
| `ENDE` | `ENDE  *PN` (star from col 7) suppresses the input echo | - |

## JSON input specifics

```json
{ "format": "mulabit-input", "schema_version": "1.0.0",
  "encoding": "cp850", "line_ending": "crlf", "steps": [ ... ] }
```

- Step `type` <-> card: `planform` UMR, `planform_change` UMRA,
  `alpha_distribution` ALS/ALA (`symmetry`), `multhopp` MLTH,
  `alpha_deviation` ABW, `mass_case` LADA, `ballast` BALL, `load_case`
  LAST, `load_case_collective` LAKO, `regulation_envelope` LFS,
  `longitudinal_stability` LSTB, `profile` PROF, `material` SCHI,
  `linear_distributions` LIVT, `shell` SCHA, `webs` STEG, `partition`
  EINT, `wing_sections` STRT, `deflection` BIEG, `fuselage_load_case`
  RULA, `fuselage_section` RUMP, `end` ENDE, `raw` (verbatim lines the
  converter could not model; keep them).
- Units are in the field names (`_m`, `_kg`, `_kmh`, `_deg`, `_per_rad`,
  `_pct`, `_cm`, `_mm`, `_g_per_cm3`, `_per_cm2` = force unit of the
  material per cm^2).
- Unknown fields are errors; omitted optional fields = program default.
- `load_case.title` is card columns 5-30: the converter keeps a leading
  blank (`" A Manoever VA  +4.4"`); max 26 characters.
- `load_case.distributions`: alpha distribution numbers (2 = first ALS).
  `ballast_marker` 0/1. `tail_correction` true = LAST with 2nd set.
- `comment`: list of lines written as `C ...` before the card.
- `dat_lines`: card text of the source deck kept by `convert` for a byte-identical
  round trip; it is ignored automatically once the step's values change,
  removing it after an edit is cleaner.
- Validate: `mulabit convert deck.json deck.dat` (exit 1 with
  `steps[i].field: ... [unit: ...]` messages); then inspect `deck.dat`.

## Templates

- `templates/minimal-wing.json` -- loads only (6 steps). Tested: 2 load
  cases (NP case + LAST), root MB 26011 N m, no diagnostics.
- `examples/legacy/LEGACY.json` -- full wing incl. cross section, BIEG
  (convert of `LEGACY.DAT`).
- `examples/legacy/LEGACY_HLW.json` -- horizontal tail, two UMR/UMRA blocks.
- `examples/legacy/LEGACY_RUMPF.json`, `LEGACY_RUMPF_VORN.json` -- fuselage.

Checklist for a new deck: chord/leading-edge polygons share the same
y range (0 .. b/2); LADA stations start at 0 and cover b/2; the shear
centre line has >= 2 points; every LAST references existing distribution
numbers; allowables are design values without j; STRT positions are at or
just above LADA stations; first SCHI decides kgf vs N.
