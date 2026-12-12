# Single card decks

A deck covers one component. For an aircraft use a project file
(`project.md`); it generates its decks. Decks are the right tool for a
single wing with explicit load cases and for existing `.dat` files.
Cards, order and units: `input-model.md`; result fields:
`output-fields.md`; traps: `pitfalls.md`.

## Helper script

`scripts/mulabit_summary.py` (stdlib Python) runs a deck (or reads a result
document) and prints diagnostics, root loads, governing RF/MoS, structure
mass, tip deflection; with two files it compares B against A.

```bash
H=skills/mulabit/scripts/mulabit_summary.py
python3 $H examples/legacy/LEGACY.DAT --cases --stations   # summary
python3 $H a.json b.json --cases --stations                # compare (B - A)
python3 $H deck.dat --config my.toml --json --strict       # JSON summary; exit 3 on error diagnostics
```

Comparison matches load cases and stations by index: use it for variants of
the same deck structure.

## Run a deck, extract root MB and minimum RF

```bash
$M run --format json -o /tmp/legacy.json examples/legacy/LEGACY.DAT
python3 - <<'EOF'
import json
d = json.load(open("/tmp/legacy.json"))
assert not [x for x in d["diagnostics"] if x["severity"] == "error"], d["diagnostics"]
mb = max(d["load_cases"], key=lambda c: abs(c["stations"][0]["bending_moment_n_m"]))
print("root MB", mb["stations"][0]["bending_moment_n_m"], "N m, LC", mb["number"], mb["title"].strip())
g, k = d["strength"]["governing"], d["strength"]["margin_kind"]
print(k, g[k], "J", g["utilization"], "at", g["position_m"], "m, LC", g["governing_load_case"])
EOF
```

Expected (default config): root MB 28531 N m (LC 5, gust +15 m/s at VC),
min RF 1.354 (J 0.492) at y = 0, LC 11 (roll at VD). `stations[0]` is the root (y = 0);
the envelope per station with its load case is in
`section_loads.stations[]`. jq is not installed here; use Python.

## Create a variant and compare

```bash
mkdir -p /tmp/var && $M convert examples/legacy/LEGACY.DAT /tmp/var/base.json
python3 - <<'EOF'
import json
d = json.load(open("/tmp/var/base.json"))
mc = [s for s in d["steps"] if s["type"] == "mass_case"][0]      # mass case A
wing = mc["total_mass_kg"] - mc["non_lifting_mass_kg"]           # keep wing mass
mc["total_mass_kg"] = round(mc["total_mass_kg"] * 1.10, 3)
mc["non_lifting_mass_kg"] = round(mc["total_mass_kg"] - wing, 3)
mc.pop("dat_lines", None)          # edited step: drop the formatting hint
json.dump(d, open("/tmp/var/m110.json", "w"), indent=1, ensure_ascii=False)
EOF
$M convert /tmp/var/m110.json /tmp/var/m110.dat   # validates (exit 1 + path/unit on error)
diff <(iconv -f cp850 examples/legacy/LEGACY.DAT) <(iconv -f cp850 /tmp/var/m110.dat) || true  # only LADA differs
python3 skills/mulabit/scripts/mulabit_summary.py examples/legacy/LEGACY.DAT /tmp/var/m110.json --cases --stations
```

Result (+10 % on G_ges of mass case A, wing mass fixed): root MB of the
governing case 28531 -> 31834 N m (+11.6 %), cases of mass case B
unchanged, governing RF 1.354 -> 1.330 (-1.8 %; J is dominated by torsion
in the roll case, which barely depends on mass), tip deflection 8.94 ->
10.00 cm. The diff shows the edited LADA written canonically: all three
sets on one line separated by double blanks, set 3 with its seven tail
words (`0.217 3.613 0 0.479 1.206 0.051` + `F` continuation `3.52`) --
same computation, and a good way to see what the program really reads. Typical edits: `load_case.load_factor`/`speed_kmh`,
`shell.layers[i].thickness_mm`, `linear_distributions` values (thickness
tables in mm), `material.sigma_allowable_per_cm2`. Step order is meaning:
find steps by `type` and position, do not reorder. Alternatively edit the
`.dat` directly (keep CP850/CRLF and the columns, see pitfalls).

## New deck from scratch

Start from `templates/minimal-wing.json` (planform, one twist distribution,
MLTH, mass case, one load case, end -- loads only) and add steps in card
order; for a full wing with cross section copy the structure of
`examples/legacy/LEGACY.json` (profile, materials, linear distributions,
shells, webs, partition, wing sections, deflection). Field-by-field
guide, required order and units: `input-model.md`; schema:
`$M schema --input`. Run `$M convert new.json new.dat` to validate and
inspect the generated cards, then `$M run --format json new.json`.

## Pitfalls in short (`pitfalls.md` before writing cards)

- `.dat`: CP850 + CRLF, fixed columns for names/titles, free
  DLFF numbers after them; a **double blank ends a set** (numbers after it
  that no further set reads are ignored; warning `ignored_numbers`), `F`
  continues a set on the next line, a `C`
  comment line directly after an `F` line is read as data.
- Card order is a state machine (UMR -> ALS/ALA -> MLTH -> LADA -> LAST ...).
- Units per field: m, kg, km/h EAS, deg; SCHI moduli/allowables in kgf/cm^2
  (kp) unless the first SCHI has ` N` (then N/cm^2); output always N.
- MLTH word 2 (xi_NP) overrides `[model] xi_np`.
- LFS/LAKO are sailplane/motor-glider regulations (LBA 1966/1973): for
  powered aircraft write explicit LAST load cases (as LEGACY.DAT does).
- Alpha distributions per planform (incl. the program's own no. 1 and the
  roll distribution): keep <= 15 (at most 14 ALS); MULABIT warns from the 16th, rejects beyond 20. Split
  larger sets with UMRA (`planform_change`).
- BIEG needs a computed section at every LADA station from the root; not
  allowed for fuselage decks.
