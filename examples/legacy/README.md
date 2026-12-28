# Example LEGACY – generic composite low-wing aircraft

`LEGACY.DAT` is a publishable example data set for MULABIT: a generic
two-seat low-wing aircraft of composite construction, **based on public
data of the Lancair Legacy** (manufacturer's data sheet, Pilot's Operating
Handbook 2008). All unpublished quantities (planform, airfoil, structure,
laminates, load assumptions) are our own plausible assumptions; every number
is backed by a source or a justification in `SOURCES.md`.

> **Not a manufacturer's data set, not a strength substantiation.** The deck
> only serves to demonstrate the program. Do not use it for certification,
> construction, repair or operation of an aircraft. "Lancair" and "Legacy"
> are names of the manufacturer; this example is not affiliated with it.

![MULABIT GUI, project view: side, front and top view, smallest reserve factor per component, consistency checks of the Legacy example](gui_project.png)

Project view of the GUI with `LEGACY_PROJECT.json`: RF at limit loads with
the factor 1.5 in the evaluation, smallest value of strength and stability.

## Contents

| File | Contents |
|---|---|
| `LEGACY.DAT` | input (CP850, CRLF, fixed columns), every card explained with a `C` comment |
| `LEGACY.json` (and `LEGACY_HLW.json`, `LEGACY_RUMPF.json`, `LEGACY_RUMPF_VORN.json`) | the same deck as JSON input (`mulabit convert LEGACY.DAT LEGACY.json`, see `docs/JSON_INPUT.md`); `mulabit run LEGACY.json` computes identically |
| `LEGACY_PROJECT.json` | the whole aircraft as one project (`docs/PROJECT.md`): every quantity entered once, components placed in global axes; the load cases are generated from CS/FAR 23 (`"source": "regulation"`, docs/PROJECT.md "Load generation"); `mulabit project build` writes the five decks (with the vertical-tail deck `LEGACY_SLW`; fin structure an assumption, SOURCES.md "Vertical tail structure"), `mulabit project run` computes them, and the GUI shows the three-view |
| `LEGACY_PROJECT_EXPLICIT.json` | the same project with the explicit load cases of the hand calculation (SOURCES.md); regenerates the four committed decks card by card |
| `LEGACY_PROJECT_FOWLER.json` | the project with the flap as a Fowler flap extended to 20°: between the flap stations the NLF(1)-0215F is split into main element and flap (airfoil "NLF(1)-0215F Fowler 20°", docs/PROJECT.md "Split airfoils"); the flap cases take effective angle 9.58° and −dcm/dα 0.0303 per degree from the polar of the split section (`mulabit project sections`, RustFoil 1db9bf5, Re 4.5 · 10⁶ at VF). The flap runs on two tracks; in the extended cases its load enters the wing at the flap leading edge in the extended position (x/c = 0.88). Geometry assumptions: SOURCES.md "Fowler flap" |
| `SOURCES.md` | data with sources, assumptions with justification, derivation of the load factors and material values |

The comments in the decks (and their echo in the listings and in the
`.json` files) are in English; card data such as load-case
titles and layer names keep their original German text.
The decks are written by generator scripts (not part of the repository).

The deck contains:

* **Planform** (`UMR`): b = 7.77 m, S = 7.66 m², trapezoid with taper ratio
  0.55 and elliptical wing tip; `cm` = −0.10.
* **Angle-of-attack distributions**: washout −2° (`ALS` 2), camber flap 30°
  (`ALS` 3), aileron full and 1/3 (`ALA` 5, 6); `MLTH` with
  dc_a/dα = 0.97 · 2π.
* **Masses** (`LADA`, `BALL`): A = maximum zero-fuel mass 861.8 kg,
  B = take-off mass 998 kg with 174.4 kg of fuel in the wing tank as ballast.
* **18 load cases** (`LAST`) per FAR/CS 23, utility category: manoeuvre
  +4.4/−2.2, gusts 15.2 m/s at VC and 7.6 m/s at VD, flaps +2.0 at VF,
  rolling with 2/3 n at VA and VD (limit loads), plus two trim cases n = 1
  with tail correction for longitudinal stability (`LSTB`). The program's
  LFS/LAKO envelopes (sailplane airworthiness codes LFS/LFSM) do not suit a
  powered aircraft and are not used.
* **Cross section**: airfoil NASA NLF(1)-0215F (`PROF` format 2, public
  domain), five layers (`SCHI` in newton: GFRP 0/90 and ±45, CFRP UD, PVC
  foam, non-structural skin; allowable = design allowable without factor of
  safety = ultimate strength / (1.25 environment · 1.15 scatter)), spar cap
  and spar web with linear thicknesses (`LIVT`), six shells (`SCHA`), spar
  web at 30 %, rear web at 72 % (`STEG`), contour segmentation (`EINT`),
  20 cuts (`STRT`, one with `*T`, last value negative → summaries) and
  `BIEG` (deflection curve and twist of the design load cases).

## Structure of the project

Zone mass of the whole aircraft, both halves and adhesive included: **51.01 kg**
(lay-ups of `LEGACY_PROJECT.json`, sized by `mulabit project optimize`, two
fuselage zones improved by hand, 2026-12-28). All checks hold. Smallest margins (RF at limit loads with the factor
1.5, smaller of room temperature dry and 80 °C wet):

| | RF | Check |
|---|---|---|
| strength | 1.116 | section strength, carry-through at the main spar frame, gust n = +4.95 |
| stability | 1.002 | panel buckling, spar cap of the horizontal tail at 0.50 m, gust at VD |
| damage tolerance | 1.000 | skin of the carry-through, gust n = +4.95 |

Margins and lay-ups per component: `SOURCES.md`, section "Tested materials and
present lay-ups".

## Results of the deck `LEGACY.DAT` (original parameters)

| Quantity | Value |
|---|---|
| maximum root bending moment | 28.5 kN m (load case 5, gust +15 m/s at VC, 861.8 kg) |
| root shear force | 17.5 kN |
| maximum utilization J under limit load (listing: `MAXIMUM SAFETY FACTOR`) | 0.499 at the root (load case 11, rolling at VD; torsion in the shell), decreasing outboard |
| smallest reserve factor RF = 1/(j J), j = 1.5 | 1.335 at the root (MoS = 0.335); y ≤ 2.2 m: 1.34 … 1.78 (load case 11), y = 2.4 … 3.4 m: 1.91 … 5.97, tip > 12 |
| mass of shell + spar + webs (`TOTAL MASS`, one side) | 20.8 kg |
| tip deflection | 8.9 cm (load case 5) |
| tip twist | −3.4° (load case 11) |

J is the ratio stress / allowable stress under **limit load** (the listing
calls it `MAXIMUM SAFETY FACTOR`). The allowable stresses are design
allowables without factor of safety; MULABIT applies j = 1.5 only in the
evaluation (`[strength] j`, `margin = "rf" | "mos"`, see
`docs/PARAMETERS.md`): RF = 1/(j J) ≥ 1 means sufficient strength. The
command line prints RF (or MoS) per station in a separate block after the
listing, the GUI in the overview and the cross section.

## Running

Command line (from `mulabit/`):

    cargo run --release -p mulabit-cli -- examples/legacy/LEGACY.DAT

The default air density is ISA sea level (1.225 kg/m³). The result tables
here hold for 1.2454 kg/m³ (`[model] rho_override`): with the default Q and
MB differ by up to about 1 %, MD by up to about 3 %.

GUI:

    cargo run --release -p mulabit-gui -- examples/legacy/LEGACY.DAT
    cargo run --release -p mulabit-gui -- examples/legacy/LEGACY_PROJECT.json

Screenshots of all views without a window:

    cargo run --release -p mulabit-gui --example screenshots -- <target_dir> \
        --deck examples/legacy/LEGACY.DAT

## Horizontal tail and fuselage

Three further decks for the same generic aircraft (data, assumptions and
load derivation: `SOURCES.md`, section "Horizontal tail and fuselage"):

| File | Contents |
|---|---|
| `LEGACY_HLW.DAT` | horizontal tail: b_H = 2.56 m (POH three-view drawing), NACA 0012, 17 load cases per CS/FAR 23.421 (balancing), 23.423 (manoeuvring, checked manoeuvre), 23.425 (gusts) in two blocks (UMR/UMRA, at most 14 ALS each); N = tail load in kN (mass 101.972 kg); one ALS per case with the effective elevator angle; cross section with spar at 30 %, rear web at 65 %, 13 cuts, summaries, BIEG |
| `LEGACY_RUMPF.DAT` | rear fuselage (cantilever from FS 138): 8 RULA cards (horizontal tail loads, vertical tail gust/sideslip, unsymmetrical horizontal tail load as torsion 23.427, landing), 5 RUMP cuts (egg/ellipse contour), summaries (s' < 0); no BIEG (not admitted for the fuselage) |
| `LEGACY_RUMPF_VORN.DAT` | forward fuselage firewall … instrument panel: engine (n = +4.4/−2.2 with engine torque 23.361, side load 23.363), nose wheel 23.499; 3 RUMP cuts |
| (generated only) `LEGACY_RUMPF_MITTE` | `mulabit project build LEGACY_PROJECT.json`: the fuselage on the wing carry-through between the spar frames (x = 2.447 … 2.985 m), sections clipped at the box top and open under the canopy cutout, the forward and rear cases supported on the two frames (docs/PROJECT.md "Wing carry-through"); not committed, the explicit project has no carry-through segment |

Results (limit loads, air density 1.2454 kg/m³; RF = 1/(1.5 J)):

| Quantity | Value |
|---|---|
| horizontal tail: maximum root bending moment per side | 1.49 kN m (gust VD −7.6 m/s, forward CG; total load −5.32 kN) |
| horizontal tail: J_max / RF | 0.524 at the root / 1.27 |
| horizontal tail: mass of shells + spar + webs | 2.0 kg per side; tip deflection 2.7 cm |
| rear fuselage: J_max / RF | 0.251 at x = 5.5 m (vertical tail 15° sideslip) / 2.66; bending stress up to 38.6 MPa |
| forward fuselage: J_max / RF | 0.096 (n = +4.4 with engine torque) / 6.9 |

The GUI shows `LEGACY_HLW.DAT` completely; pure fuselage decks (RULA/RUMP)
open on the fuselage page („Rumpf“, see `crates/gui/README.md`).

### Longitudinal stability (LSTB) in the wing deck

LSTB needs the neutral-point case of the wing and is therefore in
`LEGACY.DAT`: set 3 of both
LADA cards (Δx_S = 0.217 m, L_H = 3.613 m, c_mL = 0, t_mL = 0.479 m,
F_L = 1.206 m², Δx_NR = 0.051 m, Δα_H = 3.52°; single blanks -- an
earlier version had a double blank after the third word, which ended the
set and silently dropped the last four values), two load cases with n = 1
and tail correction (VC and VA, 998 kg; load cases 20-21, tail-corrected
n = 1.2733 and 1.1784) and `LSTB 1.206 33 5.42 3.52 1.9 0.53`.
Results (`crates/core/tests/example_legacy.rs`): tail distance 3.677 m, aircraft neutral point 45.3 % MAC, CV .568, HT lift
coefficient −.204 (VC) / −.224 (VA), elevator 1.54° (VC) and 2.96° (VA)
at a centre of gravity of 9.98 % MAC (default ISA parameters: 1.58° and
3.02°).

    cargo run --release -p mulabit-cli -- examples/legacy/LEGACY_HLW.DAT
    cargo run --release -p mulabit-cli -- examples/legacy/LEGACY_RUMPF.DAT
