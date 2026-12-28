# Sources and assumptions for `LEGACY.DAT`

`LEGACY.DAT` is a **generic** example, based on public data for the
Lancair Legacy (kit aircraft, low wing, fibre composite). These are
**not manufacturer data**: planform, structure, laminates and load
assumptions are our own plausible assumptions. The deck is not a strength
substantiation and is not intended for certification, construction or
operation.

Retrieved on 2026-12-12. Conversion: 1 ft = 0.3048 m, 1 lb = 0.45359 kg,
1 kt = 1.852 km/h, 1 US gal = 3.7854 l.

## Sources

| Key | Source |
|---|---|
| [DB] | Lancair International, data sheet „Legacy – Specifications“ (2007): <https://lancair.com/storage/2019/10/LA_Legacy_web_f.pdf> |
| [WEB] | Lancair, Legacy product page: <https://lancair.com/legacy/> |
| [POH] | Lancair Legacy RG, Pilot's Operating Handbook, February 2008, Section II (Limitations), pp. II-3 … II-8: <https://documents.lancair.com/aircraft_documents/Legacy/legRG_POH_2008_WM.pdf> |
| [WP] | Wikipedia, „Lancair Legacy“: <https://en.wikipedia.org/wiki/Lancair_Legacy> |
| [UIUC-A] | D. Lednicer, „The Incomplete Guide to Airfoil Usage“, UIUC Airfoil Data Site: <https://m-selig.ae.illinois.edu/ads/aircraft.html> |
| [TP1865] | D. M. Somers, „Design and Experimental Results for a Flapped Natural-Laminar-Flow Airfoil for General Aviation Applications“, NASA TP-1865, 1981, Table I: <https://ntrs.nasa.gov/citations/19830022115> |
| [UIUC-C] | UIUC Airfoil Coordinates Database, file `nlf0215f.dat` (digital transcription of [TP1865], Table I): <https://m-selig.ae.illinois.edu/ads/coord/nlf0215f.dat> |
| [PC] | Performance Composites Ltd., „Mechanical Properties of Carbon Fibre Composite Materials, Fibre/Epoxy resin (120 °C cure)“, typical values: <http://www.performance-composites.com/carbonfibre/mechanicalproperties_2.asp> |
| [H80] | R&G Faserverbundwerkstoffe, Divinycell H80, technical data: <https://www.r-g.de/en/art/5800H80> |
| [CM006] | EASA, Proposed Certification Memorandum CM-S-006 Issue 01 „Certification, Type Design Definition, Material and Process Qualification for Composite Light Aircraft“, 20.01.2015, Section 3.2.3.3, Table 1: <https://www.easa.europa.eu/sites/default/files/dfu/%27proposed%27%20CM-S-006%20Issue_01_Composite%20Light%20Aircraft_PUBL.PDF> |
| [FAR23] | 14 CFR Part 23 (version before Amdt. 23-64), §§ 23.333, 23.335, 23.337, 23.341, 23.345, 23.349: <https://www.ecfr.gov/> (older version via the history) |
| [CR2443] | W. H. Wentz, H. C. Seetharam, NASA CR-2443, 1974 (GA(W)-1 with 29 % and 30 % Fowler flaps), Fig. 2–4, 10, 13, 19: <https://ntrs.nasa.gov/citations/19750004871> |
| [CR2833] | W. H. Wentz, H. C. Seetharam, K. A. Fiscko, NASA CR-2833, 1977 (GA(W)-1 30 % Fowler flap, pressures), p. 5 (effective cove): <https://ntrs.nasa.gov/citations/19770018139> |
| [TR664] | NACA Report 664 (slotted flaps on the NACA 23012, flap noses from NACA sections, flap 2-h): <https://ntrs.nasa.gov/citations/19930091739> |
| [CR3687] | W. H. Wentz, C. Ostowari, NASA CR-3687, 1983 (GA(W)-1 30 % Fowler flap, gap variations and cove shapes), Fig. 42: <https://ntrs.nasa.gov/citations/19850021607> |

Licence of the airfoil coordinates: NASA reports are works of the US
Government and in the public domain in the USA. The numbers in
`LEGACY.DAT` are the design coordinates from [TP1865], Table I (spot-checked
against the scan of the report), taken from [UIUC-C].

## Aircraft data

| Quantity | Value in the deck | Source / derivation |
|---|---|---|
| Span b | 25.5 ft = 7.77 m, b/2 = 3.886 m | [DB], [WEB] (25 ft 6 in), [WP] |
| Wing area S | 82.5 ft² = 7.66 m² | [DB], [WP] |
| Aspect ratio | 7.88 (b²/S) | [DB] states 7.95; b²/S from the data-sheet values gives 7.88 |
| Empty mass | 1450 … 1500 lb (658 … 680 kg) | [POH] p. II-6 (Standard Empty Weight 1450 lb), [DB] (1500 lb); not used directly in the deck |
| Maximum take-off mass MTOW | 2200 lb = 998 kg | [DB], [POH] p. II-6 |
| Maximum zero-fuel mass (MZFW) | 1900 lb = 861.8 kg | [POH] p. II-6 |
| Fuel | 2 × 32 US gal = 242 l; × 0.72 kg/l (Avgas, assumption) = 174.4 kg | [POH] p. II-8; [DB] states 65 gal |
| Load factors, flaps retracted | +4.4 / −2.2 | [POH] p. II-7, [DB] („G Loading (utility)“) |
| Load factors, flaps extended | +2.0 / 0 | [POH] p. II-7 |
| VNE | 274 KCAS | [POH] p. II-3 |
| VA | 170 KCAS at 2200 lb, 158 KCAS at 1900 lb | [POH] p. II-3 |
| VNO | 220 KCAS | [POH] p. II-3 |
| VFE | 120 KCAS (full), 170 KCAS (≤ 10°) | [POH] p. II-3 |
| VS0 | 65 mph | [DB]; gives `cl_max_flaps` (below) |
| Flap settings | 10°, 20°, full, up | [POH] checklists (Section IV); full deflection not stated. The entry "SET (-10°)" before take-off is read as 10° with a dash: "flaps up" follows in the climb. The handbook names no reflex position |
| Airfoil root/tip | Cole GC10 / GC11 (coordinates not published) | [UIUC-A] |

## Stall speeds (`aerodynamics` of the project)

The project enters lift coefficients, not stall speeds: one value holds
for every mass case, VS = √(2 m g / (ρ₀ S CL)) (ρ₀ = 1.225 kg/m³, EAS,
S = 7.66 m²).

| Quantity | Value | Source / derivation |
|---|---|---|
| `cl_max_flaps` | 2.47 | from VS0 = 65 mph = 29.06 m/s at MTOW 998 kg [DB]: CL = 2 m g/(ρ₀ S V²) = 2.47. High for a 30° plain/slotted flap; the data-sheet figure is probably optimistic (CAS, marketing value). A smaller value raises VSF (flap stall curve; check VF ≥ 1.8 VSF) |
| `cl_max_clean` | 1.5 | estimate (not published): section c_l,max of the NLF(1)-0215F with δ_f = 0 about 1.6 … 1.7 [TP1865], wing ≈ 0.9 × section. VS = 134 km/h (72 kt) at 998 kg, 125 km/h at 861.8 kg |
| `cl_min` | −0.9 | estimate: negative c_l,max of a cambered 15 % laminar airfoil; VS_neg = 173 km/h at 998 kg |

Checks with these values: VA ≥ VS √4.4 (CS 23.335(c)(1)): 292.6 ≥ 261.6 km/h
(861.8 kg), 314.8 ≥ 281.5 km/h (998 kg); VF = 222.2 ≥ max(1.4 VS, 1.8 VSF)
= max(187.9, 188.3) km/h (CS 23.345(b)).

## Control surfaces (`control_surfaces` of the project, estimates)

Spans and chord ratios of flap, aileron and elevator as in the decks (see
"Assumptions"); the rudder replaces `rudder_chord_pct` = 35 % over the
whole fin height. Nothing below is published for the Legacy; all values
are estimates for a composite aircraft of this size.

| Quantity | Flap | Aileron | Elevator | Rudder |
|---|---|---|---|---|
| span y [m] | 0.60 … 2.30 | 2.30 … 3.65 | 0.12 … 1.23 | 0 … 0.89 (height) |
| chord [% of parent] | 25 | 25 | 33 | 35 |
| hinges y [m] | 0.94 / 1.96 | 2.57 / 3.38 | 0.34 / 1.01 | 0.18 / 0.71 |
| overhang [fraction of span] | 0.20 / 0.20 | 0.20 / 0.20 | 0.20 / 0.20 | 0.20 / 0.20 |
| actuator | inner hinge, horn 40 mm | inner hinge, horn 35 mm | inner hinge, horn 40 mm | inner hinge, horn 50 mm |
| deflection (TE down / up) [°] | 30 / 10 | 15 / 15 | 20 / 20 | 25 / 25 |
| mass [kg], c.g. [% c_f] | 1.5, 35 | 1.0, 35 | 1.2, 35 | 2.0, 35 |
| mass balance | – | 0.4 kg at y 2.40, 50 mm ahead | 0.5 kg at y 1.20, 80 mm ahead | – |
| pilot control, gearing [m] | – | stick, 0.29, dual | stick, 0.29, dual | pedals, 0.18, dual |
| `structure` | yes | yes | yes | yes |

* Hinges: about 0.2·L inboard of both ends, near the optimum 0.207·L of a
  uniformly loaded beam (support moment = span moment; usual range
  0.15 … 0.22·L).
* Deflections: typical values of this class (flap 30° landing, the
  position assumed for `cl_max_flaps`; aileron ±15°, elevator ±20°, rudder ±25°).
* Dual controls (`pilot_control.dual`, loads of 23.399): assumption —
  two side-by-side seats, each with its own stick and rudder pedals,
  interconnected (typical of the class; not taken from a POH page).
* Gearing `hinge_moment_per_pilot_force_m`: hinge moment per pilot force,
  chosen so that the 23.395(a) design moment (1.25 max|H|) is in the range
  of the 23.397(b) pilot forces.
* Section (flap, aileron, elevator, rudder): elliptic nose of 10 % of the
  surface chord ahead of a hinge spar at 10 %, straight taper to the
  trailing edge, 24 % thick; skin 0.25 mm 0/90 + 0.25 mm ±45 / 3 mm foam /
  0.25 mm ±45, hinge spar ±45 / 5 mm foam / ±45 (materials of the library).
* Flap structure (assumption of the example, not tuned to an RF): the
  aileron section and lay-up, since both are 25 % plain/slotted surfaces
  of the same NLF(1)-0215F (6.8 % of the wing chord thick at the hinge
  line, 5.8 % at the hinge spar = 27 / 23 % of the flap chord); flap chord
  0.30 → 0.23 m over 1.70 m. Zones `skin` (stack `control_skin`) and
  `hinge_spar` (stack `web_5`) with the minimum lay-ups of the aileron
  (skin 2 glass ±45 plies, core ≥ 3 mm; hinge spar 2 glass ±45 plies,
  core ≥ 4 mm for the fitting bolts). Ribs: the wing ribs at 0.60 (flap
  root), 0.94 / 1.96 (hinges; the actuator at the inner hinge) and 2.30 m
  (flap/aileron) bound the flap panels; a slotted flap's track fittings
  are not modelled separately.
* Actuator stiffness `actuator_stiffness_n_m_per_rad` (stick model,
  estimates, not measured): flap 2000, aileron 1000, elevator 1000,
  rudder 700 N·m/rad. Basis: a 12 × 1 mm aluminium pushrod
  (EA = 70 GPa · 34.6 mm² = 2.4 MN) of about 3 m (aileron) / 4 m
  (elevator) on the horn arm, k = (EA/L)·arm² ≈ 0.99 / 0.97 kN·m/rad;
  rudder: two pre-tensioned 3 mm cables (EA ≈ 0.7 MN each, 5 m) on the
  50 mm horn, 2·(EA/L)·arm² ≈ 0.7 kN·m/rad; flap: a stiffer
  electric/screw actuator, 2 kN·m/rad assumed. Pushrod/cable only: the
  real circuit (bellcranks, bearings, stick, fittings) is softer, these
  are upper bounds. Uncoupled rotation frequencies f₀ = √(k/I_h)/2π:
  flap 56.7, aileron 62.8, elevator 61.0, rudder 30.2 Hz.
* Flap mass check: skin (perimeter 2.16 c_f, 0.98 m², 1.665 kg/m²) and
  hinge spar (0.24 c_f, 0.11 m², 1.350 kg/m²) give ≈ 1.77 kg per flap
  without end/hinge ribs, fittings, paint. `control_surfaces[].mass` is
  therefore 1.8 kg per flap (was 1.5 kg; an estimate, not weighed); it is
  part of the 90 kg wing, whose remaining share shrinks to 84.4 kg (both
  sides). Effect: CG +0.4 mm (A 18.66, B 18.56 % MAC), wing torsion modes
  45.06 → 44.53 Hz (symmetric) and 45.62 → 45.14 Hz (antisymmetric), flap
  RF 1.709 → 1.712 (more inertia relief).

Results (LIMIT loads, j = 1.5 in the RF; `mulabit project run`):

| | Flap | Aileron | Elevator | Rudder |
|---|---|---|---|---|
| cases | 25 | 19 | 20 | 7 |
| largest hinge reaction inner / outer [N] | 1915 / 1679 | 817 / 730 | 371 / 326 | 841 / 619 |
| largest hinge moment [N·m] | 239.4 | 82.1 | 26.8 | 102.9 |
| control system H [N·m] | 299.2 (1.25 H) | 86.4 (max. pilot force) | 129.0 (min. pilot force) | 128.7 (1.25 H) |

Largest flap loads: turned up at VD with the downward gust (n = −2.0). Margins
with the present lay-ups: section "Tested materials and present lay-ups".

## Fowler flap (`LEGACY_PROJECT_FOWLER.json`, assumptions)

The flap geometry of the Legacy is not published. The variant cuts a Fowler
flap from the NLF(1)-0215F: lower side as on the GA(W)-1 Fowler flaps
([CR2443], [CR3687]), round nose as the flaps of [TR664]; method:
docs/PROJECT.md "Split airfoils").

| Quantity | Value | Source |
|---|---|---|
| Flap chord | 25 % | flap of the example (`control_surfaces`) |
| Shroud trailing edge (lip) | 90 % | assumption: 0.6 flap chords behind the flap leading edge; the best flap 2-h of [TR664] has its lip 0.32 flap chords behind it, the NASA 29 % flap of [CR2443] at 96 % |
| Deflection | 20° | [POH] flap setting 20° |
| Gap | 2.5 % | GA(W)-1 30 % flap at 20° ([CR2443] Fig. 13) |
| Overlap | 2 % | assumption ([CR2443]: 4.7 % with the lip at 96 %) |
| Flap thickness, nose | 0.6 of the local thickness at 0.3 flap chords, NACA four-digit nose, raised by 0.1 of the flap thickness | GA(W)-1 about half ([CR2443] Fig. 4), noses of [TR664]; raise: assumption, with 0.2 or none the coupled solution fails at several angles |
| Supports | two tracks at the stations of the hinges of `LEGACY_PROJECT.json` (0.94 m, 1.96 m), drive at the inner one | assumption: Fowler flaps run on tracks |
| Cove for the polar | quadratic curve from the cove lip tangent to the shroud, corner at the cove lip rounded over 0.5 % | „effective cove“ [CR2833] |

Result (`mulabit project sections`, RustFoil 1db9bf5, Re 4.5 · 10⁶ at VF,
y = 1.45 m, all 9 angles converged): effective angle 9.58° instead of
10.0° estimated for the 30° plain flap of `LEGACY_PROJECT.json`, −dcm/dα
0.0303 per degree of it. RustFoil c0f24b6 gives 9.64° and the same slope; the
entered 9.58° stays. The
other section values stay those of `LEGACY_PROJECT.json`.

## Assumptions (not published)

| Quantity | Value in the deck | Rationale |
|---|---|---|
| Planform | trapezoidal, taper ratio 0.55: t_root = 1.280 m, t_tip = 0.704 m, elliptical wing tip 0.15 m | from b and S (program formula S = (t_W + t_S) b/2 − 2(1 − π/4) t_S y_R) |
| Leading edge | 25 % line unswept, sweep angle 0 | usual design |
| Airfoil | NASA NLF(1)-0215F over the whole span, 15 % thick, 25 % flap | laminar airfoil of the Lancair 320/360 [UIUC-A], public domain [TP1865] |
| cm (neutral point) | −0.1532 (`LEGACY_PROJECT.json`), −0.10 (decks) | flap at 0°, computed from the contour with RustFoil at VC (two other programs give −0.151 and −0.164); the decks keep the older estimate |
| Flap in fast flight | −10° above 314.8 km/h (VA at MTOW), 0° up to it | **assumption**, not from the handbook: [TP1865] designs the airfoil with the flap at −10° in fast flight. Δα = 0.61·0.80·(−10°) = −4.9°, moment +0.12 in the span of the flap; computed for the contour +0.117 |
| dc_a/dα | 0.97 · 2π per rad (decks, 2 · 3.047); project 0.998 wing, 0.981 and 0.984 tails | decks: estimate for a thick laminar airfoil; project: RustFoil from the contours at VC |
| Neutral point ξ_NP | 0.25 | standard airfoil value |
| Twist | 0° root → −2° tip, linear | usual for this class |
| Flap | y = 0.60 … 2.30 m, 25 % chord, 30° → Δα = τ·η·δ = 0.61·0.55·30° = 10° | τ after Glauert (flap chord 25 %), η loss of effectiveness at large deflection |
| Aileron | y = 2.30 … 3.65 m, 25 % chord, ±15° → 0.61·0.80·15° = 7.3°; 1/3 deflection 5° → 3.05° | as for the flap |
| −dc_m/dα (flap, control surface) | decks 0.025 per degree; project 0.0179 wing, 0.0148 elevator, per degree of effective angle | decks: Wilser handbook p. 5; project: RustFoil, ±10° deflection (thin-airfoil theory 0.0186) |
| Fuselage width | 1.2 m (flap from y = 0.60 m) | cabin width 43.5 in inside [DB] |
| Wing mass (both sides) | 90 kg → G_ntr = G − 90 kg | about 9 % MTOW; the cross-section calculation gives 2 × 20 kg for shell, spar and webs only (without ribs, flaps, ailerons, fittings, paint) |
| Shear centre | x_VK + 0.30 t | matched with the cross-section calculation (XSC = 37.9 cm = 0.30 t at the root, CROSS SECTION SUMMARY) |
| Tank | y = 0.60 … 3.00 m, 48.7 → 24.0 kg/m (∝ t²), centre of gravity x_VK + 0.33 t (decks); `LEGACY_PROJECT.json`: x_VK + 0.376 t | volume of the box ahead of the rear web is sufficient for 121 l per side; 0.376 is the area centroid of the NLF(1)-0215F section between the leading edge and the rear web (0 … 72 % chord), the 0.33 of the hand calculation was not derived from it (the committed decks keep it) |
| Tail correction | none (LADA record 3 = 0) | n = wing load factor; simplification |
| Speeds | EAS = KCAS | low altitude, without compressibility correction |
| VC | = VNO = 220 kt = 407.4 km/h | FAR 23.335(a): VC ≥ 33 √(W/S) = 170 kt |
| VD | = VNE/0.9 = 304.4 kt = 563.8 km/h | FAR 23.1505(a): VNE ≤ 0.9 VD |
| VF | 120 kt = 222.2 km/h | = VFE |

## Load cases (FAR-23-like, utility category)

Mass case A: MZFW 861.8 kg without fuel (largest wing root bending moment);
mass case B: MTOW 998 kg = 823.6 kg + 174.4 kg fuel as BALL.

* Manoeuvre (§ 23.333(b), 23.337): n = +4.4 at VA and VD, n = −2.2 at VC.
* Gusts (§ 23.341, 23.333(c)): Δn = K_g U_de V a / (498 W/S) (V in kt, W/S
  in lb/ft²), K_g = 0.88 μ_g/(5.3 + μ_g), μ_g = 2 (W/S)/(ρ c̄ a g),
  ρ = 0.002377 slug/ft³, c̄ = S/b = 3.24 ft, a = 2π A/(2 + √(A² + 4)) = 4.89/rad
  (Helmbold, A = 7.88). U_de = 50 ft/s (15.2 m/s) at VC, 25 ft/s (7.6 m/s)
  at VD.

  | Mass | W/S | μ_g | K_g | n at VC | n at VD |
  |---|---|---|---|---|---|
  | 1900 lb | 23.0 lb/ft² | 38.1 | 0.773 | +4.62 / −2.62 | +3.51 / −1.51 |
  | 2200 lb | 26.7 lb/ft² | 44.1 | 0.786 | +4.18 / −2.18 | +3.20 / −1.20 |

  Mass case B: gusts at VD are below the manoeuvre loads and are omitted.
* Flaps (§ 23.345): n = +2.0 at VF with flap (distribution 3).
* Rolling (simplified per § 23.349): n = 2/3 · 4.4 = 2.93 at VA with
  full aileron deflection (distribution 5) and at VD with 1/3 deflection
  (distribution 6); the program balances the rolling moment with the steady
  roll (distribution 4).

The LAST cards contain **limit loads**. The allowable stresses of the SCHI
cards are **design values without factor of safety** (see Materials). The
factor of safety j = 1.5 (§ 23.303) is applied only in the MULABIT
evaluation (`[strength] j = 1.5`): the listing prints as `MAXIMUM SAFETY
FACTOR` the **utilization J** = √(JN² + JT²), JN = σ/σ_zul, JT = τ/τ_zul
under limit load; from this the reserve factor RF = σ_zul/(j σ) = 1/(j J)
and MoS = RF − 1. Sufficient strength: RF ≥ 1.

## Materials (SCHI, unit Newton: N/cm², 1 MPa = 100 N/cm²)

Stiffnesses and ultimate strengths are typical values per [PC] (UD: V_f = 60 %,
fabric: V_f = 50 %), foam per [H80]. Allowable stress =
**design value (design allowable) without factor of safety**:

  σ_zul = ultimate strength / (1.25 · 1.15) = 0.696 × ultimate strength

| Knock-down | Factor | Reference |
|---|---|---|
| Environment: temperature 54 °C, moisture | 1/1.25 = 0.80 | [CM006] Table 1, pedigree „LBA“, column „Env.“ (1,25); likewise additional factor 1,25 for testing without 54 °C (Sect. 3.2.3.3) |
| Material and manufacturing scatter | 1/1.15 = 0.87 | [CM006] Table 1, pedigree „LBA“, column „Prod.“ (1,15) |
| Factor of safety j | **not** included | j = 1.5 in the evaluation (`[strength] j`) |

[CM006] gives the factors as additional factors on the test load
(1.5 × 1.25 × 1.15 = 2.156); applied as a knock-down of the strength they
are equivalent. Without statistical data [CM006] gives a factor of 1.5
(= 0.667) instead of 1.25 · 1.15 = 1.44 — for a hand lay-up without
material qualification this would be the more conservative choice. The
example takes the „LBA“ values (qualified material, controlled manufacturing).

Earlier version of the example: σ_zul = 0.4 × ultimate strength (0.6 × F / 1.5,
factor of safety in the material values). The values below are the
design values; the utilization J therefore drops by the factor 0.575.

| No | Layer | E_long | E_trans | G | ρ g/cm³ | σ_zul | τ_zul | Derivation |
|---|---|---|---|---|---|---|---|---|
| 1 | GFRP fabric 0/90 (reference modulus) | 25 GPa | 25 GPa | 4 GPa | 1.9 | 296 MPa | 27.8 MPa | [PC] E-glass fabric; σ = 0.696 · 425 (compression), τ = 0.696 · 40 |
| 2 | GFRP fabric ±45 | 12.7 GPa | 12.7 GPa | 10.4 GPa | 1.9 | 55.7 MPa | 148 MPa | layer 1 rotated by 45° (ν₁₂ = 0.2); σ = 0.696 · 2S = 0.696 · 80, τ = 0.696 · X_c/2 = 0.696 · 212.5 |
| 3 | CFRP UD (spar cap) | 135 GPa | 10 GPa | 5 GPa | 1.6 | 835 MPa | 48.7 MPa | [PC] Std CF UD; σ = 0.696 · 1200 (compression), τ = 0.696 · 70 |
| 4 | PVC foam 80 kg/m³ | 95 MPa | 95 MPa | 27 MPa | 0.08 | 0.97 MPa | 0.80 MPa | [H80]; σ = 0.696 · 1.4, τ = 0.696 · 1.15 |
| 5 | non-load-bearing skin | ≈ 0 | ≈ 0 | ≈ 0 | 0.001 | large | large | flap/aileron region does not carry load |

## Tested materials and present lay-ups (2026-12-28)

**This section describes the example as it is.** Carbon and honeycomb only
(decision of the user; mixed glass and carbon faces were not sized): carbon fabric
T700/#2510 plain weave (`carbon_fabric`, 0.218 mm), carbon UD T700/#2510
(`carbon_ud`, 0.25 mm), B-basis values of the AGATE reports named in
`library/composites.json`; core aramid honeycomb HRH-10, 48 kg/m³ (1/8-3.0) or
32 kg/m³ (3/16-2.0), chosen by the optimizer per zone. The wet shear values of
both and all hot ratios of the 32 kg/m³ core are **assumptions**. The margins
are the smallest over two environments, room temperature dry and 80 °C wet.
The values hold for prepreg; a wet hand lay-up is weaker.

Fixed plies (`fixed: true` in the stacks, decision of the user): skins two plies
of fabric outside and one inside (at least 0.4 and 0.2 mm); webs and hinge
spars one ply per side; longerons also two plies of UD between fabric, spar
caps one ply of fabric. The optimizer adds plies and chooses per zone between
a core of at least 3 mm (`optimizer.core_thickness_min_mm`) and a solid
laminate. Adhesive: 150 g/m² on each side of every core (`adhesive_kg_per_m2`, assumption). Impact, hail and walking loads are not checked by the program. Carbon
against aluminium fittings needs an insulating layer; it is not in the
masses. Damage tolerance covers the zones marked `pse`: box skins, spar caps,
main spar webs, fuselage skins and longerons.

Sized by `mulabit project optimize --apply` (2026-12-28): zone mass of the whole
aircraft, both halves and adhesive included, **51.01 kg**; every check holds. The
faster search of that day (docs/OPTIMIZER.md, "Many steps at a time") started from
the lay-ups of 2026-12-27 (51.16 kg) and changed the UD plies of the wing spar cap: one
to three more between 0.8 and 1.4 m, one or two fewer outboard, one instead of three at the
tip. Every other component stayed. A second run changed the mass by less than 0.1 %.

Before the sizing of 2026-12-27 the
checks of panels, wrinkling, webs and fuselage loads had been corrected before;
with them the former lay-ups (51.58 kg) had RF 0.24 (wing
rear web), 0.40 and 0.68 (rear webs of fin and horizontal tail), 0.50 (hinge
spar of the flap), 0.74 to 0.90 (fuselage) and 0.89 against damage tolerance.

What changed on 2026-12-27: the four thin solid webs named got a 3 mm core (released with
`optimizer.core_allowed_zones` for that run; the entry is not in the file), the
wing skins a thicker but lighter core, the fuselage skins 1 mm more core, the
sill longerons and the cockpit section more plies.

The present design is not the result of one run. The run from the former lay-ups
ended at 53.26 kg with a ply of UD at 45° in the wing box skin. That skin is also
the floor of the cockpit section, and the wing is sized with the cockpit walls as
they were. A second start (that ply removed by hand, the cockpit walls and the main
web stronger) gave 51.58 kg. Two zones of that result were improved by hand:

* Forward sill longeron: 15 of its plies were fabric beside 20 UD plies, the limit
  `optimizer.max_plies_per_group`. Now two blocks of 11 UD plies with a ply of
  fabric between them: 0.24 kg less, column buckling RF 1.018 instead of 1.000.
* Side walls of the cockpit section: three plies of UD at 0° in place of six
  of fabric, core 23 mm: 0.14 kg less.

The runs would drop the fabric ply between the UD blocks (0.02 kg, also on
2026-12-28); it was put back by hand, so that no block has more than
20 plies.

What holds the zones with a margin well above 1:

* Skins of the control surfaces, nose skin of the fin, rear webs of the tails:
  fixed plies and the smallest core of 3 mm. Hinge spars and the rear longeron:
  fixed plies.
* Wing spar cap: tip deflection (0.15 m allowed, ratio 1.001 at 80 °C wet).
* Forward sill longeron: column buckling.
* Cockpit section (carry-through, x = 2.447 … 2.985 m): the side walls beside
  the cutout carry the bending alone; crimping and the no-growth strain govern.

One ply of ±45° fabric covers the UD plies of every spar cap on one side, the
other is bonded to the shell. Fuselage longerons have fabric above the first
and below the last UD ply (decision of the user; the fabric plies are fixed).
The spars stay where their fuselage frames are (`optimizer.move_webs` false).
The concentrated loads of the hinges are not checked in the webs. The step between the
lay-ups at the main spar frame (ply drops, overlap) is not modelled and not in the
masses. First fuselage vertical bending 11.9 Hz, first wing bending 14.1 Hz
(stick model, mass case A; no frequency limit is set).

`LEGACY_PROJECT_FOWLER.json` has the same lay-ups; all its checks hold, the smallest
margins are those below except at the flap (stability 1.529, strength
2.354). `LEGACY_PROJECT_EXPLICIT.json` has no lay-up zones and was not sized.

| Component | Zone mass of the aircraft, before → now [kg] |
|---|---|
| **all, both halves** | **51.16 → 51.01** |
| wing (both halves) | 25.27 → 25.12 |
| horizontal_tail (both halves) | 2.54 → 2.54 |
| vertical_tail | 1.29 → 1.29 |
| wing/flap (both halves) | 2.95 → 2.95 |
| wing/aileron (both halves) | 1.75 → 1.75 |
| horizontal_tail/elevator (both halves) | 1.06 → 1.06 |
| vertical_tail/rudder | 0.74 → 0.74 |
| fuselage/rear | 10.79 → 10.79 |
| fuselage/forward | 3.23 → 3.23 |
| fuselage/carry_through | 1.55 → 1.55 |

Smallest margins of the complete run with these lay-ups (`mulabit project run`,
limit loads, factor 1.5 in the margin; the smaller of both environments).
Damage tolerance is separate: no-growth strain 3000 µm/m of the carbon at limit
load, zones marked `pse` only.

| Component | Strength RF | Stability RF | Damage tolerance RF |
|---|---|---|---|
| wing | **1.195** ply strength, spar web, 0.60 m, 80 C wet, A Boe VC +15.2 m/s | **1.009** panel buckling, rear web, 1.00 m, 80 C wet, B 479 eben L=0 | 1.021, spar web |
| horizontal_tail | **2.072** section strength, 0.00 m, 80 C wet, 425 VD -7.6m/s B vorn | **1.002** panel buckling, spar cap, 0.50 m, 80 C wet, 425 VD -7.6m/s B vorn | 1.337, spar cap |
| vertical_tail | **4.534** section strength, 0.10 m, 80 C wet, 441 SLW Ruder voll VA | **1.095** panel buckling, spar cap, 0.20 m, 80 C wet, 441 SLW Ruder voll VA | 3.305, spar cap |
| fuselage/rear | **1.615** ply strength, skin, 6.05 m, 80 C wet, 441 SLW Ruder voll VA | **1.012** dimpling, skin, 2.98 m, 80 C wet, HLW 421 VD n+4.4 A vorn | 1.743, sill longeron |
| fuselage/forward | **1.425** ply strength, skin, 2.45 m, 80 C wet, 341 Boe n=+4.95 Massen A | **1.018** column buckling, sill longeron, 2.45 m, RT dry, 341 Boe n=+4.95 Massen A | 2.037, skin |
| fuselage/carry_through | **1.116** section strength, 2.45 m, 80 C wet, 341 Boe n=+4.95 Massen A [v] | **1.027** crimping, skin, 2.45 m, 80 C wet, 341 Boe n=-2.95 Massen A [v] | 1.000, skin |
| wing/flap | **2.327** ply strength, skin, 1.46 m, 80 C wet, A Klappe hoch VD Boe - n=-2.0 | **1.108** panel buckling, skin, 0.94 m, 80 C wet, A Klappe hoch VD Boe - n=-2.0 | – |
| wing/aileron | **4.119** ply strength, skin, 2.97 m, 80 C wet, B Rollen VC ab | **1.479** panel buckling, hinge spar, 2.57 m, 80 C wet, B Rollen VC ab | – |
| horizontal_tail/elevator | **5.887** ply strength, skin, 0.68 m, 80 C wet, 423a VA hoch B vorn | **3.796** crimping, skin, 1.01 m, 80 C wet, 423a VA hoch B vorn | – |
| vertical_tail/rudder | **7.987** section strength, 0.71 m, 80 C wet, 441 VA Seitenruder voll ab | **1.021** panel buckling, hinge spar, 0.18 m, 80 C wet, 441 VA Seitenruder voll ab | – |

Lay-ups (LIVT n = thickness distribution n of the component):

| Zone | Lay-up, outside to inside | Mass of the aircraft [kg] |
|---|---|---|
| wing box skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 8 mm / carbon_fabric 45°×1 | 9.26 |
| wing spar cap | carbon_fabric 45°×1 / carbon_ud 0° (LIVT 1) | 7.67 |
| wing nose skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 45°×1 | 6.15 |
| wing spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_1_8_3_0 5 mm / carbon_fabric 45° (LIVT 2) | 1.43 |
| wing rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.61 |
| horizontal_tail box skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_1_8_3_0 4 mm / carbon_fabric 0°×1 | 1.14 |
| horizontal_tail spar cap | carbon_fabric 45°×1 / carbon_ud 0° (LIVT 1) | 0.24 |
| horizontal_tail nose skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.91 |
| horizontal_tail spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45° (LIVT 2) | 0.15 |
| horizontal_tail rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.09 |
| vertical_tail box skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.67 |
| vertical_tail spar cap | carbon_fabric 45°×1 / carbon_ud 0° (LIVT 1) | 0.05 |
| vertical_tail nose skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.44 |
| vertical_tail spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45° (LIVT 2) | 0.07 |
| vertical_tail rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.05 |
| wing/flap skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 2.73 |
| wing/flap hinge spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.22 |
| wing/aileron skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 1.67 |
| wing/aileron hinge spar | carbon_fabric 45°×2 | 0.08 |
| horizontal_tail/elevator skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 1.01 |
| horizontal_tail/elevator hinge spar | carbon_fabric 45°×2 | 0.05 |
| vertical_tail/rudder skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.71 |
| vertical_tail/rudder hinge spar | carbon_fabric 45°×2 | 0.03 |
| fuselage/rear skin | carbon_fabric 0°×2 / nomex_hrh10_3_16_2_0 6 mm / carbon_fabric 0°×1 | 10.06 |
| fuselage/rear longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×2 | 0.57 |
| fuselage/rear sill longeron | carbon_fabric 90°×1 / carbon_ud 0°×5 / carbon_fabric 45°×1 | 0.16 |
| fuselage/forward skin | carbon_fabric 0°×2 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 0°×1 | 2.41 |
| fuselage/forward longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 0.21 |
| fuselage/forward sill longeron | carbon_fabric 45°×1 / carbon_ud 0°×11 / carbon_fabric 45°×1 / carbon_ud 0°×11 / carbon_fabric 45°×1 | 0.61 |
| fuselage/carry_through skin | carbon_fabric 0°×1 / carbon_ud 0°×3 / carbon_fabric 45°×2 / nomex_hrh10_1_8_3_0 23 mm / carbon_ud 0°×5 / carbon_fabric 45°×2 / carbon_fabric 0°×1 | 1.19 |
| fuselage/carry_through longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 45°×1 | 0.00 |
| fuselage/carry_through sill longeron | carbon_fabric 45°×1 / carbon_ud 0°×20 / carbon_fabric 45°×1 | 0.36 |

An optimizer result on estimated loads and geometry, not a design. Margins
close to 1 are what an optimizer aims at; they leave no reserve for the
assumptions.

## Lay-up (`laminates` of `LEGACY_PROJECT.json`, estimates)

**Starting point only** (generic glass and carbon, PVC foam, room temperature);
the present lay-ups and margins are in the section above.

The project with generated loads describes the shells as ply stacks
(docs/PROJECT.md "Lay-up"); the decks get the SCHI/SCHA cards from them.
`LEGACY_PROJECT_EXPLICIT.json` and the committed decks keep the smeared
library above. Nothing below is published for the Legacy: the plies are
the materials of the table above written as plies, the thicknesses those
of the library shells (typical hand lay-up of this aircraft class: glass
fabric skins, carbon UD spar caps, PVC foam sandwich).

| Ply / core | Values | Derivation |
|---|---|---|
| `glass_fabric` | E1 = E2 = 25 GPa, G12 = 4 GPa, ν12 = 0.2, 1.9 g/cm³, ply 0.25 mm; X_t = Y_t = 306, X_c = Y_c = 296, S = 27.8 MPa | [PC] E-glass fabric (~300 g/m²), ultimate × 0.696 (see Materials) |
| `glass_fabric_light` | as `glass_fabric`, ply 0.15 mm | lighter fabric (~160 g/m²) for the 0.3/0.4 mm ±45 layers |
| `carbon_ud` | E1 = 135, E2 = 10, G12 = 5 GPa, ν12 = 0.3, 1.6 g/cm³, ply 0.25 mm; X_t = 1044, X_c = 835, Y_t = 34.8, Y_c = 174, S = 48.7 MPa | [PC] standard-modulus UD, × 0.696 |
| `pvc_h80` | 80 kg/m³, G_xz = G_yz = 27 MPa, E = 95 MPa, τ = 0.80, σ_c = 0.97 MPa | [H80], × 0.696 |

Smeared groups (generated SCHI): glass 0°, carbon UD 0° and the foam give
exactly the library values 1, 3 and 4. The ±45 glass group is the CLT
rotation of the fabric (E_x = 12.74 GPa, G = 10.42 GPa; library: 12.7 /
10.4 GPa); its allowables follow from Tsai-Hill: σ = 55.4 MPa (library
55.7), τ = 173 MPa (library 148 MPa, hand estimate X_c/2).

| Stack | Layers (outside → inside) | Zones |
|---|---|---|
| `wing_box_skin` | glass 0° ×1 / light 45° ×2 / H80 6 mm / light 45° ×2 | wing shell 2 |
| `wing_nose_skin` | glass 0° ×1 / glass 45° ×2 / H80 6 / glass 45° ×2 | wing shell 4 |
| `spar_cap` | glass 0° / glass 45° / carbon UD (LIVT 1) / glass 45° | wing and HT shell 3 |
| `wing_spar_web`, `tail_spar_web` | glass 45° (LIVT 2) / H80 10 resp. 8 mm / glass 45° (LIVT 2) | shell 5 |
| `wing_rear_web` | light 45° ×2 / H80 6 / light 45° ×2 | wing shell 6 |
| `tail_box_skin`, `tail_nose_skin` | glass 0° / glass 45° (+ light 45°) / H80 5 / … | HT shells 2, 4 |
| `web_5` | glass 45° / H80 5 / glass 45° | HT and fin rear webs, hinge spars (flap, aileron, elevator, rudder) |
| `control_skin` | glass 0° / glass 45° / H80 3 / glass 45° | flap, aileron, elevator, rudder skin |
| `fuselage_*_skin`, `fuselage_*_longeron` | glass 0°/45° faces on H80 6 (rear) or 10 mm (forward), longerons with 4 or 8 carbon UD plies | fuselage shells 1, 2 |
| `fuselage_sill_longeron` | glass 0°/45° ×2 each side, 12 carbon UD 0° (solid, 5 mm) | fuselage shell 3 (sill caps, assumption) |

Shell 1 of wing and HT (region behind the rear web) stays the
non-structural library material. RF with the stacks: wing 1.355 (library
1.354), HT 1.318 (1.328), rear fuselage 2.742 (2.756), forward 6.919
(6.912), aileron 2.074 (2.077), elevator 3.479 (3.487); flap 1.712
(stacks only, no library model).

Minimum lay-ups of that starting point (assumptions; the present ones are the
fixed plies of the section above):

| Zone | Minimum | Reason |
|---|---|---|
| skins | wing box: 1 glass 0° + 4 light 45° plies, core ≥ 5 mm; others: stack `min_sandwich_skin` (glass 0° / 45° / 5 mm foam / 45°); core ≥ 32 kg/m³ | impact, hail, walking on the wing during handling |
| wing nose | `min_sandwich_skin` + 4 glass 45° plies | bird strike, hail, erosion |
| wing spar cap | 2 carbon UD plies (LIVT 1 ends at 0.5 mm) | minimum cap at the tip (tip fairing attachment, handling) |
| wing spar web | core ≥ 8 mm | web stability, fitting load introduction |
| rear webs, control-surface skins | 4 light / 2 glass 45° plies, core ≥ 5 / 3 mm | hinge and actuator fittings, hangar rash |

Ribs (assumptions): wing at y = 0.60 (root), 0.94/1.96 (flap hinges),
2.30 (flap/aileron), 2.57/3.38 (aileron hinges), 3.00 m (tank end; the
flap panels are bounded by 0.60, 0.94, 1.96 and 2.30 m); HT at
0.12, 0.34, 1.01 m; fin at 0.18 and 0.71 m (rudder hinges).

Frames: firewall FS 64.625 = 1.641 m [POH-VI] (carries the nose wheel:
gear leg on the firewall, assumption), spar attachments at the root webs
(30 % and 72 % of 1.28 m: x = 2.447 and 2.985 m), baggage bulkhead FS 141
= 3.581 m [POH-VI], tail attachments at the HT webs (30 % and 65 % of
0.55 m: x = 6.053 and 6.246 m). The main gear (FS 104.625 = 2.657 m)
lies inside the wing root chord and is carried by the wing.

Fin frames (assumption): `fin_front` x = 6.183 m and `fin_rear`
x = 6.563 m at the fin spar attachments (25 % and 63 % of the 1.0 m root
chord).

Stiffness targets (estimates, no flutter analysis): wing tip deflection
≤ 0.15 m (≈ 4 % of b/2) under "A Manoever VA +4.4" (computed 0.088 m);
GJ ≥ 120 000 N m² at y = 2.0 m (computed 159 536 N m²).

## Structure (assumptions)

Spar web at 30 %, rear web at 72 % of the chord (ahead of the flap hinge
at 75 % from [TP1865]); spar cap 8 cm wide, CFRP UD 9 mm (root to
y = 0.6 m) → 5.5 / 3.5 / 2.0 / 1.0 mm at y = 1.4 / 2.0 / 2.6 / 3.2 m →
0.5 mm (tip), LIVT 1; sandwich shell 0/90 + ±45 / 6 mm
foam / ±45 (±45 plies 0.3 mm, 0.5 mm at the nose); spar web ±45 (1.5 → 0.5 mm, LIVT 2) on both sides of 10 mm
foam. Region behind the rear web (flap, aileron) non-load-bearing.

## Vertical tail structure (`LEGACY_PROJECT.json`, assumptions)

Nothing is published about the Legacy fin structure; everything here is
an estimate for a composite fin of this size, labelled as such in the
deck comments: symmetrical NACA 0010 (10 % thick), front spar web at
25 %, rear (hinge) web at 63 % ahead of the rudder hinge line at 65 %
(rudder 35 %), the horizontal-tail stacks (box and nose skin glass/PVC
sandwich, spar web ±45 over 8 mm foam with LIVT 2 = 0.5 → 0.3 mm, rear
web `web_5`), CFRP UD spar caps 4 cm wide with LIVT 1 = 1.0 / 0.7 /
0.3 mm at h = 0 / 0.4 / 0.89 m, region behind the rear web
non-structural (the rudder). Lift slope 0.95 · 2π, shear centre computed (about 26 % chord),
mass 5.0 kg including the 2.0 kg rudder. Minimum lay-ups of the fin webs
(assumptions of this example, so that the optimizer does not thin the
cores to its 2 mm bound): spar web core at least 6 mm (root fittings),
rear web core at least 5 mm (rudder hinges) besides its two ±45 plies. Rudder section as the
elevator's with a 19 % thick nose (fin thickness at the hinge line).

# Horizontal tail and fuselage (`LEGACY_HLW.DAT`, `LEGACY_RUMPF.DAT`, `LEGACY_RUMPF_VORN.DAT`)

Same principles as above: generic, no manufacturer data, no
substantiation. All loads are **limit loads**; the allowable stresses of
the SCHI cards are the same design values as in `LEGACY.DAT` (without j);
j = 1.5 only in the evaluation: RF = 1/(1.5 J).
Generated with a Python generator (load calculation `loads.py`), numbers below
rounded. Retrieved on 2026-12-12.

**Load derivation now in code.** `LEGACY_PROJECT.json` generates these
loads with MULABIT's regulation load generator (`"source": "regulation"`,
`crates/core/src/project/regulation/cs23.rs`; formulas, paragraphs and
the comparison with this hand calculation: `docs/PROJECT.md`, section
"Load generation"). The tables below document the hand calculation; its
numbers are the explicit cases of `LEGACY_PROJECT_EXPLICIT.json` and of
the committed decks. The generator takes the same assumptions as input
(`load_cases.regulation`): elevator τηδ_max = 0.69 · 0.6 · 20° = 8.28°,
radii of gyration R̄_y = 0.38, R̄_z = 0.39, VT end-plate factor 1.55,
engine group 255 kg at FS 40 (hand calculation; the generated project
splits it, see "Engine group and propeller" below), tail cone/systems 5 kg (`tail_rest`) at the HT
point and the vertical tail incl. rudder 5 kg (`vertical_tail.mass_kg`, at
42 % of the fin MAC; together the 10 kg of this hand calculation), 310 hp at 2700 1/min, 6 cylinders,
propeller MT-Propeller MTV-9-D/183-109, 3 blades, 72 in = 1.829 m
diameter ([POH] p. I-8; flap slipstream 23.345(d)). Assumptions of the
slipstream estimate: take-off power = maximum continuous power = 310 hp,
propeller disc at the spinner tip FS 10 (fuselage nose; default),
thrust line on the fuselage axis z = 0 (default), propeller efficiency
not given = ideal actuator disc (conservative). It derives from the project
and the computed wing what was estimated here: downwash factor
1 − dε/dα = 0.529 (LSTB; here 0.605), wing slope 4.840/rad (here
4.888), flap moment Δc_m0 = −0.134 (here −0.11), VT centre of pressure
0.523 m above the fuselage axis (here 0.60 m). It also corrects two
simplifications: the unsymmetrical tail load (23.427) applies to the
aerodynamic load only, and the elevator angle uses the wing lift
nW − L_H. Results: HT RF 1.328 (here 1.271), rear fuselage 2.756 (here
2.655), wing 1.354 and forward fuselage 6.912 unchanged.

## Further sources

| Key | Source |
|---|---|
| [POH-I7] | [POH] p. I-7 „Legacy Three View“ (side, front, top view; length 270.25 in, height 88.25 in, dimension 50.34 in at the horizontal tail), pp. I-8/I-9 (propeller, cabin) |
| [POH-VI] | [POH] pp. VI-7 … VI-13: datum FS 0, firewall FS 64.625, nose wheel FS 50, main landing gear FS 104.625, seats FS 108.7, baggage FS 141, centre-of-gravity range FS 87.8 … 93.81 = 10 … 25 % MAC, MAC = 40.16 in |
| [WP-O550] | Wikipedia, „Continental O-550“: IO-550-N dry mass 429.97 lb (195.03 kg): <https://en.wikipedia.org/wiki/Continental_O-550> |
| [TR460] | E. N. Jacobs, K. E. Ward, R. M. Pinkerton, NACA Report 460 (1933), NACA 4-digit thickness distribution: <https://ntrs.nasa.gov/citations/19930091108> |
| [CFR16] | 14 CFR Part 23, 2016 edition (before Amdt. 23-64), §§ 23.345, 23.361, 23.363, 23.421, 23.423, 23.425, 23.427, 23.441, 23.443, 23.473, 23.499, e.g. <https://www.govinfo.gov/content/pkg/CFR-2016-title14-vol1/xml/CFR-2016-title14-vol1-sec23-425.xml> |
| [PF] | Transcription of 14 CFR 23.425/23.443 with the formula images: <https://pilotfriend.com/FARS/6/Sec.%2023.425.htm>, <https://pilotfriend.com/FARS/6/Sec.%2023.443.htm> |

## Geometry

Dimensions measured from [POH-I7] (scale via length 270.25 in and span
25 ft 8 in; uncertainty about ±3 %). x = FS · 0.0254 m. The datum FS 0
lies about 10 in ahead of the spinner tip (firewall, nose and main landing
gear of the side view then match [POH-VI] to within ±2 in).

| Quantity | Value | Source / derivation |
|---|---|---|
| HT semi-span | 50.34 in = 1.279 m | [POH-I7]: dimension figure 50.34; the dimension arrow spans the whole HT, but the drawing gives 99 … 101 in total span → 50.34 in = semi-span (assumption) |
| HT chords | 0.55 m (fuselage centreline), 0.40 m (tip), tip fairing 0.05 m | [POH-I7] measured: 21.5 in / 15.7 in |
| HT area, aspect ratio | F_H = 1.206 m², Λ_H = 5.42, F_H/S = 0.157 | program formula as for the wing |
| HT leading edge | tip 0.11 m behind the root | [POH-I7] (4.3 in) |
| Elevator | 33 % chord, y = 0.12 … 1.23 m | [POH-I7] (hinge line almost straight, elevator 7.2 in at the root) |
| HT airfoil | NACA 0012, a₀ = 0.95 · 2π | assumption (symmetrical, 12 %); coordinates analytical per [TR460], closed trailing edge |
| HT position | c/4 of the mean chord at FS 238.6 (x = 6.060 m) | [POH-I7] measured |
| Tail lever arm | l_H = 3.73 m (wing-fuselage neutral point FS 91.8 → HT) | FS 238.6 − FS 91.8; V_H = F_H l_H/(S c̄) = 0.58 |
| Wing-fuselage neutral point | 20 % MAC (25 % wing − 5 % fuselage/nacelle) | assumption |
| Mean wing chord | c̄ = 40.16 in = 1.020 m | [POH-VI]; wing planform of `LEGACY.DAT` gives 1.020 m |
| Vertical tail | S_V = 0.70 m², height 0.89 m, mean chord 0.79 m, c/4 at FS 249 (6.325 m), centre of pressure 0.60 m above the fuselage axis | [POH-I7] measured |
| VT lift-curve slope | a_V = 2.37/rad (Helmbold with 1.55 × aspect ratio: end-plate effect of fuselage/HT) | assumption |
| Rear fuselage a(x) (half width) | 0.533 / 0.450 / 0.326 / 0.182 / 0.100 m at x = 3.48 / 4.14 / 4.78 / 5.44 / 6.10 m | [POH-I7] top view (FS 137 … 240) |
| Rear fuselage height | 0.945 / 0.767 / 0.605 / 0.445 / 0.378 m at x = 3.5 … 5.5 m | [POH-I7] side view; axis at half height, half-ellipse on top (s = s_e), bottom s' = 1.06 s_e |
| Forward fuselage | a = 0.54 … 0.56 m, height 0.70 … 0.76 m at FS 65 … 75 | [POH-I7]; cabin 43.5 in wide inside [DB]; behind it the canopy cut-out |
| Canopy cutout (`components.fuselage.cutouts`, 2026-12-14; measured 2026-12-14) | sill z = 0.07 m, x = 2.16 … 3.22 m | measured from [POH] p. I-7 side view, ±0.03 m estimate: the side view (embedded raster, 957 × 361 px) scaled with the length 270.25 in over 853 px (8.05 mm/px) and the height 88.25 in over 276 px (8.12 mm/px; both scales agree to 1 %); z = 0 = the forward fuselage axis of the project outline (half height at the firewall, which also reproduces the project's bottom −0.40 m at the carry-through); the lower canopy outline (sill) is a horizontal line from x ≈ 2.30 to 3.18 m at 9 px above that axis = +0.073 m (0.48 m above the fuselage bottom); uncertainty: line ±1 px, axis ±2 px, scale ±1 % → ±0.03 m. The x range is where the outline lies within that tolerance of the sill (2.16 … 3.22 m); the full canopy outline runs from the windshield foot x ≈ 1.85 m (sill rising to the cowling) to the aft fairing x ≈ 3.40 m, the sloped ends are not opened (their edges lie 0.05 … 0.3 m higher). The sill lies 0.01 … 0.08 m below the local axis of the outline table (0.08 … 0.15 m in the cockpit), so the opening edges are on the lower contour half (docs/PROJECT.md "Canopy cutout"). The glass edge (inner line) is 0.17 m higher; the band between is taken as canopy frame (opens with the canopy) |
| Sill longerons (`cutouts[].sill_longeron`, 2026-12-14) | zone `sill_longeron` (shell 3 in both structure ranges), stack `fuselage_sill_longeron`: solid laminate glass 0° ×2 / 45° ×2 / carbon UD 0° ×12 / 45° ×2 / 0° ×2 = 5.0 mm, 8.6 kg/m²; cap 0.04 m high on each side wall below the sill; x = 1.641 … 3.581 m (firewall to baggage frame); 1.33 kg both | assumption of this example (a flat solid cockpit-rail cap of a two-seat composite aircraft; no published data); the core of the side wall runs out to solid laminate at the rail. The caps reduce the derived fuselage structure (empty mass and empty CG unchanged) |
| Sill cap profile (`sill_longeron.profile`, 2026-12-14) | `angle`: the 40 mm cap in the wall plus a 25 mm return flange of the same lay-up at the sill, turned inwards; no side wall acting (`effective_wall_height_m` 0); crippling curve `mil_hdbk_17_3f` | estimate of this example (a canopy rail is a flanged or closed profile; dimensions typical, not measured; chosen before the check was run); the flange is not yet in the section stiffness and the mass row |
| Crippling curve (`laminates.crippling_curves`, `mil_hdbk_17_3f`, 2026-12-14) | one edge free α 0.60, β 0.76, x 0.7 … 10; no edge free α 0.97, β 0.85, x 1.4 … 14 | MIL-HDBK-17-3F Vol. 3 (2002) §5.7.2.3/5.7.2.4, Fig. 5.7.2.4(a)/(b): lines digitised (±10 % in α, ±0.05 in β; checked by a second reading 0.58/0.78 and 0.97/0.85); carbon/epoxy data, applied to the glass/carbon hybrid caps with a note |
| Sill wall edge (`sill_longeron.wall_lower_edge`, 2026-12-14) | `clamped` | estimate: the side wall is bonded into the bottom shell and onto the wing box; a hinge line would be `simply_supported` (the crippling RF then drops) |
| Spar fittings (`carry_through.main_fitting_directions` / `rear_fitting_directions`, 2026-12-14) | main x, y, z; rear x, z; rigid | assumption of this example (the usual statically determinate two-frame arrangement; no manufacturer data) |
| Torque between the spar frames (`carry_through.bay_torque_fraction_main` / `_rear`) | none (computed) | since 2026-12-15 computed on the stick model (info `bay_torque`: 0 / 0.765 used, stick model −0.017 / 0.765, rigid fittings, the root shear centre 5 mm ahead of the main spar); until 2026-12-14 the input estimate 0.05 / 0.75 |
| Wing carry-through (2026-12-14) | box = wing root section between the fuselage sides (y = ±0.519 m); floor of the fuselage section = box upper skin `wing_box_skin` (default of `carry_through.floor_stack`); fittings rigid (no `*_fitting_stiffness_n_per_m`) | modelling assumptions of this example (no fitting stiffness published) |
| Radii of gyration | k_y = 0.38 L/2 = 1.30 m, k_z = 0.39 (b+L)/4 = 1.43 m | assumption: usual values for single-engine propeller aircraft (Raymer, Aircraft Design, ch. 16) |
| Downwash gradient | dε/dα = 2a/(πΛ) = 0.395 | assumption (elliptical approximation) |

## Horizontal tail loads (CS/FAR 23.421 … 23.427)

Mass case 998 kg (MTOW) is critical everywhere (861.8 kg: loads 1 … 13 %
smaller); centre of gravity forward 10 % and aft 25 % MAC [POH-VI]. ρ = 1.225
kg/m³, EAS. q = ρV²/2.

* **Balancing (23.421)**: moments about the centre of gravity without
  pitch acceleration: L_H = [n W (h − 0.20) c̄ + q S c̄ c_m0]/l_H with c_m0 =
  −0.10 (`LEGACY.DAT`), flap 30° Δc_m0 = −0.11 (assumption: locally
  −0.025/° · 10° on about 45 % of the area). Corners of the envelope: +4.4 at VA
  and VD, −2.2 at VC, 0 at VD, flaps +2.0 at VF.
  Cross-check with the LSTB calculation: at
  VC, n = 1, centre of gravity forward CA(HLW) = −0.204 → −1929 N; formula −1913 N.
* **Manoeuvre (23.423(a))**: sudden full deflection at VA from n = 1:
  ΔL = q_A F_H a_H τ δ, a_H = 4.38/rad (Helmbold), τ = 0.69 (thin
  airfoil theory, 33 % elevator) · 0.6 (large deflection), δ = ±20° (assumption)
  → ±3.58 kN at 170 kt.
* **Checked manoeuvre (23.423(b))**: θ̈ = ±39 n_m (n_m − 1.5)/V (V in
  kt, n_m = 4.4): nose-up at n = 1, nose-down at n = 4.4; ΔL_H =
  I_yy θ̈ / l_H, I_yy = m k_y².
* **Gusts (23.425)**: ΔL_ht = K_g U_de V a_ht S_ht (1 − dε/dα)/498 [lb; kt,
  ft², fps] with K_g as for the wing (0.786 at 998 kg), U_de = 50 fps at VC,
  25 fps at VD and at VF with flaps; added to the balancing load at n = 1.
  ΔL = 2.66 kN (VC), 1.84 kN (VD), 0.73 kN (VF).
* **Unsymmetrical (23.427(b))**: 100 % on one side, 100 − 10(n − 1) =
  66 % on the other. The semi-span calculation with 100 % covers the HT;
  the difference goes into the fuselage as torsion (below).
* **HT inertia force**: N of the LAST cards = (L_H − n · 7 kg · g)/1 kN (HT
  mass 7 kg including elevators: assumption; the cross-section calculation gives 2 × 2.0 kg
  for shells, spar and webs).
* **Elevator angle** (ALS per case): effective angle τδ such that the HT at
  α_H = (1 − dε/dα) α_wing + i_H produces the lift L_H; i_H from δ = 0
  at VC, n = 1, 998 kg, 17.5 % MAC (i_H = −3.52°). Gusts change α, not δ.
  Effect only via −dc_m/dα_eff = 0.016/° (thin airfoil theory, 33 %).

| Load case (998 kg) | n | V kt | L_H − n m_H g (kN) | τδ (°) |
|---|---|---|---|---|
| 421 VA +4.4, forward | 4.4 | 170 | −2.46 | −10.0 |
| 421 VD +4.4, forward | 4.4 | 304.4 | −4.63 | −2.3 |
| 421 VC −2.2, aft | −2.2 | 220 | −1.79 | 3.4 |
| 421 VD 0 | 0 | 304.4 | −3.15 | 1.3 |
| 421 VF +2.0 flaps, forward | 2.0 | 120 | −1.70 | −11.5 |
| 423a VA elevator up, forward | 1.0 | 170 | −4.89 | −9.6 |
| 423a VA elevator down, aft | 1.0 | 170 | +2.66 | 7.9 |
| 423b VA nose-up, forward | 1.0 | 170 | −2.65 | −4.4 |
| 423b VA nose-down 4.4, aft | 4.4 | 170 | +0.64 | −2.8 |
| 423b VD nose-up, forward | 1.0 | 304.4 | −4.23 | −0.1 |
| 423b VD nose-down 4.4, forward | 4.4 | 304.4 | −3.88 | −1.7 |
| 425 VC +50 fps, aft | 1.0 | 220 | +1.08 | 0.3 |
| 425 VC −50 fps, forward | 1.0 | 220 | −4.64 | −0.3 |
| 425 VD +25 fps, aft | 1.0 | 304.4 | −1.25 | 0.7 |
| 425 VD −25 fps, forward | 1.0 | 304.4 | **−5.32** | 0.5 |
| 425 VF +25 fps flaps, aft | 1.0 | 120 | −0.24 | −4.5 |
| 425 VF −25 fps flaps, forward | 1.0 | 120 | −2.09 | −6.4 |

This table holds for c_m0 = −0.10 of the decks. `LEGACY_PROJECT.json` has
−0.153 with the flap at 0° and turns the flap to −10° above VA.

## Longitudinal stability (LADA set 3, LSTB in `LEGACY.DAT`)

Table LSTB: tail data in set 3 of both LADA cards (single blanks; a double
blank would end the DLFF set) and on the LSTB card.

| Quantity | Value | Derivation |
|---|---|---|
| Δx_S | 0.217 m | shear centre at the root (2.447 m) − forward CG (10 % MAC, FS 87.8 = 2.230 m) |
| L_H | 3.613 m | HT neutral point (FS 238.6 = 6.060 m) − shear centre at the root |
| c_mL | 0 | NACA 0012 (symmetrical) |
| t_mL | 0.479 m | mean aerodynamic chord of the HT: 2/3 (c_r + c_t − c_r c_t/(c_r + c_t)), c_r = 0.55 m, c_t = 0.40 m |
| F_L = F_H | 1.206 m² | HT area (geometry above) |
| Δx_NR | 0.051 m | fuselage effect 0.05 MAC (assumption) |
| Δα_H | 3.52° | zero-lift angle wing minus HT: δ_H = 0 at VC, n = 1, 998 kg, 17.5 % MAC (i_H = −3.52°, above) |
| LSTB | R% 33, Λ_H 5.42, β_L 1.9, z_L 0.53 m | elevator chord, HT aspect ratio, program default, HT height above the wing |

Result (air density 1.2454 kg/m³; load cases 20-21 = n = 1 at VC and VA
with tail correction, 998 kg, forward CG 9.98 % MAC): tail distance
3.677 m, downwash factor 0.529, a_H = 4.379/rad, aircraft neutral point
45.3 % MAC, CV 0.568, CA(HLW) −0.204 / −0.224, elevator 1.54° / 2.96°.

## Fuselage loads (RULA, Newton)

**Rear fuselage** (`LEGACY_RUMPF.DAT`, cantilever from the cabin end FS 138,
sections x = 3.5 … 5.5 m): F_V at the HT point x = 6.060 m = HT load (already
without HT mass) − n · 10 kg · g (vertical tail + rudder 5 kg, tail cone/
systems 5 kg: assumption, conservatively applied at the tail); F_H at the VT point
x = 6.325 m; M_D = VT load · 0.60 m or unsymmetrical HT load.

| RULA | F_V | F_H | M_D (N m) | Derivation |
|---|---|---|---|---|
| 425 gust VD −7.6 m/s | −5420 | 0 | 0 | largest HT download |
| 423a VA elevator up | −4992 | 0 | 0 | |
| 423a VA elevator down | +2561 | 0 | 0 | largest upload |
| 421 VD +4.4 + masses | −5059 | 0 | 0 | n = 4.4 on 10 kg |
| 427 unsymmetrical 100/66 % | −4515 | 0 | 491 | (1 + 0.66)/2 · L; M_D = 0.34 · L/2 · y_D, y_D = 4b/(3π) = 0.543 m |
| 443 VT gust VC 15 m/s | −1677 | 1492 | 895 | L_vt = K_gt U V a_vt S_vt/498, μ_gt = 2W/(ρ c_t g a_vt S_vt) (K/l_vt)² = 163, K_gt = 0.852; HT in balance n = 1, aft |
| 441 VT 15° sideslip VA | −1416 | 2030 | 1218 | 23.441(a)(3): q_A S_V a_V · 15°; (a)(1)/(a)(2) not treated separately in this hand calculation (the generated project has both) |
| 473 landing n = 2.67 | −445 | 0 | 0 | 23.473(g): inertia force 2.67 g on 17 kg (HT + rest) |

**Forward fuselage** (`LEGACY_RUMPF_VORN.DAT`, firewall FS 64.6 to
instrument panel FS ~75, sections x = 1.66 … 1.90 m; in `LEGACY_PROJECT.json` the forward segment is derived: firewall 1.641 … main spar 2.447 m). Power plant group
255 kg at its centre of gravity FS 40 (x = 1.016 m): IO-550-N 195 kg [WP-O550] +
propeller 25 kg + oil/exhaust/accessories 15 kg + engine mount 8 kg + nose wheel
12 kg (assumptions; centre of gravity assumed; hand calculation of the
explicit decks — the generated project has no nose wheel in the engine
group, see below). Engine torque 310 hp at 2700 1/min
[DB] → 818 N m, × 1.33 (23.361(c), 6 cylinders) = 1087 N m.

| RULA | F_V | F_H | M_D (N m) | x_FV / x_FH (m) | Derivation |
|---|---|---|---|---|---|
| 333/361 n = +4.4 + torque | −11003 | 0 | 1087 | 1.016 | flight condition A with take-off torque (23.361(a)) |
| 333/361 n = −2.2 + torque | +5502 | 0 | 1087 | 1.016 | |
| 363 side load | −2501 | 3326 | 0 | 1.016 | 1.33 g lateral + 1 g (23.363) |
| 499 nose wheel | +1156 | 4748 | 5080 | 2.506 / 1.270 | static nose-wheel load MTOW, centre of gravity forward: 998 g (104.625 − 87.8)/(104.625 − 50) = 3014 N; × 2.25 = 6783 N at FS 50, minus 2.25 g on 255 kg at FS 40 → resultant +1156 N at x = 2.506 m (same moment); side 0.7 × 6783 N at the nose wheel, torsion · 1.07 m (ground contact point below the fuselage axis, [POH-I7]); the aft load 0.8 V relieves the bending moment and is omitted |

## Structure and results (assumptions)

* HT: spar web 30 %, rear web 65 % (elevator hinge line 67 %), CFRP UD cap 4 cm
  wide, 1.4 mm (root … 0.3 m) → 0.3 mm (tip); sandwich shell 0/90 +
  ±45 (0.25 mm) / 5 mm foam; elevator region non-load-bearing.
  Largest root bending moment 1.49 kN m (gust VD −7.6 m/s, centre of gravity forward),
  J_max = 0.524 at the root → **RF = 1.27** (MoS 0.27); mass of shells +
  spar + webs 2.0 kg per side; tip deflection 2.7 cm.
* Rear fuselage: sandwich 2 × (0.25 0/90 + 0.25 ±45) / 6 mm foam, CFRP
  caps 4 cm × 1 mm top and bottom, no webs. Bending stress (referred to
  GFRP 0/90) up to 38.6 MPa at x = 5.5 m, J_max = 0.251 (VT 15° sideslip) →
  **RF = 2.66**; at the root x = 3.5 m J = 0.159 (RF 4.2). Mass
  of the shell 3.5 … 6.06 m: 12.1 kg.
* Forward fuselage: sandwich 2 × (0.5 0/90 + 0.5 ±45) / 10 mm foam, CFRP
  caps 8 cm × 2 mm. J_max = 0.096 (n = +4.4 with engine torque) → **RF = 6.9**.
* Minimum thicknesses and buckling (not checked by the program) govern such
  fibre-composite shells; the high RF of the fuselage are therefore plausible.

## Mass breakdown (`mass_breakdown` of `LEGACY_PROJECT.json`)

| Quantity | Value | Source / derivation |
|---|---|---|
| Empty mass | 1450 lb = 657.7 kg | [POH] p. II-6 (standard empty weight) |
| Empty CG | FS 87.94 = 2.2337 m = 10.3 % MAC (`empty_cg`): correlated to [POH] p. VI-11 sample (IO-550, 1553 lb, FS 87.94; standard empty weight 1450 lb kept). Only the derived fuselage structure is placed (linear ramp on its shell distribution, CG 3.577 → 3.636 m); no item moved. Without it: 2.220 m = 9.0 % MAC (paint and larger items), 2.270 m = 13.9 % before them | the IO-540 example [POH] p. VI-7/13 (FS 85.32, 1473 lb) is a different engine and is not used; the sheet's % MAC values imply LEMAC FS 84.58 against FS 83.78 from the CG limits (docs/PROJECT.md) |
| MZFW / MTOW | 1900 / 2200 lb = 861.8 / 998.0 kg | [POH] p. II-6 |
| Max. baggage | 75 lb = 34.0 kg at FS 141 | [POH] p. II-6, p. VI-10/11 |
| Occupants | 2 seats at FS 108.71; case A 2 × 187.5 lb = 85.05 kg ((1900 − 1450 − 75)/2 lb), case B 2 × 77 kg + 11.9 kg baggage + 174.4 kg fuel | [POH] p. VI-10/11; split chosen so that the cases sum exactly |
| CG range | 10 … 25 % MAC = FS 87.8 … 93.81; forward limit = wing LE at BL 27 + 5.98", aft + 12", MAC LE + 1.96" | [POH] p. VI-4/5, VI-8/9 |
| Weighing points (gear extended) | nose wheel FS 50, main wheels FS 104.625 | [POH] p. VI-10 |
| Fuel arm | FS 100.45 = 2.551 m; the project tank gives 2.513 m = FS 98.9 (before the tank correction 0.33 → 0.376: 2.466 m = FS 97.1) | [POH] p. VI-10/11 |
| Positions | x = FS · 0.0254 m (POH datum = project datum; the POH CG range is 10 … 25 % MAC of the project wing within 0.5 mm) | — |
| Gear masses and retracted positions, engine-group inertia, seat y, all z | estimates of this example (marked `note` in the JSON) | — |
| Larger fuselage items (2026-12-13): canopy with frame 12 kg (x 2.65 m, z 0.60, over the cockpit 2.05 … 3.25 m), interior 9 kg (2.00 … 3.90 m), wiring harness outside the panel 7 kg (1.65 … 3.55 m), fuselage fuel system 5 kg (x 2.20 m, z −0.30), gear retraction hydraulics 7 kg (x 3.30 m, below the baggage floor) | assumptions of this example (typical masses of a two-seat composite retractable, not manufacturer data, not fitted to a CG; positions from the project outline and the cockpit layout; items below about 5 kg — ELT, ventilation, pitot-static, antennas — stay in the derived structure) | — |
| Paint (`finish`) | 0.30 kg/m² on all exterior skins: wing 4.73 kg, HT 0.74, fin 0.43 (inside their component masses), fuselage aft of the firewall 3.46 kg (modelled; the cowling paint is in the engine group) | estimate: filler/primer about 0.15 + polyurethane topcoat about 0.15 kg/m² (typical paint systems on composite skins 0.25 … 0.35 kg/m²); non-structural (no stiffness, no strength) |
| Equipment: firewall 6 kg (FS 64.6), battery 12 kg (x 1.70 m, just aft of the firewall), panel/avionics 22 kg (x 2.00 m), seats 2 × 4 kg (seat arm), flight controls 10 kg (x 2.50 m) | assumptions of this example (typical values for a two-seat composite aircraft, not manufacturer data, not fitted to a CG; marked `note` in the JSON) | — |

[POH] here: Lancair Legacy POH (RG), Feb. 2008. Not copied into the
repository; cited by page only.

## Engine group and propeller (generated project, 2026-12-13)

Ahead of the firewall (FS 64.6, x = 1.641 m) there is only the engine
with its attachments; the derived fuselage structure lies aft of it.

| item | kg | x [m] | basis |
|---|---|---|---|
| engine group | 227 | 1.016 (FS 40) | IO-550-N 195 [WP-O550] + engine mount 8 + oil, exhaust, accessories 15 + cowling and baffles 9 (assumptions; CG assumed); inertia cuboid 0.90 × 0.85 × 0.60 m (engine envelope with mount, assumption) |
| propeller | 25 | 0.304 | MT-Propeller MTV-9-D/183-109, 3 blades, 1.829 m ([POH] p. I-8); mass with hub and spinner estimated (blades 3 × 4 kg, hub and spinner 13 kg); on the thrust line z = 0, 5 cm aft of the disc at the fuselage nose (x = 0.254 m, the default `disc_x_m` of the slipstream): hub behind the blade plane (assumption) |
| propeller inertia | I_xx 3.49, I_yy = I_zz 1.75 kg m² | | blades as slender rods from the axis, n m_b R²/3 = 3 · 4 · 0.9145²/3 = 3.35, hub and spinner as a disc r = 0.15 m: 0.15; in-plane moments I_polar/2 (assumptions) |

The former engine group of 255 kg contained the nose wheel 12 kg, which
is also the item `nose_gear`: counted twice, removed. The battery
(assumption) sits just aft of the firewall at x = 1.70 m. The engine
cases of the forward fuselage (23.333/361, 363) take the masses at or
ahead of the firewall: engine group, propeller, retracted nose gear,
firewall (270 kg at x = 0.985 m; before 285 kg at 1.074 m).

## Gusts at altitude (2026-12-16)

`max_operating_altitude_m` 5486 m (18 000 ft) is an **assumption** for an
airplane with a normally aspirated engine. Gust load factor at VC, mass case
A: 4.59 -> 5.12. Smallest RF: horizontal tail 1.286 -> 1.247 (section
strength, root, 425 VD -7.6 m/s), rear fuselage 1.552 -> 1.460 (section
strength, x = 2.985 m, same). The tip-deflection target no longer names a
load case: it takes the largest deflection of the design cases.

## Drag penalty (`aerodynamics.drag_penalty`, 2026-12-27)

[POH] pp. IX-8 and IX-9, "Performance Data from N540L": pressure altitude 6500
to 17 500 ft, outside air temperature, fuel flow and true airspeed; 44 points up
to 16 500 ft used. The page states neither mass nor engine of the airplane.

* Shaft power from the fuel flow with 0.44 to 0.46 lb/(hp h) ([POH] p. II-4: 0.46
  at 77 % cruise of the IO-550-N), 6.01 lb/US gal, propeller efficiency 0.83
  (assumptions), mass 998 kg (assumption: MTOW).
* Drag coefficient from power and true airspeed, compared with the computed
  parasite and induced drag at the same lift coefficient (0.20 to 0.47); least
  squares for two factors.

| Mass, consumption | `fraction` | `induced_fraction` | best L/D |
|---|---|---|---|
| 998 kg, 0.46 | 0.52 | 0.73 | 13.1 |
| 998 kg, 0.44 | 0.59 | 0.81 | 12.5 |
| 900 kg, 0.44 | 0.58 | 1.19 | 11.3 |
| 998 kg, 0.45, means of four points (**entered**) | **0.544** | **0.789** | 12.8 |

The evaluated points are entered in `aerodynamics.drag_measurements`, the
shares come from `mulabit project drag-fit`. RMS deviation of the drag 4.4 % of
the single points, 1.6 % of the means. Check without influence on the fit: [POH]
p. III-6, glide "approximately 2 nm per 1000 feet" at 120 KIAS = L/D 12.
Reasons for the additional drag, not separated: turbulent flow (the section
drag at 5 % transition is 43 % higher on the wing and 69 % on the tail),
interference between wing and fuselage, cooling, gaps, trim.
