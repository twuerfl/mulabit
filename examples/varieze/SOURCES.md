# Sources and assumptions for `VARIEZE_PROJECT.json`

`VARIEZE_PROJECT.json` is a **generic** example in the configuration of the
Rutan VariEze (canard pusher, kit/plans-built, 1975 ff.). Only **public
data** is used: the published specifications and the airfoil usage guide.
The Rutan plans, drawings and construction manual are copyrighted and are
**not** used or reproduced; every quantity they would define (canard span,
sweep, winglet size, stations, CG range, structure) is our own estimate,
marked *Annahme/estimate* below. This is **not** manufacturer data, not a
strength substantiation and not intended for certification, construction,
repair or operation. "Rutan" and "VariEze" are names of their owners; this
example is not affiliated with them.

**Stage 1 (geometry only).** The configuration is kept, the structure is
deliberately the conventional one of `examples/legacy` (box spar with CFRP
caps and ±45 webs, glass/PVC sandwich skins, carry-through between two
spar-attachment frames, the Legacy `laminates` and material reused), not
the moldless foam-core/glass construction of the original. The layer
thicknesses are not tuned; RF values of this stage mean nothing.

Retrieved on 2026-12-14. Conversion: 1 ft = 0.3048 m, 1 in = 0.0254 m,
1 lb = 0.45359 kg, 1 US gal = 3.7854 l, 1 kt = 1.852 km/h, 1 hp = 0.7457 kW.

## Sources

| Key | Source |
|---|---|
| [WP] | Wikipedia, „Rutan VariEze“, specifications citing J. W. R. Taylor (ed.), *Jane's All the World's Aircraft 1982–83*, pp. 564–565: <https://en.wikipedia.org/wiki/Rutan_VariEze> |
| [AA] | all-aero.com, „Rutan 31 VariEze“ (specification blocks and article text): <https://all-aero.com/2025/03/30/rutan-31-varieze/> |
| [WP-O200] | Wikipedia, „Continental O-200“ (O-200-A/B: 100 hp at 2750 rpm, dry 170 lb): <https://en.wikipedia.org/wiki/Continental_O-200> |
| [UIUC-A] | D. Lednicer, „The Incomplete Guide to Airfoil Usage“, UIUC Airfoil Data Site (entry „Rutan 33 VariEze: GU25-5(11)8 / NASA GA(W)-1 mod“): <https://m-selig.ae.illinois.edu/ads/aircraft.html> |
| [UIUC-GAW] | UIUC Airfoil Coordinates Database, `ls417.dat` (NASA/Langley LS(1)-0417 = GA(W)-1; R. J. McGhee, W. D. Beasley, NASA TN D-7428, 1973): <https://m-selig.ae.illinois.edu/ads/coord/ls417.dat> |
| [UIUC-GU] | UIUC Airfoil Coordinates Database, `gu255118.dat` (University of Glasgow GU25-5(11)8): <https://m-selig.ae.illinois.edu/ads/coord/gu255118.dat> |
| [FAR23] | 14 CFR Part 23 (before Amdt. 23-64), §§ 23.333, 23.335, 23.337: <https://www.ecfr.gov/> |
| [PHOTO] | Wikimedia Commons, "G-LASS (20026308645).jpg" (VariEze, side view in flight): <https://commons.wikimedia.org/wiki/File:G-LASS_(20026308645).jpg> |
| [LEG] | `examples/legacy/SOURCES.md` (lay-ups, material values, control-surface sections, regulation inputs reused) |

## Aircraft data (public)

| Quantity | Value in the project | Source / derivation |
|---|---|---|
| Span b | 22 ft 2.5 in = 6.77 m, b/2 = 3.385 m | [WP], [AA] (second block; the prototype block gives 21 ft) |
| Wing area S | 53.6 ft² = 4.98 m² | [WP], [AA] |
| Canard area | 13 ft² = 1.21 m² | [AA] |
| Length | 4.32 m (fuselage outline incl. spinner) | [AA] 14 ft 2 in (4.32 m); [WP] gives 4.27 m for the same 14 ft 2 in (14 ft 2 in = 4.318 m, so 4.32 is the consistent conversion) |
| Empty mass | 580 lb = 263 kg | [WP], [AA] |
| MTOW | 1050 lb = 476 kg | [WP], [AA] |
| Fuel | 24 US gal = 91 l; × 0.72 kg/l (avgas, assumption) = 65.52 kg | [WP]; [AA] gives 26 USG (open question) |
| Engine | Continental O-200-B, 100 hp = 74.6 kW at 2750 rpm, 4 cylinders, dry 77 kg | [WP], [AA], [WP-O200] |
| Propeller | Hendry 56 × 70 (fixed-pitch wood, D = 56 in = 1.422 m, 2 blades), pusher | [AA] (blade count: assumption, usual for this class) |
| Max speed | 195 mph = 314 km/h | [WP] (at max cruise), [AA] („at optimum altitude“) |
| Cruise | 165 mph = 266 km/h (economy) | [WP] |
| Stall | **76 mph = 122.3 km/h** (used) | [AA]; alternative [WP] 55.5 mph = 89.3 km/h (open question: 55.5 mph would need CL ≈ 2.49 on the wing area, implausible without flaps; 76 mph gives 1.33) |
| Published limit load factors | +2.5 / −1.5 g (after the wing problems / inspection service bulletin) | [WP]. **This example deliberately uses utility +4.4 / −1.76** (below) and exceeds the published VariEze limit |
| Canard airfoil | GU25-5(11)8 (medium confidence) | [UIUC-A]; coordinates [UIUC-GU] |
| Wing airfoil | „NASA GA(W)-1 mod“ (medium confidence; the modification is not published) | [UIUC-A], [AA] („NASA GA(W)-1“); substitute: unmodified LS(1)-0417 [UIUC-GAW] |
| Controls | elevator on the canard, ailerons mid-span on the wing, rudders on the winglets (outward-going only) | [WP], [AA] |
| Gear | fixed main gear (glass-fibre legs), mechanically retractable nose gear | [AA] |

## Geometry (Annahme/estimate)

Global axes: x aft from the fuselage nose (x = 0), y right, z up from the
fuselage reference line. None of the values below is published; they are
chosen to reproduce the public areas and spans and a plausible canard
pusher layout, **not** taken from any drawing.

| Quantity | Value | Rationale |
|---|---|---|
| Wing planform | trapezoid from y = 0, c_r = 0.981 m, c_t = 0.490 m (taper 0.5), square tip (`tip_ellipse_length_m` 0) | taper 0.5 assumed; c_r from S = b (c_r + c_t)/2 = 4.98 m² (area including the part inside the fuselage — whether Jane's area includes the strakes is open) |
| Wing sweep | LE 25° (tip LE 1.578 m aft of the root LE) | estimate for a swept canard-pusher wing with winglets at the tips |
| Wing placement | root LE x = 2.45 m, z = −0.10 m, incidence 0°, dihedral 0° | estimate; wing root TE (3.43 m) ahead of the propeller disc |
| Washout | 0 → −1° at the tip | estimate |
| Canard | span 3.66 m (estimate), constant chord 1.21/3.66 = 0.331 m (AR 11), unswept, root LE x = 0.65 m, z = 0.18 m (on top of the nose), incidence +1° | span estimate; chord follows from the public area |
| Spar frames | main spar 2.744 m (wing web 30 % of the root chord), rear 3.156 m (72 %), purpose `spar_attachment` | conventional box of the Legacy (stage 1 structure) |
| Canard frames | 0.749 m (canard spar 30 %), 0.864 m (rear web 65 %), purpose **`tail_attachment`** | the schema has no `canard_attachment` purpose; `tail_attachment` is the purpose whose meaning (introduction of the tail-surface root webs) matches; they lie ahead of the spar frames, so the rear-segment end rule ("first tail_attachment behind the clamp") is not affected |
| Canard role | `components.horizontal_tail.role = "canard"` (stage 3) | the horizontal surface ahead of the wing: negative arm L_H = −2.012 m valid, upwash instead of the LSTB downwash, canard share in the gust slope, canard loads on the forward fuselage cantilever (docs/PROJECT.md, „Canard“) |
| Firewall | x = 3.45 m (aft, ahead of the engine), purpose `firewall`, carries `engine_cg` | pusher: engine CG 3.80 m, propeller disc 4.20 m (`engine.propeller.disc_x_m`), thrust line z = 0.05 m |
| Fuselage outline | max half width 0.30 m, cockpit upper 0.50 m / lower 0.30 m, nose and spinner pointed | estimates for a narrow tandem two-seater |
| Canopy cutout | x 0.95 … 2.45 m, sill z = 0.18 m, sill longerons 0.749 … 2.744 m | estimate, one canopy over both tandem seats |
| Seats | tandem: pilot x = 1.35 m, passenger x = 2.15 m | estimate |
| Nose gear | contact x = 0.35 m, z = −0.78 m; leg retracts forward into the nose | estimate |
| Main gear | contact x = 2.62 m, z = −0.78 m; bow on the fuselage bottom, track 1.40 m | estimate; gear frame at 2.62 m |
| Aileron | y 1.25 … 2.45 m (mid-span), 25 % chord, hinges 1.49 / 2.21 m, ±15° | position after [WP]/[AA] "mid-span", sizes estimated; section and lay-up of the Legacy aileron [LEG] |
| Elevator (canard) | y 0.30 … 1.75 m, 33 % chord, hinges 0.59 / 1.46 m, ±20° | estimate; section and lay-up of the Legacy elevator [LEG] |
| Section values | wing: slope 0.912 · 2π, c_m −0.1113, aileron 0.0157/°; canard: 1.071 · 2π, −0.1214, elevator 0.0161/°; winglet: 1.005 · 2π | RustFoil from the contours at VC, per degree of effective angle (before 0.95 · 2π, −0.10, 0.025 and 0.016/°) |
| Airfoil sections | wing LS(1)-0417 with the blunt TE (0.7 % c) closed at its mean; canard GU25-5(11)8 as transcribed (closed TE) | substitutes, see the table above |

## Speeds and load factors (CS/FAR 23, utility; Annahme/estimate)

No V-speeds of the VariEze are published in [WP]/[AA]; they are derived
like the Legacy example:

| Quantity | Value | Derivation |
|---|---|---|
| Category | utility, n = +4.4 / −1.76 (−0.4 n+) | 23.337 minima; **exceeds the published +2.5/−1.5 g** on purpose (comparison with the Legacy) |
| W/S | 1050 lb / 53.6 ft² = 19.6 lb/ft² | [WP] |
| VC | 0.9 × 314 = 282.6 km/h (152.6 kt) | 23.335(a)(2): VC need not exceed 0.9 VH; VH ≈ the published max speed (at altitude — open question); ≥ VC,min = 33 √(W/S) kt = 270.4 km/h (23.335(a)(1)) |
| VD | 405.7 km/h (219 kt) | 23.335(b): max(1.25 VC = 353.3, 1.50 VC,min = 405.7) (utility, W/S ≤ 20) |
| `cl_max_clean` | 1.33 | from VS = 76 mph = 122.3 km/h [AA] at 476 kg on the **wing** area: CL = 2 m g/(ρ₀ S V²) = 1.326. For a canard aircraft this is the total-aircraft lift on the wing reference (the canard carries part of it); referred to wing + canard (6.19 m²) it is 1.07. Alternative: the [WP] stall speed 55.5 mph gives 2.49 (wing) / 2.00 (wing + canard) |
| `cl_min` | −0.8 | estimate (ratio −0.6 of `cl_max_clean`, as the Legacy) |
| VA per mass case | VS √4.4: 256.6 km/h (476 kg), 220.9 km/h (353 kg) | 23.335(c)(1) (with the [WP] stall speed: 187.3 / 161.3 km/h) |
| Flaps | none (VariEze has no flaps): no `flaps_positive`, no VF, no flap distribution | [WP], [AA] |

## Canard upwash (stage 3, Annahme/estimate)

`aerodynamics.canard_upwash_factor` = 1 + dε_u/dα = **1.06** (no
published value; the program has no default). Estimate: the wing as an
elliptically loaded lifting line on its swept quarter-chord line
(root LE 2.45 m, LE sweep 25°, c_r 0.981 / c_t 0.490 m, z = −0.10 m),
discretised into horseshoe vortices (Biot-Savart, trailing legs to
infinity aft); the upwash at the canard neutral point (x = 0.733 m,
z = 0.18 m) is ε_u/C_L = 0.0133 on the centre line, 0.0125 averaged over
the canard span with elliptic weight (0.0114 at y = 1.5 m). With the
wing lift slope a_w ≈ 4.7/rad (Helmbold for A = 9.2, reduced for the
sweep): dε_u/dα = 0.0125 · 4.7 = 0.059 ≈ 0.06. Cross-check: DATCOM-type
charts (Section 4.4.1) give d ε_u/dα of the order 0.05–0.1 at about one
wing semi-span ahead of the quarter chord. The wing in the canard
downwash (lower a_w) is not modelled (conservative for the gust slope).
Effect: canard gust increments 23.425(d) and elevator angles with 1.06
instead of the LSTB aft-tail value 0.508; airplane gust slope
a = a_w + a_c (S_c/S) · 1.06 (CS 23.341(c)).

## Masses (`mass_breakdown`, Annahme/estimate)

Only the empty mass, MTOW and fuel volume are public. Every item is an
estimate (no published breakdown; the plans are not used); positions are
our own. Notes per item in the project file.

| Item | kg | x [m] | Rationale |
|---|---|---|---|
| engine group | 92 | 3.80 | O-200 dry 77 kg [WP-O200] + mount, exhaust, oil, accessories, cowling 15 |
| propeller | 6 | 4.20 | wooden 2-blade with hub/spinner |
| nose gear (retractable) | 4.5 | 0.45 (ext. 0.38) | |
| main gear (fixed bow) | 2 × 6 | 2.62 | |
| firewall | 2.5 | 3.45 | |
| battery | 7 | 0.30 | in the nose (forward CG; assumption) |
| panel/avionics | 5 | 0.95 | |
| seats | 1.5 + 1.5 | 1.35 / 2.15 | tandem |
| flight controls, canopy, interior, wiring, fuel system | 4, 6, 3, 2.5, 2.5 | 1.6 … 3.0 | |
| winglets with rudders (`vertical_tail`) | 2 × 2.5 | 4.43 | mass of the component, rudder 0.4 kg of it; until 2026-12-15 a mass item on the wing with the same mass |
| wing (component mass incl. aileron, finish) | 38 | | estimate |
| canard (component mass incl. elevator, finish) | 9 | | estimate |
| fuselage structure | derived | | empty mass − all modelled parts |
| pilot / passenger (payload, max) | 110 / 100 | 1.35 / 2.15 | |
| strake fuel (fuel item, fuselage) | 2 × 32.76 | 2.55, y ±0.45 | the project's fuel tank is a wing BALL tank; strake tanks are entered as a fuselage `fuel` item, `fuel_kg` = 0 (decision below) |

Mass cases: A MTOW 476 kg, full fuel, pilot 80 kg, passenger 67.48 kg;
B 353 kg solo, pilot 70 kg, fuel 20 kg; C MTOW 476 kg, 2 × 100 kg, fuel
13 kg (aft-loaded).

CG limits (not published, Annahme): x = 2.50 … 2.70 m, entered as x (not
% MAC: on a canard aircraft the CG lies ahead of the wing MAC, here at
−85 … −59 % of the wing MAC). Basis: a two-surface neutral-point estimate
x_N = Σ S a x_ac / Σ S a with canard a = 5.3/rad at x_ac = 0.68 m and wing
a ≈ 3.9/rad (4.6 reduced by the canard downwash) at x_ac = 3.44 m gives
x_N ≈ 2.76 m; aft limit ≈ x_N − 7 % wing MAC, forward limit 0.20 m ahead
(canard stall / elevator power, estimate). The program's LSTB neutral
point (2.98 m) is computed with the conventional tail formula and a
negative tail arm and is not meaningful (expected gap below).

**Strake fuel (decision, stage 2).** The strakes are a wing-root glove
between the fuselage side (y = 0.30 m) and the wing; the schema has no
glove/strake component and its only tank is the wing BALL tank, which
the strakes are not (x = 2.55 m lies ahead of the wing LE at y = 0.45 m).
The fuel stays a fuselage `fuel` item: its mass goes into the fuselage
line mass, which is where the glove is attached, at its true y. `project
check` warns `item_outside_fuselage` (|y| 0.45 > half width 0.30 m) —
kept on purpose as the reminder of the open point *strakes as a
wing-root glove are not modelled* (no glove structure, no glove load
path, no fuel inertia relief on the wing root).

**Fuselage structure (stage 2).** The derived structure is spread outside
the engine compartment: the engine CG (3.80 m) lies aft of the firewall
(3.45 m), so the compartment is firewall … tail and the structure spans
nose … firewall (docs/PROJECT.md, "Fuselage structure").

## Winglets and rudders

The VariEze has Whitcomb winglets at the wing tips with outward-only
rudders [AA]; directional stability and control come from them. They are
`components.vertical_tail` with `attachment.wing_tips` and `rudder_motion:
outward_only` (docs/PROJECT.md "Fins on the wing tips"). All values are per
side and **estimates** (Annahme), none is published:

| Quantity | Value | Rationale |
|---|---|---|
| Height | 0.75 m | as in the earlier stages |
| Root chord | 0.49 m | tip chord of the wing, leading edges together |
| Tip chord, tip leading edge | 0.22 m, 0.52 m aft (35°) | ratios of the outline in [PHOTO]: tip chord 0.43 of the root chord, offset 0.70 of the height |
| Area | 0.266 m² | from the above |
| Cant, toe | 12° outboard, 0° | middle of 10 to 15° |
| Rudder | 0 to 0.50 m above the root (lower 2/3), 33 % chord, hinges 0.10 and 0.40 m, 25° outboard, 0° inboard | outward only [AA], the rest estimated |
| Rudder drive | horn arm 40 mm, 300 N m/rad, pedal gearing 0.18 N m per N, one pedal moves one rudder | Legacy [LEG], stiffness reduced for the small surface |
| Structure | fin of the Legacy [LEG]: NACA 0010, spars at 25 and 63 %, glass/PVC skins, carbon UD caps 1.0 → 0.3 mm; plies unchanged, span scaled, cap width halved with the chord | not sized; stacks `fin_*` |
| Left out | the small surface below the wing tip | the program takes fins on one side only |

## Baseline diagnostics (stage 2, 2026-12-15)

`mulabit project check examples/varieze/VARIEZE_PROJECT.json`: exit 3,
1 error, 4 warnings, 43 infos. `mulabit project run` computes all decks
(wing 29, canard 15, fuselage forward/carry-through/rear; 104 generated
cases) with exit 3 and the additional run warnings below. This list is
the acceptance target of the later stages.

Stage 1 → 2 (fuselage structure outside the engine compartment, stall
76 mph): structure 58.1 → 56.6 kg (fuselage paint on 6.25 instead of
1.11 m²), empty CG 3.222 → 2.796 m; case CG A 2.663 → 2.428, B 2.812 →
2.496, C 2.585 → 2.350 m (all three now **ahead** of the estimated limits
2.50 … 2.70 m: the CG range and the item estimates need revisiting —
data, not program); VA 187.3/161.3 → 256.6/220.9 km/h; generated cases
106 → 104; RF wing 0.941, canard 0.476, rear 0.247 unchanged, forward
4.631 → 4.002, carry-through 0.506 → 0.545.

Stage 2 → 3 (canard as pitch surface, 2026-12-15: `role: "canard"`,
`canard_upwash_factor` 1.06, loads routed by position): `project check`
exit 3 → **0**, errors 1 → **0**, warnings 4 → **2**, infos 43 → 46
(the two CG-limit warnings are infos for a canard aircraft, plus the
upwash note); `project run` exit 3 → 0, run warnings (besides the two
check warnings) 7 → **4**; generated cases 104 → 102. RF: wing 0.941
unchanged (manoeuvre-governed; the wing gust cases grow with the canard
share in a), canard 0.476 → **0.490**, forward 4.002 → **6.328**
(governing 427 at 2.269 m; the canard load is a RUPL point load at
0.733 m), rear 0.247 → **5.271** (now only the pusher engine cases and
23.473(g)), carry-through 0.545 → **2.203** (canard gust 425 VC from the
forward side). Warnings now: canard buckling 0.889 → 0.912, canard ply
0.558 → 0.570, forward sill longeron 0.105 → 0.184 (governed by the canard
gust instead of the engine torque), wing ply 0.963; gone: rear buckling
0.518, rear ply 0.293, carry-through ply 0.845. CGs unchanged (A 2.428,
B 2.496, C 2.350 m).

Stage 3 → sizing (2026-12-15): two cabin frames added as estimates
(`instrument_panel` 1.25 m, `front_seat_back` 1.95 m, purpose `other`:
without them the canopy sill longeron spanned 0.87 … 2.62 m unsupported,
column buckling RF 0.18); the sill longeron got the Legacy L profile
(40 mm edge band, 25 mm return flange, lower wall edge clamped, MIL-HDBK-17
crippling curves copied into `laminates.crippling_curves`). Then
`mulabit project optimize --apply` (finite differences, 3076 evaluations,
614 s): feasible, zone mass 41.61 → 24.75 kg (wing half 12.68 → 10.34,
canard half 2.20 → 2.35, forward fuselage 21.15 → 7.81, rear 4.16 → 3.06).
Strength RF afterwards: wing 1.001, canard 1.007, aileron 2.272, elevator
4.448, rear 3.554, forward 1.019. Canard spar cap 12 → 1 carbon UD plies
root → tip; wing spar cap 24 → 2. The lay-ups are an optimizer result on
estimated loads and geometry, not a design. Check: 0 errors, 2 warnings
(the two items outside the shell).
With the shear-centre lines computed from the sections instead of entered
(30 and 35 % chord, later on 2026-12-15): wing 0.975 (section strength,
root, A Manoever VD +4.4), canard 1.012. The wing is therefore slightly
undersized until the next optimizer run.
Re-evaluated with the computed bay torque split, the sill profile in the
section and the cap always checked as a column (2026-12-15): wing 1.001,
canard 1.007, forward 1.854, rear 3.554, carry-through 1.002; sill cap
column buckling 1.666, crippling 2.618. The optimizer had still seen the
cap as a plate (6 carbon UD plies, 1.5 mm); it passes the column check, but
a cap of UD plies only has no transverse strength: give it a fixed ply of fabric.
First elastic modes (mass case A): wing bending symmetric 9.4 Hz, canard
bending antisymmetric 11.3 Hz and symmetric 14.3 Hz.

Stage 4 (2026-12-15): sweep in the lift distributions, then the winglets as
lifting surfaces instead of mass items. `project check` and `project run`
exit 0; 127 generated cases (102 before). Smallest RF (limit loads, factor
1.5), not sized again:

| Component | Strength: before, sweep, **now** | Stability: before, sweep, **now** |
|---|---|---|
| wing | 0.975, 0.949, **0.898** section strength, root, A Manoever VD +4.4 | 1.057, 1.016, **0.152** panel buckling, spar cap, y = 3.00 m, C 441 Rud+Sch VA (before: y = 1.20 m, A Boe VC +15.2 m/s) |
| canard | 1.012, 1.012, **0.993** section strength, root, 421 VD n+4.4 C vorn | 1.420, 1.417, **1.392** wrinkling, spar web, 0.20 m, same |
| winglet | –, –, **1.761** section strength, 0.10 m, 441 Rud+Sch VA Gegenfl. + | –, –, **3.238** wrinkling, box skin, root, same |
| fuselage rear | 3.554, 3.554, **3.554** section strength, x = 3.16 m, 333/361 n=+4.4 + Motormoment | 6.981, 6.981, **6.981** wrinkling, skin, same |
| fuselage forward | 1.854, 1.826, **1.847** section strength, x = 2.744 m, Canard 425 VC −15.2 B hinten | 1.666, 1.640, **1.659** column buckling of the sill, x = 2.285 m, same |
| carry-through | 1.002, 0.987, **0.998** section strength, x = 2.744 m, Canard 425 VC −15.2 B hinten [v] | 1.955, 1.926, **1.947** wrinkling, skin, same |
| aileron | 2.272, 2.241, **2.264** section strength, y = 1.85 m, A Rollen VC ab | 3.280, 3.234, **3.269** panel buckling, skin, y = 1.49 m, same |
| elevator | 4.448, 4.519, **4.327** section strength, y = 0.59 m, 421 VD n+4.4 C vorn | 1.399, 1.426, **1.364** wrinkling, skin, y = 1.04 m, same |
| rudder | –, –, **6.671** section strength, 0.10 m, 441 VA Seitenruder voll ab | –, –, **11.868** wrinkling, skin, same |

* The spar cap was sized without winglet loads: it runs down to two carbon
  UD plies at the tip and has no core. The root moment of the winglet in the
  yawing conditions buckles it there. The optimizer has to run again; nothing was changed here.
* Sweep: lift slope of the wing × 0.947, aerodynamic centre 21 mm aft.
* The side force of the winglets goes through the wing to the spar frames and
  does not load the rear fuselage (info `tip_fin_fuselage`).
* Modes (case A): wing bending symmetric 9.2 Hz, canard bending
  antisymmetric 11.3 and symmetric 14.3 Hz.

### Lift of the horizontal surface and canard wash (2026-12-15)

The wing now carries n W less the lift of the canard (docs/PROJECT.md
"Horizontal surface and wing"). Smallest RF (limit loads, factor 1.5), no
data changed, not sized again; "before" is the last state of the section
above:

| Component | Strength: before, **now** | Stability: before, **now** |
|---|---|---|
| wing | 0.898, **1.175** section strength, 0.00 m, A Manoever VD +4.4 | 0.152, **0.157** panel buckling, spar_cap, 3.00 m, C 441 Rud+Sch VA |
| horizontal_tail | 0.993, **0.944** section strength, 0.00 m, 421 VD n+4.4 C vorn | 1.392, **1.315** wrinkling, spar_web, 0.20 m, 421 VD n+4.4 C vorn |
| vertical_tail | 1.761, **1.806** section strength, 0.10 m, 441 Rud+Sch VA Gegenfl. + | 3.238, **3.326** wrinkling, box_skin, 0.00 m, 441 Rud+Sch VA Gegenfl. + |
| fuselage/rear | 3.554, **3.554** section strength, 3.16 m, 333/361 n=+4.4 + Motormoment | 6.981, **6.981** wrinkling, skin, 3.16 m, 333/361 n=+4.4 + Motormoment |
| fuselage/forward | 1.847, **1.862** section strength, 2.74 m, Canard 425 VC -15.2m/s B hinten | 1.659, **1.674** column buckling, sill_longeron, 2.29 m, Canard 425 VC -15.2m/s B hinten |
| fuselage/carry_through | 0.998, **1.007** section strength, 2.74 m, Canard 425 VC -15.2m/s B hinten [v] | 1.947, **1.964** wrinkling, skin, 2.74 m, Canard 425 VC -15.2m/s B hinten [v] |
| wing/aileron | 2.264, **2.264** section strength, 1.85 m, A Rollen VC ab | 3.269, **3.269** panel buckling, skin, 1.49 m, A Rollen VC ab |
| horizontal_tail/elevator | 4.327, **4.290** section strength, 0.59 m, 421 VD n+4.4 C vorn | 1.364, **1.353** wrinkling, skin, 1.03 m, 421 VD n+4.4 C vorn |
| vertical_tail/rudder | 6.671, **6.671** section strength, 0.10 m, 441 VA Seitenruder voll ab | 11.868, **11.868** wrinkling, skin, 0.10 m, 441 VA Seitenruder voll ab |

* Canard: more load, because its wash moves the wing lift aft (couple
  −0.136 m × canard lift); now below 1.
* Wing root: less load. The spar cap at 3.0 m is a matter of the winglet load.
* Aircraft neutral point: 2.740 m (before, with the aft-tail downwash and
  without wash: 3.021 m); aft CG limit 2.700 m.

### Gusts at altitude and new sizing (2026-12-16)

`max_operating_altitude_m` 6096 m (20 000 ft) is an **assumption**: the
altitude up to which 23.333(c) demands the full gust. Gust load factor at VC,
mass case A: 4.44 -> 4.81; the carry-through falls from 1.007 to 0.880. With
these loads, the winglet loads and the canard wash the structure was sized
again by `mulabit project optimize --apply` (1842 evaluations, 358 s):
feasible, zone mass 25.650 -> 25.995 kg (wing half 10.30 -> 10.01, canard
half 2.35 -> 1.89, winglet 0.70 -> 0.57, forward fuselage 7.81 -> 9.10).
Wing spar cap 13 carbon UD plies at the root (before 26) and 4 at the tip
(before 2); canard spar cap 16 -> 1. Smallest RF (limit loads, factor 1.5):

| Component | Strength: before, **now** | Stability: before, **now** |
|---|---|---|
| wing | 1.139, **1.027** section strength, 0.00 m, A Boe VC +15.2 m/s | 0.157, **1.043** panel buckling, box skin, 0.00 m, A Boe VC +15.2 m/s |
| horizontal_tail | 0.944, **1.001** section strength, 0.50 m, 421 VD n+4.4 C vorn | 1.315, **1.140** panel buckling, spar cap, 1.00 m, 421 VD n+4.4 C vorn |
| vertical_tail | 1.806, **1.421** section strength, 0.00 m, 441 Rud+Sch VA Gegenfl. + | 3.326, **1.142** panel buckling, spar cap, 0.20 m, 441 Rud+Sch VA Gegenfl. + |
| fuselage/rear | 3.554, **3.554** section strength, 3.16 m, 333/361 n=+4.4 + Motormoment | 6.981, **6.980** wrinkling, skin, 3.16 m, 333/361 n=+4.4 + Motormoment |
| fuselage/forward | 1.627, **2.989** section strength, 2.29 m, 427 unsymm. 100/66 % | 1.454, **1.121** column buckling, sill longeron, 2.29 m, Canard 425 VC -15.2m/s B hinten |
| fuselage/carry_through | 0.880, **1.066** ply strength, sill longeron, 2.74 m, Canard 425 VC -15.2m/s B hinten [v] | 1.716, **1.292** wrinkling, skin, 2.74 m, Canard 425 VC -15.2m/s B hinten [v] |
| wing/aileron | 2.264, **2.264** section strength, 1.85 m, A Rollen VC ab | 3.269, **3.269** panel buckling, skin, 1.49 m, A Rollen VC ab |
| horizontal_tail/elevator | 4.290, **4.290** section strength, 0.59 m, 421 VD n+4.4 C vorn | 1.353, **1.353** wrinkling, skin, 1.03 m, 421 VD n+4.4 C vorn |
| vertical_tail/rudder | 6.671, **5.114** section strength, 0.25 m, 441 VA Seitenruder voll ab | 11.868, **8.608** wrinkling, skin, 0.10 m, 441 VA Seitenruder voll ab |

An optimizer result on estimated loads and geometry, not a design.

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
aircraft, both halves and adhesive included, **28.28 kg**; every check holds. The
faster search of that day (docs/OPTIMIZER.md, "Many steps at a time") started from
the lay-ups of 2026-12-27 (28.30 kg) and changed only the wing: the main web has one
fabric ply per side at the root instead of two, the spar cap one UD ply more
there. A second run changes nothing.

Before the sizing of 2026-12-27 the
checks of panels, wrinkling, webs and fuselage loads had been corrected before;
with them the former lay-ups (28.39 kg) had RF 0.48 (rear web of the canard), 0.56
(its nose skin), 0.80 (cockpit section), 0.92 (wing box skin) and 0.95 (webs of
the winglets).

What changed on 2026-12-27: rear web of the canard and both webs of the winglets got a 3 mm core
(released with `optimizer.core_allowed_zones` for that run; the entry is not in the
file), the solid nose skin of the canard two plies of ±45° fabric in place of one of UD, the wing box skin a
thicker but lighter core, the cockpit section a ply of UD. The rear web of the wing
and the forward sill longeron became lighter.

One zone is set by hand: the optimizer had taken a second ply of UD at +45° in the
nose skin of the canard. Two plies of ±45° fabric are balanced and hold with
0.08 kg less; the strength RF of the canard rises from 1.254 to 1.681. The runs of
2026-12-28 keep it.

What holds the zones with a margin well above 1: rear fuselage, forward skin,
winglets, control surfaces and nose skin of the wing have their fixed plies and the
smallest core of 3 mm. The spar caps of wing and canard are at the no-growth
strain (damage tolerance) at the root and at panel buckling outboard. The nose
skin of the canard would have RF 0.52 with one ply less.

One ply of ±45° fabric covers the UD plies of every spar cap on one side, the
other is bonded to the shell. Fuselage longerons have fabric above the first
and below the last UD ply (decision of the user; the fabric plies are fixed).
The original is a foam-core aircraft with wet glass lay-ups; this structure
shares only its shape. Many skins are at the minimum lay-up: thinner is not
allowed, not impossible. The spars stay at their frames
(`optimizer.move_webs` false). The concentrated loads of the hinges are not checked in
the webs. The fuselage between the two spar frames (carry-through, x = 2.744 …
3.156 m) is a structure range with lay-ups of its own.

| Component | Zone mass of the aircraft, before → now [kg] |
|---|---|
| **all, both halves** | **28.30 → 28.28** |
| wing (both halves) | 12.97 → 12.96 |
| horizontal_tail (both halves) | 3.22 → 3.22 |
| vertical_tail (both halves) | 0.85 → 0.85 |
| wing/aileron (both halves) | 1.32 → 1.32 |
| horizontal_tail/elevator (both halves) | 0.97 → 0.97 |
| vertical_tail/rudder (both halves) | 0.39 → 0.39 |
| fuselage/rear | 2.36 → 2.36 |
| fuselage/forward | 5.40 → 5.40 |
| fuselage/carry_through | 0.81 → 0.81 |

Smallest margins of the complete run with these lay-ups (`mulabit project run`,
limit loads, factor 1.5 in the margin; the smaller of both environments).
Damage tolerance is separate: no-growth strain 3000 µm/m of the carbon at limit
load, zones marked `pse` only.

| Component | Strength RF | Stability RF | Damage tolerance RF |
|---|---|---|---|
| wing | **1.779** section strength, 0.00 m, 80 C wet, A Boe VC +15.2 m/s | **1.004** panel buckling, box skin, 0.00 m, 80 C wet, A Boe VC +15.2 m/s | 1.002, spar cap |
| horizontal_tail | **1.681** section strength, 0.60 m, 80 C wet, 421 VD n+4.4 C vorn | **1.001** panel buckling, spar cap, 1.20 m, 80 C wet, 421 VD n+4.4 C vorn | 1.006, spar cap |
| vertical_tail | **1.761** ply strength, spar cap, 0.30 m, 80 C wet, 441 Rud+Sch VA Gegenfl. + | **1.628** panel buckling, spar cap, 0.30 m, 80 C wet, 441 Rud+Sch VA Gegenfl. + | 1.149, spar cap |
| fuselage/rear | **6.508** ply strength, longeron, 3.16 m, 80 C wet, 341 Boe n=+5.83 Massen B | **3.160** dimpling, skin, 3.16 m, 80 C wet, 341 Boe n=+5.83 Massen B | 4.719, longeron |
| fuselage/forward | **2.591** section strength, 2.29 m, 80 C wet, 427(b) 425 VC +15.2m/s C hinten | **1.044** panel buckling, longeron, 2.29 m, RT dry, Canard 423a VA tief A vorn | 3.430, sill longeron |
| fuselage/carry_through | **1.168** section strength, 3.16 m, 80 C wet, Hauptfwk C 479 eben L=2/3 [v] | **1.107** panel buckling, skin, 2.74 m, 80 C wet, Hauptfwk C 479 eben L=2/3 [v] | 1.052, skin |
| wing/aileron | **7.181** ply strength, skin, 1.85 m, 80 C wet, A Rollen VC ab | **3.891** panel buckling, hinge spar, 1.49 m, 80 C wet, A Rollen VC ab | – |
| horizontal_tail/elevator | **2.750** ply strength, skin, 1.03 m, 80 C wet, 421 VD n+4.4 C vorn | **2.299** crimping, skin, 1.03 m, 80 C wet, 421 VD n+4.4 C vorn | – |
| vertical_tail/rudder | **16.390** ply strength, skin, 0.40 m, 80 C wet, 441 VA Seitenruder voll ab | **7.796** crimping, skin, 0.40 m, 80 C wet, 441 VA Seitenruder voll ab | – |

Lay-ups (LIVT n = thickness distribution n of the component):

| Zone | Lay-up, outside to inside | Mass of the aircraft [kg] |
|---|---|---|
| wing box skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 6 mm / carbon_fabric 45°×1 | 5.33 |
| wing spar cap | carbon_fabric 45°×1 / carbon_ud 0° (LIVT 1) | 2.99 |
| wing nose skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 3.26 |
| wing spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45° (LIVT 2) | 0.85 |
| wing rear web | carbon_fabric 45°×1 / nomex_hrh10_1_8_3_0 3 mm / carbon_fabric 45°×1 | 0.53 |
| horizontal_tail box skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.89 |
| horizontal_tail spar cap | carbon_fabric 45°×1 / carbon_ud 0° (LIVT 1) | 0.71 |
| horizontal_tail nose skin | carbon_fabric 0°×1 / carbon_fabric 45°×3 / carbon_fabric 0°×1 | 1.20 |
| horizontal_tail spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_1_8_3_0 3 mm / carbon_fabric 45° (LIVT 2) | 0.25 |
| horizontal_tail rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.18 |
| vertical_tail box skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.59 |
| vertical_tail spar cap | carbon_fabric 45°×1 / carbon_ud 0° (LIVT 1) | 0.05 |
| vertical_tail nose skin | carbon_fabric 45°×3 | 0.12 |
| vertical_tail spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45° (LIVT 2) | 0.05 |
| vertical_tail rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.04 |
| wing/aileron skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 1.26 |
| wing/aileron hinge spar | carbon_fabric 45°×2 | 0.06 |
| horizontal_tail/elevator skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.92 |
| horizontal_tail/elevator hinge spar | carbon_fabric 45°×2 | 0.04 |
| vertical_tail/rudder skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.38 |
| vertical_tail/rudder hinge spar | carbon_fabric 45°×2 | 0.01 |
| fuselage/rear skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 0°×1 | 2.20 |
| fuselage/rear longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×2 | 0.16 |
| fuselage/rear sill longeron | carbon_fabric 0°×2 / carbon_fabric 45°×2 / carbon_ud 0°×12 / carbon_fabric 45°×2 / carbon_fabric 0°×2 | 0.00 |
| fuselage/forward skin | carbon_fabric 0°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 0°×1 | 4.47 |
| fuselage/forward longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×2 | 0.53 |
| fuselage/forward sill longeron | carbon_fabric 45°×1 / carbon_ud 0°×4 / carbon_fabric 45°×1 | 0.40 |
| fuselage/carry_through skin | carbon_fabric 0°×1 / carbon_ud 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_1_8_3_0 4 mm / carbon_fabric 0°×1 | 0.73 |
| fuselage/carry_through longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 6 mm / carbon_fabric 45°×1 | 0.07 |
| fuselage/carry_through sill longeron | carbon_fabric 45°×4 | 0.01 |

An optimizer result on estimated loads and geometry, not a design. Margins
close to 1 are what an optimizer aims at; they leave no reserve for the
assumptions.

**Expected configuration gaps** (the program models a conventional aft-tail tractor; stage 3 status in brackets):

| Diagnostic / result | Cause |
|---|---|
| ERROR `horizontal_tail/tail_arm`: L_H = −2.012 m not positive | canard entered as `horizontal_tail` (NP x = 0.733 m ahead of the wing shear centre 2.744 m) [**resolved** stage 3: `role: "canard"`, the negative arm is valid] |
| WARNING `mass_cases/cg_limits` (both limits outside the wing MAC, −85.4 / −59.2 % MAC) | canard CG range lies ahead of the wing MAC; limits in % wing MAC are no criterion [**resolved**: info for a canard aircraft] |
| WARNING `mass_breakdown/item_outside_fuselage` strake_fuel (\|y\| 0.45 > 0.30 m) | strakes (wing-root glove) not representable; kept on purpose (section „Strake fuel“) |
| WARNING `mass_breakdown/item_outside_fuselage` main_gear (\|y\| 0.55 > 0.30 m) | fixed main-gear bow on the fuselage: the wheel lies outside the shell by design |
| info `cg_in_limits` A, B, C: CG 2.428 / 2.496 / 2.350 m ahead of the forward limit 2.50 m | empty CG 2.796 m with the structure nose … firewall; estimated item positions and CG range not refitted (open) |
| LSTB neutral point 2.984 m, downwash 1 − dε/dα from LSTB, `downwash_parameter` 1.9 | conventional tail formulas; canard upwash on the wing / downwash on the inner wing not modelled [**partly**: the regulation loads use the entered upwash 1.06; the LSTB block of the wing deck (aircraft neutral point 2.984 m, LSTB elevator angles of the trim cases) still uses the aft-tail model and is not meaningful; the canard downwash on the wing is not modelled] |
| canard cases 23.421–23.425 (e.g. „421 VD n+4.4 C vorn“) and „HLW“ RULA resultants applied to the **rear** fuselage segment and to the carry-through „[h]“: rear RF 0.247, buckling 0.518, ply 0.293 at x = 4.20 m; carry-through ply RF 0.845 | tail loads are routed to the aft cantilever; the canard root is at the nose (frames 0.749/0.864 m, purpose `tail_attachment`) [**resolved**: loads routed by position, „Canard …“ cases on the forward cantilever (RUPL point load at 0.733 m) and the carry-through „[v]“] |
| WARNING canard `buckling` 0.889 / `ply_strength` 0.558 | canard balancing loads from the tail formulas with negative arm (and lay-up not sized) [stage 3: 0.912 / 0.570; the trim formula is exact for the negative arm (hand check), the canard lifts; the lay-up is the unsized Legacy one — data] |
| forward segment „333/361 n=+4.4 + Motormoment“ | engine torque 23.361 applied to the forward cantilever (tractor default); pusher engine sits on the rear segment [**resolved**: engine cases on the rear cantilever; open: the engine (3.80 m) lies inside the rear cantilever, so its mass is a RUPL lump, the torque acts on every rear cut and the 23.363 side load covers only the propeller beyond the free end] |
| no 23.479–23.485 main-gear reactions; 23.473(g) only as rear-segment inertia case; main-gear point inside the wing root chord counted as wing-carried | fixed main gear on the **fuselage** (bow at 2.62 m) has no landing cases; schema has gear landing only for wing-mounted gear |
| no `vertical_tail`: no 23.441–23.445 fin/rudder cases, no fin deck | winglets with rudders not representable [**resolved** stage 4: fins on the wing tips, section „Winglets and rudders“] |

**Data issues** (inputs of this example, not program defects):

| Diagnostic / result | Note |
|---|---|
| WARNING `wing/ply_strength` 0.963, wing RF 0.941 (box skin at the root, „A Manoever VD +4.4“) | Legacy lay-ups not resized for this wing (stage 1); utility +4.4 exceeds the published VariEze +2.5 g |
| WARNING `fuselage/forward/buckling` sill longeron 0.117 (crippling at 2.269 m) | sill longeron stack/width of the Legacy, not sized |
| `cl_max_clean` 1.33 (wing reference) | from the [AA] stall speed 76 mph; alternative [WP] 55.5 mph (CL 2.49) |

**Unexpected** (to be checked by the program owner): none found that is not
explained by the canard/pusher configuration above. Silent point: the
out-of-limit CGs are infos (with a mass breakdown), not warnings.

## Drag (`aerodynamics.drag_measurements`, 2026-12-28)

Full-scale airplane in the NASA Langley 30- by 60-foot tunnel, trimmed at the
middle centre of gravity, without leading-edge droop, propeller off, inlet
closed (no cooling air), nose gear off, main gear without fairings, Reynolds
number 1.6 million, S = 4.98 m²:

* L. P. Yip, NASA TP-2382 (1985), fig. 11 (curve, read to ±0.0005);
* L. P. Yip, P. F. Coy, ICAS-82-6.8.2 (1982), fig. 14b: measured points with the
  elevator at 0°, taken to trim with the elevator drag of TP-2382 fig. 16.

They differ by 0.0012 to 0.0021 up to C_L 0.7; entered is the mean at C_L 0.2 to 0.95.
Main gear after TP-2382 fig. 18: C_D 0.0085 without fairings (0.042 m², taken off),
0.0042 with fairings (0.021 m², entered in `drag_penalty`).

Cooling air is missing in the tunnel. Level flights in the designer's
newsletters (Canard Pusher 12, 13 and 22, power in percent, mass and temperature
not stated) give C_D 0.001 less to 0.005 more than the tunnel, depending on the
propeller efficiency (0.75 to 0.84). Entered: 0.010 m² (C_D 0.002), **assumption**.

The computed drag of the canard rises too early (its section GU25-5(11)8 loses
lift at about 6° in the section solver): +7 % at C_L 0.6. Table I of TP-2382 also
gives chords, dihedral and incidences that differ from the geometry estimated
here (root chord 1.058 m, tip chord 0.405 m, dihedral −4°, incidence +1.2° to
−1.8°, canard incidence 0°); the example is not changed yet.

## Open data questions

* Canard span, wing sweep, taper, winglet size/cant: not public (estimates above).
* Fuel 24 US gal [WP] vs 26 USG [AA]; stall 55.5 mph [WP] vs 76 mph [AA] (76 used); length 4.27 m [WP] vs 4.32 m [AA] for the same 14 ft 2 in.
* Whether the 4.98 m² wing area includes the strakes / centre section.
* Strakes as a wing-root glove (structure, load path, fuel inertia relief on the wing root) are not modelled; the strake fuel is a fuselage item.
* „GA(W)-1 mod“: nature of the modification; copyright status of the GU25-5(11)8 coordinates (UIUC database, University of Glasgow origin) not determined.
* CG range, V-speeds, empty-mass breakdown: not public (derived/estimated).
