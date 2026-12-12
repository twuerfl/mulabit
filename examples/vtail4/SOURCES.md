# Sources and assumptions for `VTAIL4_PROJECT.json`

`VTAIL4_PROJECT.json` is a **generic** four-seater in the configuration of
the Beechcraft V35B Bonanza: low wing, V-tail with ruddervators, tractor
engine of 285 hp, utility category, 3400 lb. Only **public data** is used.
**The structure is our own composite design, not the structure of the real
aircraft** (which is sheet metal), the lay-ups are sized by the
optimizer, and the landing gear is **fixed** (project decision; the original
retracts it). This is **not** manufacturer data, not a strength
substantiation and not intended for certification, construction, repair or
operation. "Beechcraft" and "Bonanza" are names of their owners; this
example is not affiliated with them.

Every value below has a source key or is marked **estimate** with its
reason. Retrieved on 2026-12-15. Conversion: 1 in = 0.0254 m, 1 lb =
0.45359 kg, 1 kt = 1.852 km/h, 1 hp = 0.7457 kW, 1 sq ft = 0.092903 m².

## Sources

| Key | Source |
|---|---|
| [TCDS] | FAA Type Certificate Data Sheet 3A15, rev. 98, section XI (Model V35B) and "Specifications Pertinent to All Models" (datum, equipment list with weights and arms) |
| [ECK] | J. C. Eckalbar, *Flying the Beech Bonanza*, 1997, ch. 1 (airfoils, incidence, squared tips, tail dimensions; the author measured the tail with a tape and calls the values "only roughly accurate") |
| [AA] | all-aero.com, "Beechcraft 35 Bonanza", two data blocks of the V35B and the block of the V35TC: <https://all-aero.com/2024/01/01/beechcraft-35-bonanza/> |
| [UIUC-A] | D. Lednicer, *The Incomplete Guide to Airfoil Usage* (Beech 35 Bonanza: NACA 23016.5 / NACA 23012): <https://m-selig.ae.illinois.edu/ads/aircraft.html> |
| [TR824] | I. H. Abbott, A. E. von Doenhoff, L. S. Stivers, NACA Report 824, 1945 (NACA 23012, 23015: moment about the aerodynamic centre; equations of the 230 mean line and the four-digit thickness form) |
| [ENG] | Continental 520 series specification sheet (distributor copy, airpowerinc.com): IO-520-BB 462.7 lb. **Read only as a search-engine excerpt**, the document itself was not accessible |
| [AC239] | FAA AC 23-9 (1988), V-tail loads; NACA Report 823 (1945): docs/PROJECT.md, "V-tail" |
| [FAR23] | 14 CFR Part 23 before Amdt. 23-64, §§ 23.333–23.345, 23.423, 23.441, 23.473–23.499 |
| [LEG] | `examples/legacy/SOURCES.md` (materials, minimum lay-ups, finish, gyration ratios reused) |

## Datum

x = 0 is the datum of [TCDS]: 83.1 in forward of the jack pads on the front
spar. No shift. The front spar therefore lies at x = 83.1 in = 2.111 m
(assuming the jack pads on the spar line), and every arm of [TCDS] is
entered directly as x. The spinner lies ahead of the datum (negative x).
z = 0 is the propeller axis.

## Which span and area

| Pair | Where |
|---|---|
| 32 ft 10 in, 177.6 sq ft | earlier models ([AA]: F35) |
| **33 ft 6 in, 181 sq ft** (used) | [AA]: V35B, both blocks; N35 |

[ECK] explains the difference: the squared tips from the M35 on added "a
little more than seven inches" of span and 3.3 sq ft. The two pairs differ
by 8 in and 3.4 sq ft, so each pair is consistent in itself and the larger
one belongs to the V35B. Mixed pairs (33 ft 5 in with 177.6 sq ft) occur in
the data of the K35 in [AA] and are not used.

## Geometry

| Quantity | Value in the project | Source |
|---|---|---|
| Wing span | 33 ft 6 in = 10.21 m, b/2 = 5.105 m | [AA] |
| Wing area | 181 sq ft = 16.816 m² | [AA] |
| Wing taper | 0.5: c = 2.196 → 1.098 m, trapezoid, square tip | **estimate** (chords are in none of the sources; 0.5 is usual for the class), root chord from the area |
| Wing x position | front spar unswept at x = 2.111 m = 25 % chord: root LE 1.562 m, tip LE 0.2745 m further aft | spar [TCDS]; 25 % **estimate**, plausibility: the CG range of [TCDS] becomes 15.9 … 28.9 % MAC, the tank arm (+75 in) lies in the nose box ahead of the spar |
| MAC | 1.708 m, LE at x = 1.684 m | derived |
| Airfoils | NACA 23016.5 at the root, 23012 at the tip, thickness linear between them | [ECK], [UIUC-A]; coordinates from the equations in [TR824] (closed trailing edge). Entered as 7 profile steps of constant thickness over 0.5 … 0.75 m (see "Schema gaps") |
| Incidence | 4° at the root, 1° at the tip: incidence 4°, washout −3° | [ECK] |
| Airfoil moment | −0.007 (root), −0.014 (tip) | [TR824] for 23015 and 23012; the root value is an **estimate** for 16.5 % |
| Wing dihedral, height | 6°, root LE z = −0.36 m | **estimate** (low wing inside the fuselage outline) |
| Flap | y 0.62 … 2.90 m, 25 % chord, 30° | travel [TCDS]; span and chord **estimate** |
| Aileron | y 2.95 … 4.85 m, 25 % chord, ±20° | travel [TCDS]; span and chord **estimate** |
| Effective angles | flap 0.61 · 0.55 · 30° = 10.1°; aileron 0.61 · 0.75 · 20° = 9.2°, one third 0.61 · 6.7° = 4.1° | thin-airfoil τ for 25 % chord = 0.61, effectiveness factors **estimate** [LEG] |
| −dc_m/dα_eff | 0.019/° (25 % chord), 0.015/° (35 %) | thin-airfoil theory |
| V-tail panel | dihedral 33°, span 68 in = 1.727 m, chords 50.5 and 35.5 in = 1.283 and 0.902 m, both panels 40.6 sq ft = 3.773 m² | [ECK], text. Table 1 of [ECK] (36.4 and 23.6 sq ft projected) corresponds to 43.4 sq ft: the same tape measurement is not consistent to better than 7 %; the dimensions are used |
| V-tail position | root LE x = 6.468 m, z = 0.15 m, tip LE 0.45 m aft of the root LE | **estimate**: tip trailing edge at the aft end of the published length, tip height 7 ft 7 in above the ground |
| V-tail airfoil | NACA 0010 | **estimate** (not in the sources) |
| V-tail incidence | 0° | **estimate**; it shifts only the ruddervator angle of the trimmed cases |
| Ruddervator | y 0.18 … 1.68 m, 35 % chord | **estimate** |
| Fuselage length | 26 ft 5 in = 8.05 m: x = −0.25 … 7.80 m | [AA]; the spinner tip 0.28 m ahead of the propeller (+1 in, [TCDS]) is an **estimate** |
| Fuselage outline | half width 0.57 m, height 1.40 m at the cabin | cabin 42 in wide, 50 in high inside [AA] + walls; the rest of the outline is an **estimate** |
| Overall height | 7 ft 7 in = 2.31 m: ground at z = −1.22 m, tail tip z = 1.09 m | [AA]; split **estimate** (propeller clearance 0.20 m; 23.925 asks for 7 in = 0.18 m) |

## Control travels [TCDS]

| Quantity | Value | Note |
|---|---|---|
| Elevator action | 22.5° up, 19° down | |
| Rudder action | 26° (used) | the sheet gives 23° up / 26° down on the left and 26° up / 23° down on the right panel; the format takes one limit, the larger one is used (conservative) |
| Combined | 44° up, 40° down (used) | the sheet gives left 44/37, right 35/40; the larger value of each direction is used |
| `elevator_full_effective_deg` | 9.5° = 0.71 · 0.6 · 22.5° | thin-airfoil τ for 35 % chord, effectiveness 0.6 **estimate** [LEG]; one value for both directions, the larger travel is used |
| Gearings | control wheel 0.33 m (pitch), 0.30 m (roll), pedals 0.16 m | **estimate**: travel of the control per radian of the surface |

## Speeds and load factors

| Quantity | Value | Source |
|---|---|---|
| Category | utility, n = +4.4 / −1.76, flaps 2.0 | [TCDS], [FAR23] |
| VA | 132 kt CAS = 244.5 km/h at 3400 lb, ∝ √m for the lighter cases | [TCDS] |
| VC | 165 kt CAS = 305.6 km/h | [TCDS] (maximum structural cruising speed) |
| VD | 216.7 kt = 401.3 km/h = VNE / 0.9 | VNE 195 kt CAS [TCDS]; VD itself is not published; above 1.5 · 33 √(W/S) = 214.5 kt |
| VF | 122 kt CAS = 225.9 km/h, flaps 30° | [TCDS]. The 15° limit (152 kt) is not used, see "Schema gaps" |
| `cl_max_clean` | 1.403 | from VA = VS √4.4 at 3400 lb: VS = 62.9 kt. [AA] gives 64 kt without saying CAS or IAS (1.355) |
| `cl_max_flaps` | 1.84 | stall 55 kt with gear and flaps down [AA], first V35B block and V35TC (second V35B block: 51 kt, 2.13) |
| `cl_min` | −0.85 | **estimate** (−0.6 of the positive value) |
| Fuselage NP shift, downwash parameter | 5 % MAC, 1.9 | **estimate** [LEG] |

The speeds of the certificate sheet are kept although the fixed gear would
make the aircraft slower.

## Engine and propeller

Continental IO-520-BB, 285 hp = 212.5 kW at 2700 rpm for take-off and
continuous, six cylinders [TCDS]. McCauley 3A32C406, three blades, 80 in =
2.032 m, 63 lb + spinner 5 lb at +1 in [TCDS] items 18(a), 18(b).

## Masses

Empty mass 2110 lb = 957.1 kg: standard empty weight of the V35B in the
second block of [AA] (the first block: 2204 lb). It is **taken over** for
this composite design with fixed gear: **estimate**, the retraction
mechanism is assumed to weigh as much as the larger legs and the fairings.

| Item | kg | x | Source |
|---|---|---|---|
| engine group | 254 | 24 in | 209.9 kg [ENG] + mount with nose-gear support 14, exhaust 8, oil 8.5 (10 qt [TCDS]), baffles and cowling 14: **estimates**; CG **estimate** between oil (+25 in), alternator (+11 in) and starter (+39 in) [TCDS] |
| propeller, spinner | 30.84 | 1 in | [TCDS] |
| nose gear | 15 | 14 in | wheel and tyre 10 lb at +12 in [TCDS], leg and fairing **estimate** |
| main gear | 2 × 25 | 94 in | wheels, brakes, tyres (19 + 24 lb the pair) at +97 in [TCDS], legs and fairings **estimate** |
| battery | 11.34 | 45 in | [TCDS] item 310(a) |
| unusable fuel | 2 × 8.16 | 75 in | 3 US gal per tank [TCDS] at 6 lb/gal |
| firewall | 6 | 1.27 m | **estimate** (station between the battery positions ahead of, +45 in, and behind, +54 in, the firewall [TCDS]) |
| cabin structure | 75 | 2.40 m | **estimate**: floor, seat rails, spar frames with fittings, door and window frames |
| panel, avionics | 27 | 1.60 m | **estimate** |
| seats | 2 × 10, 2 × 7 | 87, 123 in | masses **estimate**; arms +85, +121 in [TCDS] plus 2 in |
| controls 16, doors and windows 28, interior 20, heating 6, wiring 9, fuel system 5 | 84 | see project | **estimates** (fuel system at the boost pump, +74 in [TCDS]) |
| wing with flaps and ailerons | 200 | 33 % chord | **estimate**: 11.9 kg/m², as the Legacy example; plus mass balance 2 × 1.2 kg |
| V-tail with ruddervators | 22 | 35 % chord | **estimate**: 5.8 kg/m², as the Legacy example; plus mass balance 2 × 1.5 kg |
| finish on the fuselage 5.0, sill longerons 3.9 | 8.9 | — | computed |
| fuselage shell | 117.3 | 144 in | derived: the rest of the empty mass, spread with the perimeter aft of the firewall (7 kg/m² with frames and joints: plausible) |
| **empty** | **957.1** | **80.0 in** | |

Payload: front seats +85 in, rear seats +121 in, baggage +150 in (270 lb),
fuel 74 US gal usable at +75 in [TCDS], 6 lb/gal = 201.4 kg; tank y 0.62 …
2.75 m **estimate**.

| Case | Loading | Mass | CG | Limits [TCDS] at this weight |
|---|---|---|---|---|
| A | 2 × 111 kg front, 2 × 80.85 kg rear, full fuel | 1542.2 kg = 3400 lb | 84.39 in | 82.1 … 84.4 |
| B (forward) | 2 × 77 kg front, full fuel | 1312.5 kg | 79.84 in | 77.0 … 85.7 |
| C (aft) | 4 × 77 kg, 30 kg fuel | 1295.1 kg | 85.38 in | 77.0 … 85.7 |
| D (light) | pilot 77 kg, 30 kg fuel | 1064.1 kg | 80.26 in | 77.0 … 85.7 |

The payload of case A is chosen to reach the maximum weight inside the
range; it lies at the aft limit. (Since the carbon sizing of 2026-12-16 1 kg
per person sits in front instead of behind: the lighter sill longerons leave
1.4 kg more to the shell, which moved the CG 1.1 mm aft, 0.8 mm past the
limit.) Four persons of 77 kg with full fuel (1466.5
kg, 3233 lb) give 84.1 in against an aft limit of 84.9 in. The baggage
compartment is empty in all four cases: with baggage the rear seats have to
be lighter.

**The empty CG depends on estimates that were revised once.** The first set
(engine group 246 kg, V-tail 28 kg, no item for the cabin structure) gave an
empty CG of 85.7 in and cases A and C aft of the range. Revised: the cabin
structure as an item of its own (75 kg out of the shell, which is spread with
the perimeter and puts too much mass into the tail cone), the V-tail with
the areal mass of the Legacy example, 8 kg more for engine mount and cowling.
Result 80.0 in. The range is thus met with plausible masses, but it is not
an independent confirmation of them. For comparison, a published
loading example for this family (safety highlights report of the AOPA Air
Safety Foundation, read only as a search-engine excerpt, model not stated)
has an empty weight of 2167 lb at about 78.5 in.

`cg_limits` holds the three points of [TCDS] (landing gear extended),
straight lines between them: 3400 lb: 82.1 … 84.4 in; 3000 lb: 78.0 … 85.7
in; 2900 lb and below: 77.0 … 85.7 in. The load cases use the limits at
the weight of the mass case; the point at 3000 lb has no mass case of its
own (info `cg_limits`). Against the outer range for all weights (first
version of this example) the largest panel load of the V-tail falls from
6466 to 6230 N (−3.6 %).

### Fixed or retractable gear

[TCDS] states the CG range for the landing gear **extended**, and the fixed
gear stands where the extended gear of the original stands (wheels +12 and
+97 in). The fixed gear therefore corresponds to the certified range without
any correction.

| | A | B | C | D |
|---|---|---|---|---|
| CG shift of the whole gear (65 kg at 75.6 in) | −0.39 in | −0.22 in | −0.52 in | −0.30 in |
| of which nose gear / main gear | −0.68 / +0.31 | −0.75 / +0.54 | −0.83 / +0.34 | −0.93 / +0.65 |
| gear 20 kg heavier | −0.24 in | −0.21 in | −0.30 in | −0.26 in |
| nose gear 20 in further aft (retracted) | +0.19 in | +0.23 in | +0.23 in | +0.28 in |

(The shift of the whole gear is against the aircraft without gear, the two
shares are moments about the CG of the case.) The fixed gear moves the CG
forward, away from the critical aft limit; with the nose gear retracted aft
case A would leave the range (84.58 in). **The fixed gear stays.**

## Structure (own design, preliminary)

Conventional layout from the materials of [LEG] (E-glass fabric, carbon UD,
PVC foam 80 kg/m³); all thicknesses are **estimates**, chosen as plausible
engineering values before the first run and **not tuned**. They were the
starting point of the sizing (next section).

| Part | Lay-up |
|---|---|
| Wing | front spar 25 %, rear web 70 % chord; caps 80 mm wide, carbon UD 8.0 mm at the root → 0.5 mm at the tip; web ±45 glass 2 × 1.25 → 2 × 0.5 mm on 10 mm foam; box skin 0.50 + 0.25 mm glass on 8 mm foam; nose skin 0.75 + 0.50 mm on 6 mm |
| V-tail | spar 30 %, rear web 62 %; caps 50 mm wide, carbon UD 2.5 → 0.5 mm; web 2 × 0.75 → 2 × 0.5 mm on 8 mm; skins 0.50 + 0.25 mm on 5 mm |
| Control surfaces | skin 0.50 + 0.25 mm on 3 mm foam, hinge spar at 10 % chord |
| Fuselage front | skin 0.75 + 0.75 mm on 10 mm, longerons top and bottom with 6 carbon UD plies |
| Fuselage rear | skin 0.50 + 0.50 mm on 8 mm, longerons with 6 carbon UD plies |
| Sill longerons | L profile, 50 mm edge band, 30 mm flange, 12 carbon UD plies |

Frames: firewall 1.27 m, instrument panel 1.66, front spar 2.111, rear web
3.099, rear seat back 3.48, cabin end 4.10, tail cone 5.00 and 5.90, tail
spars 6.853 and 7.263 m. Spars and tail spars follow from the geometry, the
others are **estimates**.

**Cabin.** Windshield, one front window on the left, the cabin door with
its window on the right, one rear window per side, a carrying roof. All
dimensions are **estimates** from the general layout of the type (one cabin
door on the right above the wing), none is measured:

| Opening | x | z | Side |
|---|---|---|---|
| windshield (open to the top, carries nothing) | 1.45 … 2.00 m | above 0.22 m | — |
| front window | 2.08 … 3.00 m | 0.22 … 0.60 m | left |
| door | 2.08 … 3.00 m | 0.05 … 0.60 m | right |
| rear windows | 3.12 … 3.85 m | 0.22 … 0.52 m | both |

The posts are the strips between them, 80 mm wide at x = 2.04 m and 120 mm
at x = 3.06 m, with the lay-up of the forward fuselage longerons
(**estimate**, not sized). The sill longerons run along the lower edges from
the firewall to the cabin end. Method and assumptions: docs/PROJECT.md "Side
openings with a carrying roof". The door is computed on **both** sides.

Further **estimates** [LEG]: gyration ratios 0.38 and 0.39, actuator
stiffnesses, horn arms, masses of the control surfaces and their balances,
the wing fittings (main spar x, y, z, rear spar x, z; rigid).

## Tested materials and present lay-ups (2026-12-16)

**This section describes the example as it is.** Carbon and honeycomb only
(decision of the user; mixed glass and carbon faces were not sized): carbon fabric
T700/#2510 plain weave (`carbon_fabric`, 0.218 mm), carbon UD T700/#2510
(`carbon_ud`, 0.25 mm), B-basis values of the AGATE reports named in
`library/composites.json`; core aramid honeycomb HRH-10, 48 kg/m³ (1/8-3.0) or
32 kg/m³ (3/16-2.0), chosen by the optimizer per zone. The wet shear values of
both and all hot ratios of the 32 kg/m³ core are **assumptions**. The margins
are the smallest over two environments, room temperature dry and 80 °C wet.
The values hold for prepreg; a wet hand lay-up is weaker.

Minimum lay-ups (decision of the user): skins at least 0.4 mm outside (two
plies of fabric) and 0.2 mm inside (one ply); webs and hinge spars 0.2 mm per
side; longerons also two plies of UD. Smallest core heights 5 mm (skins) and
3 mm (control surfaces) are assumptions of the example, like those of the
webs. Impact, hail and walking loads are not checked by the program. Carbon
against aluminium fittings needs an insulating layer; it is not in the
masses. Damage tolerance covers the zones marked `pse`: box skins, spar caps,
main spar webs, fuselage skins and longerons.

Sized by `mulabit project optimize --apply`: feasible, zone mass of the
whole aircraft (both halves) 84.44 kg, of one half with the fuselage 52.65 kg
(before with glass fabric and PVC foam: 141.04 and 88.86 kg), 6089 evaluations, 865 s.
The spars stay at their frames (`optimizer.move_webs` false). Three runs, each
from the result of the one before; evaluations and times are the sums.
The fuselage between the two spar frames (carry-through, x = 2.111 … 3.099 m) is a
structure range with lay-ups of its own since the last run; before it shared
the lay-up of the forward fuselage. Zone mass with the split 56.43 → 52.65 kg.
The step between the two lay-ups at the frame (ply drops, overlap) is not
modelled and not in the masses.

| Component (wing, tail: one half) | Zone mass, glass → carbon [kg] | Run time [s] |
|---|---|---|
| wing | 40.17 → 22.95 | 529 |
| horizontal_tail | 4.87 → 3.19 | 174 |
| wing/flap | 3.48 → 2.66 | 9 |
| wing/aileron | 1.95 → 1.61 | 3 |
| horizontal_tail/ruddervator | 1.71 → 1.38 | 3 |
| fuselage/rear | 21.64 → 13.84 | 80 |
| fuselage/forward | 15.04 → 2.85 | 36 |
| fuselage/carry_through | (in forward) → 4.18 | 6 |

Smallest margins of the complete run with these lay-ups (limit loads, factor
1.5 in the margin; damage tolerance: no-growth strain 3000 µm/m of the carbon
at limit load, zones marked `pse` only):

| Component | Strength RF | Stability RF | Damage tolerance RF |
|---|---|---|---|
| wing | **2.063** section strength, 2.50 m, 80 C wet, A Manoever VA +4.4 | **1.000** wrinkling, box skin, 1.50 m, 80 C wet, A Manoever VA +4.4 | 1.522 |
| horizontal_tail | **2.151** section strength, 0.10 m, 80 C wet, 5f- HR auf+SR VA A vorn | **1.006** panel buckling, spar web, 0.20 m, 80 C wet, 5f- HR auf+SR VA A vorn | 1.348 |
| fuselage/rear | **1.550** section strength, 6.85 m, 80 C wet, VLW 441- Ruder VA A vorn | **1.041** column buckling, sill longeron, 3.85 m, 80 C wet, VLW 5f+ HR ab+SR VA A hinten | 1.386 |
| fuselage/forward | **1.930** section strength, 2.03 m, 80 C wet, 333/361 n=+4.4 + Motormoment | **1.073** column buckling, sill longeron, 2.03 m, 80 C wet, 333/361 n=+4.4 + Motormoment | 2.445 |
| fuselage/carry_through | **1.192** section strength, 2.11 m, 80 C wet, 333/361 n=+4.4 + Motormoment [v] | **1.018** wrinkling, skin, 3.05 m, 80 C wet, VLW 423a VA hoch A vorn [h] | 1.076 |
| wing/flap | **3.702** ply strength, skin, 1.07 m, 80 C wet, A Klappen VF Gegenboe + Strahl 75% MCP | **1.413** panel buckling, skin, 1.07 m, 80 C wet, A Klappen VF Gegenboe + Strahl 75% MCP | – |
| wing/aileron | **5.383** section strength, 3.33 m, 80 C wet, A Rollen VC ab | **1.436** panel buckling, skin, 3.33 m, 80 C wet, A Rollen VC ab | – |
| horizontal_tail/ruddervator | **5.156** section strength, 0.48 m, 80 C wet, 5f+ HR ab+SR VA A hinten | **1.381** panel buckling, skin, 0.48 m, 80 C wet, 5f+ HR ab+SR VA A hinten | – |

Lay-ups (LIVT n = thickness distribution n of the component):

| Zone | Lay-up, outside to inside | Mass, glass → carbon [kg] |
|---|---|---|
| wing box skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 10 mm / carbon_fabric 45°×1 | 20.50 → 9.56 |
| wing spar cap | carbon_fabric 0°×2 / carbon_ud 0° (LIVT 1) / carbon_fabric 45°×1 | 3.72 → 3.49 |
| wing nose skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 45°×1 | 13.57 → 4.77 |
| wing spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_1_8_3_0 3 mm / carbon_fabric 45° (LIVT 2) | 1.61 → 4.60 |
| wing rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 2 mm / carbon_fabric 45°×1 | 0.77 → 0.52 |
| horizontal_tail box skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_1_8_3_0 5 mm / carbon_fabric 45°×1 | 2.18 → 1.38 |
| horizontal_tail spar cap | carbon_ud 0° (LIVT 1) | 0.35 → 0.32 |
| horizontal_tail nose skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 45°×1 | 1.94 → 1.21 |
| horizontal_tail spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_3_16_2_0 2 mm / carbon_fabric 45° (LIVT 2) | 0.27 → 0.17 |
| horizontal_tail rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 2 mm / carbon_fabric 45°×1 | 0.14 → 0.10 |
| wing/flap skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 3.18 → 2.47 |
| wing/flap hinge spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 0.30 → 0.19 |
| wing/aileron skin | carbon_fabric 45°×1 / carbon_fabric 0°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 1.76 → 1.50 |
| wing/aileron hinge spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 0.19 → 0.12 |
| horizontal_tail/ruddervator skin | carbon_fabric 45°×1 / carbon_fabric 0°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 1.52 → 1.29 |
| horizontal_tail/ruddervator hinge spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 0.19 → 0.09 |
| fuselage/rear skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 45°×1 / carbon_fabric 0°×1 | 19.20 → 12.22 |
| fuselage/rear longeron | carbon_fabric 45°×2 / carbon_ud 0°×2 / nomex_hrh10_3_16_2_0 6 mm / carbon_fabric 0°×1 | 2.08 → 1.46 |
| fuselage/rear sill longeron | carbon_fabric 45°×4 | 0.36 → 0.15 |
| fuselage/forward skin | carbon_fabric 0°×2 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 0°×1 | 12.89 → 2.41 |
| fuselage/forward longeron | carbon_ud 0°×2 / carbon_fabric 90°×1 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 0°×1 | 0.72 → 0.21 |
| fuselage/forward sill longeron | carbon_ud 0°×7 | 1.43 → 0.23 |
| fuselage/carry_through skin | carbon_fabric 0°×3 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 9 mm / carbon_fabric 45°×1 / carbon_fabric 0°×3 | (in forward) → 3.66 |
| fuselage/carry_through longeron | carbon_ud 0°×2 / nomex_hrh10_3_16_2_0 10 mm / carbon_fabric 0°×1 | (in forward) → 0.14 |
| fuselage/carry_through sill longeron | carbon_ud 0°×10 | (in forward) → 0.38 |

An optimizer result on estimated loads and geometry, not a design. Margins
close to 1 are what an optimizer aims at; they leave no reserve for the
assumptions. Adhesive between core and faces is not in the masses.

## Results of the preliminary design (2026-12-15)

**Before the sizing**, generic materials at room temperature; the present
state is in the section above.

`mulabit project run`: exit 0, no errors. RF = reserve factor against
ultimate (limit loads, factor 1.5), smallest of strength and of stability:

| Component | Strength RF | Stability RF |
|---|---|---|
| wing | 1.568 section strength, y = 1.25 m, A 479 eben L=0 (landing) | **0.685** (0.676 before the balancing tail load was in the wing cases) panel buckling, box skin at the root, A Manoever VA +4.4 |
| V-tail | 1.218 section strength, root, 5f− HR auf+SR VA A vorn | 1.121 panel buckling, box skin, y = 0.20 m, same case |
| fuselage rear | **0.599** section strength and ply strength (skin) at x = 6.853 m, VLW 5f− HR auf+SR VA A vorn | 2.015 wrinkling, same place and case |
| fuselage forward | 2.761 section strength, x = 2.030 m, 333/361 n=+4.4 + Motormoment | 3.222 column buckling of the sill, same |
| carry-through | **0.353** section strength, x = 2.111 m, 333/361 n=+4.4 + Motormoment [v] | **0.926** column buckling of the sill, x = 3.050 m, VLW 423a VA tief A hinten [h] |
| flap | 1.495 section strength, inner hinge, A Klappen VF Gegenboe + Strahl 75% MCP | **0.601** panel buckling, skin, y = 1.77 m, A Klappen VF Gegenboe |
| aileron | 2.070 section strength, inner hinge, A Rollen VC ab | 1.022 panel buckling, skin, same |
| ruddervator | 1.918 section strength, inner hinge, 5f+ HR ab+SR VA A hinten | **0.998** panel buckling, skin, same |

The sweep in the lift distributions (docs/PROJECT.md "Sweep in the lift
distribution") changed the V-tail from 1.220 / 1.125 to 1.218 / 1.121; the
straight wing did not change.

**Effect of the cabin.** The lower edge of the door (z = 0.05 m, taken on
both sides) governs the carry-through: above the wing box only a shallow
trough is left there, and the posts couple the roof to it only in part.
Smallest RF of section strength / column buckling of the sill:

| Cabin | carry-through | forward |
|---|---|---|
| earlier input: canopy opening above z = 0.22 m, no roof | 0.544 / 0.690 | 3.852 / 4.667 |
| **this example** (door edge at 0.05 m on both sides) | **0.353** / 0.926 | 2.761 / 3.222 |
| as before, posts transfer nothing | 0.313 / 0.899 | 2.854 / 3.599 |
| door edge raised to the window edge, 0.22 m | 0.664 / 1.000 | 3.798 / 4.285 |
| the same, posts transfer nothing | 0.582 / 0.738 | 3.806 / 4.609 |

Posts (in no reserve factor, limit loads, per side): x = 2.04 m 1452 N and
399 N m at the post ends, edge strain 0.16 %; x = 3.06 m 5415 N and
1489 N m, 0.27 %.

Values below 1 are results of lay-ups that were not sized, not defects of
the example. Largest V-tail loads (limit): 6230 N net normal to one panel
(5f−, full elevator up and full rudder at VA with the 1 g balancing load);
rear fuselage 4016 N side force and 6932 N m torsion (441 Ruder VA), and in
case 5f− 4807 N down, 3668 N side force and 6333 N m torsion together.

First elastic modes (case A): fuselage lateral bending 9.8 Hz, wing bending
symmetric 10.3 Hz, fuselage vertical bending 13.2 Hz (14.4 Hz with the
canopy opening), fuselage torsion 13.4 Hz, wing fore-and-aft bending 16.2
(symmetric) and 16.4 Hz (antisymmetric), wing bending antisymmetric
17.3 Hz, second fuselage vertical bending 17.9 Hz.

**Warnings, all explained:** the margins below 1 above (`buckling`,
`ply_strength`), `window_posts` (forces of the two window posts, whose
strength is not checked) and `v_tail_dual_controls`: dual controls (23.399) are not
evaluated for the two axes of a ruddervator (open point of the program,
docs/ROADMAP.md). The info `load_point_on_fuselage` of case 499 is the line
of action of a small resultant (ground load minus inertia), no load
introduction.

## Schema gaps

What the format could not express, with the way around it and the proposed
change. Nothing was changed in the program for them.

| # | What | Where | Now | Proposal |
|---|---|---|---|---|
| 1 | CG limits that depend on the weight | `cg_limits` | **closed** (2026-12-15): list of `{mass_kg, forward, aft}`, used by the check, the generator and the display | — |
| 2 | Closed cabin: windows, door, windshield with a carrying roof | `components.fuselage.cutouts` | **closed** (2026-12-15): `z_below_m`, `side`, `window_posts` | openings on one side only without doubling them |
| 3 | Airfoil that varies along the span | `components.wing.structure` | several `profile` steps between the `wing_sections` steps, thickness in stairs; three-view, finish area and carry-through use the first one | named profiles at span stations, interpolated |
| 4 | Fixed landing gear | `mass_breakdown.items[].extended_position` | the flight position is entered again as the extended one, its presence marks the main gear | a landing-gear block with `fixed`/`retractable`, wheel contact point and role (main, nose) |
| 5 | Rudder travel with different values up and down | `ruddervator.rudder_limit_deg` | the larger value (26°) | up and down limits as for the elevator |
| 6 | Combined travel that differs between left and right | `deflection_limits_deg` | the larger value of each direction | limits per side, or the statement that the panel shown is the more critical one |
| 7 | Full elevator effectiveness per direction | `regulation.elevator_full_effective_deg` | one value from the larger travel | up and down values, or an effectiveness factor and the travels |
| 8 | Several flap settings with their own speed (15° to 152 kt, 30° to 122 kt) | `speeds_kmh.VF`, `wing.flap_distribution` | only the full setting | list of flap settings {deflection, VF, distribution} |
| 9 | Local reinforcement of the shell mass | derived fuselage structure | spread with the perimeter only; the cabin structure is a lumped item | spread with the areal mass of the lay-up zones |
| 10 | Deck titles are limited to 16 characters, the message names `steps[0].title` and not the field | `components.*.title` | shorter title | name `components.wing.title` in the message |

## Open data questions

* Wing chords, taper and dihedral, spans of flap and aileron, airfoil and
  incidence of the V-tail, tail station, fuselage outline: in none of the
  sources, estimated.
* Whether the 68 in panel span counts from the fuselage side or the centre
  line; here from the centre line.
* Empty weight 2110 lb or 2204 lb, stall speed with flaps 51 or 55 kt ([AA]
  contradicts itself).
* Weight of the engine: the type certificate data sheet E5CE was not
  consulted.

## Gusts at altitude (2026-12-16)

`max_operating_altitude_m` 5486 m (18 000 ft) is an **assumption**. Gust load
factor at VC, mass case A: 3.77 -> 4.17. No smallest RF changes.
