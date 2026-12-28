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
| Airfoils | NACA 23016.5 at the root, 23012 at the tip, thickness linear between them | [ECK], [UIUC-A]; coordinates of the 23015 from the equations in [TR824] (closed trailing edge), thickness scaled about the camber line (`airfoil_stations`) |
| Incidence | 4° at the root, 1° at the tip: incidence 4°, washout −3° | [ECK] |
| Airfoil moment | −0.0079 | RustFoil from the contours at VC; [TR824] measured −0.007 for 23015 and −0.014 for 23012 |
| Lift slope | 1.002 · 2π wing, 0.988 · 2π V-tail | RustFoil from the contours at VC (before 0.95 **estimate**) |
| Wing dihedral, height | 6°, root LE z = −0.36 m | **estimate** (low wing inside the fuselage outline) |
| Flap | y 0.62 … 2.90 m, 25 % chord, 30° | travel [TCDS]; span and chord **estimate** |
| Aileron | y 2.95 … 4.85 m, 25 % chord, ±20° | travel [TCDS]; span and chord **estimate** |
| Effective angles | flap 0.61 · 0.55 · 30° = 10.1°; aileron 0.61 · 0.75 · 20° = 9.2°, one third 0.61 · 6.7° = 4.1° | thin-airfoil τ for 25 % chord = 0.61, effectiveness factors **estimate** [LEG] |
| −dc_m/dα_eff | 0.0174 and 0.0176/° (25 % chord), 0.0145/° (35 %) | RustFoil, ±10° deflection (thin-airfoil theory 0.019 and 0.015) |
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
| Fuselage NP shift | 3.5 % MAC | calculated from the fuselage outline (docs/PROJECT.md "Fuselage and neutral point") |
| Downwash parameter | 1.9 | **estimate** [LEG] |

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

Sized by `mulabit project optimize` (2026-12-28): **94.18 kg** zone mass of the whole
aircraft (both halves) with the adhesive, every component at least RF 1. The
faster search of that day (docs/OPTIMIZER.md, "Many steps at a time") started from the
lay-ups of 2026-12-27 (95.66 kg); a second run changed the mass by less than
0.1 %. What changed:

* Wing, 45.83 → 45.38 kg: box and nose skin 1 mm less core, main spar web with
  the lighter honeycomb and two more fabric plies per side at the root, spar cap
  one UD ply more inboard of 0.5 m.
* V-tail, 7.62 → 7.47 kg: box skin with 1 mm more of the lighter honeycomb, spar cap two
  UD plies fewer at the root.
* Carry-through, 6.99 → 6.11 kg: skin with fabric at 0°/90° inside in place of
  ±45°, two fabric plies fewer and 1 mm more core, sill longeron two UD plies fewer.

**Sizing of 2026-12-27**, from the lay-ups before (94.05 kg) to 95.66 kg.
The checks had been corrected: panel loads along the contour, flat webs,
wrinkling by direction and on honeycomb with the coefficient 0.60, more load
cases. With them the former lay-ups had fallen to RF 0.405 (panel buckling,
solid hinge spar of the ruddervator), 0.426 (hinge spar of the aileron), 0.495
(crimping, longeron of the carry-through) and 0.534 (panel buckling, main spar
web of the wing). What changed:

* The hinge spars of aileron and ruddervator were solid and buckled. They have a
  core of 3 mm now (`optimizer.core_allowed_zones` was set for this run only).
* The main spar web of the wing has 6 instead of 3 mm core and one fabric ply per
  side over the whole span; that of the V-tail also has one ply per side.
* The spar cap of the wing lost three fabric plies and has more UD outboard.
* Box and nose skin of the wing, the skins of all control surfaces and of the
  rear fuselage have 1 to 2 mm more core.
* The skin of the carry-through has two more fabric plies and 2 mm more core
  for the damage tolerance (it had RF 0.917).

One ply of ±45° fabric covers the UD plies of every spar cap on one side, the
other is bonded to the shell. Fuselage longerons have fabric above the first
and below the last UD ply (decision of the user; the fabric plies are fixed).
The spars stay at their frames (`optimizer.move_webs` false).
The fuselage between the two spar frames (carry-through, x = 2.111 … 3.099 m) is a
structure range with lay-ups of its own.
The step between the two lay-ups at the frame (ply drops, overlap) is not
modelled and not in the masses.

| Component | Zone mass of the aircraft, before → now [kg] |
|---|---|
| **all, both halves** | **95.66 → 94.18** |
| wing (both halves) | 45.83 → 45.38 |
| horizontal_tail (both halves) | 7.62 → 7.47 |
| wing/flap (both halves) | 7.05 → 7.05 |
| wing/aileron (both halves) | 4.23 → 4.23 |
| horizontal_tail/ruddervator (both halves) | 3.61 → 3.61 |
| fuselage/rear | 16.78 → 16.78 |
| fuselage/forward | 3.56 → 3.56 |
| fuselage/carry_through | 6.99 → 6.11 |

766 and 790 evaluations, 269 and 302 s for the two runs, with other programs on the same
machine. All components converged.

Smallest margins of the complete run with these lay-ups (limit loads, factor
1.5 in the margin; damage tolerance: no-growth strain 3000 µm/m of the carbon
at limit load, zones marked `pse` only):

| Component | Strength RF | Stability RF | Damage tolerance RF |
|---|---|---|---|
| wing | **1.429** ply strength, spar cap, 1.00 m, 80 C wet, A Manoever VA +4.4 | **1.002** dimpling, spar web, 0.75 m, RT dry, A Manoever VA +4.4 | 1.015, spar cap |
| horizontal_tail | **1.708** section strength, 0.00 m, 80 C wet, 5f- HR auf+SR VA A vorn | **1.001** panel buckling, spar cap, 0.70 m, 80 C wet, 5f- HR auf+SR VA A vorn | 1.105, spar cap |
| fuselage/rear | **1.594** section strength, 6.85 m, 80 C wet, VLW 441+ Ruder VA A hinten | **1.048** column buckling, sill longeron, 3.85 m, 80 C wet, VLW 5f+ HR ab+SR VA A hinten | 1.425, skin |
| fuselage/forward | **1.756** section strength, 2.03 m, 80 C wet, 341 Boe n=+5.13 Massen D | **1.131** crimping, longeron, 2.03 m, 80 C wet, 341 Boe n=-3.13 Massen D | 1.689, sill longeron |
| fuselage/carry_through | **1.408** ply strength, skin, 2.11 m, 80 C wet, 333/361 n=+4.4 + Motormoment [v] | **1.008** crimping, longeron, 2.11 m, 80 C wet, 341 Boe n=+5.13 Massen D [v] | 1.019, skin |
| wing/flap | **3.569** ply strength, skin, 1.77 m, 80 C wet, A Klappen VF Gegenboe | **1.272** panel buckling, skin, 1.07 m, 80 C wet, A Klappen VF Gegenboe + Strahl 75% MCP | – |
| wing/aileron | **6.020** section strength, 3.92 m, 80 C wet, A Rollen VC ab | **1.372** panel buckling, skin, 3.33 m, 80 C wet, A Rollen VC ab | – |
| horizontal_tail/ruddervator | **5.703** section strength, 1.38 m, 80 C wet, 5f- HR auf+SR VA A vorn | **1.190** panel buckling, skin, 0.48 m, 80 C wet, 5f+ HR ab+SR VA A hinten | – |

Smallest over strength and stability: **1.001**, panel buckling of the spar cap
of the V-tail. Damage tolerance: 1.015, spar cap of the wing; it holds the UD
plies there.

Lay-ups (LIVT n = thickness distribution n of the component):

| Zone | Lay-up, outside to inside | Mass of the aircraft [kg] |
|---|---|---|
| wing box skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 9 mm / carbon_fabric 45°×1 | 23.06 |
| wing spar cap | carbon_fabric 0°×1 / carbon_ud 0° (LIVT 1) / carbon_fabric 45°×1 | 6.16 |
| wing nose skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 11.51 |
| wing spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_3_16_2_0 6 mm / carbon_fabric 45° (LIVT 2) | 3.18 |
| wing rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 1.48 |
| horizontal_tail box skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 6 mm / carbon_fabric 45°×1 | 3.35 |
| horizontal_tail spar cap | carbon_fabric 45°×1 / carbon_ud 0° (LIVT 1) | 0.51 |
| horizontal_tail nose skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 2.93 |
| horizontal_tail spar web | carbon_fabric 45° (LIVT 2) / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45° (LIVT 2) | 0.39 |
| horizontal_tail rear web | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.28 |
| wing/flap skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 6 mm / carbon_fabric 45°×1 | 6.55 |
| wing/flap hinge spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.50 |
| wing/aileron skin | carbon_fabric 45°×1 / carbon_fabric 0°×1 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 3.91 |
| wing/aileron hinge spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.32 |
| horizontal_tail/ruddervator skin | carbon_fabric 45°×1 / carbon_fabric 0°×1 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 3.37 |
| horizontal_tail/ruddervator hinge spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.23 |
| fuselage/rear skin | carbon_fabric 0°×1 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 6 mm / carbon_fabric 45°×1 / carbon_fabric 0°×1 | 14.97 |
| fuselage/rear longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 0°×1 | 1.66 |
| fuselage/rear sill longeron | carbon_fabric 45°×4 | 0.15 |
| fuselage/forward skin | carbon_fabric 0°×2 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 0°×1 | 2.98 |
| fuselage/forward longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 0°×1 | 0.29 |
| fuselage/forward sill longeron | carbon_fabric 90°×1 / carbon_ud 0°×7 / carbon_fabric 45°×1 | 0.29 |
| fuselage/carry_through skin | carbon_fabric 0°×2 / carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 17 mm / carbon_fabric 0°×8 | 5.55 |
| fuselage/carry_through longeron | carbon_fabric 45°×1 / carbon_ud 0°×2 / carbon_fabric 45°×1 / nomex_hrh10_1_8_3_0 7 mm / carbon_fabric 0°×1 | 0.24 |
| fuselage/carry_through sill longeron | carbon_fabric 45°×1 / carbon_ud 0°×7 / carbon_fabric 45°×1 | 0.33 |

Control-surface skins and hinge spars stay far above RF 1: the fixed plies and
the thinnest core of 3 mm hold them there, in the skins one core step less buckles.

An optimizer result on estimated loads and geometry, not a design. Margins
close to 1 are what an optimizer aims at; they leave no reserve for the
assumptions.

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
| 3 | Airfoil that varies along the span | `airfoils`, `airfoil_stations` | **closed** (2026-12-20): named airfoils at span stations, thickness linear in between; finish area still from the root section | — |
| 4 | Fixed landing gear | `mass_breakdown.items[].extended_position` | the flight position is entered again as the extended one, its presence marks the main gear | a landing-gear block with `fixed`/`retractable`, wheel contact point and role (main, nose) |
| 5 | Rudder travel with different values up and down | `ruddervator.rudder_limit_deg` | the larger value (26°) | up and down limits as for the elevator |
| 6 | Combined travel that differs between left and right | `deflection_limits_deg` | the larger value of each direction | limits per side, or the statement that the panel shown is the more critical one |
| 7 | Full elevator effectiveness per direction | `regulation.elevator_full_effective_deg` | one value from the larger travel | up and down values, or an effectiveness factor and the travels |
| 8 | Several flap settings with their own speed (15° to 152 kt, 30° to 122 kt) | `speeds_kmh.VF`, `wing.flap_distribution` | only the full setting | list of flap settings {deflection, VF, distribution} |
| 9 | Local reinforcement of the shell mass | derived fuselage structure | spread with the perimeter only; the cabin structure is a lumped item | spread with the areal mass of the lay-up zones |
| 10 | Deck titles are limited to 16 characters, the message names `steps[0].title` and not the field | `components.*.title` | shorter title | name `components.wing.title` in the message |

## Drag (`aerodynamics.drag_measurements`, 2026-12-28)

This airplane was never built. Its penalty comes from a similar one, the Beech
E33A Bonanza (same wing as the V35B, 16.82 m², conventional tail, gear retracted):

* four level flights at 6000 ft, 140 to 171 kt, power from the engine chart
  (D. F. Rogers, nar-associates.com, technical notes on the flight tests of an
  E33A); the two slower flights are left out, their drag lies above the glide of
  the handbook, which even contains the windmilling propeller;
* five cruise points of the handbook, 6000 to 14 000 ft, given by the same author.

The measured drag of the E33A is compared with the computed drag of this
example; the airplanes are similar, not equal. The induced share is the
uncertain one: glides of a Beech T-34B with the early Bonanza wing and
feathered propeller give an Oswald factor of 0.87 (NASA CR-147092), the points
used here about 0.6.

Fixed gear 0.075 m²: Piper Saratoga with fixed and with retractable gear, 140
against 149 kt at 65 % power and 8000 ft, same wing and engine; 0.06 to 0.095 m²
with the rounding of the speeds. NACA Report 485 gave 0.05 to 0.36 m² for the
gears of 1934, of which 0.15 m² was entered before.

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
