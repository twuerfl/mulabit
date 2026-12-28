# Sources and assumptions for `STARSHIP_PROJECT.json`

The variant `STARSHIP_OPTIMIZED_PROJECT.json` has its own section, "Optimized
variant"; everything else describes `STARSHIP_PROJECT.json`.

Twin turboprop pusher with a forward wing of variable sweep, an aft-swept
cranked wing with strake and tip sails, after the Beechcraft Starship (Model
2000A, 14 900 lb). Dimensions and lay-ups are **evaluated** from publicly
accessible documents; no drawing, text or table of them is reproduced.
Everything else is an estimate and marked so. This is **not** manufacturer
data, not a strength substantiation and not intended for certification,
construction, repair or operation. "Beechcraft" and "Starship" are names of
their owners; this example is not affiliated with them.

Purpose: a test of the project format (docs/ROADMAP.md, "Architecture
test") and a comparison with the published wing test ("Validation").

**Cabin pressure.** 8.4 psi (57.9 kPa), the setting of the outflow valves
([SPEC], [MM] 21-30-00), between the forward bulkhead at FS 95 and the aft
bulkhead at FS 416 ([SRM] 51-10-00), which is a hemisphere there; its radius
0.39 m is **read** from the small side view. Superposed on every fuselage case
and 1.33 times alone (docs/PROJECT.md "Cabin pressure"). The lay-ups of the
real bulkheads are not known; they are checked only in the optimized variant.
Windows, door, floor and the bending of the shell at the frames are missing,
so the margins say nothing about the real aircraft.

Retrieved on 2026-12-15. 1 in = 0.0254 m, 1 lb = 0.45359 kg, 1 kt = 1.852
km/h, 1 sq ft = 0.092903 m², 10⁶ in-lb = 112.98 kN m. FS = fuselage station,
BL = butt line, WL = water line, in inches. Page = page of the PDF file.

## Sources

| Key | Source |
|---|---|
| [TCDS] | FAA Type Certificate Data Sheet A38CE, rev. 11 (Model 2000A, commuter category) |
| [SRM] | Beechcraft Starship, *Structural Repair Manual*: station diagrams, plan form, repair lay-ups. The manual itself is not part of this repository |
| [MM] | Beechcraft Starship 1, *Maintenance Manual*, chapters 27 (flight controls), 28 (fuel), 57 (wings): text and drawings. The manual itself is not part of this repository |
| [AFM] | Beechcraft Starship 1, Model 2000, *Airplane Flight Manual*, section 6: loading table of the usable fuel. The manual itself is not part of this repository |
| [JAMS] | J. Tomblin, L. Salah, Wichita State University, JAMS Technical Review, 17 June 2008 (FAA sponsored): plan view of the wing with grid, spars and ribs, materials, photographs of cut skins, limit bending moment and strains of the wing test |
| [SPEC] | Raytheon Aircraft Company, Starship specifications: areas, spans, weights, fuel; the same data in a second list (forward wing 61.51 sq ft with 30 % of the load, wing 70 %) |
| [IM.E.008] | EASA Type Certificate Data Sheet IM.E.008, PT6A-67 series: dry weight and dimensions of the PT6A-67A |
| [UIUC-A] | D. Lednicer, *The Incomplete Guide to Airfoil Usage*: forward wing Roncz 1085, wing Roncz sections. Coordinates are not public |
| [TR824] | NACA Report 824: equations of the 230 mean line and the four-digit thickness form |
| [WIKI] | Wikipedia, "Beechcraft Starship" (cites the flight manual): stall speed 97 kt clean at maximum weight |
| [LIB] | `library/composites.json` with its own sources (NCAMP reports on 8552/AS4 tape and 8552S/AS4 3K plain weave, Hexcel HRH-10) |
| [FAR23] | 14 CFR Part 23 before Amdt. 23-64 |
| [VT4] | `examples/vtail4/SOURCES.md` (gyration ratios, structure of the control surfaces reused) |

## Datum

x = fuselage station of [TCDS]: the datum lies 86.2 in ahead of the front
jack point. z = 0 is the fuselage axis, WL 105 ([SRM] p.35).

## Geometry

### Wing

| Quantity | Value | Source |
|---|---|---|
| Leading edge (BL/FS) | 33.8/227.3, 45/245, 55/261.4, 65/277.9, 78/297.9, 95/322.4, 107/337.3, 120/352.4, 137/370.7, 155/387.6, 172/401.5, 190/411.6, 235/433.4, 300/465.3, 326.35/478.2 | [SRM] p.36, measured, ±1 in |
| Trailing edge, flaps retracted | 13.3/449, 48.3/443.5, 73.9/430.4, 95/437.7, 139/452.5, 209/476.2, 262/494.2, 300/506.9, 326.35/515.3 | [SRM] p.30, 31, 36; between fuselage and nacelle p.36 disagrees (FS 463 to 470), the plan views and [JAMS] agree; tip extrapolated from BL 308 |
| Inside the fuselage | leading edge FS 227.3, trailing edge FS 449 | convention |
| Spars | forward FS 358.5, centre 386.8, rear 415.5 up to BL 72.3, then straight to 480.8, 492.6, 500.0 at BL 324 | [SRM] p.36, [JAMS] |
| Landing-gear spar and curved spar | FS 324 at BL 31.3, straight to FS 343 at BL 104.5, from there curved to the forward spar at BL 178; one web, plies 5 PW45, 2 PW0 on 0.50 in | [SRM] p.36, 123 to 125; lay-up of the inner part used for the whole spar |
| Wheel well | between landing-gear and forward spar inboard of BL 104.5 only an upper skin: the lower side is a bolted cover and the gear door | [MM] 57-00-00; [SRM] p.134, 139 to 142 |
| Ribs | BL 32.7, 72.3, 104.5, 139, 206.2, 258.5, 324; two more at the outer elevon hinges | [SRM] p.36, 122; BL 32.7 and the two hinge ribs **estimate** |
| Depth (BL: in) | 40: 27.1, 60: 23.0, 72: 20.5, 104: 15.7, 139: 11.2, 178: 8.7, 206: 8.0, 258: 6.6, 300: 5.8 | [SRM] p.29, measured, ±0.4 in |
| Section shape | tip section with cusped (reflexed) upper side, thickness scaled about its camber line; smooth curve through the points read (class function √x(1−x) times Bernstein polynomials of degree 4, deviation up to 0.34 % chord, nose radius 0.95 %) | [SRM] p.38; **estimate** for all other stations. The side view p.29 shows the same shape at the root. A forum names the Roncz 1107 for the wing, another seven sections per side (both read only in search results); coordinates are not public |
| Section values | slope 0.994 · 2π; moment per degree of effective angle: elevon 0.0155; forward wing 0.997 · 2π, −0.0078, elevator 0.0157; tip sail 0.995 · 2π | RustFoil from the contours at VC. Flaps: 0.02 **estimate** (slotted flap on tracks, not computed) |
| Section moment of the wing | −0.01 | **estimate**. The contour itself gives +0.08; with that for the whole wing the carry-through would have RF 0.16. The tip section does not stand for the strake and the inner wing |
| Twist | root +1.1°, tip −2.3°, linear | tip [SRM] p.38; root **estimate** |
| Dihedral, height | 1°, root z = −0.40 m | [SRM] p.29, 35, 36 |
| Sweep of the load axis | 24.5° | [JAMS] |
| Flap | BL 73.9 to 203.8, chord 0.72 to 0.70 m, nested under the wing | [SRM] p.36; its travel aft is not modelled |
| Division of the flap | two flaps, joined at BL 139; each on a track at both ends, the drive at the inner end of the inner and at the outer end of the outer flap | [MM] 27-50-00 (text and drawing: two roller supports at the middle track, joined by a plate and a rod). Joint at BL 139 **inferred**: [SRM] p.36 marks BL 139 as the flap track rib. Coupling of both flaps at the joint not modelled; mass 2 × 7 kg **estimate** |
| Engine axis | BL 62.883 at FS 357, turned 1° about the vertical: the aft end inboard. Engine CG FS 468 at BL 60.9 (1.548 m), propeller FS 515 at BL 60.1 (1.527 m), nacelle CG FS 440 at BL 61.4 (1.560 m) | [SRM] p.36, 37; the stations of the two CGs **estimate** |
| Engine power | 1200 shp at 1700 1/min, take-off and maximum continuous (894.84 kW) | [TCDS] |
| Propeller | 104 in, five blades; thrust line z = 0.15 m (WL 111) | [TCDS]; height **estimate**: engine mount points WL 87.5 and 124.2, [SRM] p.37 |
| Propeller inertia, windmilling drag | 29.4 kg m² about its axis; drag of the failed propeller 0.25 of the thrust | **estimates**: five blades of 10 kg as rods; usual value of preliminary design for a propeller stuck at its blade angle |
| VMC | 191 km/h | not in the sources; **assumption** stall speed clean at 14 900 lb (VA/√n), conservative: the thrust is larger than at the real VMC |
| Elevon | 5.27 to 7.82 m, 32 % chord | [SRM] p.36 |
| Elevon hinges | 5.49, 6.566, 7.64 m, push rod at the middle one | three hinge brackets (text and drawing) and drive [MM] 27-30-00; the middle one at the rib BL 258.5, the others **read** from the perspective drawing |

**Reference area.** The plan form to the centreline has 438 sq ft (40.7 m²),
[SPEC] gives 280.88 sq ft. The straight outer panel extended to the
centreline has 283 sq ft, so the published value is most probably this
trapezoid. The project uses the real plan form.

### Other parts

| Quantity | Value | Source |
|---|---|---|
| Forward wing | 61.51 sq ft, span 21 ft 11.5 in, swept 30° aft; root leading edge FS 70.6, taper 0.56; NACA 23015 | [SPEC], [TCDS], [SRM] p.30; section **substitute**, see [UIUC-A] |
| Tip sail | chord 1.311 and 0.660 m, height 2.367 m, offset of the tip 1.207 m, leaning 6.16° inboard, NACA 0012 | [SRM] p.38; section **estimate** (12 % thick); toe 0° **estimate**; the part below the wing is left out |
| Rudder | 0.02 to 2.035 m, chord 0.333 to 0.190 m | [SRM] p.38 |
| Rudder hinges | 0.05, 1.089, 1.857 m, push rod at the lowest one | [SRM] p.38, drive [MM] 27-20-00 |
| Fuselage | round, outside radius 35 in (cross section `cabin` at FS 157 and 324), axis WL 105, FS 0 to 546 | [SRM] p.35, 36; lower part behind FS 357 simplified |
| Elevator | 1.00 to 3.25 m, 30 % chord | **estimate** |
| Elevator hinges | 1.19, 2.12, 3.05 m, push rod at the inner one | three hinges, equally spaced, and drive [MM] 27-30-00; stations **read** from the perspective drawing |
| Horn arms, drive stiffnesses, pilot gearings | see the file | **estimate** |

**Reading of hinge stations.** The drawings are perspective sketches. The
position along the hinge line was taken as a fraction of the surface length.
Check: the middle elevon hinge comes out at 6.54 m, its rib is at 6.566 m
(BL 258.5). The readings are good to a few centimetres, no better.

**Supports.** All fittings are entered without stiffness, i.e. rigid. The
reactions from the bending of the wing are therefore rather too high.

The sail root chord is larger than the wing tip chord: the sail is faired
into the tip (warning `root_on_wing_tip`).

**Check.** A vortex lattice of wing and forward wing (not part of the
program, 4 rows) gives for the lift the wing loses by the wash of the forward
wing 0.637 of its lift, arm of the pitching moment −1.18 m, upwash 0.080; the
program 0.624, −1.11 m, 0.084 (all with the section lift slope 0.95 · 2π).

## Control travels [TCDS]

| Surface | [TCDS] | In the project |
|---|---|---|
| Elevator (forward wing) | trailing edge up 13°, down 28° | the same |
| Elevon | right, up/down: 33/9 at pitch full aft, 19/16 neutral, 15/17 full forward; left 37/5, 23/12, 19/13 | `aileron` with the largest values, 37° up, 19° down |
| Flap | 14° | 14° |
| Rudder | ±34° | the same, both rudders to the same side |
| Forward wing | 30° aft (flaps up), 4° forward (flaps down) | 30° aft only (gap 5) |

## Speeds and load factors

| Quantity | Value | Source |
|---|---|---|
| VA, VB, VF | 181, 192, 180 kt; VA of the lighter cases with the root of the mass | [TCDS] |
| VC | 265 kt | [TCDS]: VMO 245 kt to 10 000 ft, 265 kt from 12 000 ft; the larger value at sea-level density is conservative |
| VD | 331.25 kt = 1.25 VC | **estimate** (minimum of 23.335(b)) |
| n | +3.07 / −1.23, flaps 2.0 | [FAR23] 23.337: 2.1 + 24 000/(W + 10 000), the same formula for the normal and the commuter category |
| CL max | 1.07 clean, 1.51 flaps, for the area of the project | from 97 kt [WIKI]; flaps with the ratio 79/94 kt published for the first version of 12 500 lb |

## Masses

**Tanks.** Two per side. The forward one is a box of its own ahead of the
landing-gear spar (BL 35.5 to 104.5), bolted at three points ([MM] 28-10-00,
[SRM] p.148); it carries no wing loads and is mass only. The aft one is a bladder
between the forward and the centre spar (BL 33 to 72.3; entered from BL 35.5, the
side of the fuselage). The loading table of the
flight manual ([AFM] 6-14) gives the order and the amounts: the first 365 gal at
FS 302.7 in the forward tanks, up to 520 gal in the aft ones (FS 371 from its
moments), the last 45 gal again in the forward ones. Entered: 205 and 77.5 gal
per side at 6.7 lb/gal, the forward tanks filled first; the last 45 gal are
counted there from the start. The centres calculated from the walls are FS 303.2
for the forward tanks and 322.0 for all, against 302.7 and 321.0 in the manual.
Volume between the walls within the outer contour, per side: forward 921 l for
776 l of usable fuel (84 %), aft 322 l for 293 l (91 %); the rest is skin, ribs,
expansion space and unusable fuel.

Empty 10 120 lb [SPEC], maximum 14 900 lb and zero fuel 12 600 lb [TCDS],
fuel 565 gal = 3785 lb [SPEC] at FS 321.0 [TCDS]. The items are
**estimates** (reason in the `note` of each) except:

| Item | Value | Source |
|---|---|---|
| Engine, dry | 229.5 kg of the 305 kg per side | [IM.E.008] |
| Oil | 58.5 lb at FS 447.4 | [TCDS] |
| Unusable fuel | 38.0 lb at FS 326.0 | [TCDS] |
| Crew, couch, baggage | FS 143, 340, 182 (160 lb), 386 (525 lb) | [TCDS] |

The fuselage shell is the derived rest, 716.1 kg; it contains what the
estimates miss. Empty CG FS 324.7. The tip sail with rudder has 45 kg per
side.

**CG of the wing structure.** Constant fractions of the local chord do not
fit a wing with a strake: the heavy spar box lies far behind the middle of
the 5.6 m root chord. The CG was therefore calculated from the entered
lay-ups (skins, webs, 0.5 kg/m² adhesive and finish, 1 kg/m² for the cover
aft of the rear spar): FS 390, which is 65.6 % of the chord in the
distribution of the program. Outboard this fraction is too far aft. No
loading was changed afterwards.

| Case | Mass [kg] | CG [FS] | [TCDS] at this weight |
|---|---|---|---|
| A maximum weight, full tanks | 6758.5 | 315.6 | 310.9 … 320.0 |
| B maximum weight, largest payload | 6758.5 | 314.0 | 310.9 … 320.0 |
| C crew, two front rows, 500 kg fuel | 5762.9 | 308.6 | 307.0 … 320.0 |
| D largest weight without fuel | 5715.3 | 314.4 | 307.0 … 320.0 |
| E light, crew only | 5060.4 | 317.3 | 307.0 … 320.0 |

`cg_limits` holds the outer range FS 307 … 320 for all weights, so the
generated cases use FS 307 at 14 900 lb too (conservative). The shift by the
retraction of gear and forward wing (+2316 in-lb [TCDS], 0.2 in) is ignored.

## Structure

**Reading of the lay-ups.** [SRM] lists repair plies, not the original
structure. A standard repair covers one face sheet, so the list may stand for
**each** face sheet (reading A) or for **both together** (reading B).
Photographs of cut skins in [JAMS] give 73 to 105 % of reading A; the strains
of the wing test clearly speak for reading B ("Validation"). The file uses
**reading B**: every listed ply counts half per face sheet. Both are an
interpretation, not a statement of the manufacturer.

Wing, plies of the list from outside (HS = satin fabric 360 g/m², TG = tape
280 g/m², PW = plain weave 195 g/m², number = direction):

| Zone | Plies | Core [in], [pcf] | [SRM] page |
|---|---|---|---|
| upper, centre, forward bay | 2 HS45, TG0, HS90, HS0, 2 TG0, HS45 | 1.0, 6 | 138 |
| upper, inboard of BL 72 | HS45, TG0, HS0, TG0, HS0, TG0, HS45 | 1.0, 3 | 139 |
| upper, BL 72 to 206, forward bay | HS45, TG0, HS90, HS0, 2 TG0, 2 HS0, TG0, HS45 | 1.0 / 0.75, 6 | 145, 146 |
| upper, BL 72 to 206, aft bay and nose | HS45, TG0, HS90, HS0, HS90, TG0, HS45 | 1.0, 3 / 0.75, 6 | 140 to 143 |
| upper, BL 206 to 258 | the same 7 plies | 0.50, 6 | 144 |
| upper, BL 258 to 316 | HS45, TG0, HS0, TG0, HS0, TG0, HS45 | 0.50, 6 | 147 |
| lower, inboard of BL 72 | HS45, 2 TG0, HS45, 2 TG0, HS45 | 0.75, 3 | 131 |
| lower, BL 72 to 316 | HS45, 2 TG0, HS0, 2 TG0, HS45 | 0.75 / 0.50, 3 | 132, 133 |
| lower, strip ahead of the rear spar, BL 72 to 206 | 5 HS plies, no tape | 0.75 / 0.50, 3 | 136, 137 |
| lower nose | 2 HS45, HS0, 2 HS45 | 0.75, 3 | 134, 135 |
| forward spar; centre spar **estimate** the same | 2 PW0, 3 PW45, 2 PW0 | 0.46 | 126 |
| rear spar inboard / outboard | HS45, HS0, HS45, HS0, HS45 / HS45, PW45, PW0, PW45, HS45 | 0.47 / 0.46 | 128, 129 |

Forward wing HS45/0/45/−45/0/45 on 0.33 in (p.106), webs **estimate**. Tip
sail 0/45/90/−45/0 to 45/0/−45 on 0.375 in (p.108 to 114), webs and nose
**estimate**. Control surfaces PW45/0/0/45 (p.104), core **estimate**.
Fuselage shell p.85 to 88, one lay-up per segment. Not modelled: joint
flanges, access holes, windows and door.

**Materials.** [JAMS] names AS4 carbon with E7K8 resin. No public allowables
of it were accessible: 8552/AS4 tape and 8552S/AS4 plain weave of [LIB] stand
in with the thickness scaled by the areal weight, the plain weave also for
the satin. Data sets room temperature dry and 80 °C wet (`environments`, all
zones and load cases), strengths B-basis. Honeycomb HRH-10-1/8 with 3 and 6
pcf, data sheet. Its wet shear values are an **assumption**: the published
charts show wet compression only, its wet/dry ratio (modulus 0.82, strength
0.77) is applied to the dry shear values at 82 °C.

**Principal structural elements** (`pse`): skins and webs of wing, forward
wing and tip sail without the noses, and the fuselage shell with its
longerons; an engineering choice of this example.

## Results

`mulabit project run`: exit 0, no errors. Smallest RF (limit loads, factor
1.5; damage tolerance at limit load without factor, no-growth strain 3000
µm/m, an assumption of library/README.md). All govern at 80 °C wet unless
noted.

| Component | Strength | Stability | Damage tolerance (PSE) |
|---|---|---|---|
| wing | **0.519** ply strength, web_fwd, 2.50 m, B 481 Heck L=0 | **0.703** wrinkling, us_inner, 0.75 m, B Boe VC +15.2 m/s | **0.485** web_fwd, 2.50 m, B 481 Heck L=0 |
| forward wing | **0.323** section strength, 0.10 m, 421 VA n+3.1 B vorn | **0.238** panel buckling, box_skin, 0.10 m, 421 VA n+3.1 B vorn | **0.259** box_skin, 0.10 m, 421 VA n+3.1 B vorn |
| tip sail | **1.444** section strength, 0.00 m, 441 Ruder voll VA + | **0.915** panel buckling, skin_mid, 0.45 m, 441 Ruder voll VA + | **1.201** skin_mid, 0.45 m, 441 Ruder voll VA + |
| fuselage rear | **23.090** ply strength, skin, 10.55 m, 341 Boe n=+4.53 Massen E | **13.553** panel buckling, skin, 10.55 m, 341 Boe n=+4.53 Massen E | **20.295** longeron, 10.55 m, 341 Boe n=+4.53 Massen E |
| fuselage forward | **0.614** ply strength, skin, 9.11 m, 427(b) 425 VC +15.2m/s D hinten + Innendruck | **0.690** wrinkling, skin, 9.11 m, 473 Landung n=2.67 Massen | **0.823** longeron, 9.11 m, 473 Landung n=2.67 Massen + Innendruck (RT dry) |
| carry-through | **0.295** section strength, 9.11 m, 473 Landung n=2.67 Massen [v] | **0.723** wrinkling, skin, 9.11 m, 473 Landung n=2.67 Massen [v] | **0.629** skin, 9.11 m, 473 Landung n=2.67 Massen [v] + Innendruck |
| flap, inner | **8.328** section strength, 2.70 m, A Klappen VF Gegenboe | **1.493** panel buckling, skin, 1.88 m, A Klappen VF n=+2.0 | – |
| flap, outer | **7.283** section strength, 4.35 m, A Klappen VF n=+2.0 | **1.630** panel buckling, skin, 3.53 m, A Klappen VF Gegenboe | – |
| elevon | **3.313** section strength, 6.57 m, A Rollen VC auf | **1.421** panel buckling, skin, 6.57 m, A Rollen VC auf | – |
| elevator | **1.922** section strength, 2.12 m, 421 VA n+3.1 B vorn | **1.226** crimping, skin, 2.12 m, 421 VA n+3.1 B vorn | – |
| rudder | **1.691** section strength, 1.09 m, 441 VA Seitenruder voll ab | **1.070** crimping, skin, 1.09 m, 441 VA Seitenruder voll ab | – |

Smallest over strength and stability: 0.238, panel buckling of the box skin of
the forward wing (computed 2026-12-27 with the corrected loads and checks).

Wing at room temperature dry: 0.758 strength, 0.885 wrinkling, 0.530 damage
tolerance. The wing fell below 1 when the closed nose ahead of the landing-gear
spar was taken out of the section (2026-12-20). The landing cases are
pessimistic here: the gear moment enters only through the closed cells, not
through the gear fittings on two spars.

Values below 1 are **results of this model, not statements about the real
aircraft**: the lay-ups are read from a repair manual in the lower reading,
the resin is a substitute, and 80 °C with full moisture in the whole
structure is a severe assumption. The forward wing has the largest gap; its
webs are estimates and its lay-up is one list for the whole span. Nothing was
changed to reach RF 1.

Elastic modes (case A): wing bending 2.87 Hz symmetric, 3.87 antisymmetric;
forward wing bending 5.34 / 4.84; fuselage vertical bending 4.62; wing
torsion 5.61 / 5.51 Hz.

## Optimized variant

`STARSHIP_OPTIMIZED_PROJECT.json` is the same aircraft (geometry, masses,
speeds, load cases, environments) with a structure **of this project**: other
materials and lay-ups, sized by `mulabit project optimize --apply`. It says
nothing about the lay-ups of the real aircraft.

* Materials as in the other examples: carbon fabric T700/#2510 (0.218 mm),
  carbon UD T700/#2510 (0.25 mm), honeycomb HRH-10 with 32, 48 and 96 kg/m³;
  room temperature dry and 80 °C wet, assumptions as in
  `examples/vtail4/SOURCES.md`.
* Fixed plies (`fixed: true`, decision of the user): 0.4 mm outside, 0.2 mm
  inside, webs and hinge spars 0.2 mm per side; cores of at least 3 mm or
  solid laminate. Adhesive 150 g/m² on each side of every core (assumption).
* The zones are those of `STARSHIP_PROJECT.json`. New: the box skin of the
  forward wing has carbon UD with a tapered thickness in both faces (9 plies
  per face at the root, 5 from 0.1 m, 1 from 1.6 m); `STARSHIP_PROJECT.json`, without it,
  has strength RF 0.32 there.
* Cabin pressure included; every zone was sized again with it. The skin of the
  forward fuselage carries the hoop load with fabric at 0°/90° inside. The
  bulkheads were sized by hand: the flat forward one is heavy because beams are
  not modelled; core shear governs its cores (RF 1.016). Its faces have five
  fabric plies since 2026-12-27, before three: wrinkling had fallen to RF 0.569,
  four plies are not enough. It has two cores of 31 mm with two
  fabric plies between them (decision of the user): the shear strength of a
  honeycomb falls with its thickness (factor 0.74 at 51 mm, 0.84 at 31 mm,
  [LIB]). The single core of 52 mm had RF 0.74 with this factor.
* The floor of the carry-through is the lower skin of the wing centre section
  (`floor_stack`). The fuselage skin beside it is sized with it.
* Joints, landing-gear fittings, windows, door and damage by impact are not
  covered.
* Spars fixed (`optimizer.move_webs` false), up to 30 plies per group.

Zone mass of the whole aircraft, both halves: **476.2 kg**, with the pressure
bulkheads **495.5 kg** (before 489.2 and 508.5 kg). Smallest RF over strength and
stability **1.000** (1.0003, panel buckling, skin of the carry-through);
damage tolerance 1.000 (1.0004, box skin of the forward wing). The tables give the masses of
the whole aircraft, both halves of wing, forward wing and tip sail.

**Sized again (2026-12-28)** with the faster search (docs/OPTIMIZER.md, "Many steps
at a time") from the lay-ups of 2026-12-27. The second run changed the mass by 0.1 %.

* Wing, 236.3 → 229.5 kg: lighter honeycomb (48 in place of 96 kg/m³) in the lower
  skin of the centre section, the aft upper skin and the nose; one ply of UD and one of
  fabric fewer in the upper skin `us_fwd_139`, two of UD in the nose; two plies of fabric
  more in `us_aft_139`.
* Forward wing, 44.3 → 39.7 kg: nose skin with nine instead of eleven UD plies and
  without its six free fabric plies, box skin with more UD at the root and 1 mm more core,
  webs with 14 mm of the 48 kg/m³ honeycomb in place of 20 mm with 32 kg/m³.
* Tip sail, 16.0 → 13.9 kg: fewer plies in skins and webs, a thicker nose. It bends more,
  and its rudder with it: the hinge spar of the rudder has eleven instead of four UD plies, the
  rudder weighs 4.3 instead of 3.8 kg.
* The other control surfaces and the fuselage stayed as they were.

| Run of 2026-12-28 | Zone mass, both halves [kg] | Evaluations | Run time [s] | Converged |
|---|---|---|---|---|
| first | 489.2 → 476.8 | 4065 | 937 | yes |
| second | 476.8 → 476.2 | 2465 | 442 | yes |

Other programs ran on the same machine.

**Sizing of 2026-12-27**, masses per half for wing, forward wing and tip sail; the lay-ups
named are those of that day, one component after the other from the lay-ups
before. The checks had been corrected: panel loads along the contour, flat webs,
wrinkling by direction and on honeycomb with the coefficient 0.60, flight load
factors and landing inertia for every part of the fuselage. With them the former
lay-ups had fallen to RF 0.066 (rear fuselage skin), 0.317 (webs of the tip
sail), 0.329 (hinge spar of the elevon), 0.363 (carry-through) and 0.435 (outer
aft web of the wing), all panel buckling.

* The fuselage takes the mass: forward 94.7 → 122.1 kg (panel buckling of the
  skin under the landing inertia at the wing, one more UD ply and a heavier core
  of 10 instead of 6 mm). One lay-up covers the whole range and its worst station,
  9.11 m at the wing, sizes all of it; more ranges would save mass. Rear 7.4 → 18.7 kg, carry-through
  15.9 → 20.2 kg.
* The rear fuselage skin is a solid laminate and stays one: eight fabric plies,
  held by panel buckling (RF 1.445, with seven plies 0.726). With seven the
  buckling series does not converge and its conservative value from below counts
  (docs/BUCKLING.md, "Assumptions and limits"), so the eighth ply may be more than needed. It had only fixed
  plies, which leaves the optimizer without a variable, so the free plies were
  entered by hand. As a sandwich with 3 mm core this part would weigh 10.1
  instead of 18.7 kg.
* The wing became lighter, 126.7 → 118.1 kg per half: the runs before had stopped
  at the evaluation limit. A first run did too (3079 evaluations, 119.8 kg). With
  the limits raised for this example (15000 evaluations, 60 and 400 iterations of
  the two stages) a second run from there converged. It changed the skins of the
  centre section only.
* The forward wing became lighter, 25.3 → 22.2 kg per half. Its nose skin is a
  solid laminate now with eleven UD plies. It is not a principal structural element
  and relieves the box skin, which the damage tolerance governs. With a core
  kept in the nose the optimizer ends at 24.6 kg.
* Solid webs that buckled have a core now: webs of the tip sail, outer aft web of
  the wing, hinge spars of elevon and elevator (`optimizer.core_allowed_zones` was
  set for these runs only).

| Component | Evaluations | Run time [s] | Converged |
|---|---|---|---|
| wing (two runs) | 3079 + 8126 | 1918 + 1547 | yes, in the second run |
| horizontal_tail | 521 | 248 | yes |
| vertical_tail | 526 | 210 | yes |
| wing/flap_inner | 40 | 6 | yes |
| wing/flap_outer | 45 | 3 | yes |
| wing/aileron | 108 | 27 | yes |
| horizontal_tail/elevator | 54 | 9 | yes |
| vertical_tail/rudder | 80 | 8 | yes |
| fuselage/rear | 24 | 49 | yes |
| fuselage/forward (two runs) | 353 | 733 | yes |
| fuselage/carry_through (two runs) | 424 | 232 | yes, in the second run |

The times were taken with other runs on the same machine (load 18 to 30 on 8
threads) and say little about an undisturbed run. The wing takes longer than the
5 min per component of the other examples: 342 variables in 19 zones, 110 of them
active, and more than 11000 evaluations in two runs.

Zone mass of the variant after earlier steps, both halves without the
bulkheads: 385 to 393 kg before the adhesive and the fixed plies counted
(until 2026-12-20), 428.7 kg with the mass of the adhesive and fixed plies
(2026-12-20), 421.6 kg with the new shear-centre line and 468.9 kg with the
critical tail cases of the fuselage (2026-12-26). At y = 2.5 m, where a web
ends, the shear centre lies 0.08 m (0.16 m in `STARSHIP_PROJECT.json`) off the
line.

The last column of the next table is the zone mass of
`STARSHIP_PROJECT.json`, from the same zone areas; that structure does not
reach RF 1 (section "Results").

| Component | Before [kg] | Optimized [kg] | `STARSHIP_PROJECT.json` [kg] |
|---|---|---|---|
| **all, both halves** | **489.2** | **476.2** | – |
| wing (both halves) | 236.3 | 229.5 | 219.2 |
| horizontal_tail (both halves) | 44.3 | 39.7 | – |
| vertical_tail (both halves) | 16.0 | 13.9 | 16.0 |
| wing/flap_inner (both halves) | 8.5 | 8.5 | 13.8 |
| wing/flap_outer (both halves) | 8.4 | 8.4 | 13.6 |
| wing/aileron (both halves) | 7.6 | 7.6 | 11.6 |
| horizontal_tail/elevator (both halves) | 3.5 | 3.5 | 6.2 |
| vertical_tail/rudder (both halves) | 3.8 | 4.3 | 6.0 |
| fuselage/rear | 18.7 | 18.7 | 12.9 |
| fuselage/forward | 122.1 | 122.1 | 86.8 |
| fuselage/carry_through | 20.1 | 20.1 | 13.3 |
| pressure bulkhead forward | 17.9 | 17.9 | – |
| pressure bulkhead aft | 1.4 | 1.4 | – |

(Forward wing: no value, its box skin has a variable thickness in the variant.)

| Component | Strength RF | Stability RF | Damage tolerance RF |
|---|---|---|---|
| wing | **1.109** section strength, 1.00 m, 80 C wet, B Boe VC +15.2 m/s | **1.001** panel buckling, us_fwd_139, 3.75 m, 80 C wet, A Boe VC +15.2 m/s | 1.002 web_fwd, 2.50 m |
| horizontal_tail | **1.168** ply strength, box_skin, 0.00 m, 80 C wet, 421 VA n+3.1 B vorn | **1.028** wrinkling, spar_webs, 1.80 m, 80 C wet, 421 VA n+3.1 B vorn | 1.000 box_skin, 0.80 m |
| vertical_tail | **1.069** ply strength, nose_skin, 1.05 m, 80 C wet, 441 Ruder voll VA + | **1.007** panel buckling, skin_mid, 0.45 m, 80 C wet, 441 Ruder voll VA + | 1.039 skin_mid, 0.45 m |
| fuselage/rear | **30.517** section strength, 10.55 m, 80 C wet, 341 Boe n=+4.53 Massen E | **1.445** panel buckling, skin, 10.87 m, RT dry, 341 Boe n=+4.53 Massen E | 51.929 skin, 10.55 m |
| fuselage/forward | **1.047** ply strength, skin, 9.11 m, 80 C wet, 473 Landung n=2.67 Massen + Innendruck | **1.011** panel buckling, skin, 9.11 m, 80 C wet, 473 Landung n=2.67 Massen | 1.360 skin, 9.11 m |
| fuselage/carry_through | **1.006** section strength, 9.11 m, 80 C wet, 473 Landung n=2.67 Massen [v] | **1.000** panel buckling, skin, 9.11 m, 80 C wet, 473 Landung n=2.67 Massen [v] | 1.087 skin, 9.11 m |
| wing/flap_inner | **2.244** ply strength, skin, 2.70 m, 80 C wet, A Klappen VF Gegenboe | **1.137** panel buckling, skin, 1.88 m, 80 C wet, A Klappen VF n=+2.0 | – |
| wing/flap_outer | **1.972** ply strength, skin, 4.35 m, 80 C wet, A Klappen VF n=+2.0 | **1.080** panel buckling, skin, 3.53 m, 80 C wet, A Klappen VF Gegenboe | – |
| wing/aileron | **1.052** ply strength, skin, 6.57 m, 80 C wet, A Rollen VC auf | **1.033** dimpling, hinge_spar, 6.57 m, 80 C wet, A Rollen VC auf | – |
| horizontal_tail/elevator | **1.648** ply strength, skin, 2.12 m, 80 C wet, 423a VA tief B vorn | **1.339** dimpling, skin, 2.12 m, 80 C wet, 423a VA tief B vorn | – |
| vertical_tail/rudder | **1.011** ply strength, skin, 1.09 m, 80 C wet, 441 VA Seitenruder voll ab | **1.173** panel buckling, skin, 0.05 m, 80 C wet, 441 VA Seitenruder voll auf | – |
| pressure bulkhead forward | **1.016** core shear, pressure_bulkhead_forward, 2.41 m, 80 C wet, Innendruck 1.33 Δp allein | **1.313** wrinkling, pressure_bulkhead_forward, 2.41 m, 80 C wet, Innendruck 1.33 Δp allein | – |
| pressure bulkhead aft | **19.576** ply strength, pressure_bulkhead_aft, 10.55 m, RT dry, Innendruck 1.33 Δp allein | – | – |

| Zone | Lay-up, outside to inside | Mass of the aircraft [kg] |
|---|---|---|
| wing us_center_fwd | carbon_fabric 45°×1 / carbon_ud 0°×1 / carbon_ud 0°×3 / nomex_hrh10_1_8_6_0 22 mm / carbon_fabric -45°×4 / carbon_ud 0°×1 / carbon_fabric 45°×1 | 6.18 |
| wing us_inner | carbon_fabric 45°×1 / carbon_ud 0°×1 / carbon_ud 0°×1 / carbon_fabric -45°×1 / nomex_hrh10_1_8_6_0 22 mm / carbon_ud 0°×3 / carbon_fabric 45°×1 / carbon_fabric 45°×1 | 35.86 |
| wing us_fwd_72 | carbon_fabric 45°×2 / carbon_ud 0°×4 / nomex_hrh10_1_8_6_0 19 mm / carbon_ud 0°×2 / carbon_fabric 45°×3 / carbon_fabric 45°×1 | 13.77 |
| wing us_fwd_139 | carbon_fabric 45°×2 / carbon_ud 0°×5 / nomex_hrh10_1_8_6_0 17 mm / carbon_ud 0°×1 / carbon_fabric 45°×1 / carbon_fabric 45°×1 | 8.18 |
| wing us_206 | carbon_fabric 45°×2 / carbon_ud 0°×1 / nomex_hrh10_1_8_6_0 9 mm / carbon_ud 0°×2 / carbon_fabric 45°×1 | 7.07 |
| wing us_258 | carbon_fabric 45°×2 / carbon_ud 0°×2 / nomex_hrh10_1_8_6_0 8 mm / carbon_ud 0°×1 / carbon_fabric 45°×1 | 5.77 |
| wing us_aft_72 | carbon_fabric 45°×2 / carbon_ud 0°×1 / nomex_hrh10_1_8_3_0 13 mm / carbon_fabric 45°×1 / carbon_fabric 45°×1 | 11.18 |
| wing us_aft_139 | carbon_fabric 45°×2 / nomex_hrh10_1_8_6_0 10 mm / carbon_fabric 90°×2 / carbon_ud 0°×1 / carbon_fabric 45°×1 | 4.71 |
| wing ls_center | carbon_fabric 45°×1 / carbon_ud 0°×1 / carbon_ud 0°×6 / nomex_hrh10_1_8_3_0 17 mm / carbon_ud 90°×1 / carbon_ud 0°×3 / carbon_fabric 45°×2 / carbon_fabric 45°×1 | 38.93 |
| wing ls_72 | carbon_fabric 45°×1 / carbon_ud 0°×1 / carbon_fabric 45°×1 / carbon_ud 0°×4 / nomex_hrh10_1_8_6_0 15 mm / carbon_ud 0°×2 / carbon_fabric 45°×3 / carbon_fabric 45°×1 | 24.33 |
| wing ls_139 | carbon_fabric 45°×2 / carbon_ud 0°×3 / nomex_hrh10_1_8_6_0 14 mm / carbon_ud 0°×2 / carbon_fabric 45°×1 / carbon_fabric 45°×1 | 30.38 |
| wing ls_strip_72 | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 45°×1 | 0.74 |
| wing ls_strip_139 | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.51 |
| wing ls_nose | carbon_fabric 45°×2 / carbon_ud 0°×1 / nomex_hrh10_1_8_3_0 12 mm / carbon_fabric 45°×1 | 2.78 |
| wing web_fwd | carbon_fabric 45°×1 / carbon_fabric 45°×2 / nomex_hrh10_1_8_6_0 10 mm / carbon_fabric 45°×3 / carbon_fabric 45°×1 | 30.25 |
| wing web_aft_in | carbon_fabric 45°×1 / nomex_hrh10_1_8_3_0 5 mm / carbon_fabric 45°×1 | 1.83 |
| wing web_aft_out | carbon_fabric 45°×1 / nomex_hrh10_1_8_3_0 4 mm / carbon_fabric 45°×1 | 0.85 |
| wing web_gear | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 2.47 |
| wing le_cover | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 3.67 |
| horizontal_tail box_skin | carbon_fabric 45°×2 / carbon_ud 0° (LIVT 1) / nomex_hrh10_1_8_6_0 17 mm / carbon_ud 0° (LIVT 1) / carbon_fabric 45°×3 / carbon_fabric 45°×1 | 27.63 |
| horizontal_tail nose_skin | carbon_fabric 45°×2 / carbon_ud 0°×9 / carbon_fabric 45°×1 | 9.26 |
| horizontal_tail spar_webs | carbon_fabric 45° (LIVT 2) / nomex_hrh10_1_8_3_0 14 mm / carbon_fabric 45° (LIVT 2) | 2.83 |
| vertical_tail skin_root | carbon_fabric 45°×1 / carbon_ud 0°×1 / nomex_hrh10_1_8_6_0 11 mm / carbon_ud 0°×1 / carbon_fabric 45°×1 | 1.80 |
| vertical_tail skin_mid | carbon_fabric 45°×2 / carbon_ud 0°×1 / nomex_hrh10_1_8_3_0 12 mm / carbon_fabric 45°×1 / carbon_fabric 45°×1 | 5.24 |
| vertical_tail skin_outer | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 8 mm / carbon_fabric 45°×1 | 4.24 |
| vertical_tail nose_skin | carbon_fabric 45°×1 / carbon_ud 0°×1 / carbon_fabric 0°×1 / carbon_ud 0°×2 / carbon_fabric 45°×1 | 1.61 |
| vertical_tail spar_webs | carbon_fabric 45°×1 / nomex_hrh10_1_8_3_0 5 mm / carbon_fabric 45°×1 / carbon_fabric 45°×1 | 1.06 |
| wing/flap_inner skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 9 mm / carbon_fabric 45°×1 | 7.96 |
| wing/flap_inner hinge_spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.57 |
| wing/flap_outer skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 9 mm / carbon_fabric 45°×1 | 7.81 |
| wing/flap_outer hinge_spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.56 |
| wing/aileron skin | carbon_fabric 45°×2 / nomex_hrh10_1_8_3_0 8 mm / carbon_fabric 45°×1 | 7.10 |
| wing/aileron hinge_spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.47 |
| horizontal_tail/elevator skin | carbon_fabric 45°×2 / nomex_hrh10_3_16_2_0 4 mm / carbon_fabric 45°×1 | 3.21 |
| horizontal_tail/elevator hinge_spar | carbon_fabric 45°×1 / nomex_hrh10_3_16_2_0 3 mm / carbon_fabric 45°×1 | 0.25 |
| vertical_tail/rudder skin | carbon_fabric 45°×2 / nomex_hrh10_1_8_3_0 5 mm / carbon_fabric 45°×1 | 3.36 |
| vertical_tail/rudder hinge_spar | carbon_fabric 45°×1 / carbon_ud 45°×6 / carbon_ud -45°×5 / carbon_fabric 45°×1 | 0.90 |
| fuselage/rear skin | carbon_fabric 45°×2 / carbon_fabric 45°×5 / carbon_fabric 45°×1 | 18.00 |
| fuselage/rear longeron | carbon_fabric 45°×1 / carbon_fabric 45°×1 / carbon_fabric 45°×1 | 0.66 |
| fuselage/forward skin | carbon_fabric 45°×2 / carbon_ud 0°×2 / carbon_ud 45°×1 / nomex_hrh10_1_8_3_0 10 mm / carbon_fabric 0°×1 | 118.81 |
| fuselage/forward longeron | carbon_fabric 0°×1 / carbon_ud 0°×1 / carbon_fabric 0°×1 / nomex_hrh10_1_8_3_0 5 mm / carbon_fabric 0°×1 | 3.29 |
| fuselage/carry_through skin | carbon_fabric 45°×2 / carbon_ud 0°×4 / nomex_hrh10_1_8_6_0 10 mm / carbon_fabric -45°×2 / carbon_fabric 0°×1 | 20.09 |
| fuselage/carry_through longeron | carbon_fabric 45°×1 / carbon_fabric 90°×3 / carbon_fabric 45°×1 / carbon_fabric 45°×1 | 0.07 |
| pressure bulkhead forward | carbon_fabric 45°×1 / carbon_fabric 0°×4 / nomex_hrh10_1_8_6_0 31 mm / carbon_fabric 0°×2 / nomex_hrh10_1_8_6_0 31 mm / carbon_fabric 0°×4 / carbon_fabric 45°×1 | 17.88 |
| pressure bulkhead aft | carbon_fabric 45°×1 / carbon_fabric 0°×1 / nomex_hrh10_3_16_2_0 5 mm / carbon_fabric 45°×1 | 1.38 |

First elastic modes (stick model, case A; `STARSHIP_PROJECT.json` in
brackets): wing bending 2.91 Hz (2.87) symmetric, 3.85 (3.87) antisymmetric,
wing torsion 5.11 (5.61) symmetric, 5.28 (5.51) antisymmetric. The empty mass
is fixed, so the zone mass changes neither the take-off mass nor the
loads.

## Validation

### Limit bending moment of the wing

Reference: condition 4A of [JAMS], "largest positive bending moment", limit,
read off a diagram (about ±0.03·10⁶ in-lb). The load station s runs along the
load reference line through FS 340.7 at BL 0 with 24.47° sweep. The cut loads
of the program are turned into the fuselage axes, the torsion is moved to the
point on this line, then both are turned to its direction
(`core/tests/example_starship.rs`). Envelope of the symmetric flight cases:

| s [in] | 0 | 66 | 98 | 130 | 157 | 183 | 211 | 258 |
|---|---|---|---|---|---|---|---|---|
| 4A [10⁶ in-lb] | 2.58 | 2.18 | 1.80 | 1.37 | 1.03 | 0.75 | 0.50 | 0.23 |
| model / 4A | 0.79 | 0.72 | 0.74 | 0.72 | 0.72 | 0.71 | 0.71 | 0.66 |

The **shape** of 4A is met, a **level** of about a quarter is missing. The
part of the moment that grows with the load factor is 81 to 87 % of the
published envelope; a constant positive part is missing. The washout, of
which the root value is an estimate, explains at most half of it. [JAMS] does
not say which weight, speed and load factor belong to 4A, nor whether a
factor for temperature and moisture is contained. Nothing was tuned.

### Strains of the wing test

Condition 4A applied as a load (independent of the generated loads), data set
room temperature dry, skin strain in µm/m (computed before the contour was
smoothed; the depth is unchanged):

| Gauge | measured | reading B (file) | reading A |
|---|---|---|---|
| upper skin, BL 174 | −2480 / −2690 | −2515 | −1296 |
| lower skin, BL 208 | 2880 / 2770 | 2082 | 1070 |

The upper skin agrees with reading B. The lower skin of the model is too
stiff there: with two or three instead of four tape plies outboard of BL 139
it would give 3176 or 2509. The manual lists four plies from BL 139 to the
tip, so the model stays as it is.

## Drag and engine power (2026-12-28)

`aerodynamics.drag_measurements`: ten steady cruise states of the Pilot's
Operating Manual (Beechcraft, section IV, pp. 4-18 and 4-58), 13 000 lb,
ISA, maximum cruise and maximum range power at 10 000, 20 000, 26 000, 31 000 and
35 000 ft. Shaft power from the torque (100 % = 3707 ft lb, [TCDS]) at 1600 rpm.
These are tables of the manufacturer, not single test points.

* They fix only C_D/η. The propeller efficiency is not published: 0.80
  **assumed**, exhaust thrust contained in it. η 0.75 gives a penalty of about
  125 %, η 0.85 about 160 %.
* The induced share would be about −9 % and is set to zero: the lattice describes
  the rise of the drag with the lift without a penalty.
* 142 % is much because nacelles, propeller slipstream and the inboard
  strakes' interference are not computed.

Power over altitude: the same tables show 97 % torque from 12 000 to 20 000 ft,
94 % at 22 000 ft and 57 to 58 % at 35 000 ft, which is constant power to about
6700 m and then in proportion to the density (`power_lapse.flat_rated`). The
earlier σ^0.75 from sea level gave 30 % too little power at 26 000 ft and hid the
drag that was too small.

## Schema gaps

Ranked by the effect on the result. Workarounds only, nothing in the format
was changed. Effort: S = a field and its use in one place, M = several
modules, L = a new kind of component or concept.

| # | What | Where | Workaround | Effect | Proposal | Effort |
|---|---|---|---|---|---|---|
| 1 | Tip sails with rudders | `components.vertical_tail`, `attachment.wing_tips` | **closed**: loads, rudder, 23.441/23.443 with 1 g, effect on the wing lift, stiffness in the modes | open rest: side force and yawing moment of the sails at the spar frames and lateral inertia of the fuselage not modelled, no part below the wing, no mass balance of the rudder entered | side force and yawing moment of the sails at the spar frames | M |
| 2 | Wing with a forward wing: lift share and downwash | wing load cases of `regulation` | **closed** | – | – | – |
| 3 | Engines on the wing: torque, side load, gyroscopic loads, thrust, engine failure | `regulation.engine` | **closed** since 2026-12-16 (docs/PROJECT.md "Engine loads") | open rest: in-plane bending of the wing from thrust and pitch velocity, slipstream, stoppage torque 23.361(b) (no public value), mount and nacelle not checked | in-plane bending in the wing deck | L |
| 4 | Strake ahead of the wing with the forward part of the fuel | `wing.fuel_tanks` | **closed** since 2026-12-20: two tanks per side between spar lines | – | – | – |
| 5 | Forward wing in two positions, coupled with the flaps | one geometry per file | cruise position only. A trial file at 4° forward (about 2000 lines duplicated) gave 0.344 instead of 0.474 for the strength of the forward wing, 0.861 instead of 1.570 for the elevator, 1.18 instead of 3.31 for the carry-through; it also contains VC and VD cases that do not exist with flaps down, and one station error of the trial deck was not followed up | medium, **not conservative** for the forward wing | `configurations`: overrides of geometry with the cases they are valid for | L |
| 6 | Elevon as elevator and aileron, travels that depend on the pitch input, different left and right | `control_surfaces[].motion` | aileron with the largest travels | medium: no combined case; the pitch moment of the wing is missing | `motion: elevon` with a travel table | M |
| 7 | Commuter category: VB gusts of 66 ft/s, 23.367 engine failure, climb and landing weights | `regulation.category` | `normal`: the same manoeuvre factor | small for the wing (VB gust 4 % below VC); engine failure closed (row 3) | category `commuter`, VB as gust speed | M |
| 8 | Maximum landing weight | ground cases | 14 900 instead of 13 680 lb | conservative by 9 % | `landing_mass_kg` per case or limit | S |
| 9 | Spar lines along the span | `box_layout` | **closed** since 2026-12-20: spars straight between their kinks, at most 0.1 % of the chord beside the places read | – | – | – |
| 10 | Third spar without a fitting | `fuselage.frames`, exactly two `spar_attachment` | centre spar as web only, frame without a wing load | small to medium: all root loads on two frames, conservative for these | any number of attachments with their stiffness | M |
| 11 | Windows, door, windshield | `fuselage.cutouts` (canopy only) | closed shell | not conservative for the fuselage | side openings (in progress elsewhere) | – |
| 12 | CG limits that depend on the weight | `cg_limits` (a table over the mass is supported, not used in this file) | outer range | small, conservative: FS 307 instead of 310.9 at 14 900 lb | enter the table | S |
| 13 | VMO and VD that depend on the altitude, MMO | `speeds_kmh` | the largest speed at sea level | conservative | table over the altitude, cases at several altitudes | M |
| 14 | Published reference area beside the real plan form | `planform` | real plan form | none on loads, but coefficients and areas of sources cannot be entered as published | optional `reference_area_m2` for coefficients | S |
| 15 | Elevator effectiveness per direction | `elevator_full_effective_deg` | one value from the larger travel | small, conservative for the smaller travel | up and down values | S |
| 16 | Cabin pressure | `components.fuselage.pressurization` | **closed** since 2026-12-16 | open rest: bending of the shell at frames, windows, door, floor | – | – |

What worked without a workaround: the cranked plan form, three spars in the
cross sections, the canard role with its trim and gust loads, retracted and
extended gear on the wing, engines as masses on the wing with their inertia
relief and in the modes, five mass cases, the division of the fuselage.

The first model uncovered three defects of the program, all fixed: webs entered
for several span stations were all taken as webs of the root; the nose-wheel
reaction loaded the fuselage ahead of the wheel; concave plan forms were
filled wrongly in the three-view.

## Open data questions

* Original lay-ups per face sheet (reading A or B), lower skin outboard.
* Weight, speed and load factor of condition 4A, factors contained in it.
* Root incidence and spanwise course of the twist, airfoils.
* Toe and camber of the tip sails.
* Webs of the forward wing and of the tip sails.
* Allowables of AS4/E7K8.
