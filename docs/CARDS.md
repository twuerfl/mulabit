# Card inventory

Source: H. Wilser, Diplomarbeit, program manual (page numbers below =
manual page).

Card recognition: exact comparison of columns 1-4 with the card name table
(25 entries, `aero::cards::CARD_NAMES`, plus the
extension card `PKTL`, see below). No match -> a line starting with `C` is
echoed as a comment, otherwise `WRONG LINE`.

Status: **P** = complete and tested, **T** = partial, **-** = not
available, **E** = extension of the card format.

## Cards

| No | Card | Manual | Status | Tests / remark |
|---|---|---|---|---|
| 1 | `UMR` | p. 5 | P | listing regression tests (wing decks), tip ellipse F8 |
| 14 | `UMRA` | p. 5 | P | as UMR, column 21 blank -> title only (diagnostic regression test) |
| 2 | `ALS` | p. 5 | P | listing regression tests (VERTEILUNG blocks); ALS after ALA rejected (F5) |
| 3 | `ALA` | p. 6 | P | roll distribution m_s+1 (listing regression tests) |
| 4 | `MLTH` | p. 6 | P | word 1/2, sweep angle column 21 (F10, swept-wing regression decks) |
| 20 | `ABW` | pp. 6-7 | T | ABW regression test (linearity) |
| 12 | `LADA` | pp. 7-10 | P | stations, neutral-point case, set 3; word 7 delta alpha_H (a non-empty set 3 first sets -20 = not given, then word 7) for LSTB (LSTB regression test) |
| 13 | `LAST` | p. 9 | P | all load cases of the listings to print rounding |
| 16 | `BALL` | p. 10 | P | listing regression tests (ballast cases) |
| 18 | `LAKO` | pp. 11, 14 | T | LFS regression test (collective against LAST cases) |
| 17 | `LFS` | pp. 11-15 | T | as LAKO; profiles LFS/LFSM (`aero::regulation`) |
| 21 | `LSTB` | p. 16 | P | aircraft neutral point, CA (horizontal tail), elevator deflections of the cases with card N = 1 (stored, max. 25); `aero::lstb`, regression decks; lever arm F25, division by 0 F23 |
| 6 | `PROF` | pp. 16-17 | P | format 3 and format 2 (regression deck, normal angles computed) |
| 7 | `SCHI` | p. 17 | P | `N` (newton), `1` in column 5 (renumbering) |
| 15 | `LIVT` | p. 17 | P | cross-section tests |
| 8 | `SCHA` | p. 17 | P | SCHALE blocks (section regression decks, `examples/legacy`) |
| 9 | `STEG` | p. 18 | P | cross-section tests |
| 10 | `EINT` | pp. 18-20 | P | cross-section tests, segmentation error path (K11) |
| 11 | `STRT` | p. 20 | P | section regression tests, `example_legacy.rs`; last value < 0 -> summaries |
| 24 | `BIEG` | p. 21 | P | bending/torsional deformation per load case (regression deck, `example_legacy.rs`) |
| 23 | `RULA` | p. 21 | P | fuselage regression deck, `example_legacy_tail_fuselage.rs` |
| 19 | `RUMP` | pp. 21-22 | P | fuselage regression decks; s' < 0: fuselage summary (2n lines OLD SUMMARY) |
| 5 | `ENDE` | p. 22 | P | end of run, input echo `DATA OF THIS RUN` (listing regression tests, 12 listings) |
| 22 | `C   ` | - | P | name `C` + 3 blanks; other `C...` lines are echoed as comments |
| 25 | `LEER` | - | P | not described in the manual |
| ext. | `PKTL` | - | E | **extension**: point load of the next LAST card, see "Extension: point loads (PKTL)"; `tests/point_loads.rs` |
| ext. | `RUPL` | - | E | **extension**: fuselage point load of the next RULA card, see "Extension: fuselage point loads (RUPL)"; `tests/section_fuselage.rs` |
| ext. | `RUMP` 7th word, `EINT` shell 0 | - | E | **extension of the port**: floor of a fuselage section and an opening in the contour, see "Extension: RUMP floor, EINT opening"; `tests/section_open_fuselage.rs` |
| ext. | `RUMP` 8th and 9th word | - | E | **extension of the port**: torsion of an open section by the side-wall couple of its cutout bay, see "Extension: cutout bay"; `tests/section_cutout_bay.rs` |
| ext. | `RUMP` 10th to 15th word | - | E | **extension of the port**: side openings with a carrying roof, see "Extension: window bay"; `tests/window_row.rs` |
| - | `LAFA` | p. 4 (list) | - | not a card (LAST or LADA is meant) |
| - | `LFSM` | p. 13 | - | not a card but a table; selected via the LAKO end mark 998 or T(6) = 3.5 |

## Options (`*<letter>` -> on, `*<letter>N` -> off)

| Card | Option | Manual | Status | Remark |
|---|---|---|---|---|
| MLTH | `*P` / `*PN` | p. 6 | - | Multhopp printout; the port prints the aero result in its own format |
| LADA | `*S` / `*SN` | p. 8 | P | set-3 line from column 2; one line `LOADCASE SUMMARY` per load case instead of the load-case block; the switch stays on until `*SN`; an empty set 3 after cases skips the scanner; header F24 (regression decks). LADA has no option `*P` |
| LIVT | `*P` / `*PN` | p. 17 | - | printout of the linear distributions |
| SCHA | `*P` / `*PN` | p. 17 | - | printout of the shell computation (the port always prints) |
| SCHI | ` N` from column 41 | p. 17 | P | force unit newton |
| SCHI | `1` in column 5 | p. 17 | P | layer numbering restarts at 1 |
| STRT | `*Q` / `*QN` | p. 20 | P | straight contour pieces |
| STRT | `*T` / `*TN` | p. 20 | P | additional output TORSION/QUERKRAFT (regression deck, `examples/legacy`) |
| STRT | `*P`, `*PL`, `*PN`, `*PLZ`, `*P Z` + set | p. 20 | - | plot file; 9 regression decks use `STRT ... *P` (no effect on the listing) |
| STRT | last value < 0 | p. 20 | P | three summaries, then continues |
| RULA | ` N` | p. 21 | P | newton (F14) |
| RUMP | `*Q`, `*T` | p. 22 | P | as STRT |
| RUMP | `*P` + set | p. 22 | T | only the 3rd word (number of points) takes effect; no plot |
| RUMP | s' < 0 | p. 22 | P | fuselage summary, then continues (regression decks) |
| ENDE | `*P` / `*PN` | p. 22 | P | input echo `1 DATA OF THIS RUN` at the end of the listing (default on); scanner from column 7: `ENDE *PN` has no effect (warning), `ENDE  *PN` does |
| ENDE | `*H` | - | - | not in the manual; calls an undocumented routine with the number of load cases (content unknown) |

## Extension: point loads (PKTL)

The card format of the manual has no point loads: concentrated masses are
narrow BALL blocks, external forces cannot be entered. This extension adds one
card; decks without it parse and compute exactly as before (no extra
integration knots, no change of the listing).

```
PKTL y F_z [x [M_y [M_x]]]        DLFF set from column 6
```

| word | meaning |
|---|---|
| y | span station [m], 0 <= y <= b/2 (else the card is rejected) |
| F_z | force normal to the deck plane [N], positive like the lift (LIMIT load) |
| x | chordwise application point [m] in the axes of LADA set 2 / BALL set 2; absent: on the reference (shear-centre) axis |
| M_y | concentrated moment about the y axis [N m], sign of MD (nose up positive); e.g. a drag force times its height, a hinge moment |
| M_x | concentrated moment about the x axis [N m], sign of MB; e.g. a side force times its height |

Values are positional (M_y needs x, M_x needs M_y). Semantics:

* A PKTL card belongs to the **next LAST card**; several cards add up.
  The LAST card takes them all; UMR, UMRA, LADA, LFS and ENDE discard
  pending loads with a warning. LFS/LAKO cases never get point loads.
* The loads are superposed exactly on the strip integration (they are
  linear): at a station y, Q is the sum of the forces at y_P >= y (a load
  at the station belongs to its cut, the inboard side of the jump), the
  moment of forces and concentrated moments about the reference-axis
  point x_axis(y) is projected onto the axis direction (MD) and its normal
  in the deck plane (MB) with the slope the strip integration uses at y
  (at the root: the global axes). So Q jumps, MB has a kink and MD jumps
  exactly at y_P; there is no integration error.
* The tail correction (LAST set 2) uses the root torsion **without** the
  point loads: it balances the aerodynamic and mass moments of the
  aircraft, the point loads are external loads.
* Listing: rows of stations that carry a point load end with `*PKTL`;
  after the table the block `PUNKTLASTEN (PKTL)` lists y, F_z, x (or
  `ACHSE`), M_y, M_x. JSON output: `load_cases[].point_loads`; JSON input:
  step `point_load`.

The project generates PKTL cards for control-surface hinge reactions and
for the landing-gear reactions of the ground cases (docs/PROJECT.md).

## Extension: fuselage point loads (RUPL)

A RULA card has one resultant per direction, which applies
to every cut (Q = F at each x_i): a load between two cuts, e.g. the
inertia of a mass inside a fuselage cantilever, cannot be entered. The
extension adds one card; decks without it parse and compute exactly as before.

```
RUPL x F_V F_H M_D x_E        DLFF set from column 6, all 5 words
```

| word | meaning |
|---|---|
| x | fuselage station of the load x_P [m] |
| F_V | vertical force [N], up positive like the RULA F_V (vertical load case 2j-1) |
| F_H | horizontal force [N], sign of the RULA F_H (horizontal load case 2j) |
| M_D | torsion moment [N m], sign of the RULA M_D (horizontal load case 2j) |
| x_E | clamp side [m]: a station on the clamp side of the cuts, e.g. the clamp section |

* A RUPL card belongs to the **next RULA card**; several cards add up.
  UMR, UMRA, STRT, RUMP and ENDE discard pending loads with a warning.
  The unit is always newton (also when the RULA cards are in kp).
* A load acts on every cut x_i **between x_P and x_E** (both inclusive
  within 1e-5 m): the cuts it lies on the free side of. A load at a cut
  belongs to that cut. With the RULA moment rule: vertical
  Q += F_V, MB += (x_P − x_i) F_V; horizontal Q += F_H,
  MB += −(x_P − x_i) F_H, MD += M_D. The loads are linear and exact.
* The clamp is needed because the deck has no orientation of its own:
  the RULA resultant lies beyond the free end and loads every cut, the
  RUPL loads of the project lie inside the cantilever as well.
* Listing: after the RULA line the block `PUNKTLASTEN (RUPL)` lists x,
  F_V, F_H, M_D, x_E. JSON output: `fuselage.load_cases[].point_loads`
  (empty without RUPL); JSON input: step `fuselage_point_load`.

The project generates RUPL cards for the inertia of the fuselage masses
inside the cantilevers (docs/PROJECT.md "Fuselage line mass").

## Extension: RUMP floor, EINT opening

For the fuselage section between the wing spar frames (docs/PROJECT.md
"Wing carry-through"): the shell sits on the wing box and is open under
the canopy.

    RUMP x_R a b s b' s' d_f      d_f = floor depth below the axis [m]
    EINT n 0 mode pos offset      shell 0 = opening (no wall)

* **Floor** (7th RUMP word, 0 < d_f < b'; at least 13 contour points,
  `FLOOR_MIN_POINTS`): the upper contour half is unchanged; below, the
  contour runs from the left end down the side to the floor corner, along
  a straight floor at −d_f (normal angle π/2) and up the right side. Each
  corner is two coincident points (side and floor angle); the lower points
  are shared by length. `section::fuselage::floor_contour`,
  `floor_corner_x_pct`, `upper_x_pct_at_height` (the EINT positions of
  the corners and of an opening edge).
* **Opening** (EINT shell 0, `OPENING_LAMINATE`): a stretch of the
  contour without wall: no stiffness, mass or shear compliance, it closes
  the cell area only geometrically. Allowed in single-cell sections (no
  webs; else "Öffnung … nur in einzelligen Querschnitten"). The section
  is then **open**: the constant closing flow is the negative open flow in
  the opening (zero flow there) instead of the Bredt condition; no Bredt
  torsion flow; GJ = Σ G t³ s / 3 of the walls (Saint-Venant, homogenized
  wall, connectors excluded), twist = M_T / GJ, torsion shear stress
  τ = M_T G t / GJ at the wall surface. The shear centre, the transverse
  shear stiffness and Q(INT) follow from the same flow. The opening is no
  row of the segment table. In the `OLD SUMMARY` the extreme fibres are
  still taken over all contour points (also those of the opening).
* An EINT card holds at most 80 columns: the project writes the
  partition of such a section per station (an EINT step before each
  RUMP card).
* **Boundary in the last contour piece** (2026-12-14): the walk accepts a
  section boundary inside the last piece of the contour (before its end
  point); the rest of the piece belongs to the following sections
  (`FINAL_BOUNDARY_TOLERANCE_CM`). Before, such a boundary ended the
  partition and the following sections were lost (an edge or cap end on
  the right side wall just above the contour start). The 108 regression
  listings are unchanged (no regression deck has such a boundary).
  The project writes edges and cap ends on the side walls as y searches
  (modes 3/4): an x search is ill-conditioned on a nearly vertical wall.

## Extension: cutout bay (RUMP words 8 and 9)

    RUMP x_R a b s b' s' d_f a_c L_c   a_c = x - x_mid of the bay [m],
                                       L_c = bay length [m]; d_f = 0: no floor

For the open sections inside a canopy cutout (docs/PROJECT.md "Torsion in
the cutout bay"): the torsion is carried by the differential bending of
the two side walls between the frames bounding the bay (Bruhn 1973, Niu
1988: cutouts in semi-monocoque shells; docs/REFERENCES.md), not by
Saint-Venant shear. Only an open section (EINT shell 0) uses them; L_c >
0 and |a_c| ≤ L_c/2 (+1 mm), else the card is rejected; eight words are
rejected.

* **Walls**: the contour pieces left and right of the section middle
  (a piece crossing it, the bottom or floor, is split there in proportion
  to x); per wall from the piece end points (straight between them, the
  arc length as the length): centroid z_c, EI = Σ E t s ((z̄ − z_c)² +
  Δz²/12), G A = Σ G t Δz²/s. b = the section width.
* **Stresses per load case** (replacing the Saint-Venant torsion terms):
  σ = ± E (T/b) a_c (z − z_c)/EI at the piece ends (added to the bending
  stress, + right wall), τ = ± G (T/b) Δz/(s G A) (added to the shear
  stress). The segment output carries them for the torsion envelope
  (`torsion_flow_n_per_cm`, `sigma_torsion_n_per_cm2`).
* **GJ**: the section's torsional stiffness is GJ_eq = b² L_c / Σ_walls
  (L_c³/(12 EI) + L_c/(G A)) (walls guided at both frames); twist =
  MT/GJ_eq. JSON input: `cutout_bay_arm_m`, `cutout_bay_length_m`; output:
  `solution.cutout_walls`.
* **Limits**: piece geometry straight between the partition points (a
  curved piece is taken by its chord for z; its arc length counts), the
  shear uniform over the wall projection.

## Extension: window bay (RUMP words 10 to 15)

    RUMP x_R a b s b' s' d_f a_c L_c a_p p x_p L e K

a_p = x − x_mid of the post bay [m], p = its length [m], x_p = its middle
from the forward end of the window row [m], L = length of the row [m], e =
ends of the roof (0 both free, 1 forward end at the closed shell, 2 aft
end, 3 both), K = stiffness of the posts of both sides per length [MN/m²].
Needs two openings (EINT shell 0), one on each side wall; method in
docs/PROJECT.md "Side openings with a carrying roof". Words 8 and 9 hold
the bay of the torsion couple (lower part). Rejected: 10 to 14 words, p or L
≤ 0, |a_p| > p/2 (+1 mm), x_p outside the row, K < 0. A card that does not
fit on one line continues after `F`; its options follow the `F` on the first
line. JSON input: `window_bay`; output: `solution.window_bay`.

Walls are parabolas between their end points with the exact static moment
(`tests/window_row.rs`).

## Unported and used in the regression decks (priority)

No card of the regression decks is unported (count of columns 1-4 over all
`*.dat`: UMR, UMRA, ALS, ALA, MLTH, LADA, LAST, BALL, PROF, SCHI, SCHA,
STEG, EINT, LIVT, STRT, ENDE). Open options affecting their listings:

1. (done: ENDE `*P`, input echo)
2. STRT `*P` (9 decks): plot file -- no listing content, only a graphics file
   (the port has the GUI display).
3. (done: LSTB, LADA `*S`; checked with regression decks)
4. MLTH/LIVT/SCHA `*PN`: extent of the printout, no computed result.

## Card decks and listing output

After the load tables, the cross-section part prints for each STRT station
the listing block (SCHALE, CHECK Q, segment table, DESIGN
LOADCASE, MAXIMUM SAFETY FACTOR = utilization J); with the STRT option `*T`
(valid until `*TN`) it prints before that the additional TORSION output
(twist, mass) / QUERKRAFT-BELASTUNG (shear-force loading) per cell and
segment. Fuselage (`core::section::fuselage`, cards RULA/RUMP, see
below): A negative last STRT value prints
the three summaries (`OLD SUMMARY`, `CROSS SECTION SUMMARY`
stresses/masses, `TOTAL MASS`; `core::section::summary`); the run then
continues. The BIEG card (`core::section::deflection`) computes the
deflection curve and twist per load case (result `Results::deflections`;
GUI: additional plots under "Schnittlasten" (section loads)). The ENDE card prints the input up to the ENDE line (`1 DATA OF
THIS RUN`; `ENDE  *PN` -- asterisk from column 7 on -- suppresses the echo).
LSTB (`core::aero::lstb`) computes the aircraft neutral point, the CA of the
horizontal tail and the elevator deflections of the load cases with card
N = 1 (result `Results::lstb`); `*S` in the LADA set-3 line prints one line
`LOADCASE SUMMARY` per load case instead of the load-case block (until
`*SN`). All cards and options with manual page and status: see above.

### Fuselage cards (manual Wilser pp. 21/22)

| Card | Columns | Contents |
|---|---|---|
| `RULA` | 6-40 | load-case text |
| | from 41 | DLFF F_V F_H M_D x_FV [x_FH] (kp or kp m, x in m; 4 words -> x_FH = x_FV). F_V vertical, upwards; F_H horizontal |
| | further | first RULA card only (again after UMR): DLFF a(x) pairs (x, fuselage half-width a, m), then DLFF cut stations x_i (empty -> the x values of a(x)). A new line only via an `F` continuation! ` N` after the data: unit newton |
| `RUMP` | from 7 | DLFF x_R a b s b' s' (m; a unused, = a(x_k)); cut at the next smaller station x_k <= x_R. Contour y = a(1+sigma) cos phi, z = b(1+sigma) sin phi, sigma = (s/s_e - 1) sin^2 2phi, s_e = sqrt((a^2+b^2)/2); lower half b', s'. s' < 0: fuselage summary (OLD SUMMARY twice per station: vertical/horizontal; TOTAL MASS up to max(x_FV, x_FH) of the last RULA card), the run continues |
| | options | `*Q`, `*T` as for STRT; `*P` + set (width, height, number of points; default 37 points) |

Each RULA card gives two load cases: 2j-1 vertical (Q = F_V,
MB = (x_FV - x) F_V, MD = 0) and 2j horizontal (Q = F_H,
MB = -(x_FH - x) F_H, MD = M_D). Each RUMP card gives two tables: vertical
(envelope MX/Q, without torsion and without load cases) and horizontal (MZ,
QH, MT) with J per load-case pair from the superposition of both. STEG/EINT
before the first RUMP card; the contour runs from x = 50 % (y = +a) over the
top to -50 % and back along the bottom.

