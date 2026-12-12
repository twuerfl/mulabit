# MULABIT material and lay-up library

`composites.json` (fibre composites) and `wood.json` (aircraft woods and
plywood, section "Wood" below) are the public libraries that ship with
MULABIT (they are compiled into the program). The file format is described in
docs/PROJECT.md, section "Material library". The schema is
`docs/schema/mulabit-library.schema.json` (`mulabit schema --library`).

User libraries use the same format. They live **outside the repository**
(company data, test results). Add them with `--library <file>` in the CLI or
under "Werkstoffbibliothek → Nutzerbibliothek hinzufügen" in the GUI.

## Value convention

The environment is not a knock-down factor: a material has one data set per
condition (`conditions`, docs/PROJECT.md "Material data per condition"), and
zone and load decide which set applies. The library has two kinds of entries:

| Quantity | Entries **with** data sets | Entries **without** data sets |
|---|---|---|
| Moduli E1, E2, G12, ν12 | mean of the tests in that condition; E = mean of tension and compression | typical values of the data sheet, room temperature, dry |
| Strengths | **B-basis** (plies) or data-sheet minimum (honeycomb) of that condition, no further reduction | **typical × 0.696** |
| Safety factor j = 1.5 | not included | not included |

0.696 = 1/1.25 × 1/1.15 (EASA CM-S-006, the "LBA factors"): 1/1.25 covers
the environment (hot/wet up to 54 °C), 1/1.15 material and manufacturing
scatter. It stays only where no tested sets exist. It covers the strengths,
**not** the moduli, so buckling with these entries is a room-temperature
result. An environment that asks such an entry for `hot_wet` is an error,
never a silent fallback. **Do not mix both kinds in one comparison of
margins**: the strength of the old kind is already reduced at room
temperature.

### No-growth strain (damage tolerance)

Every carbon ply has `no_growth_strain` = 3000 µm/m in tension and
compression: the fibre strain at **limit** load below which a damage that may
stay undetected does not grow. 3000 to 3300 µm/m is usual engineering practice
for carbon structures; the lower end is entered, for every condition. It is
an **assumption** until tests with damage replace it. It is used only for the
zones a project marks as principal structural elements (`pse`,
docs/PROJECT.md "Damage tolerance"), never in the strength check. Glass,
aramid and wood have no value.

### Conditions

| Set | Meaning | Data |
|---|---|---|
| `rt_dry` (the values of the material itself) | room temperature, as fabricated | RTD |
| `hot_dry` | 82 °C (180 °F), dry | ETD |
| `hot_wet` | 80–82 °C, moisture equilibrium at 85 % relative humidity | ETW |
| `hot_wet_121` | 121 °C (250 °F), wet, for hot zones | ETW of the 8552 |

The AGATE materials were tested at 82 °C. The 8552 was tested at 121 °C; its
80 °C set follows the interpolation of AGATE-WP3.3-033051-134, 1.5.6:
RTW = RTD − (ETD − ETW), then linear in the temperature from RTW to ETW. The
moisture acts in full at every temperature. Where no ETD test exists (shear,
transverse tension, moduli), the moisture part of the loss is that of the
short-beam strength (0.32 tape, 0.37 fabric): an **assumption**. An ETD
strength above RTD counts as RTD.

Sets with **assumed** values (stated in their `source`): `hot_wet` of the
Nomex honeycomb (wet compression measured, the shear values follow its
ratio) and of the PVC foams (moduli × 0.59 from the published compressive
modulus of H100 over temperature, strengths × 0.50). The manufacturer of the
PVC foam gives 70 °C as the limit of continuous service; 80 °C is above it.

Open gaps: no hot set of the PMI foams, the HexPly 913 fabrics, S2-glass,
aramid and wood.

Further cautions:

- **Prepreg vs. wet lay-up**: most ply data come from prepreg data sheets
  (HexPly 913, 8552). A wet hand lay-up has a lower fibre volume fraction
  and more voids. The values are **upper bounds** for it. Use your own
  coupon tests, or reduce further (thickness up, strength down by about
  10–20 %).
- **Fabric plies without data sets**: G12 and S are taken from the UD values
  of the same fibre/resin class (no data-sheet value). ν12 of the fabrics
  is an assumption (0.05 carbon, 0.15 glass).
- **Foams**: the in-plane modulus is the tensile modulus of the data sheet
  (assumption, the foam's share of the membrane stiffness is small).
- **Honeycomb**: the strength in the library is the **W direction**
  (weaker). G_xz is the L direction (ribbon along the laminate x axis).
  If the ribbon runs along y, swap G_xz and G_yz in the project.
- **Adhesive**: the film or resin that bonds a core to its faces is not in
  the masses. Foam and honeycomb need about the same, so the comparison of
  cores holds; the absolute mass of a sandwich is slightly low.
- Every entry names its source in `source`. On import the project's copy
  gets `library:<file>#<name>`, and the library keeps the data-sheet
  reference.

## Contents and sources

### Ply materials

| Name | Fibre / form | Source |
|---|---|---|
| cf_ud_t700_300 | carbon UD | Toray T700S TDS CFA-005 (E1, Xt, Xc, Yt); Tsai & Hahn 1980 T300/5208 (E2, G12, ν12, Yc, S) |
| cf_ud_as4_8552 | carbon UD prepreg, data sets | NCAMP NCP-RP-2010-008 Rev D (2011) |
| cf_pw_as4_8552s | carbon plain weave prepreg, data sets | NCAMP NCP-RP-2010-011 Rev B (2012) |
| cf_ud_t700g_2510 | carbon UD prepreg, data sets | AGATE-WP3.3-033051-135 (2002) |
| cf_pw_t700s_2510 | carbon plain weave prepreg, data sets | AGATE-WP3.3-033051-134 (2002) |
| gf_7781_2510 | E-glass fabric prepreg, data sets | AGATE-WP3.3-033051-136 (2002) |
| gf_7781_mgs418_wet | E-glass fabric, wet lay-up, data sets | AGATE-WP3.3-033051-114; fill direction tested, used for both |
| cf_pw_3k_mgs418_wet | carbon plain weave, wet lay-up, data sets | AGATE-WP3.3-033051-115; fill direction tested, used for both |
| cf_fabric_as4_195_4hs | carbon fabric | Hexcel HexPly 913 data sheet (AGP195CSW) |
| gf_fabric_7781_300 | E-glass fabric | Hexcel HexPly 913 data sheet (7781) |
| gf_fabric_120_105 | E-glass fabric | Hexcel HexPly 913 data sheet (120) |
| gf_ud_eglass | E-glass UD | Tsai & Hahn 1980 (Scotchply 1002) |
| gf_ud_s2_913 | S2-glass UD | Hexcel HexPly 913 data sheet (S2GL); transverse from Scotchply |
| ar_ud_kevlar49 | aramid UD | Tsai & Hahn 1980 (Kevlar 49/epoxy) |

### Core materials

| Name | Kind | Source |
|---|---|---|
| pvc_h60, pvc_h80, pvc_h100 | PVC foam | Diab Divinycell H technical data rev19 SI (2020), rev26 (2026): guaranteed minimum strengths; `hot_wet` set assumed |
| pmi_rohacell_51, pmi_rohacell_71 | PMI foam | Evonik ROHACELL IG/IG-F technical information (2014) |
| nomex_hrh10_1_8_3_0 | aramid honeycomb, data sets (`hot_wet` shear assumed) | Hexcel HexWeb HRH-10 product data sheet (2017); ratios 180 °F / 70 °F from the NIAR core qualification (JAMS 2025) |
| nomex_hrh10_3_16_2_0 | aramid honeycomb 32 kg/m³, data sets (ratios of the 48 kg/m³ core, assumed) | Hexcel HexWeb HRH-10 product data sheet (2017) |

### Standard stacks

Each stack has a zone, a suggested minimum lay-up and a reason (shown in
`mulabit library show <name>` and in the GUI preview). Lay-ups may be
unsymmetric, as is common in hand-laminated shells (one-sided 0° ply,
extra ply on the outside). The label states it, and the preview shows the
coupling |B|/(|A| h).

| Stack | Zone | Construction | Minimum reason |
|---|---|---|---|
| wing_skin_glass_sandwich | wing skin | glass/PVC sandwich, unsymmetric | impact, hail, handling |
| wing_skin_carbon_sandwich | wing skin | carbon/PMI sandwich, unsymmetric | impact, hail, handling |
| d_nose_glass_sandwich | D-nose | glass/PVC sandwich | bird strike, hail, erosion |
| d_nose_carbon_solid | D-nose | carbon solid laminate | leading-edge impact, buckling |
| spar_web_carbon_sandwich | spar web | carbon ±45 on PVC | web stability, fittings |
| spar_web_glass_solid | spar web | glass ±45 solid | shear buckling, fittings |
| spar_cap_carbon_ud | spar cap | carbon UD with glass wrap | minimum cap at the tip |
| control_skin_glass_sandwich | control surface | glass/PVC sandwich | hangar rash, handling |
| control_skin_glass_solid | control surface | thin glass solid | hangar rash, hail |
| fuselage_glass_sandwich | fuselage shell | glass/PVC sandwich | impact, local loads |
| fuselage_glass_solid | fuselage shell | glass solid | impact, local loads |
| fuselage_cockpit_aramid | fuselage shell | aramid/glass hybrid, symmetric and balanced | crash energy, penetration |

## Open points

- **Balsa** (end-grain) cores: no public data sheet could be verified. A
  balsa entry needs its own core kind and is still open.
- **Aramid fabric** (Kevlar 49 style 281/285): no verifiable public
  laminate data sheet yet. Only aramid UD from the literature is included.

## Wood (`wood.json`)

**Sole source** (binding project decision): H. Winter, *Richtlinien für
den Holzflugzeugbau* (Kriegsversion / Ringbuch, TU Braunschweig). The
scanned copy is kept locally (`doc/external/`, outside this repository) and
is only cited. Every entry names the section ("Abschnitt"), the page of
that section ("S.") and the page of the scan ("PDF S."). No other source
(ANC-18, Wood Handbook, ...) is used.

### Basis of the values

| Item | Rule |
|---|---|
| Strength values | Winter's **Festigkeitsrechenwerte** (calculation values for the strength proof), not mean values. The table ranges ("Grenzwerte") are for orientation only and are not used. Solid beech/birch: minimum values of the regulation reproduced by Winter (C VIa, BVF Deckblatt 9, Forderung 2511: "Mindestwerte, auf die der Festigkeitsnachweis abzustellen ist") |
| Knock-down 0.696 | **not applied** (it is the composite convention); safety factor j = 1.5 is applied in the RF evaluation as everywhere |
| Reference moisture | solid wood u = 12 % (20 °C, 65 % r.h.; B IIa2 S. 8, PDF S. 44), plywood u = 7 % (B IIIa S. 16, PDF S. 88) |
| Units | Winter gives kg/cm² (kilogram-force); converted to MPa with g_n/100 = 0.0980665 (`mulabit_core::wood::KGF_PER_CM2_TO_MPA`). The original values stay in `wood[].values` |
| Density | the Rechenwert for weight calculations (first, unbracketed value); the values for quality comparison / acceptance and the permitted maximum are kept in the record |
| Ply material axes | 1 = grain (plywood: face grain), 2 = across. Solid wood and multi-ply plywood are laminae of **1 mm** (the stack count is the thickness in mm); normal plywood is one sheet per ply material (thickness = sheet) |
| Transverse strengths | Yc = smaller of radial/tangential compression across the grain, S = smaller of the radial/tangential shear strength. Winter notes lower transverse compression at 45° to the growth rings (pine 32, spruce 13, ash 78 kg/cm²); these remarks are in the notes, not in the ply |
| Derived values (marked "DERIVED") | spruce 4010/4011: E2 and G12 (Winter leaves them open) from Carrington's spruce compliances (B IIa2, Zahlentafel 2, S. 3, PDF S. 39): E2 = E_L·5.87/155, G12 = E_L·5.87/115. ν12 of solid woods: ν_LT = 3.33/5.87 = 0.567 (Carrington; Winter: similar ratios for all grown woods), ash 3.2/6.21 = 0.515 (Hörig, B IIc Zahlentafel 2, PDF S. 62). Plywood ν12 from G_diagonal with Winter's Gl. (7) (B IIIa S. 13, PDF S. 85): 0.214 (normal plywood), 0.25 (multi-ply) |

### Transcribed values (kg/cm², density g/cm³)

Solid wood, u = 12 %, Festigkeitsrechenwerte:

| Value | Kiefer 4001 | Kiefer 4002 | Fichte 4010 | Fichte 4011 | Esche | Linde |
|---|---|---|---|---|---|---|
| Wichte (Gütevergleich) (Abnahme) | 0.60 (0.51) (0.57) | 0.60 (0.56) (0.62) | 0.46 (0.42) (0.48) | 0.52 (0.50) (0.57) | 0.70 (0.65) (0.75) | 0.52 (0.50) (0.55) |
| Zug längs / quer | 700 / 30 | 800 / 30 | 600 / 20 | 700 / 30 | 1000 / 60 | 700 / 20 |
| Druck längs | 400 | 480 | 350 | 400 | 450 | 350 |
| Druck quer radial / tangential | 40 / 60 | 40 / 60 | 30 / 45 | 40 / 60 | 110 / 130 | 40 / 30 |
| Biegung | 650 | 750 | 550 | 650 | 900 | 650 |
| Verdrehung | 130 | 130 | 60 | 80 | 150 | 60 |
| Abscheren radial / tangential / Hirnschnitt | 50 / 40 / 150 | 60 / 50 / 180 | 40 / 40 / 130 | 50 / 40 / 150 | 90 / 90 / 400 | 40 / 40 / 130 |
| Lochleibung längs / quer | 250 / 90 | 300 / 100 | 220 / 80 | 250 / 90 | 400 / 150 | 220 / 80 |
| E Zug längs / quer | 100000 / ~5000 | 100000 / ~5000 | 100000 / – | 100000 / – | 120000 / 9000 | 70000 / 3000 |
| E Druck längs / quer | 100000 / – | 100000 / – | 100000 / – | 100000 / – | 120000 / 12000 | 70000 / 3000 |
| E Biegung | 100000 | 100000 | 100000 | 100000 | 120000 | 70000 |
| Drillungsmodul | 8000 | 8000 | – | – | 11000 | 10000 |
| Biegewechselfestigkeit | – | – | – | – | 300 | – |
| Fundstelle | B IIa2 Zt. 1, S. 4, PDF S. 40 | same | B IIb Zt. 1, S. 4, PDF S. 51 | same | B IIc Zt. 1, S. 2, PDF S. 60 | B IId Zt. 1, S. 6, PDF S. 71 |

"–" = left open by Winter. Catalogue-only (C VIa, Forderung 2511, S. 4,
PDF S. 267; minimum values at u = 12 %, density = permitted maximum):
Buche 0.72 / Druck 500 / Zug 1000 / Biegung 900 / E 140000, Birke 0.70 /
400 / 1000 / 900 / 140000. No transverse, shear or G values, hence no ply
material.

Plywood (u = 7 %, Rechenwerte):

| Value | Normalsperrholz DIN L 182/183, Sorte 1 und 2 (B IIIa Zt. 3, S. 15, PDF S. 87) | Vielschichtsperrholz, 0.5 mm veneers (B IIIa Zt. 9, S. 24, PDF S. 96) |
|---|---|---|
| Wichte (max) | 0.90 (1.00) 0.6 mm; 0.90 (0.95) 0.8, 1.2 mm; 0.85 (0.90) 1.0, 1.5–2.0 mm; 0.80 (0.85) 2.5–16 mm | 0.80 (0.85) |
| Zug längs / quer | 700 / 500 (0.6), 550 (0.8–1.0), 600 (1.2–16 mm) | 750 / 750 |
| Zug diagonal | 400 (0.6–3.0), 350 (4–8), 300 (10–16 mm) | 450 |
| Druck längs / quer / diagonal | 480 / 420 / 400 | 550 / 550 / 500 |
| Biegung längs | 800 | 800 |
| Schub parallel / diagonal | 200 / 350 | 180 / 360 |
| Leimfestigkeit / Abscheren ∥ Schicht / ⊥ Schicht | 35 / – / – | – / 35 / 250 |
| Lochleibung Bolzen ⊥ / ∥ Schicht | 700 / 500 | 700 / 500 |
| Verdrehfestigkeit | 100 | 100 |
| E Zug längs / quer / diagonal | 100000 / 70000 / 30000 | 100000 / 100000 / – |
| E Druck längs / quer / diagonal | 100000 / 70000 / 30000 | 90000 / – / – |
| E Biegung | 80000 | 80000 |
| G parallel / diagonal / Drillung | 10000 / 35000 / 4000 | 10000 / 40000 / 6000 |
| Biegewechselfestigkeit | 225 | 225 |

Sorte 3 (not shipped): Zug längs 630, quer 450/500/540, diagonal
360/315/270, Biegung 720, Schub 180/315, the rest as Sorte 1 und 2.

### Corrections (`mulabit_core::wood`)

| Rule | Formula | Fundstelle |
|---|---|---|
| Moisture, solid wood | compression and bending σ₁₂ = σ_u·20/(32 − u) for 9 % ≤ u ≤ 15 %; tension: no conversion in 9–15 %; torsion about 3 % per 1 % moisture (US FPL, quoted, no function) | B IIa2 S. 9–10, PDF S. 45–46; B IIb S. 6, PDF S. 53; B IId S. 5, PDF S. 70 |
| Moisture, plywood compression | σ₇ = σ_u·25/(32 − u) for 6 % ≤ u ≤ 14 % | B IIIa S. 17, PDF S. 89 |
| Grain angle, solid wood | σ_γ = σ_l σ_q / (σ_l sinⁿγ + σ_q cosⁿγ), n = 2 tension, 2.5 compression, 2 bending | B IIa2 S. 8, PDF S. 44; Bild 10 |
| Grain angle, plywood (tension, E) | 0–30°: (v_l+v_d)/2 + (v_l−v_d)/2·cos 6γ; 30–60°: v_d; 60–90°: (v_q+v_d)/2 + (v_q−v_d)/2·cos 6(90°−γ) | B IIIa S. 16–17, 20–21, PDF S. 88–89, 92–93 |
| Temperature, compression | σ(t₂) = σ(t₁) − 4.76·γ₀·(t₂ − t₁) [kg/cm², γ₀ g/cm³, °C] (Kollmann, oven-dry wood) | B I S. 21, PDF S. 26 |
| Column buckling | Natalis σ_K = σ_dB (1+A)/(1+A+A²), A = σ_dB λ²/(π² E) | B IIa2 S. 6–7, PDF S. 42–43; B IIIa S. 18, PDF S. 90 |
| Veneer rule, plywood | E = (E₀ d₁ + E₉₀ d₂)/(d₁ + d₂); 1/G_d = 1/E₁ + 1/E₂ + 2ν₁₂/E₁ (Gl. 7) | B IIIa S. 13, PDF S. 85 |

The library values are at the reference moisture and room temperature; a
project in other conditions applies these rules by hand to the copied ply.

Discrepancies and gaps of the source:

- The printed 60–90° plywood formula has cos 6γ, which gives v_q at 60°
  and v_d at 90°, contrary to Winter's own curves (Bild 31, Bild 39). The
  curves are followed (angle from the cross grain).
- The appended standard DIN 9140 Beiblatt (PDF S. 285, July 1944) converts
  plywood/laminated-wood test values with 18/(25 − u) instead of
  25/(32 − u); the guideline text (B IIIa) is used.
- Normal plywood: lamina theory with Winter's E_l, E_q, G_p and the derived
  ν12 gives E at 45° = 33300 kg/cm² against Winter's 30000 (11 % stiffer).
  Winter's diagonal strengths are in the record for checks by hand; the
  ply criterion (Tsai-Hill on X, Y, S) does not use them.
- Load-duration factor: not given (creep described only qualitatively,
  B I S. 21, PDF S. 26; B IIa2 S. 6, PDF S. 42).
- Size effect of the bending strength of solid sections: Winter refers to
  chapter F III, which is not in the copy.
- Unclear in the scan: Fichte 4011 Lochleibung längs "250" carries a mark
  (smudge or footnote sign), read as 250. All other transcribed values
  were read at 170–250 dpi without doubt.

### Standard wood stacks

| Stack | Zone | Construction (Winter's recommendation) |
|---|---|---|
| spar_cap_spruce_4011 | spar cap | solid spruce 4011, 20 mm |
| spar_cap_pine_4002 | spar cap | solid pine 4002, 20 mm |
| spar_web_plywood_diagonal | spar web | plywood 2.0 mm at 45° (diagonal plywood for spar webs, B IIIa S. 4) |
| d_nose_plywood_diagonal | D-nose | plywood 2.0 mm at 45° (diagonal plywood for torsion boxes, B IIIa S. 4) |
| wing_skin_plywood | wing skin | plywood 1.5 mm at 0° (normal plywood for skins) |
| control_skin_plywood | control surface | plywood 1.0 mm at 0° |
| fuselage_plywood | fuselage shell | plywood 2.0 mm at 0° |
| rib_cap_lime | rib cap | solid lime 8 mm (lime for rib caps, B IId S. 3) |

The thicknesses and the suggested minimum lay-ups are MULABIT suggestions,
not Winter's (the reasons say so). Wood stacks become SCHI/SCHA like all
plies (balanced ±θ pairs), so wooden spars, box spars, plywood skins and
webs run through the strength path; `crates/core/tests/wood.rs` checks a
box spar against hand values of EI, GJ and the stresses.
