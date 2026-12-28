# Constants and parameters

As of 2026-12-11. Principle: exact definition values in double
precision. Origin "method": value of the method and card format after
H. Wilser, Diplomarbeit.

## 1. Constants (`core::consts`, not configurable)

| Name | Value | Unit | Meaning |
|---|---|---|---|
| `PI` | `std::f64::consts::PI` | - | pi |
| `DEG_TO_RAD` | PI/180 | rad/deg | angle conversion |
| `RAD_TO_DEG` | 180/PI | deg/rad | 1 rad in degrees (basic distribution, roll distribution; BETA of the summary = angle / (pi/180)) |
| `G0` | 9.80665 | m/s^2 | standard acceleration of gravity; kp -> N, kgf/cm^2 -> N/cm^2 |
| `KMH_PER_MS` | 3.6 | (km/h)/(m/s) | speed conversion |
| `K_Q` | 2*3.6^2 = 25.92 | - | q = rho V^2 / K_Q (V in km/h) |
| `ISA_T0` | 288.15 | K | ISA sea level (ISO 2533) |
| `ISA_P0` | 101325 | Pa | ISA sea level |
| `ISA_R` | 287.05287 | J/(kg K) | gas constant of dry air |
| `ISA_LAPSE` | 0.0065 | K/m | temperature lapse rate, troposphere |
| `ISA_TROPOPAUSE` | 11000 | m | validity limit (h is clamped to -1000..11000 m) |
| `MULTHOPP_M` | 31 | - | Multhopp collocation points theta_n = n pi/32 |
| `MM_PER_CM` | 10 | mm/cm | laminate thicknesses D/DS/DN [mm] -> wall thickness H [cm] (cross section) |
| `CM_PER_M` | 100 | cm/m | moments N m -> N cm (stresses, Bredt: MT * 100/2), y in cm and twist per cm in BIEG, extreme fibres of the summary |
| `KG_PER_M_PER_G_PER_CM` | 0.1 | (kg/m)/(g/cm) | mass per unit length of the cross section |

Fuselage (`section::fuselage`, `section::station_input`; method/format constants):

| Name | Value | Meaning |
|---|---|---|
| `fuselage::RUMP_DEFAULT_POINTS` | 37 | contour points without `*P` |
| `fuselage::RUMP_COL`, `RULA_COL` | 7, 41 | first data column RUMP, RULA |
| `fuselage::STATION_TOL_M` (internal) | 1e-5 m | station search x_i - eps <= x_R |
| `station_input::FUSELAGE_WIDTH_FACTOR` | 2 | chord = 2 a(x) (a = fuselage half-width) |
| contour frame | +-50 % | x of the contour in % of 2a |

LSTB (`aero::lstb`, not configurable):
`BETA_L_DEFAULT` = 1.9 (manual p. 16), `DALPHA_H_UNSET_DEG` = -20
(LADA without word 7), `DALPHA_H_VALID_MIN_DEG` = -10,
`LOAD_FACTOR_ONE_TOL` = 0.001 (stored only if |N - 1| <= 0.001),
`MAX_CASES` = 25; downwash pi^2/16, /24, 0.5, 0.2, 0.9, control
effectiveness 0.573 = 0.9 2/pi from r% <= 0.999.

Array limits (structural constants; a warning from the 16th distribution): `aero::cards::MAX_STATIONS` = 80 stations,
`aero::cards::MAX_DISTRIBUTIONS` = 20 distributions, `aero::cards::MAX_POLYGON_POINTS` = 15 polygon
points per ALS/ALA, `cores::MAX_TABLE_POINTS`
= 60 chord table points, `lfs::MAX_LAKO_ENTRIES` = 150 LAKO entries, DLFF buffer
300 words, `params::LFS_LOAD_FACTOR_COUNT` = 12 manoeuvre load factors.

## 2. Model parameters (`core::params::ModelParams`, TOML `[model]`)

| Name | Default | Unit | Meaning | Origin |
|---|---|---|---|---|
| `altitude_m` | 0.0 | m | flight altitude for the ISA density | - |
| `rho_override` | none | kg/m^3 | fixed air density instead of ISA | method |
| `g` | 9.80665 | m/s^2 | acceleration of gravity (mass -> weight, ballast, gust mass ratio mu) | physics (standard gravity) |
| `xi_np` | 0.26 | - | airfoil neutral point (fraction of chord from the LE); default if the MLTH card has no 2nd word | method |
| `cm_np` | -0.10 | - | airfoil cm in the neutral-point load case | method |

Effective density: `rho_override`, otherwise `isa_density(altitude_m)`; h = 0 ->
1.2250 kg/m^3.

**Precedence of xi_NP:** word 2 of the MLTH card (`MLTH c xi_NP`) wins;
without word 2, `xi_np` applies. Every MLTH card sets
the value anew; it applies to the following load cases
(strip interpolation A, ballast moment, neutral-point case). Test
the listing regression test `mlth_word2_neutral_point_takes_precedence`.

The **sweep angle** (MLTH from column 21, degrees) is input, not a
parameter; formula constants of the sweep correction (`cores::SWEEP_SERIES`
= 1/3, 0.2; otherwise pi, 1/2, 2), see
`cores::sweep_slope`.

### LFS/LAKO: airworthiness codes (`core::aero::regulation`, TOML `[regulation]`)

The load assumptions of the V-n envelope are **not model parameters** but
values of two airworthiness codes of the LBA (German civil aviation
authority); they are named profiles in `aero/regulation.rs` (references
there: H. Wilser, Diplomarbeit, program documentation pp. 11-15 = PDF pages
7-9). The former keys `[model.lfs]` and `[num] lfs_eps` no
longer exist.

| Profile | Source | Selection | Rules |
|---|---|---|---|
| `lfs` | "Lufttuechtigkeitsforderungen fuer Segelflugzeuge" (airworthiness requirements for sailplanes), LBA 1966 (Wilser [9]) | default at program start | V_M, V_T (aerotow), V_W (winch launch), V_F = max(1.7 V_S, 2.2 V_S0); gusts 10 m/s |
| `lfsm` | "... fuer Segelflugzeuge und Motorsegler" (... for sailplanes and powered sailplanes), LBA draft 1973 (Wilser [10]) | LAKO end mark 998; formerly 999 with n(6) = 3.5 | V_A, V_M, V_B, V_F = max(1.4 V_S, 2.0 V_S0), V_E = max(1.05 V_A, 2.75 V_S); gusts 7.5/15 m/s; n(9), n(10) computed |
| `far` | placeholder | LAKO end mark 997 | zero tables, LFS rules |

- LFS word 6 (MUK) selects the **category** utility (0, table T) or
  aerobatic (!= 0, table T2) -- in both codes; V_D depends on it as well
  (utility 18 (m/(S c_wmin))^(1/3), aerobatic 3.5 m/S + 200).
- LAKO 999: user-defined n tables (utility, aerobatic) under the current
  code. A deck with n(6) = 3.5 gets a warning
  (the code is not switched).
- `[regulation] profile = "auto"` (default, as above) | `"lfs"` | `"lfsm"`:
  code fixed; LAKO end marks 997/998 are then ignored (note), 999 tables
  still apply.

Formula constants (for all profiles, not configurable):

| Name | Value | Meaning |
|---|---|---|
| `PRATT_FACTOR`, `PRATT_MU_OFFSET` | 0.88, 5.3 | gust alleviation factor k_g = 0.88 mu/(5.3 + mu) |
| `VD_UTILITY_FACTOR` | 18 | V_D = 18 (m/(S c_wmin))^(1/3) |
| `VD_ACRO_FACTOR`, `VD_ACRO_OFFSET_KMH` | 3.5, 200 | V_D = 3.5 m/S + 200 (aerobatic) |
| `GUST_U_REF_M_PER_S` | 10 m/s | reference gust; LFSM gusts as U/10 = 0.75, 1.5 |
| `GUST_SLOPE_REF` | 25/18 | dn/dV = rho S a k_g * 25/18 / W (U_ref/(2*3.6)) |

Profile tables (n(U)/n(A), case c = 1..12; gusts c = 13..20; V index
1..8) with descriptive names: `Regulation::manoeuvres`, `::gusts`,
`::speeds`.

### Rigid connector, laminate 21 (`[model.connector]`, preset at program start)

Connects the reference lines of two shells at a thickness step; flexible in
bending, stiff in shear, massless.

| Name | Default | Unit | Origin |
|---|---|---|---|
| `d_mm` | 1.0 | mm | method |
| `ds_mm` | 0.5 | mm | method (DN = DS) |
| `g` | 1e8 | N/cm^2 | method |
| `e` | 1000 | N/cm^2 | method |
| `sigma_adm` | 1000 | N/cm^2 | method |
| `tau_adm` | 1e8 | N/cm^2 | method |

## 3. Numerical parameters (`core::params::NumParams`, TOML `[num]`)

| Name | Default | Unit | Meaning | Source |
|---|---|---|---|---|
| `strip_step` | 0.02 | m | step size of the strip integration h0 | method |
| `smp_y_min` | 1e-6 | m | minimum y of the 1st shear-centre node (LADA loader) | method |
| `spruk_eps` | 1e-6 | - | special branch of SPRUK for |sin theta_n - sin theta*| < eps | method |
| `station_eps` | 1e-9 | m | tolerance when generating the LADA stations (guards against floating-point drift of y += dy; 0 creates an extra station in a section regression deck) | numerics |
| `sec_degenerate_eps` | 1e-8 | cm | cross section: a contour piece with |dx|+|dy| < eps is not integrated | method |
| `sec_jump_eps` | 1e-4 | cm | minimum step of the reference line for a connector (laminate 21) | method |
| `sec_prof_close_eps` | 1e-5 | % | PROF: airfoil closed if |x-x1|+|y-y1| < eps | method |
| `sec_prof_angle_tol` | 1e-6 | - | PROF format 2: normal-angle iteration stops when the max. correction <= tol (at most 16 passes) | method |
| `sec_prof_angle_switch` | 0.09 | - | PROF format 2: denominator with slope terms if w_i^2 + w_r^2 >= switch, otherwise arc length | method |
| `sec_cos_hi`, `sec_cos_lo` | 0.7, 0.71 | - | stress formula via cos or sin of the neutral-axis angle | method |
| `sec_ratio_start` | 100 | - | start value of the minimum search allowable stress/modulus (homogenisation) | method |
| `sec_fibre_kink_tol` | 1e-6 | rad | extreme fibres of the summary: parabolic refinement only if the normal angle jumps by >= tol to both neighbours | method |

### Strength evaluation (`core::strength::StrengthParams`, TOML `[strength]`)

Convention: **all loads are limit loads** -- LAST cases, LFS/LAKO cases,
Q/MB/MD and the section loads of the cross section. The allowable stresses
of the SCHI cards (SIGMA, TAU) are **design allowables without a hidden
factor of safety** (ultimate strength with knock-downs for scatter and
environment). The cross-section part yields per station the
**utilization J** = sqrt(JN^2 + JT^2), JN = sigma/sigma_allow,
JT = tau/tau_allow under limit load, at the segment ends and at the contour
points between them (formerly the ends only; the segment table of the
listing keeps the values of the ends); the listing prints it as
`MAXIMUM SAFETY FACTOR` (it is actually a
utilization: J > 1 = allowable stress exceeded). The factor of safety j
only enters the evaluation:

  RF = sigma_allow / (j sigma_limit) = 1 / (j J),   MoS = RF - 1

| Key | Default | Unit | Meaning |
|---|---|---|---|
| `j` | 1.5 | - | factor of safety (ultimate load = j x limit load), > 0 |
| `margin` | `"rf"` | - | display: `"rf"` reserve factor (sufficient from 1) or `"mos"` margin of safety (sufficient from 0) -- only ever one of the two |

Where: `Results::margins` (`core::strength::StationMargin` per computed
station: line, y, critical load case, J, RF and the selected value); CLI:
separate block `Strength evaluation` at the end, after the listing; GUI: overview (smallest value + table
per station), cross section (side panel, design load cases, header, segment
tooltip), parameters. The colour scale stays J.

Old decks whose SCHI values already contain the factor of safety
(allowable = strength/j) are run with `j = 1.0`: then RF = 1/J.

## 4. TOML configuration

`mulabit --config file.toml x.dat`; in the GUI "Referenz -> Parameter laden
(TOML)" (reference -> load parameters; shown under "Parameter"). Missing
keys keep their default, unknown keys are an error. Example:

```toml
[model]
altitude_m = 1500.0      # ISA density at 1500 m

[regulation]
profile = "lfsm"        # LFS envelope per LFSM (instead of LAKO end mark 998)

[num]
strip_step = 0.01

[strength]
j = 1.5                 # factor of safety on the limit loads
margin = "mos"          # "rf" (default) or "mos"
```
