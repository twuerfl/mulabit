# Panel buckling (`project run`)

`project run` checks every skin and web panel of the lay-up zones for
buckling under all load cases (LIMIT loads). The analysis is a
Rayleigh-Ritz energy method for anisotropic, unsymmetric, curved and
sandwich panels under combined membrane loads, plus the closed-form face
checks of sandwich (wrinkling, intracell dimpling). Library:
`mulabit_core::buckling` (model) and `mulabit_core::project::buckling`
(panels, loads, criteria).

## Panels

* **Across** (y, along the contour): in each wall zone of a computed cross
  section (the wall between two web junctions) every run of consecutive
  segments of the same shell is one panel. A change of shell (skin → spar
  cap, skin → longeron) and every web junction is a panel edge. Rigid
  connectors are transparent; a closed contour that starts inside a panel
  (fuselage) is joined. Runs narrower than 10 × the stack thickness
  (spar caps at the root, longerons, flanges) are stiffeners, not plates:
  no plate buckling. The local modes of a sandwich (wrinkling, dimpling,
  crimping) do not depend on the width and are checked there all the same;
  a solid strip has no stability check. The info diagnostic
  `buckling_narrow` names such zones, one line per zone (caps checked as
  columns are left out; slivers narrower than the wall itself, where two
  walls meet at a corner, too). Where a thin cap is wider than the limit
  (outboard) it is checked as a plate strip between its neighbours. Shells without a lay-up zone (library
  materials) are not checked. Carry-through segment (docs/PROJECT.md
  "Wing carry-through"): the floor shell (the wing box upper skin, a
  panel of the wing deck) has no fuselage zone and is not checked here;
  an opening (canopy cutout) ends the panel at its edge. With a sill
  longeron the panel edge is the cap (simply supported there, note "Rand
  am Brüstungsgurt"; the cap is checked itself, section "Sill
  longerons"); without one the free edge is still taken as simply
  supported, which is unconservative (note "freier Rand am Ausschnitt").
* **Along** (x, span or fuselage axis): the panel ends at the ribs/frames
  around the station (`frames::panel_boundaries`; what counts as a support
  at the ends: docs/PROJECT.md "Panel boundaries"). Panels exist only at
  computed stations. A station on a rib or frame is the loaded end of the
  bay before it or behind it, depending on the direction in which the loads
  grow (wing: inwards, forward fuselage: aft): it is evaluated with the length
  of both bays, and every panel and cap keeps the worse result. (The longer bay
  is not always the worse one: a plate a little longer than wide buckles later
  than a square one.) The info diagnostic `buckling_bays` lists the bays
  without a station, where nothing is checked, and those with a station only
  at their less loaded end (the next station beyond the other end has the
  larger bending moment), where the largest load is not checked. Without ribs/frames, or
  for a bay longer than 3 × the panel width, the panel is **infinitely long**:
  the mode is periodic in x and the half-wavelength is part of the
  solution (minimum over 24 log-spaced wavelengths 0.02 b … 10 b with a
  parabolic refinement in ln l; wavelengths are solved in the order of
  their lower bounds, and those that cannot govern are skipped). The
  integrals across the panel are shared by all wavelengths. The long-panel value is within a few
  percent of the finite one in compression and conservative in shear.
* **Pieces**: each contour segment of the panel is divided into equal
  pieces of at most 15° of its arc and 1/6 of the section depth, each with
  its own loads; curvature and stiffness are those of the segment (stack of
  the zone at the station, thickness distributions evaluated there). Webs
  keep their two halves; their width is taken between the wall lines of the
  two skins (half a skin more at each end than the free height, conservative).
* **Curvature**: per segment from arc length s and chord c of the outer
  contour assuming a circular arc, c = 2 R sin(s/2R) (straight when
  c > (1 − 10⁻⁴) s, i.e. R > 20 s). Positive = convex outward (D-nose,
  fuselage shell). Webs are flat.
* **Loads** per load case, linear over every piece: N_x = σ t and
  N_xy = q_Q + q_T at the contour points of the section analysis, i.e. from
  the distance to the neutral axis and the running static moment there. A
  skin from crown to belly so carries its shear peak V/(π R) at the side
  although both of its ends are free of shear, and at 45° from the crown
  0.71 of the bending stress there (with the values of the segment ends
  alone: 0 and 0.5). Only in a window row the shear flow stays linear
  between the segment ends. The loads are scaled to the load case exactly as in the strength evaluation
  (M_x/M_x,ref, Q/Q_ref, −M_D/M_T,ref; fuselage: the vertical and the
  horizontal run superposed per RULA pair). N_y = 0 (no chordwise loads
  from the beam model). Tension positive.

## Ritz model

Panel axes: x along the panel, y across (0 … b), z the outward normal (the
first stack layer is outside, as in CLT).

* **Energy** (Donnell shallow shell, full ABD):
  U = ½ ∫ [εᵀAε + 2εᵀBκ + κᵀDκ + γᵀA_sγ] dA with
  ε = (u,x, v,y + w/R, u,y + v,x),
  κ = (−w,xx, −w,yy, −2w,xy) for solid laminates (Kirchhoff) and
  κ = (ψx,x, ψy,y, ψx,y + ψy,x), γ = (w,x + ψx, w,y + ψy) for sandwich
  (first-order shear deformation).
  Load potential V = ½ ∫ [N_x w,x² + 2 N_xy w,x w,y + N_y w,y²] dA.
* **Full D** including D16, D26 (bending-twist coupling): the two shear
  directions then give different loads. The sign convention of the shear
  flow in the panel frame is not tracked against the ply-angle
  convention, so both directions are evaluated and the smaller λ is used
  (one evaluation when all 16/26 terms vanish — then x → −x is a
  symmetry).
* **Unsymmetric stacks (B ≠ 0)**: bending-extension coupling is kept in
  the energy with the in-plane displacements u, v as unknowns (Navier-type
  in-plane functions). This is the exact Navier solution for antisymmetric
  cross-ply plates with S2 edges (Jones §6.3) and lies above the
  *reduced bending stiffness* D* = D − B A⁻¹ B (Ashton 1969, Whitney
  1987), which assumes the membrane forces of the buckle vanish and is
  a lower bound; `buckling::reduced_bending_stiffness` provides D* and the
  validation compares both.
* **Trial functions** (tensor products): simply supported w = sin·sin,
  u = cos·sin, v = sin·cos, ψx = cos·sin, ψy = sin·cos (Navier type, edges
  w = M_n = N_n = u_t = 0); clamped w = beam functions in x and y (w = w,n
  = 0), ψ = sin·sin, in-plane as simply supported. Long panels: cos/sin(kx)
  pairs in x. Properties depend only on y, so every matrix entry is a
  product of 1D integrals (Gauss-Legendre per piece; periodic rule along a
  long panel).
* **Condensation**: u, v, ψ carry no load term, so they are condensed
  statically, K* = K_ww − K_wr K_rr⁻¹ K_rw; the eigenproblem
  (K* + λ G) q = 0 has only the w unknowns.
* **Eigen-solver**: the dense kernels of the rust-fea linear-algebra
  backend (crates `fea-linalg` + `fea-linalg-faer`, MIT OR Apache-2.0,
  pinned git dependency; see "Dependency" below), shared with the stick
  model (docs/MODES.md); where only eigenvalues are needed, faer directly
  without eigenvectors: Cholesky
  K* = L Lᵀ (a squared pivot ≤ 1e-13 of the largest diagonal term counts as
  not positive definite), triangular solves for A = L⁻¹ G L⁻ᵀ and the
  condensation, symmetric eigen decomposition (faer, sequential and
  deterministic) for the smallest eigenvalue μ of A; λ = −1/μ. μ ≥ 0: no buckling under this load (reported as not critical).
  Load cases whose Weyl lower bound (Σ c_i μ_min(c_i A_i)) cannot undercut
  the current minimum are skipped.
* **Stiffness-factor cache**: the factor L of K* depends only on the panel
  (pieces: width, curvature, ABD, A_s; edges), the along configuration
  and the terms, not on the loads. It is kept in a process-wide cache
  (128-bit hash of the exact bit patterns; two generations of 20 000
  entries or 500 MB) and reused, so a hit gives exactly the factor the assembly
  would compute (results bit-identical). The optimizer profits most: a
  neighbour design changes one zone, the panels of the other zones keep
  their factors (Legacy optimize 774 → 496 s, 2026-12-15; about
  300 MB more memory at the peak).
* **Terms**: flat finite panels 6 … 8 per direction (more along a long
  bay), long panels 8 across. A curved panel buckles in short waves of its
  shell, whatever its length: half-wave l = π (D11/C)^¼ √(1 − N₀/(2 S)),
  C = 1/(a22 R²), N₀ = 2 √(D11 C) (S = core shear stiffness; isotropic
  l = 1.73 √(R t)). It needs 1.15 terms per half-wave along and 0.85 across.
  With 8 terms a sandwich of R = 1 m, 8 mm face distance, was 38 % too
  strong in shear at b/a = 4 and 7 % in compression at a/b = 3. For the run
  time all load cases are solved with at most 12 terms per direction and 96
  products of them. **Convergence check** where the plate mode governs or
  lies within 25 % above the governing face mode: the governing case again
  with all terms needed, at most 24 per direction and 240 products (a flat
  panel: 2 more per direction). While the value still changes by > 2 %, or a
  plane wave shorter than the terms resolve would buckle below it (next
  point), the terms per direction grow by a quarter, up to 400 products (long panel: 32
  terms across). The smallest value is used. Reaching the terms needed is no
  proof by itself: a sandwich still fell by 7 % beyond them.
* **What does not converge** does not count with the value of the series, which
  is an upper bound. The panel keeps `converged: false`, and `panel_factor` is
  a value from below, the larger of two:
  * the *limit of the series*, if its terms resolve the waves of the panel. The
    slow panels are sandwiches whose buckles tend to shear crimping; their error
    falls like 1/n (n = terms per direction), which leaves
    (λ₀ − λ₁) n₀/(n₁ − n₀) after the last step. A faster series leaves less.
    In 579 steps of 368 slow panels of the examples it was never above the
    value with the most terms (up to 45 × 20 or 20 × 41), in the median 1 to
    6 % below, at worst 30 %.
  * the *plane wave under the local load* (`buckling/local_wave.rs`): least
    factor of w = cos(k_x x + k_y y) of an infinite wall with the stiffness,
    curvature and load of a point, over all points and k_x ≥ π/a, k_y ≥ π/b
    (long panel: a = the longest wave of the search), not above shear crimping.
    Exact for a long cylinder in compression; for a flat plate in shear 1.54 π²D/b²
    instead of 5.35, so a flat panel takes the larger of it and 1/λ = r (1/λ_b +
    1/λ_c) (λ_b without core shear deformation, λ_c shear crimping). This sum
    alone is too large where the bending or core stiffness differs along and
    across the panel (by 10 % for D22 = 10 D11, S_y = 0.6 S_x): the core then
    also shears across the load. r ≥ 1 is the same sum for the plane wave over
    the reciprocal of its exact factor, so the value is exact for uniform
    compression but for the integer number of waves; in shear it is an estimate.
    For 900 panels (300 flat; bays 150 to 900 mm long, 300 to 3000 mm wide, five loads)
    it was at most 1.4 % above the Ritz value with 480 terms. With the
    SP-8007 knock-down.

  Both are estimates on the safe side, not proven bounds. If the value from
  below is no lower than the governing one (within 2 %), for example crimping
  that has its own check, the panel counts as converged: the series cannot
  govern.

* **Run time** (2026-12-27, one component free, machine under load), before →
  with the longer series and the value from below: Legacy wing 0.41 → 0.64 s
  per evaluation (460 evaluations, 293 s), V-tail four-seater rear fuselage
  0.99 → 2.19 s (110 evaluations, 240 s). Machine nearly idle: Legacy wing
  185 s, Starship optimized forward fuselage 244 s for the whole run.
* **Run time** (2026-12-26, one component free, machine under load): Starship
  forward fuselage 127 s for 152 evaluations (25 s for 114 with 8 terms),
  Legacy wing 127 s for 252 (52 s for 156). The program evaluates no more
  sections at once than there are cores, also for several designs of the
  optimizer: memory at the peak 1.4 GB for the Legacy wing.

## Sandwich

* Transverse shear stiffness A55 = G_xz d²/c, A44 = G_yz d²/c (Allen 1969;
  d = distance of the face centroids, c = core thickness) in the Ritz
  energy. G_xz is the modulus along the ribbon of a honeycomb (L), G_yz the
  one across it (W). The **angle of the core layer** (`angle_deg`, absent:
  0° = span or fuselage axis) turns them into the laminate axes like the
  stiffness of a ply: A55, A44 and the coupling A45 (0 at 0° and 90°).
* **Shear crimping** (Allen 1969; CMH-17 vol. 6): in the limit of short
  waves the faces shift against each other and only the core resists. A wave
  along n is critical at λ (−nᵀN n) = nᵀS n; the smallest λ over all
  directions is 1/λ = largest eigenvalue of S⁻¹(−N). Compression alone gives
  N_cr = G_xz d²/c, shear alone N_xy,cr = √(G_xz G_yz) d²/c. Evaluated at
  every point of the panel with the local membrane load, ultimate load as for
  the other sandwich checks. The check is conservative in two ways: the
  bending stiffness of the single faces is left out (it helps thick faces on
  a thin core), and the largest load at a panel edge counts although the edge
  is supported there. The Ritz value contains crimping too, but with few
  waves it averages the load over the panel and does not see a local peak.
* **Face wrinkling** (Hoff & Mautner 1945): σ_wr(φ) = 0.5 (E_f(φ) E_c G_c(φ))^{1/3},
  for every face with its own stress and for the wave direction φ from 0 to
  180° in steps of 3°. The face factor is the smallest σ_wr(φ)/σ(φ) over the
  directions with a compressive stress σ(φ), for both signs of the shear
  stress. So a UD face has its fibre modulus under a load along the fibres,
  and a small stress across them is checked against the small modulus there.
  * E_f(φ) = 12 (1 − ν²) D11(φ)/t_f³: the face bends in the wrinkles, so
    the **bending** stiffness in the direction of the load counts and not the
    membrane modulus (Ley, Lin, Mbanefo, NASA/CR-1999-208994, eq. 18). D is
    turned to φ and taken as D − B A⁻¹ B. That is the bending stiffness of
    the face about its own **neutral axis**, which in an unsymmetric face
    (fabric outside, UD inside) does not lie at half the thickness; it is NOT
    a knock-down for the coupling. The coupling moment of an unsymmetric face
    comes from the load introduction; in the field the core and the other face
    keep the face flat. Strictly it holds for a face free to strain within
    the wrinkle; the core hinders that a little, so the value is slightly low
    (0.2 mm fabric + 0.14 mm UD: at most 4 to 6 % in σ_wr). ν² = D12²/(D11 D22) in the direction
    where it is smallest (own choice: the source does not say which ν; for an
    isotropic face E_f = E). A UD ply between fabric plies counts less than
    in the membrane modulus, outside of them more.
  * G_c(φ) = G_xz cos²φ + G_yz sin²φ with φ from the ribbon (NASA TP-1785,
    eq. B7: the modulus of the load direction; the turning in between is the
    usual one of a tensor).
  * E_c = `e_through_thickness_mpa` of the core (foam without it:
    E_c = 2 (1 + ⅓) min G_c, Gibson & Ashby; honeycomb without it: not
    evaluated).
  * The search over φ is a derivation of the port (cylindrical wave on a thick
    core). Fagerberg and Zenkert (2005) are reported to have the same
    criterion for anisotropic faces; only the abstract was seen.
* **Second form for honeycombs**: the coefficient 0.5 comes from 12 valid tests
  with SOLID cores (NASA/CR-1999-208994, p. 16). A core of the `kind`
  `honeycomb` is therefore also checked with the form for anti-plane cores
  (same report, eq. 17)
  σ_wr(φ) = k √(E_f(φ) E_c t_f/t_c), k = 0.60, and the **lower** of both
  counts in every direction. A `foam` keeps the first form alone.
  * It holds wherever faces are checked: panels, narrow strips, control
    surfaces, flat pressure bulkheads and every evaluation of the optimizer.
  * t_c = thickness of the core between the two faces. The value **falls with
    the core thickness**: a deeper core helps against panel buckling and
    lowers the wrinkling stress. Several cores of a bulkhead count together,
    as springs in series (Σ t/E_c); thin plies between them move along with
    the core and support nothing.
  * k is the input `buckling.honeycomb_wrinkling_coefficient` (default 0.60),
    a design value and NOT a guaranteed lower bound. Values of
    NASA/CR-1999-208994, table 3 (p. 29):

    | tests | k | remark of the report |
    |---|---|---|
    | theory | 0.82 | |
    | Norris et al., nearly flat faces | 0.82 | solid cores |
    | **Norris et al., imperfect faces** | **0.60** | solid cores; "reasonable lower bound" (p. 19) |
    | Norris, Boller, Voss | 0.82 | honeycomb cores |
    | Camarda (NASA TP-1785) | 0.41 | probably violate an assumption of the theory (wrinkles at a supported edge) |
    | Bansemir, Pfeifer | 0.33 to 0.42 | violate an assumption (unsymmetric faces) |
    | Harris, Crisman | 0.21 to 0.38 along, 0.14 to 0.28 across the ribbon | probably violate assumptions |
    | Jenkinson, Kuenzi | 0.125 | probably violate assumptions |

  * **Limit of the default**: 0.60 was found on solid cores with imperfect
    faces, not on honeycombs, and it lies ABOVE the honeycomb tests of Camarda
    and of Bansemir and Pfeifer. With it the check gives 1.3 to 1.8 times the
    failure stress of the nine panels of TP-1785 (table VII: one
    quasi-isotropic face, one stiff glass honeycomb, t_c/t_f from 24 to 46).
  * **Conservative check**: set k = 0.33, the lower handbook value (NASA
    CR-1457; quoted as the conservative value of CMH-17 in ICAS 2024-0479,
    eq. 2; TP-1785, eq. B4, there "useful for design purposes"). It gives 73
    to 97 % of the failure stress of those nine panels. Advisable for faces with
    visible waviness and for panels without a test.
  * For thin cores the first form governs (E_f = 60 GPa, E_c = 138 MPa,
    G_c = 40 MPa: below t_c/t_f = 25); for thick ones the value falls
    without limit, an extrapolation. Not contained: the amplitude of the
    waviness, strength of the bond and of the core under the wrinkles, a
    smaller strength across the ribbon (30 % less in one series; the second
    form knows no direction of the core).
  * **Symmetric and antisymmetric wrinkling**: the second form is the symmetric
    mode (the faces move against each other). On an anti-plane core, as a
    honeycomb is, the antisymmetric mode lies 1.732 times higher (Hemp, quoted
    in NASA/CR-1999-208994, p. 11), so it never governs and is not checked. Shear
    crimping (above) stays a check of its own.
* **Intracell dimpling** (honeycomb): σ_d = 6/(s² t_f) · [2 √(D11 D22) + 2 D12 +
  4 D66], s = `cell_size_mm` (without it: not evaluated). The cell is a small
  plate bent in both directions; the bracket is the form of eq. B3 of NASA
  TP-1785 for orthotropic faces, the factor is set so that an isotropic face
  has σ_d = 2 E_f/(1 − ν_f²) (t_f/s)² (Norris/Kuenzi; Hexcel AGU 075b; eq. B1 of
  TP-1785). B3 itself is 36 % higher. The smallest bracket over all axes
  counts, so a fabric with its small shear modulus gets about 60 % of the value
  with its modulus E. It is compared with the largest principal compression; a
  second compression across it is not counted (unconservative for biaxial
  compression, as in the middle of a pressure bulkhead).
* The stress of a face is its membrane share A_f A⁻¹ N at every piece end, so
  shear and biaxial loads count.

## Imperfection knock-down of curved panels

The Ritz value of a curved panel is the classical (perfect-shell)
bifurcation load; curved shells under axial compression fail far below
it because of their imperfection sensitivity. For every load case with
axial compression in a curved panel (N_x,min < 0) the curvature gain is
knocked down with the lower-bound correlation factor of NASA SP-8007
(*Buckling of Thin-Walled Circular Cylinders*, 1965/1968; kept as the
conservative baseline in NASA/SP-8007-2020/REV 2):

    gamma = 1 − 0.901 (1 − e^−phi),  phi = (1/29.8) sqrt(R / (D11 D22/(A11 A22))^(1/4))

(the orthotropic/sandwich form; for an isotropic wall it is
phi = sqrt(R/t)/16), with R the smallest radius of the panel and A, D of
the zone's stack. As for curved panels in SP-8007 and Bruhn (C9) only
the gain over the flat panel is reduced:

    lambda = lambda_flat + gamma (lambda_curved − lambda_flat)

where lambda_flat is the same panel with all curvatures 0 (same edges,
loads and terms). A flat panel is unchanged; a curved panel never drops
below its flat twin. Load cases without axial compression that load a
curved panel in shear get the SP-8007 factor of cylinders in torsion on
the same curvature term,

    lambda = lambda_flat + 0.67 (lambda_curved − lambda_flat)

(`SP8007_TORSION_FACTOR`; SP-8007 gives 0.67 for isotropic, orthotropic
and sandwich cylinders in torsion, independent of R/t).

Combined compression and shear take the axial gamma as long as it is at most
0.67. Above that (R/t_eq below about 185 with t_eq = (D11 D22/(A11 A22))^(1/4),
half the face distance of a sandwich: tight curvature, thick walls) the axial
gamma would be too favourable for a panel that is mainly sheared; there the
factor goes over to the torsion value with the share of the shear in the load:

    gamma = (1 − s) gamma_axial + s · 0.67,  s = |N_xy|max / (|N_xy|max + |N_x,min|)

Example: R = 500 mm, face distance 10 mm, R/t_eq = 100, gamma_axial = 0.743;
equal compression and shear give 0.707. Limits: the weighting by the load share
is a choice of this program, continuous between the two sourced values; it is
not the SP-8007 interaction of separately knocked-down allowables, which is not
modelled. The two loads are the extreme values of the panel, which may lie at
different points. For gamma_axial below 0.67 a jump remains between pure shear
(0.67) and shear with a trace of compression (gamma_axial); it is on the safe
side.

Constants
`buckling::imperfection::SP8007_AMPLITUDE` (0.901),
`SP8007_ORTHOTROPIC_DIVISOR` (29.8) and `SP8007_TORSION_FACTOR` (0.67).
Run JSON per panel:
`classical_panel_factor` (the Ritz value) and `knock_down` (gamma) of the
governing case when the knock-down was applied.

Legacy with the shear factor: 9 outer wing box-skin panels (2.2–3.8 m)
are governed by cases with tension and shear; their plate factors drop by
1–2 % (7.822 → 7.689 at 2.2 m), face wrinkling still governs them, so no
margin in the table below changes.

## Spar-cap column buckling on the web (optional)

This is column (flexural) buckling of the cap on an elastic foundation
("Gurtknicken"), not crippling (local failure of the plate elements of
a profile, section "Sill longerons"); the input keeps its name.

```json
"buckling": { "cap_crippling_zones": ["spar_cap"] }
```

Default: none. Each named lay-up zone is a spar cap; its strips that are
too narrow for the plate model (width < 10 stack thicknesses) and touch
the end of a web run (a shell of the `webs` structure step; touching
within the sum of both wall thicknesses) are checked as a column on an
elastic (Winkler) foundation, after Hetenyi, *Beams on Elastic
Foundation* (1946), and Timoshenko & Gere, *Theory of Elastic
Stability* §2.10 (docs/REFERENCES.md):

* The strips of one shell at the same web end form one cap (both sides
  of the web); bending stiffness out of the skin plane
  EI = D*11 · b (D* = D − B A⁻¹ B of the cap stack, b = cap width).
* Foundation modulus k = (1/a22)/h: the web as a membrane spring over its
  height h to the opposite cap, which is taken as rigid
  (a22 = (A⁻¹)22 of the web stack). Skin bedding and the web's bending
  stiffness are neglected (conservative). A web without lay-up zone:
  not evaluated (note).
* Pinned at the ribs: P_cr = min over the integer half-wave count m of
  EI (m π/L)² + k (L/(m π))², L = rib bay; without ribs the infinite
  column P_cr = 2 √(k EI). Module `buckling::foundation`.
* Load: compressive force of the cap P = −Σ σ t s over its segments,
  combined per load case like the panel loads; λ = P_cr/P; mode
  `column_buckling` ("Gurtknicken"; `crippling` before 2026-12-14).
* Criterion **ultimate** (RF = λ/j) for every cap, solid or not: a cap
  has no post-buckling reserve. Not prescribed by the regulation;
  project decision (2026-12-13).

Run JSON: such panels carry `cap` (EI, web height, k, P_cr, P of the
governing case); `half_wavelength_mm` is L/m (or the infinite
half-wave). Legacy example with `["spar_cap"]` (not set in the example
file): wing root cap λ 5.19 (RF 3.46; EI 6.9e8 N mm², k 225 N/mm²,
P_cr 801 kN, half-wave 120 mm in the 0.6 m bay), HT root cap λ 2.38
(RF 1.59). The zones `spar_cap` of wing and HT are then governed by
column buckling (before: plate strips outboard, RF 5.84 / 9.71).

## Sill longerons

The caps of `components.fuselage.cutouts[].sill_longeron`
(docs/PROJECT.md "Sill longerons") are narrow runs of their zone; at an
opening one of their ends is the free edge of the section. Such a cap is
always checked (no setting) and whatever its thickness (the limit of 10
thicknesses does not apply: as a plate its free edge would count as
supported), with two checks, both criterion **ultimate** (λ/j):

**Profile** (`sill_longeron.profile`, or `profile_name` of a profile in
`laminates.profiles`; input): `rectangle` (the run in
the wall alone, default), `angle` (plus a return flange of
`flange_width_m` at the free edge, perpendicular to the wall) or `hat`
(two legs of `flange_width_m` perpendicular to the wall and a crown of
`crown_width_m`, default the cap width); flange, legs and crown of
`flange_stack` (default the cap's stack); `effective_wall_height_m` of
the side wall acts with the cap in column buckling (default
`DEFAULT_EFFECTIVE_WALL_HEIGHT_M` = 0, conservative). The element in the
wall is the section run; the others carry its strain. Since 2026-12-15
their axial stiffness and mass are smeared into the run's shell
(docs/PROJECT.md "Sill longerons"), so the run's force is the force of
the profile elements; the column force is that force times
EA/EA_profile (EA_profile = run + flanges, i.e. only the acting wall
height adds to it).
Per element E_xc = 1/(a11 t), EA = E_xc t b; lateral EI (bending out of
the wall plane about the profile centroid) = Σ [own + EA d²] − (Σ EA
d)²/EA, own = D*11 b for elements parallel to the wall, E_xc t b³/12
perpendicular to it.

**1. Column buckling ("Gurtknicken", mode `column_buckling`)**: the
profile as a column bending out of the wall plane on the side wall as a
Winkler foundation, k = 3 D22*/h³ (the wall as a cantilever strip
clamped at its lower edge, h = wall run height; `wall_lower_edge:
simply_supported` gives k = 0); pinned at the frames (the bay of
`frames::panel_boundaries`; a segment between two frames is one bay),
infinitely long without frames (Hetényi 1946; Timoshenko & Gere 1961,
§2.10). With a crippling curve the column load is reduced by the
crippling-slenderness interaction of MIL-HDBK-17-3F Eq. 5.7.2.6(a)
written in forces: P_cr = P_cc (1 − P_cc/(4 P_e)) for P_e ≥ P_cc/2, else
P_e, with P_e the elastic load of the bedded column (its equivalent
length L' = π ρ √(EA/P_e), ρ = √(EI/EA), Eq. 5.7.2.6(b)) and P_cc the
column force at the profile's crippling stress.

**2. Crippling** (mode `crippling`, MIL-HDBK-17-3F §5.7.2): per plate
element (b, t, edge condition: one edge free or none) the
non-dimensional parameters of Eq. 5.7.2.3(a), x = (b/t)(Ē/E_xc)
√(F_cu/√(E_xc E_yc)), y = (F_cc/F_cu)(E_xc/Ē) with Ē = 12 (1 − ν_xy
ν_yx) D*11/t³ (Eq. 5.7.2.3(b), D* = D − B A⁻¹ B as Eq. 5.7.2.1(b)); y
= α x^−β of the curve named by `profile.crippling_curve`
(`laminates.crippling_curves`: α, β and the x range per edge condition,
with `source`); F_cc ≤ F_cu (below the data range); above it the line is
extrapolated with a note "außerhalb des Datenbereichs". F_cu: first-ply
failure of the element's lay-up under N_x (the strength criterion of the
section check). Section: F_cc,st = Σ F_cc,i b_i t_i / Σ b_i t_i (Eq.
5.7.2.4; the handbook's caution on elements of non-uniform thickness,
end of §5.7.2.4, applies: each element has one lay-up here). λ = F_cc,st
A / P_profile. Without a curve or coefficients: n.a. with the note
"Crippling-Beiwerte fehlen (MIL-HDBK-17 Bd. 3)".

Element edge conditions: `rectangle`: the cap, one edge free; `angle`:
the cap (wall below, flange above) none, the flange one; `hat`: all
none. Library curve `mil_hdbk_17_3f` (library/composites.json and the
Legacy laminates): lines digitised from Fig. 5.7.2.4(a)/(b), one edge
free α 0.60, β 0.76, x 0.7 … 10; no edge free α 0.97, β 0.85, x 1.4 … 14
(±10 % in α, ±0.05 in β; re-read 2026-12-14: 0.58/0.78 and 0.97/0.85);
carbon/epoxy data (IM7/5250-4, IM8/HTA, AS/3501-6), applied to glass
and hybrid lay-ups with a note.

The side-wall panel next to such a cap is simply supported at it (note
"Rand am Brüstungsgurt gelenkig gestützt"): the edge member of a cutout
that the panel buckles against (Niu 1988 and Bruhn 1973 on edge members
of cutouts; docs/REFERENCES.md). Caps inside a closed wall (outside the
cutout) are bedded on both sides and not checked.

Loads in a cutout bay: besides the bending and shear flows of the open
section, the panels and the sill caps get the normal flow of the
side-wall couple (docs/PROJECT.md "Torsion in the cutout bay": wall
bending F (x − x_mid), opposite on the two sides) and its wall shear,
both with the torsion factor of the load case; the cap force includes
these kick loads.

Legacy (2026-12-14). Before: a flat 40 × 5 mm cap as a column with
EI = D*11 b (3.7 × 10⁷ N mm²) — buckling of a flat strip about its weak
axis, not crippling — on the wall spring, infinitely long in segments
bounded by two frames, without the couple kick loads: RF 0.033 / 0.056 /
0.113 (forward / rear / carry-through). Now the cap is an L (input,
estimate SOURCES.md: 40 mm in the wall + 25 mm return flange, both 5 mm
of the zone's stack `fuselage_sill_longeron`): EI 1.67 × 10⁹ N mm², EA 2.89 × 10⁷ N.

| cap | column buckling RF (case, x) | crippling RF |
|---|---|---|
| forward | 0.557 (333/361, 2.447 m; P 31.2 kN, P_cr 26.0 kN, bay 0.806 m, k 0.011 N/mm²) | 2.85 |
| rear | 2.58 (423a, 2.985 m) | 7.43 |
| carry-through | 0.622 (333/361 [v], 2.447 m; P 89.4 kN, P_cr 83.4 kN with interaction, elastic 89.0 kN) | 0.995 |

With the flange in the sections (2026-12-15; the cap run's EA × 1.625:
the open sections are stiffer, the cap strain lower) and the computed bay
torque split, both modes reported separately:

| cap | column buckling RF (case, x) | crippling RF (case, x) |
|---|---|---|
| forward | 0.828 (333/361, 2.447 m) | 4.24 (333/361, 2.447 m) |
| rear | 4.01 (423a, 2.985 m) | 11.5 (423a, 2.985 m) |
| carry-through | 0.990 (333/361 [v], 2.447 m) | 1.58 (333/361 [v], 2.447 m) |

F_cc = F_cu = 410 MPa (the elements are stocky, x below the data). The
forward cap is still too weak as a column over the 0.806 m bay on the
soft upper side wall (k = 0.011 N/mm²), and the carry-through cap
carries 89 kN in the shallow U on the box. Without `flange_stack` the
flange has the zone's stack, so the optimizer sizes cap and flange
together within the given geometry; the profile dimensions are design
inputs.

## Criterion and margin

| construction | criterion | RF |
|---|---|---|
| sandwich (stack with a core) | no buckling (and no wrinkling/dimpling/crimping) up to **ultimate** load | λ/j |
| solid laminate | no buckling up to **limit** load; post-buckling beyond limit is allowed, strength to ultimate via the stress RF | λ |

λ is the critical factor of the LIMIT load of the load case (minimum of
panel buckling, wrinkling, dimpling and crimping). The run shows RF or MoS = RF − 1
(`strength.margin`), never both. Per panel the governing load case is
reported, per zone the panel with the smallest margin.

## Input

```json
"buckling": { "edges": "simply_supported", "honeycomb_wrinkling_coefficient": 0.60 }
```

`edges`: `simply_supported` (default, conservative) or `clamped`, for all
panel edges. `honeycomb_wrinkling_coefficient`: k of the second wrinkling form
for honeycomb cores ("Sandwich"; absent: 0.60). Core materials may give `e_through_thickness_mpa` (wrinkling
of honeycomb) and `cell_size_mm` (dimpling).

## Output

Run JSON `buckling`: `edges`, `zones[]` (governing panel per zone:
station, load case, mode, load factor λ, margin, sufficient; `modes[]`:
per mode its smallest margin with station, load case, λ and panel
count — a sill cap reports `column_buckling` and `crippling` each with
its own RF and governing case; `crimping`: the smallest crimping margin of
a sandwich zone, also where another mode governs) and
`panels[]` (per station and panel: section index and segment range, width,
length or null = long, smallest radius, governing load case, mode, λ,
panel/wrinkling/dimpling factors, `crimping` with its own load case, λ and
margin, half-wavelength, N_x,min and |N_xy|max
of the governing case, margin, convergence, notes);
`narrow_zones[]` (component, zone, `faces_checked`, number of strips, range
of their widths) and `bays_without_station[]` (component, both ends). Diagnostics
`buckling` per zone (warning if insufficient; a cap zone: one per mode),
`buckling_convergence` (warning if the smallest margin of these panels is
insufficient), `buckling_narrow`, `buckling_bays` (info).
Listing block "Buckling" (a sandwich zone: below its row one "sandwich" row
with the crimping margin; a cap zone: below its row one "per mode" row
per mode). GUI: *Lagenaufbau* shows the zone's buckling summary (a cap:
a table of the modes with RF, λ, station and load case) and its panels, the
zone table a buckling column; the cross-section view of a project deck has
the overlay "Beulen (RF/MoS)".

## Assumptions and limits

* Linear bifurcation buckling of the pre-buckling membrane state; curved
  panels in compression or shear with the SP-8007 knock-down of the curvature
  gain (section above), using the smallest radius of the panel
  (conservative for panels of varying curvature).
* Shallow-shell (Donnell) theory: accurate for panels with b²/(R t) up to
  a few hundred and moderate opening angles; a fuselage side panel over
  a large opening angle is treated with its mean curvature: one radius per
  contour segment, so a skin with a flat side and round corners is too
  strong in the flat part. A partition with more segments separates them.
* Load cases other than the governing one are compared with the terms of the
  first solution, and plate factors more than 25 % above the governing face
  mode are not checked for convergence. Neither is the flat panel of the
  SP-8007 knock-down, which keeps the terms of the first solution: in the
  examples the knocked-down factor is up to 4 % too large by that (V-tail
  four-seater, fuselage). A change of 2 % ends the series; with
  an error like 1/n up to about 8 % may then remain (above).
* Thin solid shells between far apart frames, and bays much shorter than wide
  with small radii, need more than the 400 products: there the plane wave
  counts, which can be far too low (Starship optimized with its former rear skin of three plies,
  622 mm × 2133 mm with R = 711 mm:
  0.066 against 0.164 of the series, which is still falling). Closer frames or
  a sandwich make the panel computable.
* Panel edges at spar caps, webs, longerons, ribs and frames are rigid
  supports (w = 0); their own stability (cap column buckling, rib/frame
  stiffness) is not part of this check, except the sill caps at an
  opening (section "Sill longerons").
* N_y = 0, no pressure loads; the loads are the beam-model stresses of the
  section analysis. N_y would need chordwise loads (pressure, rib
  crushing) that the beam model does not have. The cabin pressure
  (docs/PROJECT.md "Cabin pressure") is left out on purpose: it pulls on
  the shell, so the case without it is the critical one. Fuel pressure is
  no input.
* Spar-cap column buckling only on request (`cap_crippling_zones`, section
  below); without it solid caps narrower than 10 stack thicknesses are not
  checked for stability (diagnostic `buckling_narrow`). The limit is a sharp
  one: a sandwich strip just above it is a plate, just below it only its
  faces are checked.
* Transverse core shear (G_xz/G_yz of the core) enters only the panel
  stiffness (A_s), wrinkling and crimping. The beam-section analysis is a
  thin-walled membrane model (Bredt shear flow, in-plane G of the
  smeared walls); the through-thickness core shear stress of a sandwich
  wall under the section's shear flow is q/d (face distance d), a check
  of the core shear allowable that needs out-of-plane loads (pressure,
  load introduction) the beam model does not carry. Not implemented
  beyond buckling.

## Validation

Tests `crates/core/src/buckling/validation.rs` (k = N b²/(π² D)):

| case | reference | computed | tolerance |
|---|---|---|---|
| isotropic square plate, SS, compression | k = 4 (Timoshenko & Gere 1961) | 4.000000 | 1e-6 |
| isotropic plate a/b = 1.5, SS, compression | (m b/a + a/(m b))² = 4.340 (m = 2) | 4.340 | 1e-6 |
| long plate, SS, compression | k = 4 at l = b | 4.0000 | 1e-4 |
| long plate, SS, shear | k = 5.35 (Southwell & Skan 1924; exact 5.336) | 5.336 | 1 % |
| square plate, SS, shear | k = 9.34 (Stein & Neff 1947) | 9.326 | 1 % |
| long plate, SS, in-plane bending | k = 23.9 (Timoshenko & Gere) | 23.88 | 1 % |
| long plate, long edges clamped, compression | k = 6.97 (Timoshenko & Gere) | 6.972 | 1 % |
| long plate, long edges clamped, shear | k = 8.98 (Timoshenko & Gere) | 8.978 | 1 % |
| square plate, all edges clamped, compression | k = 10.07 (Levy; Timoshenko & Gere) | 10.076 | 1 % |
| specially orthotropic plate a/b = 1.5, SS | Navier closed form (Jones §6.3) | = closed form | 1e-6 |
| long specially orthotropic plate | 2π²/b² (√(D11 D22) + D12 + 2 D66) (Whitney) | 7.8167 (exact 7.8167 N/mm) | 1e-4 |
| long orthotropic plate in shear, B = 2.45 | Seydel 1933 (curve fit) 6.942 N/mm | 7.039 | 3 % |
| long orthotropic plate in shear, B = 0.5 | Seydel 1933 (curve fit) 8.197 N/mm | 8.279 | 3 % |
| D16 = D26 ≠ 0, long plate in shear | the two shear directions differ | > 20 % apart | qualitative |
| curved long panel, axial compression, Z = 10 | Batdorf (Donnell) k = 7.080 | 7.080 | 1e-3 |
| curved sandwich a/b = 3 and 4.1, b/a = 4.1, SS, compression (terms of the run) | cylinder with core shear N₀ − N₀²/(4 S) = 248.65 N/mm | 249 … 252 | 2 % |
| flat plate b/a = 4.1, SS, shear; a and b exchanged | k = 5.35 + 4/4.1² = 5.59 (approximation) | 5.61; equal | 3 %; 1 % |
| curved sandwich b/a = 3, 4.1, 6, shear (terms of the run) | 8 × 30 terms | equal | 1 % |
| ring under bending and shear, segment crown to belly | N_x = M cos φ/(π R²), N_xy = V sin φ/(π R) | equal | 1 % |
| the same skin as one or as seven segments | equal factors | equal | 2 % |
| curved long panel, axial compression, Z = 30 | Batdorf (Donnell) k = 21.059 | 21.059 | 1e-3 |
| sandwich square plate, SS, S = 2 N_b | N_b/(1 + N_b/(2 S)) (Allen, Plantema) | = closed form | 1e-6 |
| sandwich, very soft core (S = 0.01 N_b), long | shear crimping N → S | 1.0004 S | 1 % |
| crimping, combined N_x, N_y, N_xy, ribbon at 30° | scan over the wave directions | = closed form | 1e-6 |
| sandwich square in shear, ribbon 0° / 90°; 30° with N_xy / −30° with −N_xy | equal by symmetry | equal | 1e-6 |
| antisymmetric cross-ply [0/90] (B11 = −B22), SS | Jones §6.3 coupled Navier solution | = closed form; D* ≤ λ < λ(B = 0) | 1e-6 |
| curved long panel Z = 30, axial compression, SP-8007 knock-down | lambda_flat + gamma (21.059 − lambda_flat), gamma(R/t) isotropic form | = formula, flat 4.000 < knocked < classical | 1e-3 |
| gamma of a load case, axial 0.743 (R/t_eq = 100) with equal compression and shear | (0.743 + 0.67)/2 = 0.707; no shear 0.743, no compression 0.67 | = formula | 1e-4 |
| SP-8007 gamma, isotropic R/t = 50 … 1500 | 1 − 0.901 (1 − e^(−sqrt(R/t)/16)); fig. 3: 0.58 at R/t = 100 | 0.581 | 2e-3 (divisors) |
| Winkler column, infinite (Hetenyi) | P = 2 sqrt(k EI), half-wave pi (EI/k)^(1/4) | = closed form | 1e-12 |
| Winkler column, pinned length L | min over m of EI (m pi/L)² + k (L/(m pi))²; k = 0: Euler pi² EI/L²; m → m+1 at k L⁴/(pi⁴ EI) = m²(m+1)²: 4 → P/P_E = 5 (m = 1, 2), 36 → 13 (m = 2, 3) | = closed form, integer m | 1e-12 |
| Winkler column, L → ∞ | → infinite value, P/P_inf − 1 < 0.5 l/L | yes | — |
| Legacy caps (integration) | every reported cap: P_cr = closed form with the reported EI, k, L; λ = P_cr/P; RF = λ/1.5 | yes; root bay: finite ≈ infinite (< 5 %) | 1e-12 |
| tension only | no buckling | none | — |

Further unit tests: beam roots and orthogonality of the clamped beam
functions (Blevins), Cholesky (incl. the relative pivot bound), reduction
and smallest eigenvalue against known spectra, Hoff-Mautner and dimpling
formulas, arc curvature.

Solver swap (2026-12-12, own Householder/Sturm/Lanczos → rust-fea
backend): largest relative change of a critical load factor λ over all
validation tests 2.5e-12, over all Legacy panels and load cases 3.3e-11;
largest change of a Legacy buckling RF 1.8e-11. All tolerances above
unchanged.

## Dependency

`fea-linalg` and `fea-linalg-faer` come from the rust-fea repository
(`ssh://git@github.com/twuerfl/rust-fea.git`, private, pinned `rev` in
`mulabit/Cargo.toml`). Pure Rust (faer, rayon, gemm, num-complex,
thiserror, inventory, serde): no C library, no HDF5/ARPACK, the Windows
cross-build is unchanged. `mulabit/.cargo/config.toml` sets
`net.git-fetch-with-cli = true` so cargo uses the system git and its SSH
keys. The faer backend is found by a link-time symbol; `use
fea_linalg_faer as _;` in `buckling/eigen.rs` keeps it linked. Offline
builds: docs/TESTING.md.

## The Legacy example

Earlier state with generic materials and PVC foam at room temperature; present
margins: examples/legacy/SOURCES.md.

`LEGACY_PROJECT.json` (simply supported edges, j = 1.5, RF; ribs in the
wing at 0.6, 0.94, 1.96, 2.3, 2.57, 3.0, 3.38 m, HT and fin ribs, frames
in the fuselage; the fin structure is an assumption, see
examples/legacy/SOURCES.md):

| component | zone | criterion | panels | station [m] | λ | mode | RF | governing load case |
|---|---|---|---|---|---|---|---|---|
| wing | box_skin | ultimate | 40 | 0.000 | 1.829 | panel | 1.219 | A Manoever VD +4.4 |
| wing | spar_cap | limit | 36 | 2.800 | 5.827 | panel | 5.827 | B Manoever VA +4.4 |
| wing | nose_skin | ultimate | 20 | 0.000 | 3.424 | panel | 2.283 | A Boe VD -7.6 m/s |
| wing | spar_web | ultimate | 17 | 0.000 | 3.918 | wrinkling | 2.612 | A Boe VC +15.2 m/s |
| wing | rear_web | ultimate | 14 | 0.000 | 3.592 | wrinkling | 2.395 | A Rollen VD 1/3 |
| horizontal_tail | box_skin | ultimate | 26 | 0.000 | 3.863 | wrinkling | 2.575 | 423a VA hoch B vorn |
| horizontal_tail | spar_cap | limit | 32 | 0.500 | 9.707 | panel | 9.707 | 423a VA hoch B vorn |
| horizontal_tail | nose_skin | ultimate | 13 | 0.000 | 4.166 | wrinkling | 2.777 | 423a VA hoch B vorn |
| wing/flap | skin | ultimate | 6 | 0.940 | 1.621 | panel | 1.081 | B Klappen VF Gegenboe + Strahl 75% MCP |
| wing/flap | hinge_spar | ultimate | 3 | 0.940 | 8.201 | wrinkling | 5.467 | B Klappen VF Gegenboe + Strahl 75% MCP |
| wing/aileron | skin | ultimate | 6 | 2.570 | 3.284 | panel | 2.190 | B Rollen VC ab |
| horizontal_tail/elevator | skin | ultimate | 6 | 0.340 | 7.878 | panel | 5.252 | 423a VA hoch B vorn |
| vertical_tail | box_skin | ultimate | 18 | 0.000 | 4.762 | panel | 3.175 | 441 SLW Ruder voll VA |
| vertical_tail | spar_cap | limit | 36 | 0.000 | 9.806 | panel | 9.806 | 441 SLW Ruder voll VA |
| vertical_tail | nose_skin | ultimate | 9 | 0.000 | 11.22 | wrinkling | 7.479 | 441 SLW Ruder voll VA |
| vertical_tail | spar_web | ultimate | 2 | 0.000 | 7.045 | wrinkling | 4.697 | 441 SLW Ruder voll VA |
| vertical_tail | rear_web | ultimate | 4 | 0.000 | 11.44 | wrinkling | 7.624 | 441 SLW Ruder voll VA |
| vertical_tail/rudder | skin | ultimate | 6 | 0.180 | 2.950 | panel | 1.967 | 441 VA Seitenruder voll auf |
| vertical_tail/rudder | hinge_spar | ultimate | 1 | 0.180 | 14.74 | wrinkling | 9.825 | 441 VA Seitenruder voll ab |
| fuselage/rear | skin | ultimate | 20 | 5.700 | 7.612 | wrinkling | 5.075 | 441 SLW Ruder voll VA |
| fuselage/forward | skin | ultimate | 8 | 1.641 | 18.73 | panel | 12.49 | 333/361 n=+4.4 + Motormoment |

The wing box skin (sandwich, unsymmetric with the single outer 0° ply)
governs with RF 1.22 against ultimate at the root bay (0 … 0.6 m),
after the SP-8007 knock-down of its slight curvature (gamma 0.48 at
R = 2.1 m; classical RF 1.47, with the main-gear inertia relief). The
spar caps appear as plate strips only outboard, where the tapered cap is
thinner than 1/10 of its width. The webs and the rear fuselage are
governed by face wrinkling of the PVC foam sandwich (E_c from G_c,
foam), the forward fuselage by panel buckling at the firewall.
Runtime of the whole buckling evaluation: about 0.25 s (parallel over
the stations).
