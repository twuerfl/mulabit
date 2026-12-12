# API wishes to `mulabit-core` from the GUI -- status

As of 2026-12-11 (after the workspace restructuring):

| Wish | Status | Implementation |
|---|---|---|
| W1 Input model with line reference | done | `input::parse(&str) -> (Deck, Vec<Diagnostic>)`, `Deck::write`/`replace_card` lossless, start columns centralised in `cards::first_data_column` |
| W2 Computing without a file | done | `cards::run_bytes(data, &RunOptions) -> Results` (GUI without temp file) |
| W3 Diagnostics from the core | done | `Results::diagnostics` (line, severity, kind); GUI shows them together with the plausibility-check messages |
| W4 Load case header data | done | `LoadCaseResult::{speed_kmh, lift_coefficient_wing, lift_coefficient_total, non_lifting_mass_kg, ballast_kg, distribution_numbers, line}` |
| W5 CA LOK per station | done | `StationLoads::ca_local` (checked against listings) |
| W6 Lift distributions | done | `Results::distributions: Vec<Vec<Distribution>>` (y, c, alpha, gamma, alpha_i, cl_lok, CA) |
| W7 Geometry | done | `Results::geometry: Option<input::geometry::Geometry>` |
| W8 Stability of the types | ok | `LoadCaseRecord`/`LoadCaseResult`/`StationLoads` preserved, only extended |
| W9 Drawing data of the input | done (preview) | `input::structure::read(&Deck)` (SCHI/SCHA/STEG/EINT/LIVT/PROF/STRT, state per STRT card, unverified points in the module docs), `input::aero_input` (`alpha_distributions`, `control_surfaces`, `lada_cards`, `ball_cards`), `Results::envelopes` |
| W10 Cross-section segment stream | done | `core::section` (contour traversal), `Results::sections` (per STRT station: input/loads, segments with coordinates, laminate, H, cell/zone, sigma/tau/shear flow, utilization + load case; cells; centroid, shear centre x, EI, principal axes, mass; design load cases, max. utilization; homogenised shells), `Results::planform`, `Results::section_loads`; GUI `section::CoreSource` |

New: `RunOptions { params, n1_override }`, `params::Params` (TOML).

---

Original wishlist:


As of 2026-12-11, stage 1 of the GUI. The GUI uses only the public API
(`cards::run_collect`, `LoadCaseRecord`, `LoadCaseResult`, `wing_loads::StationLoads`,
the former constants `K25`, `RHO_F`, `dlff::DlffReader`). For everything else there are
interim solutions in the GUI crate, marked `TODO(API)` in the code.

## W1 – Input model with line reference
```rust
pub fn mulabit::input::parse(text: &[u8]) -> (Input, Vec<Diagnostic>);
pub struct Input { pub cards: Vec<CardEntry> }          // incl. comments, order
pub struct CardEntry { pub name: [u8; 4], pub lines: Range<usize>, pub sets: Vec<Vec<f64>>, pub raw: Vec<u8>, .. }
```
Interim: `src/deck.rs` segments by itself (rules as in DLFF, incl. `F` continuation
and `C` line as data) and reads the data sets per card with `DlffReader::from_bytes`.
The start columns (UMR 21, LAST 31, LADA/MLTH/BALL 6, otherwise 5) are copied from
`aero/cards/mod.rs` – risk that they drift apart.

## W2 – Computing without a file
```rust
pub fn run_collect_bytes(data: Vec<u8>, n1_override: &[(usize, f64)]) -> Vec<LoadCaseRecord>;
// or more generally:
pub fn run_session_bytes(data: Vec<u8>, mode: Mode) -> Results;
```
Interim: `src/compute.rs` writes the editor content (CP850 + CRLF) to
`std::env::temp_dir()/mulabit-gui-<pid>-<gen>.dat`, calls `run_collect` and deletes
the file. (`DlffReader::from_bytes` already exists; only the entry point without
a path is missing, e.g. `Session::new` + a publicly settable `mode`.)

## W3 – Diagnostics from the core
```rust
pub struct Diagnostic { pub line: Option<usize>, pub severity: Severity, pub message: String }
// in Results or as return value of run_*: Vec<Diagnostic>
```
Wanted: messages that today only go to stdout (e.g. `WRONG SPECIFICATION
OF SECTIONS LADA-LINE`), ignored/unknown cards, load cases that are skipped
because of missing MLTH/stations (today silently, `run_load_case` returns
`Ok(())`), panics as errors. Interim: `src/plausi.rs` (cheap checks) and
`catch_unwind` around `run_collect`.

## W4 – More load case header data in `LoadCaseResult`
```rust
pub struct LoadCaseResult { .., pub vkmh: f64, pub ca: f64, pub ca0: f64, pub mf: f64,
                       pub ballast_n: f64, pub dists: Vec<i64>, pub line: usize }
```
Interim: V is back-calculated from `q`: `V = sqrt(q*K25/RHO_F)`. CA, MFUS,
ballast, distribution list are missing from the display. `line` = line of the
LAST card (for jumping result → input).

## W5 – Complete station values
Add `ca_local: f64` (listing column "CA LOK.") to `StationLoads`. Currently
compared/displayed: Y, T (`c`), Q, MB, MD, CM, SMP% (`xi*100`).

## W6 – Lift distributions (for tab "Verteilung" (distribution))
```rust
pub struct Distribution { pub kind: i32 /* +1 ALS, -1 ALA */, pub ca: f64, pub gamma: [f64; 31],
                  pub y: Vec<f64>, pub cl_lok: Vec<f64>, pub alpha_i: Vec<f64> }
pub fn Results::distributions -> Vec<Distribution>
```
Meanwhile `cards::run_mlth_summaries(path) -> Vec<MlthSummary>` exists (CA + γ at
31 stations per distribution) – not yet used in stage 1; additionally wanted:
y support points (θ_n → y), cl_lok, αᵢ and a bytes variant (W2).

## W7 – Geometry for the planform (stage 4)
```rust
pub struct Geometry { pub b2: f64, pub area: f64, pub aspect: f64,
                      pub chord: Polyline, pub xle: Polyline, pub smp: Polyline, pub x_np: f64,
                      pub stations: Vec<f64>, pub ballast: Option<(Polyline, Polyline)> }
```
Interim: `deck::umr_summary` computes b/2, S and Λ itself from UMR data set 1 (like `Session::handle_umr`).

## W8 – Stability of the public types
`LoadCaseRecord`, `LoadCaseResult`, `StationLoads` are used directly by the GUI; please
preserve them during restructuring (workspace split `mulabit-core`) or replace them via `Results`.
