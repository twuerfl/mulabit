# mulabit-gui – desktop GUI for MULABIT

egui/eframe GUI for the Rust port (crate `mulabit-core`, public API only).
Concept: `../../docs/GUI_CONCEPT.md`; wishes for the core API:
`../../docs/API_WISHLIST.md`.

The GUI is German or English (switch in the status bar); below the German labels
are quoted, with an English gloss.

## Build & run (Linux / WSL2)

    cargo build --release
    ./target/release/mulabit-gui [file.dat]
    cargo test --release        # unit tests + headless smoke test
    cargo clippy --release --all-targets

WSL2: runs under WSLg (Wayland/X11 are provided by Windows; the `libEGL warning`
messages at start-up are harmless). File dialogs (`rfd`) go through the
XDG desktop portal (or `zenity` as a fallback); if both are missing, no dialog
opens → **Datei › Pfad öffnen…** (File › Open path…, type the path) or pass the
file as an argument. One way to install: `sudo apt install zenity`.

## Windows build (cross-compiled from WSL)

    export PATH=$HOME/.local/bin:$HOME/.cargo/bin:$PATH   # zig, cargo-zigbuild
    cargo zigbuild --release --target x86_64-pc-windows-gnu
    # -> target/x86_64-pc-windows-gnu/release/mulabit-gui.exe (single file, ~15 MB)

Prerequisites: `rustup target add x86_64-pc-windows-gnu`, `cargo-zigbuild`, `zig`.
Release builds run on Windows without a console window
(`windows_subsystem = "windows"`). Can be tested directly from WSL:
`./target/x86_64-pc-windows-gnu/release/mulabit-gui.exe "$(wslpath -w file.dat)"`.
On Windows the file dialogs are the native ones.

## Input pages (graphical, as of 2026-12-12)

Each input page = a large drawing area (egui_plot: zoom/pan, mouse wheel, double
click on an empty area = reset) + a small table beside it. **Click** in the drawing
selects and scrolls the table row into view, a click in the table highlights the
element in the drawing; **hover** shows values with units; **double click**
jumps into the raw text (side panel „Rohtext daneben“ (raw text alongside); changes
→ recomputed and redrawn after 0.3 s). A card deck is edited in the text only, an
aircraft project on its pages (below).

| Page | shows | data |
|---|---|---|
| **Grundriss** (planform) | half wing (y →, flight direction ↑): LE/TE, LIVT positions over y (webs bold, shell boundaries dashed, no. + comment of the card), shear-centre and neutral-point lines, shell trailing edge (LIVT whose card comment reads „…schale…Hinterkante“ (…shell…trailing edge)), flaps (ALS) and ailerons (ALA) from α steps coloured separately – identical ranges once with all distribution numbers, band from the shell trailing edge to the TE, without such a LIVT schematically 75–100 % (marked) –, ballast range + ballast position x(y), STRT stations bold and labelled (click → cross section), output stations (LADA) optional; webs outside LE…shell TE → warning | UMR via the same function as the cross-section part (`section::station_input::Planform::chord_at` incl. tip ellipse), LIVT/EINT/STEG (`input::structure`), ALS/ALA (`input::aero_input`), BALL, computation (shear centre, x_NP) |
| **Rumpf** (fuselage; only with RULA/RUMP cards; pure fuselage decks start here) | one drawing, same scale: top view ±a(x) (fuselage half-width of the first RULA card, mirrored) and below it a schematic side view (b top, b' bottom from the RUMP cards); RULA cuts x_i thin, RUMP cross sections bold and labelled with x_R (click → cross section, tooltip with a, b, s, b', s' and RF/MoS incl. RF_σ/RF_τ), click on a cut → tooltip/table Q, MB, MD of all load cases at x_i; load points of all cards grey, cutouts of the project (canopy, windows) dashed and shaded; force arrows of the selected RULA card: F_V in the side view at x_FV, F_H (+ M_D) in the top view at x_FH, length ∝ \|F\| (minimum length); tables RULA load cases (LC vertical/horizontal, F_V, x_FV, F_H, x_FH, M_D) and RUMP cross sections (x_R, shell closed / open / window row, computed cut x_k, a, b/b', s/s', LC, RF_σ, RF_τ, RF (or MoS_σ, MoS_τ, MoS), button „Querschnitt“ (cross section)) | `Results::fuselage` (section loads, a(x)), `Results::rula_cards`, `Results::rump_results`, `Results::margins` (`StationAxis::Fuselage`) |
| **Querschnitt** (cross section) | at computed STRT stations the exact segment flow of the core: wall per segment (thickness H, exaggeration ×1…20), colouring laminate / σ / τ_Q / τ_T / τ (colour scale, unit N/cm² or MPa) / RF or MoS (capped scale, see below), centroid S, shear centre SM (x), principal axes, cells with torsional and closing flow, design load cases with RF_σ, RF_τ and RF (or MoS_σ, MoS_τ, MoS, depending on `[strength] margin`), header with smallest RF/MoS (and its σ/τ parts), j and critical load case, RF/MoS at segment start/end in the segment tooltip and table; tables of section properties (EA, EI, principal axes, mass), cells, segments (as in the listing, but with RF/MoS instead of the listing's JM columns). Free y or no computation: **preview** (`section::PreviewSource`), clearly marked. Curved skin segments (arc length A clearly > chord, e.g. a D-nose between two EINT boundaries without `*Q`, fuselage shells) are drawn along the airfoil contour instead of as a chord. RUMP cards appear in the same station selection („Rumpf x = …“ (fuselage x = …)); toggle run horizontal (superposed, default) / vertical; header x_R → cut x_k, width 2a; at a canopy or window row the part of the contour without a wall is dashed, with the values of the bay (side-wall couple, composite action of roof and lower shell) | `Results::sections` (`section::CoreSource`), card state |
| **Werkstoffe & Laminate** (materials & laminates) | SCHI table + bars per property (E longitudinal/transverse, G, ρ, allowable σ/τ; kgf/cm² ↔ N/mm²), SCHA as stacked ply bars (thickness to scale, colour = material), card state selectable per STRT card | `input::structure` |
| **Aerodynamik** (aerodynamics) | α(y) per distribution (input polygons, optionally mirrored), after computation γ(y) and cl_loc(y) below (coupled y axis); list with type, −dcm/dα, CA | ALS/ALA, `Results::distributions` |
| **Massen** (masses) | LADA mass cases (G_total, G_non-lifting, wing), ballast m'(y) as bars per segment, shear-centre line, station spacing, ballast position x(y) | LADA, BALL (the cards have no mass distribution of the wing itself) |
| **Lastfälle (V-n)** (load cases) | each load case as a point (V, n); with an LFS card VS/VA/VF/VD as lines, otherwise n_max/n_min of the cases; case list | computation, `Results::envelopes` |

Strength: all loads (LAST, LFS/LAKO, Q/MB/MD, section loads) are **limit loads**,
the SCHI values are design allowables without factor of safety. The factor of
safety j and the display setting (`[strength] j = 1.5`, `margin = "rf" | "mos"`,
parameter file) decide whether **RF** or **MoS = RF − 1** is shown – never both.
Decks generated from a project, and all project pages, follow `strength` of the
project file instead.
Per failure mode RF_σ = σ_zul/(j·σ) and RF_τ = τ_zul/(j·τ); the combined value uses
the quadratic interaction RF = 1/√(RF_σ⁻² + RF_τ⁻²)
(MoS_σ, MoS_τ, MoS likewise). Station values are taken at the point and load case
with the smallest combined RF. The GUI never shows the utilization
(listing column „MAXIMUM SAFETY FACTOR“). The cross-section colour map „RF / MoS“
uses a fixed, capped scale: RF ≤ 1 red, RF = 2 yellow, RF ≥ 3 green (MoS ≤ 0 …
≥ 2), grey = ∞ (segment unloaded, or not checked because the SCHI card has no
allowables); legend bar in the plot and in the hover. RF/MoS is shown in the
header, side panel, tooltip and the overview (smallest value + table per station
with critical load case, RF_σ, RF_τ, RF; values below the limit in red). The
Flugzeug (aircraft) summary shows the combined RF/MoS per component.

Output: overview, distributions, **Schnittlasten** (section loads; Q/MB/MD coupled,
envelope max/min over the selected cases as a band + table „maßgebender Fall“
(critical case) per station), load-case tables, comparison with `.L`. With RULA
cards, section loads has the tab **Rumpf-Lasten (RULA)** (fuselage loads; for pure
fuselage decks without tabs): Q/MB/MD over x per RULA load case
(vertical/horizontal) and envelope, below that one plot RF(x) (or MoS(x)) per
RUMP station – combined, RF_σ dashed, RF_τ dotted – with the limit 1 (MoS 0);
values above RF 5 (MoS 4) are drawn at the cap, on the left the table „Festigkeit je
RUMP-Station“ (strength per RUMP station). For fuselage decks the **overview**
shows a fuselage line (a(x) range, maximum width, number of
cuts/cards/cross sections) and the RULA load cases with the section loads at the
first cut x₁ instead of the (empty) wing root values. Card list (old group view)
and raw text remain reachable.

Colours: fixed categorical palette (8 hues, `views::case_color`); materials/laminates
via `views::entity_color/entity_fill` by number – from no. 9 on the same hue with a
lighter fill, the number is always in the tooltip/table.

### Editing the lay-up of a project

On the page „Lagenaufbau“ (button „Bearbeiten“) or beside the cross-section
(click a wall): material, angle, ply count and core thickness of every layer;
order, duplicate, remove, add a core; thickness of a spar cap over the span;
another stack. If other places use the stack too, a dialog asks: for all places,
only here (the zone gets a copy) or cancel. Undo/redo.

The changes go into the opened project, not into the file. The results stay
those of the last computation, marked as outdated, until „Neu rechnen“ computes
the project in the background; then the smallest strength, stability and damage
tolerance margins of the component stand beside those before. „Projekt
speichern“ writes the file (previous version as `.bak`). While the optimizer
runs or its result is waiting, the lay-up is locked. Code:
`src/views/layup_editor.rs`, core `project::layup_edit`; undo, computing and
saving are shared with the geometry editor (`src/views/project_editor.rs`).

### Definitions, input tables and new project

Described in `../../docs/PROJECT.md` ("Named definitions", "Input tables", "New
project"); the code:

| Input | GUI | core |
|---|---|---|
| page „Definitionen“, drop-downs at the element | `src/views/definitions.rs`, `cross_sections.rs`, `cap_profiles.rs` | `project::definition_edit`, `cross_section_edit`, `profile_edit` |
| question for all places or only here | `src/views/edit_scope.rs` | the same |
| tables of the mass and V-n page | `src/views/record_table.rs` | `project::table_edit` |
| start form „Neues Projekt…“ | `src/views/new_project.rs` | `project::new_project` |

### Editing the geometry of a project

The drawing has no input fields until an element is clicked; then its one to
four values appear beside it:

| Page | Element | Values |
|---|---|---|
| Planform | station (square on the outline: root, kink, tip) | y, chord, leading edge |
| Planform | rib | y; add, remove |
| Planform | web | position in the chord; if it varies over the span, the distance behind the leading edge (the web is shifted parallel) |
| Planform | control surface | inner and outer end, chord |
| Planform | support of a control surface (diamond) | y |
| Fuselage | frame | x |
| Fuselage | cutout (canopy, windows) | forward and aft end, sill, upper edge |
| Fuselage | outline point (square) | top view: x, half width; side view: x, axis, heights above and below it, and its cross section (half width, shape above and below) |

What belongs together moves together: the spar cap strip and the attachment
frame of the fuselage with the web, the structure ranges and sill longerons
with the frame they end at, rib and actuator with the support of a control
surface. A frame or rib that carries something else as well stays, and the
checks report the distance. Nose and tail of the outline keep their x; outline
points outside the computed segments (cowling) are not shown. Changes are drawn
dashed until „Neu rechnen“. Code:
`src/views/geometry_editor.rs`, core `project::geometry_edit`.

**Dragging.** An element can also be grabbed in the drawing and moved with
the pointer (the pointer turns into a hand over it; elsewhere the drawing
pans as before). Ribs, supports and frames move along the span or the
fuselage; a planform station grabbed at the leading edge moves the edge, at
the trailing edge it changes the chord; a control surface, tank or cutout
moves the end nearest to the pointer (in the side view also sill or upper
edge); an outline point moves in x and in its half width or height. Values
are limited to their range as in the fields; one drag is one undo step.

**Dimensions.** The selected element shows its dimensions: distances to its
neighbours (stations, ribs, frames, supports, the root), its chord, length or
height. A click on a value opens a field: the entered length moves the
element so that the dimension has that length (decimal comma allowed). A
length outside the range of the value is refused with a message.

**Tables.** Below the editor the geometry is also shown as editable tables
(collapsed at first): the planform stations of the opened surface (y, chord,
leading edge), the fuselage outline over its whole length, the cowling too
(top view: x, a; side view: x, axis, b, b', both shape factors), and the
frames. A click on the row number selects the element in the drawing; „+“
inserts a row midway to the next one with the values the tables give there
(the geometry does not change until it is edited), „−“ removes it. Root and
tip, nose and tail stay; a frame can be removed only without a purpose and
if nothing refers to its name; a removal that would leave the project
invalid is refused. Core: `project::geometry_rows`.

**Cross section.** A selected point of the side outline shows the cross
section at that station beside the drawing: the RUMP contour with grips for
the half width, the heights above and below the axis, the axis itself and
both shape factors (grips at 45°, where the factor is the distance from the
axis in units of the ellipse). The shape factors are stored per station
(`height[].upper_shape_factor`, `lower_shape_factor`, linear between the
stations; without an entry the value of the structure range applies). A half
width set here adds a point of the top view at this station if there is
none. Code: `src/views/geometry_drag.rs`, core `project::geometry_drag`.

### Cross section: segment flow (core) and preview

`src/section.rs`: `SectionDrawing` (contour, segments or shell pieces, webs, cells,
`preview` flag, `analysis`) is the interface of the drawing page; `trait
SectionSource` provides it. `CoreSource` converts the segment flow of a computed
STRT station (`mulabit_core::section::SectionStation`): reference line of the skin
on the outside, wall towards the inside (towards the cell centre), webs centred,
connectors (laminate 21) as a thin line. `PreviewSource` (from the card state:
division at the EINT boundaries, inner contour = outer contour − sum of plies, webs
vertical) remains as the fallback for free y.

## Screenshots (headless, no GPU)

    cargo run --release -p mulabit-gui --example screenshots [target_dir]   # default ../.scratch/gui
    cargo run --release -p mulabit-gui --example screenshots -- [target_dir] --lang en   # English GUI, files *_en.png

egui tessellates, a small software rasteriser writes PNGs (light/dark,
public example `examples/legacy/LEGACY.DAT` and
`LEGACY_HLW.DAT`; cross section additionally with σ/τ/RF overlays, station y = 1.201,
preview at y = 2 m, planform with the first STRT station selected).
`--deck` with RULA/RUMP cards (e.g. `examples/legacy/LEGACY_RUMPF.DAT`,
`LEGACY_RUMPF_VORN.DAT`) additionally produces `<stem>_10_rumpf`, `_10b_rumpf_seitenlast_rump1`
(card with the largest side force, first RUMP selected), `_10c_rumpf_schnitt1_lasten`,
`_02c_querschnitt_letzter_rump_vertikal_sigma` and – only with wing load cases –
`_07b_rumpf_lasten`.

## Structure

| File | Contents |
|---|---|
| `src/main.rs` | start-up (eframe, window title „MULABIT“, optional file argument) |
| `src/app.rs` | state, menu (Datei/Referenz = file/reference), navigation, debouncing (300 ms), dialog „ungespeicherte Änderungen“ (unsaved changes), persistence |
| `mulabit_core::encoding` | CP850 ↔ UTF-8, always saved with CRLF; UTF-8 files are detected |
| `mulabit_core::input::deck` | card segmentation of the raw text (line references, topic groups), sets via `mulabit_core::dlff::DlffReader` |
| `src/plausi.rs` | lightweight plausibility checks |
| `src/compute.rs` | computation in a background thread (`std::thread` + `mpsc`), `catch_unwind` |
| `mulabit_core::listing` | parser for MULABIT listings `.L`/`.ERG` (taken over from the listing regression tests, extended) |
| `src/units.rs` | central unit table original ↔ SI |
| `src/i18n/` | GUI language German/English: `Lang`, `tr("German text")` over static tables (one per GUI area), `trf!("de {x}", "en {x}")` for formatted texts; tests |
| `src/model.rs` | input data of the drawing views (planform from UMR, cross-section cards, α polygons, LADA/BALL), rebuilt on every parse |
| `src/section.rs` | drawable cross section (`SectionDrawing`, `SectionSource`, `CoreSource`, `PreviewSource`, overlays/colour scale) |
| `src/views/canvas.rs` | hit testing (pixels), tooltip/click/double click, fill strips as a triangle mesh |
| `src/views/*.rs` | planform, fuselage, cross_section, materials, aerodynamics, masses, vn; raw_text, cards, overview, distributions, section_loads, load_cases, comparison, parameters, status |
| `tests/smoke.rs` | draws all views headless via `egui::Context::run_ui` – four inputs, light/dark, with hover/click; additionally both fuselage example decks (start page fuselage, all RUMP runs in the cross section) |
| `examples/screenshots.rs` | PNG screenshots without GPU |

## What else works (stage 1)

- **Datei** (file): new project, open (Ctrl+O), open path, recently opened, save
  (Ctrl+S, a deck in the file's encoding, default CP850; without a changed deck the
  project), save as (CP850), save as UTF-8, save project, save project as; decks
  always with CRLF. Characters that cannot be represented → message with
  the line, nothing is written. Modified marker, confirmation before discarding/quitting.
- **Rohtext** (raw text): editor with line numbers; card names (columns 1-4) coloured,
  unknown cards orange, comments green, `C` lines after an `F` continuation
  (they are read as data!) red; lines with diagnostics highlighted.
- **Computation**: automatically 300 ms after the last change, in the background;
  status bar „rechnet…/ok/Fehler“ (computing…/ok/error) with run time.
- **Diagnostics** (status bar, overview): mandatory cards UMR/MLTH/LADA/LAST,
  order (UMR first, MLTH before LADA/LAST, LADA before LAST, LAKO before LFS,
  ALS/ALA before MLTH), monotonic y in UMR/ALS/ALA/LADA/BALL, chord > 0, masses,
  station step > 0, y within b/2, V > 0, unknown cards. Click → line in the raw text.
- **Input groups** geometry/aerodynamics/masses/load cases/structure/other:
  cards grouped by name, read-only, with the DLFF sets; clicking „Z. n“ (line n)
  jumps into the raw text. Geometry shows b/2, S, Λ.
- **Übersicht** (overview): file, characteristic values, load cases with root values, diagnostics.
- **Schnittlasten** (section loads): Q(y), MB(y), MD(y) stacked, x axis and crosshair
  coupled, cases via checkbox, stations as markers, legend.
- **Lastfälle** (load cases): table Y, T, Q, MB, MD, CM, SMP% per case, header with N, M, V, q;
  „Tabelle kopieren (TSV)“ (copy table).
- **Vergleich** (comparison): load a reference listing (menu Referenz or button) → summary
  of all cases (|ΔN|, max|ΔQ/ΔMB/ΔMD|, ok/deviation), actual/expected plot and
  difference plot per quantity (Q, MB, MD, T); points outside the tolerance
  `mulabit_core::listing::tolerance` (print rounding plus the single-precision-pi
  allowance, 0.052 + 5e-7·|value|; for T 0.0005) red. Cases are matched by order,
  stations by y (±0.0051) – as in the listing regression tests.
- **Units** original ↔ SI (status bar). Visibly, only V changes at present
  (km/h ↔ m/s): Q [N], MB/MD [N·m], y/T [m], masses [kg] are already SI.
  kp → N and kgf/cm² → N/mm² are in the table for the structure forms.
- **Language** German ↔ English (status bar „Sprache: DE | EN“, next to the
  unit switch; default German, persisted). See „Internationalisation“ below.
- **Persistence** (eframe): recently opened files, last reference,
  unit system, language, selected view, window size/position.

## Internationalisation (German / English)

Lightweight, without dependencies (`src/i18n/`):

- `Lang` (`De` default, `En`), process-wide (`i18n::set_lang`), stored in the
  persisted state (`lang`); switching regenerates the GUI's own diagnostics.
- `tr("Grundriss")` → „Planform“: the key is the German text itself, the English
  texts are in static tables `src/i18n/*.rs`;
  a missing entry falls back to German.
- `trf!("Fläche {a:.3} m²", "Area {a:.3} m²")` for formatted texts: both format
  strings at the call site, checked by the compiler against the arguments.
- Tests (`src/i18n/tests.rs`): tables unique and complete (no empty English
  text, same line breaks), every `tr("…")` literal in the sources has an entry,
  every `trf!` has both strings, enum labels (card groups, component kinds,
  overlays) are translated, and a source scan that fails on German-looking
  literals outside `tr`/`trf!` (ids and serde names excepted).
- Terminology: aerospace English (planform, cross section, spar, web, spar cap,
  rib, limit load, section loads, load cases, horizontal/vertical tail, aileron,
  flap, CG, neutral point; Hinweis/Warnung/Fehler → Info/Warning/Error).

**Known limitations:** diagnostics produced by the core (the „Kern: …“ entries
and the project consistency checks) stay German; listing text, card names and
the persisted/serde names stay original; the screenshot file names stay German
(`_en` suffix for English).

## Open

- Shear centre: the core computes only x; z is drawn at the
  height of the centroid.
- The flap chord is only known via a LIVT shell trailing edge (comment
  convention); otherwise the band is schematic.
- CSV/PNG export from the GUI.
- Format 2 of the PROF card (the preview reads only format 3).
