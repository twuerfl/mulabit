# MULABIT GUI – Concept (egui)

As of: 2026-12-11. For the implementation status see the sections "Status" at the end and `crates/gui/README.md`.
The first sections describe the plan for card decks; an aircraft project is edited
on its own pages (last section).

## Goal

Edit input data (`.dat` cards) grouped by topic and see immediately what they
mean geometrically; show computed results (lift distribution, section loads
(shear force, bending moment, torque), load cases) as plots and tables; compare
against reference listings (`.L`/`.ERG`) for verification.

Guiding principle: **The `.dat` file remains the master format.** The GUI is a
structured editor for it – comments and card order are preserved on saving, so
that files stay valid card decks.

## Architecture

```
mulabit-rs/                (Cargo workspace)
├── mulabit-core/          current lib: dlff, cores, cards  (+ new data model)
├── mulabit-cli/           current executable `mulabit` (stdout as before)
└── mulabit-gui/           eframe + egui_plot + egui_extras + rfd
```

Prerequisites in the core (needed before the GUI):

1. **Input model** `Input` as Rust structs per card (`Umr`, `Als`, `Mlth`,
   `Lada`, `Ball`, `Last`, `Lako`, `Lfs`, `Schi`, `Scha`, `Steg`, `Eint`, `Livt`,
   `Prof`, `Strt`, …) with
   - `parse(&str) -> (Input, Vec<Diagnostic>)` – via the existing DLFF reader;
     each card remembers its line numbers;
   - `write(&Input) -> String` – lossless: unchanged cards are written back as
     their original text, only changed ones are reformatted; `C` comments
     remain separate elements in the card list.
2. **Results model** `Results` instead of stdout only: per lift distribution
   (y, γ, cl_lok, αᵢ, CA), per load case (title, n, V, q, CA, stations with
   Q/MB/MD/SMP%/cm), masses, intermediate quantities (fine grid optional).
   The CLI formats the previous output from it → e2e tests remain valid.
3. **Diagnostics** with line reference: syntax errors, missing mandatory cards,
   ordering rules (e.g. LAKO before LFS, MLTH after UMR/ALS), value ranges.

Computation: in a worker thread (`std::thread` + channel), automatically re-run
after every change with ~300 ms debouncing; the computation takes milliseconds,
so it is effectively live. Errors only block the affected results.

## Window layout

```
┌ Menu: File (Open/Save/Save as/Recent) · Load reference (.L/.ERG) · Export ┐
├──────────────┬──────────────────────────────────────────────────────────────┤
│ Navigation   │  Tab bar of the selected area                                │
│  INPUT       │                                                              │
│   Project    │  left: form / table             right: live preview plot     │
│   Geometry   │                                                              │
│   Aerodyn.   │                                                              │
│   Masses     │                                                              │
│   Load cases │                                                              │
│   Structure  │                                                              │
│   Raw text   │                                                              │
│  OUTPUT      │                                                              │
│   Overview   │                                                              │
│   Distrib.   │                                                              │
│   Int. loads │                                                              │
│   Load cases │                                                              │
│   V-n        │                                                              │
│   Comparison │                                                              │
├──────────────┴──────────────────────────────────────────────────────────────┤
│ Status bar: file · modified? · status · diagnostics · units · language DE/EN  │
└──────────────────────────────────────────────────────────────────────────────┘
```

The tabs correspond to the topic areas. Each input page shows a preview on the
right that updates while typing.

## Input tabs

| Tab | Cards | Content / controls | Preview |
|---|---|---|---|
| **Project** | header, `C` comments, parameter `C` | title, comment block, options | – |
| **Geometry** | UMR | chord polygon (y, chord, leading edge) as editable table, cm distribution, span; computed and displayed: S, Λ, b/2 | **Planform** (top view of the half wing: leading/trailing edge, c/4 line, neutral point line, SMP line, ballast region, evaluation stations) |
| **Aerodynamics** | ALS, ALA, MLTH | list of α distributions (symmetric/antisymmetric), per distribution α polygon + −dcm/dα; MLTH parameters (a₀) | α(y) per distribution; after computation γ(y) overlaid |
| **Masses** | LADA, BALL | wing mass, non-lifting mass, station list (y, Δy), SMP line; ballast sets (mass/length, x position) | mass distribution m′(y), SMP line in the planform, total masses/centre of gravity |
| **Load cases** | LAST, LAKO, LFS | table of the LAST cases (title, n, V, ballast yes/no, distribution list); LAKO collective as group editor; LFS parameters (CA_max, cw_min, V values, category) | V-n diagram with all cases as points |
| **Structure** | SCHI, SCHA, STEG, EINT, LIVT, PROF, STRT | material table (E, G, ρ – unit kgf/cm² visible!), laminates per shell (ply stack), webs, LIVT distributions, airfoil coordinates | airfoil section at a selectable station with shells/spar caps/webs in colour; LIVT distributions over y |
| **Raw text** | all | text editor with card-name highlighting and diagnostic markers; sync with the forms | – |

Note in the Structure tab: the cross-section computation (G·IX/IY/IXY, stresses)
is not yet verified in the port → there initially only input + geometry preview,
results marked as "vorläufig" (provisional) or hidden.

## Output tabs

| Tab | Content |
|---|---|
| **Overview** | characteristic values: S, Λ, b/2, CA_grund (dCA/dα), masses, number of cases; diagnostics of the computation |
| **Distribution** | γ(y), cl_lok(y), αᵢ(y) per α distribution; selection via checkbox, overlay |
| **Section loads** | Q(y), MB(y), MD(y) – three coupled plots (shared y axis, coupled zoom/cursor); load cases selectable/overlaid; **envelope** (max/min over all cases) with indication of the critical case per station |
| **Load cases** | table per case as in the listing (Y, T, Q, MB, MD, cm, SMP%, CA_lok), sortable/copyable |
| **V-n** | V-n diagram from LFS (manoeuvre and gust limits, VA/VD/VS…) plus computed cases |
| **Comparison** | load reference listing (`.L`/`.ERG`) → actual/expected overlaid + difference plot per quantity, marker "innerhalb Druckrundung" (within print rounding); this is our verification tool |

Plot features (egui_plot): zoom/pan, crosshair with value readout, legend for
showing/hiding, stations as markers, kinks (SMP polygon) as vertical guide
lines. Export: CSV per table/plot, PNG screenshot, listing in `.L` style (from
the CLI formatting).

## Crates

- `eframe` / `egui` – window, widgets
- `egui_plot` – line plots, markers, coupled axes
- `egui_extras` – `TableBuilder` for large tables, syntax highlighting in the raw text
- `rfd` – native file dialogs
- `serde` + `ron`/`toml` – GUI state (recently opened files, layout); not the data itself

## Stages

1. Core: `Input` model with lossless parse/write (round-trip test over all
   `.dat` in the repo: `write(parse(x)) == x`) and `Results` structure; switch
   the CLI over to it, e2e tests must continue to pass.
2. GUI skeleton: open/save file, raw text tab, diagnostics, worker computation.
3. Output: internal-load and distribution plots, load case table, comparison with `.L`.
4. Input tabs Geometry/Aerodynamics/Masses/Load cases with live preview
   (planform as a dedicated drawing widget).
5. LFS/LAKO + V-n diagram (as soon as implemented in the core).
6. Structure tab (input + airfoil section preview); results only after
   verification of the cross-section solver.

## Decisions (user, 2026-12-11)

- **Desktop only** (Linux/Windows), no WASM – native file dialogs (`rfd`) ok.
- **Plausibility check yes, but start lean:** initially only cheap checks
  (mandatory cards present, order, monotonic y values in polygons, positive
  chords/masses, stations within b/2). Extension later.
- **Units switchable via a toggle** (original ↔ SI) in the status bar.
  Implementation: the internal computation stays in card units; conversion happens only in display/input via a
  central unit table per quantity (e.g. kgf/cm² ↔ N/mm², km/h ↔ m/s, kp ↔ N).
  Saving is always in the card format of the `.dat`.
- **GUI language German/English** (2026-12-12): switch in the status bar next to
  the units („Sprache: DE | EN“), default German, persisted. Implemented without
  dependencies: `tr("German text")` over static tables, `trf!(de, en, args)` for
  formatted texts (compile-time checked); tests check completeness and scan the
  sources for untranslated German literals. Core diagnostics and listing text
  stay German (known limitation). Details: `crates/gui/README.md`.

## File formats & encoding (decision 2026-12-11)

- **Internally UTF-8 only.** `.dat` is converted from CP850 to UTF-8 on reading
  (umlauts in comments, e.g. 0x81 = ü).
- **Save in the card format by default:** CP850 + CRLF; optionally "Speichern als UTF-8" (save as
  UTF-8).
- **Comment rule in the new reader:** `C` in column 1 followed by blank/end of
  line = comment; additionally `#` as an unambiguous comment character. Warning
  if a line `C<card name>` (e.g. `CLADA`) is read as continuation data (seen in a
  regression deck: `LADA ... F` + `CLADA ... F`).
- **TOML/JSON in parallel:** the `Input` model gets `serde` derives.
  - **TOML** as a readable, commentable project format (one table per card
    type, polygons as arrays of pairs, units in the key or comment text).
  - **JSON** for exchange/scripts (incl. results export `Results`).
  - Conversion `.dat ↔ TOML/JSON` via the common model, test:
    `dat → toml → dat` yields the same computed results (comments only as far
    as representable). `.dat` remains the reference.

## Reorientation after user feedback (2026-12-11)

Stage 1 (raw text + plots) was rejected: "Eingabe graphisch aufbereitet" (input
prepared graphically).

- **Each input page = large drawing canvas** (main view) + small table, coupled
  selection. **For now, changes are made only in text** (raw text/table);
  direct dragging in the graphic later.
- Pages: **Planform** (edges, LIVT spar/web positions over y, SMP/NP line,
  flap/aileron regions, ballast, STRT stations; click → cross section),
  **Cross section** (airfoil at a station via slider, shells coloured by
  laminate, spar caps with true thickness, webs, cells; hover → ply stack;
  after computation centroid/SMP/principal axes/stresses), **Materials &
  laminates**, **Aerodynamics**, **Masses**, **Load cases** (V-n). Raw text as
  a secondary view.
- Cross-section preview marked as "Vorschau" (preview).
- Project structure: Cargo workspace `mulabit/` with `crates/core` (input, aero,
  section, listing), `crates/cli`, `crates/gui`.

## Status (2026-12-11, after the reorientation)

Implemented (`crates/gui`): input pages **Planform, Cross section,
Materials & laminates, Aerodynamics, Masses, Load cases (V-n)**, each as a
drawing canvas with synchronised table, hover tooltips, click selection,
double-click → raw text (side panel); output section loads with envelope and
critical case.
Core additions (pure data extraction, no numerics): `input::structure`
(cross-section cards as a state machine with the state per STRT card, preview
reader), `input::aero_input` (α polygons with distribution number, flap regions,
LADA/BALL), `Results::envelopes` (LFS envelopes). Cross section via
`section::SectionSource`: at computed STRT stations the exact segment stream of
the core (`core::section`, `Results::sections`) with σ/τ/RF colouring, centroid,
shear centre, principal axes, cell flows, design load cases with RF_σ, RF_τ and
combined RF (or MoS) according to `[strength]` (no utilization J in the GUI; RF
three colour bands: RF < 1.00 red, 1.00 … 1.25 yellow, > 1.25 green, ∞ grey); otherwise preview.
Planform and cross section use the same T(y)/x_VK(y) function.
Headless screenshots: `cargo run --release -p mulabit-gui --example screenshots`.

Deviations from the draft: a wing mass distribution m'(y) does not exist in
the cards (only BALL ballast and G_ges/G_ntr) – the Masses page therefore shows
ballast bars, LADA cases and station spacing. Flap chord is missing from the
cards: with a LIVT shell trailing edge (comment) the band extends from there to
the trailing edge, otherwise it is drawn schematically.

## Status (2026-12-28, project pages)

With an aircraft project open, the navigation gains a PROJECT area
(screenshot: [images/gui_project.png](images/gui_project.png)):

* **Aircraft**: side, front and top view of all components in global
  axes, component summary (RF, governing case) and consistency checks;
  sub-pages per control surface (loads, hinge reactions, flap slipstream
  region).
* **Definitions** (stacks, airfoils, ply and core materials, fuselage cross
  sections, cap and frame profiles: uses, copy, rename, delete; docs/PROJECT.md "Named
  definitions", there also the question for all places or only here when a
  shared stack, cross section or profile changes),
  **Lay-up** (zones, stacks, ribs/frames, buckling per zone; the editor shows the
  structural mass of the component, both halves first),
  **Optimizer** (design-variable tree with a checkbox per variable,
  counts "active n/m", master switches; proposal with web positions,
  taper plots and zone table; "Apply" writes the project with .bak),
  **Aero panels** ([images/gui_aero_panels.png](images/gui_aero_panels.png);
  the vortex lattice from above, coloured by Δcp per
  degree of angle of attack or of a control surface, with the load across
  the span; a click on a surface shows its strip and the number of strips
  and rows, the only thing to enter: the limits of the panels follow the
  planform and the hinge lines; winglets are drawn folded out; the fuselage with its slender-body elements
  and, dashed, the interference tube, a click shows the element, its cross
  section and the numbers of elements; below the drawing the load per degree
  or, computed on request, the lift coefficient of the strips at the first
  stall against the maximum of the sections),
  **Airfoils** (contour at the stations of the surfaces, polars at a Reynolds
  number without and with a deflected plain flap; computed in the background),
  **V-n diagram** and **Mass breakdown** (items, CG per mass case), both with
  input tables behind "Edit" ([images/gui_input_tables.png](images/gui_input_tables.png);
  docs/PROJECT.md "Input tables"),
  **Modes** (stick model view, 3D mode shapes, distributions),
  **Performance** (drag, power, speeds, range, take-off; PROJECT.md "Performance").
* Input side: **Material library** (import into the project).
* The status bar shows "Projekt geändert" for unsaved project edits;
  quitting asks before discarding them. *File → Save project* and *Save
  project as…* write it; after *as…* the GUI goes on with the new file, the old
  one stays as it is. Ctrl+S saves the open deck if it was changed, else the
  project if that has unsaved changes. An invalid project is not written.
* *File → New project…* opens the start form (docs/PROJECT.md "New project"); it
  replaces the empty card text of the former *New*. The page **Aircraft** has
  fields for name and description behind a button.

README screenshots: `cargo run --release -p mulabit-gui --example
screenshots -- <dir> --project examples/legacy/LEGACY_PROJECT.json
--relative-paths --lang en` (relative paths keep user directories out of
the image).
