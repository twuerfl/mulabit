# Roadmap

Planned work and the decisions already taken. Order = intended order.
Status: `[ ]` open, `[~]` in progress, `[x]` done (move done items to the
end or delete them once merged).

## Standing rules (apply to every step)

- Loads are **limit loads**; the safety factor j (default 1.5) is applied only
  in the evaluation. Show **RF or MoS** (configurable), never both. The GUI
  shows no utilization J; the CLI listing/JSON keep it.
- Every named constant/tolerance has a doc comment: purpose, unit, origin,
  effect of changing it. Merge constants by purpose, not by value.
- Degenerate cases are reported as *not evaluated* (`n.a.`, JSON `null`,
  GUI "–"), never a silent 0 or NaN.
- Project JSON is the single source of truth; no duplicated input.
- Only `examples/legacy` and synthetic decks are public.

## 1. GUI: structure display and project V-n  `[x]`

- [x] Planform view: webs and spar caps from the section cards (STEG/EINT/
      LIVT) inside the outline (wing and HT decks).
- [x] Three-view: webs/spars (later control surfaces) in the component plane —
      shared core function component-local (y, chord fraction, z) → global
      (x, y, z) using placement, dihedral, incidence, sweep.
- [x] Project V-n diagram per mass case: manoeuvre envelope (stall curves,
      n_max VA..VD, n_min to VC then to 0 at VD, flap envelope to VF), gust
      lines VB/VC/VD and the combined envelope from the regulation generator;
      load cases as points per component; flag points outside the envelope
      and corners without a load case.

## 2. Control surfaces and flaps  `[x]`

- [x] Hierarchical in the project under the parent component's
      `control_surfaces` (wing: flap, aileron; horizontal tail: elevator;
      vertical tail: rudder — the VT gets the same structure;
      `rudder_chord_pct` superseded).
- [x] Geometry local to the parent: y range, hinge-line chord %, exactly
      **two hinges** (statically determinate beam, overhangs allowed),
      actuator point (default: inner hinge), deflections, mass and mass
      balance, own `structure` block. Global position derived from the
      parent.
- [x] CS-23 loads: aileron §23.455, flaps §23.345/§23.457, elevator per HT
      case, rudder §23.441/§23.443, §23.393, hinge moments §23.395, pilot
      forces §23.397; App. A chordwise distribution.
- [x] Strength: beam on two supports (shear, bending, torsion to the
      actuator), section analysis of the surface with RF/MoS.
- [x] Hinge and actuator reactions fed back as point loads to the parent:
      reported (run JSON, GUI); where the regulation combines a surface
      case with a parent case (`parent_case`), the self-equilibrated
      transfer set (−R at the hinges, hinge moment at the actuator, minus
      the surface load) enters that deck case as PKTL cards (card-format
      extension, docs/CARDS.md). Legacy: root loads unchanged, wing RF
      1.375 → 1.374, HT spar-cap buckling 9.707 → 9.557.
- [x] Checks: two hinges (since 2026-12-16 two or more), hinges inside the range, hinge line aft of
      the parent's rear web, no overlapping surfaces, actuator in range,
      hinge at a surface end (info).
- [x] GUI tree: Aircraft → Wing → Aileron; surface view (Q/M/T, cases,
      reactions, RF); hinges and actuators in the three-view.
- [x] Flap slipstream, 14 CFR/CS 23.345(d) (pre-Amdt. 64 numbering):
      (d)(1) head-on gust 25 ft/s + slipstream of 75 % MCP, (d)(2)
      slipstream of take-off power, both at VF, full flap, n = 1;
      actuator-disc momentum theory with the partially contracted stream
      at the flap, circular overlap about the thrust line (low-wing offset
      and dihedral included), piecewise pressure on the flap. Input
      `engine.propeller` (diameter, blades, η default = ideal disc,
      disc x, axis z); none → cases omitted + info. Legacy (MTV-9-D,
      1.829 m, 310 hp, ideal disc η 0.892/0.934): (d)(2) V_s/V 1.237,
      q_s/q 1.530, R 0.871 m at 2.80 m behind the disc, overlap
      y 0.600–0.841 m (0.24 m of 1.70 m); (d)(1) q_s/q 1.294, overlap
      to 0.858 m. Governing: (d)(1) for the inner hinge |R1| 1276 N (was
      1147 N head-on gust without slipstream) and the hinge moment
      151.4 N m (was 143.6); outer hinge unchanged (1006 N, gust without
      slipstream). Flap RF: next item.
- [x] Take-off power `engine.takeoff_power_kw` (optional, absent =
      `power_kw` = maximum continuous; optional `takeoff_propeller_rpm`):
      14 CFR 23.345(d)(2) slipstream and 23.361(a)(1) take-off torque
      with 0.75 n (generated only when it exceeds the (a)(2) torque);
      (d)(1) and 23.361(a)(2) keep the maximum continuous power. Legacy
      unchanged (IO-550: same power).
- [x] Engine loads for all examples (2026-12-16, docs/PROJECT.md "Engine
      loads"): engines on the fuselage and on the wing, 23.361(a)(3)/(b),
      23.363 with n+/3 (was 1.33 only: not conservative above n+ = 4) and
      with a pusher engine inside the fuselage, 23.367, 23.371, thrust.
      Open: in-plane bending of the wing, engine mount, nacelle,
      slipstream of engines on the wing, failure with a V-tail.
- [x] Legacy flap structure (RF): aileron section and lay-up (assumption,
      SOURCES.md), zones `skin`/`hinge_spar` with the example's minimum
      lay-ups, panels bounded by the wing ribs 0.60/0.94/1.96/2.30 m;
      optimizer variables `wing/flap/...`. B 23.345(d)(1) (gust + 75 %
      MCP slipstream) governs: RF 1.709 at the inner hinge, skin buckling
      RF 1.079 (ultimate). Structure ≈ 1.77 kg per flap (skin + hinge spar)
      against 1.5 kg in the mass breakdown.
- [x] Legacy flap mass 1.5 → 1.8 kg per flap (user decision; wing total
      stays 90 kg): CG +0.4 mm (A 18.66, B 18.56 % MAC), wing torsion
      45.06 → 44.53 / 45.62 → 45.14 Hz, flap RF 1.709 → 1.712, skin
      buckling 1.079 → 1.081.
- [x] Elevator/HT in the slipstream: checked, not applied. 23.421,
      23.423, 23.425 have no slipstream term, 23.345(c) lets slipstream
      be zero for the airplane as a whole; slipstream appears only in
      23.427(a), whose conventional-airplane substitute 23.427(b) is
      generated (docs/PROJECT.md "Horizontal tail", "Slipstream").
- [x] §23.399 dual controls (`pilot_control.dual`): pilots in
      opposition (max(0.75 F_395, 23.397(b) min.) per pilot) and together
      (1.5 H_design on the surface drive), reported with the control
      system; Legacy: dual sticks and pedals (assumption).
- [ ] Open: viscous reduction of the thin-airfoil c_n; torsion
      about the surface shear centre; surface cases without a parent case
      (gusts on the flap, rolling at VC, the opposite rolling direction,
      23.393) stay reported only.
- [x] Vertical-tail deck and strength model: the fin mirrored at its
      root as a wing deck (unit mass 2 kN/g, N = side force), CS-23
      23.443 / 23.441 sideslip / 23.441(a)(1) full rudder (also on the
      rear fuselage), fin structure, zones, ribs, frames, buckling,
      optimizer, stiffness targets, rudder on the fin's shear-centre line;
      Legacy fin structure an assumption. docs/PROJECT.md "Vertical tail
      (fin deck)".
- [x] Fin inertia relief in the fin deck (one LADA per mass case,
      G_ntr = G (1 − m_fin/M)); 23.441(a)(2) overswing (full rudder +
      1.5 × 15° sideslip) for fin deck, rear fuselage and rudder; Legacy
      minimum cores of the fin webs (assumption: spar web 6 mm, rear web
      5 mm). Legacy fin RF 3.054 → 3.070.
- [x] Fuselage M_D of the fin cases from the fin deck's centre of
      pressure (root MB/Q) instead of the MAC height; Legacy lever
      0.523 → 0.501 m, rear fuselage RF 2.364 → 2.388. Yaw-acceleration
      relief of the fin: not applied, 23.441/23.443 define no yaw
      acceleration (conservative, docs/PROJECT.md).
- [ ] Open: fin root attachment rigid. (The hinge spars
      of rudder, elevator and ailerons now have a minimum lay-up, an
      assumption of the example: 2 × glass_fabric ±45°, core 4 mm.)

## 3. Lay-up, ribs and frames in the project  `[x]`

- [x] Lay-up per zone as plies with angles (and core for sandwich) instead of
      smeared stiffnesses; construction (sandwich / solid laminate) follows
      from the presence of a core. CLT (ABD, smeared moduli, Tsai-Hill
      first-ply allowables) generates SCHI/SCHA; Legacy migrated (RF ≤ 0.8 %).
- [x] **Minimum lay-up** per zone (plies per orientation, named minimum stack,
      minimum core thickness/density) with a mandatory reason — hard lower
      bound for the optimizer; warning if the stack does not contain it.
- [x] Stiffness targets as alternative constraints (max tip deflection for a
      load case, min GJ at a station), evaluated in `project run`.
- [x] Optional **ribs** (wing/tail, y positions) and **frames** (fuselage,
      x positions with name/purpose/carries). Panel boundaries accessor;
      load introduction checks (spar/tail attachments, gear on frames,
      hinges on ribs). Frame ring strength itself: later.
- [x] Material/stack library file with import into the project (CLI and
      GUI, step 3b).
- [x] Transverse core shear (G_xz/G_yz): used in buckling (step 4,
      panel A_s, wrinkling); beyond that not meaningful in the membrane
      beam-section model (no out-of-plane loads), docs/BUCKLING.md.
- [x] Per-ply strength check (`project::ply_strength`, project run only;
      deck listings unchanged): first-ply failure of every lamina in its
      material axes (Tsai-Hill, the criterion of the smeared allowables;
      ply allowables of the library), N_x/N_xy per segment end and load
      case, both shear directions; RF = λ/j per station next to the
      smeared section RF, per zone, diagnostics, GUI line. Legacy: the
      ply RF is at least the section RF everywhere (wing 1.375 → 1.436
      root box skin 0° fabric, HT 1.318 → 1.458, flap 1.712 → 2.153):
      the smeared check stays governing. Open: cores (in-plane), the
      optimizer does not use the ply check yet.
- [ ] Open: VT attachments (the fin has no structure yet).

## 3b. Material database and standard lay-ups

- [x] Library file(s) (JSON, same structure as the project's materials and
      stacks): ply materials (UD, fabrics: carbon, glass, aramid), core
      materials (foams, honeycombs); values only from
      public data sheets/literature with source per entry (no confidential
      data); typical knock-downs documented. `library/composites.json`,
      `library/README.md`, schema `docs/schema/mulabit-library.schema.json`.
      Open: balsa cores and aramid fabrics (no verifiable public data
      sheet yet), adhesives/fillers.
- [x] **Wood** as a material class, values solely from H. Winter,
      "Richtlinien für den Holzflugzeugbau" (Kriegsversion/Ringbuch, TU
      Braunschweig; local copy in doc/external/, not in the repo — only
      cited with section and page): `library/wood.json` (pine 4001/4002,
      spruce 4010/4011, ash, lime as solid-wood plies at u = 12 %; birch/
      beech plywood DIN L 182/183 1.0–4.0 mm and multi-ply plywood at
      u = 7 %; beech and birch solid as catalogue-only records), ply forms
      `solid_wood`/`plywood`, catalogue records `wood[]` with the
      transcribed kg/cm² values, value basis and page reference; 8 standard
      wood stacks (spar caps, diagonal-plywood web and D-nose, skins, rib
      cap). Corrections in `mulabit_core::wood` (moisture, temperature,
      grain angle solid/plywood, Natalis column buckling, veneer rule).
      Wood stacks map to SCHI/SCHA like all plies; box-spar test against
      hand values (EI, GJ, stresses). GUI filter "Holz", CLI `library
      list/show`. Open: load-duration and size factors (not in the copy;
      Winter refers to chapter F III), laminated wood (Schichtholz:
      transverse modulus missing), glue-joint data as allowables.
- [x] Standard lay-ups: named stacks for typical zones of light aircraft and
      sailplanes (skins, D-nose, webs, spar caps, control surfaces, fuselage
      shells), sandwich and solid, with minimum lay-up proposals (12
      stacks; unsymmetric ones say so in their label).
- [x] GUI: browse/filter the library, preview (ply table, ABD summary,
      areal weight), "add to project" — entries are copied into the project
      (project stays self-contained) with `source = library:<file>#<name>`;
      check `library_entry` (info) when the library entry changed. Project
      saving from the GUI (canonical JSON, `.bak`).
- [x] User libraries: additional library files (e.g. company data) can be
      loaded (GUI setting, CLI `--library`); they stay outside the public repo.
- [x] CLI access to the library (`mulabit library list|show|import`).
      Open: MCP.

## 4. Buckling module (Ritz / Rayleigh)  `[x]`

- [x] Panels: skin fields between spars/webs and shell changes (ribs/frames
      as panel ends if given), web fields between caps; loads N_x, N_xy per
      panel and load case from the section stresses (N_y = 0: not
      available from the beam model). docs/BUCKLING.md.
- [x] Ritz double series, full A/B/D incl. D16/D26 and bending-extension
      coupling (u, v in the energy; D* = D − B A⁻¹ B as lower bound),
      simply supported (sine) and clamped (beam functions) edges, both
      shear directions; eigen-solver of rust-fea (fea-linalg/faer, the
      one solver of MULABIT); convergence check in the number of terms.
- [x] Curved panels (D-nose, fuselage) via Donnell shallow-shell terms.
- [x] Sandwich: transverse core shear (FSDT, A_s = G d²/c); face wrinkling
      (Hoff-Mautner) and intracell dimpling (honeycomb).
- [x] Criterion: sandwich no buckling up to ultimate (RF = λ/j), solid
      laminates up to limit (RF = λ); construction from the stack.
- [x] Without ribs: long panel, wavelength from the solution.
- [x] Validation tests against literature (k = 4, 5.35, 9.34, 23.9, 6.97,
      8.98, 10.07; orthotropic and antisymmetric cross-ply closed forms;
      Seydel shear; Batdorf curved panels; sandwich shear crimping).
- [x] Run JSON `buckling`, listing, diagnostics; GUI: Lagenaufbau summary
      and panel table, cross-section overlay.
- [x] Imperfection knock-down of curved panels in compression (NASA
      SP-8007 gamma on the curvature gain over the flat twin;
      docs/BUCKLING.md).
- [x] Spar-cap crippling (optional `buckling.cap_crippling_zones`):
      cap as a column on the web's Winkler foundation, pinned at the
      ribs; criterion ultimate (choice: no post-buckling reserve).
- [x] SP-8007 torsion factor 0.67 on the curvature gain of curved panels
      in shear without axial compression
      (`imperfection::SP8007_TORSION_FACTOR`, `load_case_factor`).
      Legacy: 9 outer wing box-skin panels (2.2–3.8 m) governed by
      tension + shear, plate factors −1…2 % (7.822 → 7.689 at 2.2 m),
      wrinkling still governs: no margin changes.
- [ ] Open: N_y (needs chordwise loads) and fuel pressure; combined compression + shear on curved
      panels takes the axial gamma (SP-8007 interaction of separately
      knocked-down allowables not modelled); rib/frame stiffness (edges
      are rigid supports); skin bedding of the caps.

## 5. Lay-up optimizer  `[x]`

- [x] Design variables per zone: ply count per ply group (whole plies) and
      core thickness (step, bounds) from the zone's stack; symmetric /
      balanced rules link variables; `fixed_zones`. docs/OPTIMIZER.md.
- [x] Objective: zone mass. Constraints: strength RF ≥ 1, buckling RF ≥ 1
      (sandwich λ/j, solid λ), minimum lay-up (hard lower bound), stiffness
      targets, optional manufacturing rules (symmetric, balanced, max
      consecutive equal plies, ply drop between adjacent zones, minimum
      thickness); unsymmetric lay-ups allowed.
- [x] Two stages per component (loads independent of the lay-up):
      continuous MMA with finite-difference sensitivities and trust region
      (`optimizer/mma.rs`, copied from rust-fea fea-opt, MIT OR Apache-2.0,
      behind the `ContinuousStep` trait), then rounding + deterministic
      local search (±1 moves, swaps); full `project run` verification.
- [x] Report per zone: lay-up before/after, mass, margins, governing
      (strength / buckling / stiffness / minimum lay-up / manufacturing /
      bounds) with details; JSON schema + listing.
- [x] CLI `mulabit project optimize [--apply] [--json]`; GUI page
      Optimierer (progress, table, web positions, taper plot, Übernehmen).
- [x] Extension (user decisions): web positions as variables (main spar
      ± 5 % chord, auxiliary webs up to 3 % in front of the control-surface
      hinge line, hinge spars fixed; STEG/EINT of the deck move along);
      ply groups added (project materials, 0/±45/90°, sensitivity
      screening) and removed; core material choice among the project
      cores (no sandwich ↔ solid switch); tapered spar caps (plies per
      station, drops at stations, 20 t per ply, ≤ 4 per station); optional
      frequency limits from the stick model; p-norm aggregation (p = 8,
      corrected, rust-fea `aggregate.rs`); empty mass fixed, loads not
      iterated. Legacy (with the flap zones): 51.49 → 35.82 kg zone mass,
      573 s (3411 evaluations).
- [ ] Open: ply-drop adjacency across components (components are
      optimized independently and share no section); ribs as drop stations
      (drops only at computed sections); a load iteration with the lay-up
      mass (empty mass fixed by decision); replace the MMA/aggregate copies
      by a dependency once rust-fea splits them into a standalone crate.

## 6. Agent interface (MCP)  `[x]`

- [x] MCP server `mulabit-mcp` (crate `crates/mcp`, stdio, in-process over
      the core; project JSON stays the source, read on every call):
      `project_check`, `project_run` (summary; `component` detail with
      stations, load cases, section loads, buckling/ply-strength zones;
      `full_output`), `project_build`, `project_get` (JSON pointer,
      outline for large values), `project_set` (pointer/value or JSON
      patch subset, validation with field paths + checks + diff; write
      only with `write: true`, `.bak`), `library_list|show|import`,
      `optimize` (proposal, `apply: true` writes a feasible design;
      progress notifications), `optimize_list_variables`,
      `set_inactive_variables`, `modes` (BDF export), `schema` (outline,
      pointer, file), `run_deck`. docs/MCP.md.
- [x] Small default answers (one summary line + JSON), details on request;
      structured errors (code, message, path, details); core diagnostics
      (severity, component, check, German message) passed through.
- [x] `skills/mulabit/SKILL.md`: design workflow with the MCP tools
      (create → check → run → size → assess → vary).
- Decision 2026-12-13: hand-written JSON-RPC on `serde_json` instead of
      the `rmcp` SDK (async runtime and a second schemars major for a
      sequential stdio server; no new dependency, Windows build unchanged).
- [ ] Open: `compare_variants` (two projects or a project against its
      `.bak`), new-project templates (`project_new`), a filtered
      `results_query` beyond the per-component detail, MCP resources
      (docs, schemas), cancellation of a running optimizer call.

## 7. Stick model / normal modes  `[x]`

- [x] One eigen solver for MULABIT: rust-fea `fea-linalg` + `fea-linalg-faer`
      (pinned git dependency, pure Rust); the buckling module uses it too.
- [x] Beam element (EA, EI both planes, GJ, optional shear; consistent or
      lumped mass with torsional inertia and mass-centre offset →
      bending-torsion coupling), point masses (CONM2-like), rigid links
      (RBE2-like), SPCs; `mulabit_core::modal`, stiffness ported from
      rust-fea `bar.rs`.
- [x] Model from the project: wing/HT beams along the shear-centre line
      with EA/EI/GJ of the computed sections, mass shape from the sections
      scaled to the component mass, fuel, control surfaces and mass
      balances, fuselage beam (computed segments, constant beyond),
      concentrated masses, fuselage remainder mass closing mass and CG of
      the mass case; rigid junctions; free-free full model or symmetric/
      antisymmetric half model.
- [x] Frequencies, shapes, generalized masses, classification (component,
      deformation, symmetry, ordinal), wing torsion/bending ratio as a
      simple flutter indicator; run JSON `modes`, listing, CLI `project
      modes` (`--json --count --mass-case --half --lumped --bdf`), BDF
      export (SOL 103), GUI page "Eigenformen". docs/MODES.md.
- [x] GUI stick-model view: model (beams coloured by EI/GJ/EA/m', point
      masses, rigid links, mass-centre line), picking with section source,
      3D view (rotate/zoom) next to the three views, distribution plots
      per component; torsion/bending pair searched beyond the reported
      modes. docs/MODES.md "GUI".
- [x] Fin beam from the fin sections, rigid on the fuselage, rudder
      masses on the fin (docs/MODES.md).

- [x] Explicit mass breakdown (`mass_breakdown`: empty mass once, mass
      items with position, inertia, carrying component and category,
      payload/fuel per mass case `loading_kg`; fuselage structure the only
      derived quantity; sum check per case as error; CG derived from the
      items, an entered case CG only a check): stick model with the items
      as point masses on the right beam (retracted main gear on the wing,
      nose gear/occupants/baggage/engine group with inertia on the
      fuselage) and the fuselage structure ∝ perimeter instead of the
      β-weighted remainder; load generator's concentrated masses = the
      empty fuselage/fin items; GUI page "Massenaufstellung".
      docs/PROJECT.md "Mass breakdown".
- [x] Fuselage equipment as entered items instead of a weighting of the
      shell (firewall, battery, panel/avionics, seats, controls; Legacy:
      assumptions, case A 25.25 → 18.6 % MAC, B 23.4 → 17.7 % MAC).
- [x] Main-gear inertia relief on the wing deck: wing items as 0.1 m
      BALL blocks with the fuel, corners as knots of the LADA line
      (Legacy wing RF 1.355 → 1.375).
- [x] Ground cases with the extended gear: 23.499(c) and 23.473(g) take
      the segment masses at `extended_position`.
- [x] Wing landing cases (23.479 level, 23.481 tail-down, λ = 2/3 and 0,
      23.485 side load, 23.493(b) braked roll): main-gear reactions at
      `extended_position` and the gear inertia as PKTL cards, ground LADA
      (wing lift λW) and BALL without the gear. Legacy: braked roll
      governs the wing, RF 1.374 → 1.306 (y = 1.0 m).
- [x] The rear-fuselage 23.473(g) case uses
      `landing_inertia_load_factor` (absent: 2.67; Legacy unchanged).
      Nose-wheel share of the level landing: App. C splits V and D of the
      inclined-reactions attitude by a′/d′ ≤ 1 for the mains, so the
      nose-clear attitude (all on the mains) stays the governing wing
      case and is kept (docs/PROJECT.md).
- [ ] Open (ground loads): the nose-wheel share of the inclined-reactions
      level landing on the nose gear/forward fuselage; chordwise wing bending from the gear drag
      and lateral inertia (not in the deck); a taildragger gear.
- [x] Legacy tank fuel CG: chord fraction 0.33 → 0.376 (area centroid of
      the box ahead of the rear web); FS 97.1 → 98.9 against the POH
      arm FS 100.45 (remaining 3.8 cm: unknown real tank extent, generic
      planform/airfoil).
- [x] Fuselage beam on the neutral axis of the computed fuselage
      sections (linear between them, outline-parallel beyond; shell mass
      kept on the outline centre as an offset); Legacy modes change by
      ≤ 0.5 %.
- [x] Fuselage entered as one structure over its whole length
      (`components.fuselage.structure`: x ranges with shells and lay-up
      zones); the forward (firewall … forward spar frame) and rear (aft
      spar frame … first tail-attachment frame) cantilevers are derived
      from the `spar_attachment` frames, clamp sections always computed;
      manual `segments` still valid. Legacy: the clamp regions 1.90 …
      2.447 m and 2.985 … 3.50 m are now checked; RF forward 6.250 →
      6.244, rear 2.388 → 1.730 (free ends govern). docs/PROJECT.md
      "Fuselage: one structure, derived segments".
- [x] Masses inside a fuselage segment: fuselage line mass m'(x) from
      the mass breakdown (structure ∝ shell, items at their positions,
      payload per case), lumped per section interval as RUPL point loads
      (card extension) with the case's inertia load factor; Q, M, T exact
      at every section. Legacy: forward 6.244 → 5.562, rear 1.730 →
      1.724; clamps 10.02 → 7.69 / 4.33 → 4.00. docs/PROJECT.md
      "Fuselage line mass".
- [ ] Open: lateral inertia of the fuselage masses in the fin cases
      (relief, not applied: conservative); RUPL for explicit fuselage
      cases.
- [x] Fuselage structure only aft of the firewall (2026-12-13, user
      decision): the engine group covers engine, propeller, mount,
      cowling and accessories; the derived shell (line mass, stick
      model) starts at the frame with purpose `firewall` (none: whole
      length). Legacy: 38.0 kg move aft, empty CG 1.0 → 15.2 % MAC,
      cases A/B 18.7/18.6 → 29.5/27.9 % MAC (aft of the 25 % limit:
      the breakdown estimates are open), forward fuselage RF 5.562 →
      6.244, rear 1.724 → 1.723.
- [x] Legacy propeller as a mass item of its own (25 kg at the hub,
      own inertia), engine group 227 kg without the double-counted nose
      wheel, battery aft of the firewall: structure 191.9 kg, empty CG
      13.9 % MAC, cases A/B 28.5/27.0 % MAC, forward fuselage RF 6.562.
- [x] Legacy mass cases aft of the CG limit (2026-12-13, user
      decisions): paint as a non-structural finish
      (`mass_breakdown.finish`, areal mass, no stiffness/strength, never
      in a deck; inside the wing/tail component masses, a modelled
      fuselage row), larger fuselage items discretized (canopy 12,
      interior 9, wiring 7, fuel system 5, gear hydraulics 7 kg):
      structure 191.9 → 148.4 kg, empty CG 13.9 → 9.0 % MAC, A/B
      28.5/27.0 → 24.8/23.8 % MAC. Then the empty CG correlated to the
      POH p. VI-11 sample (IO-550, FS 87.94; standard empty weight kept)
      by placing only the derived structure (`empty_cg`, structure CG
      3.577 → 3.636 m): empty 10.3 % MAC, A 25.8 % MAC (9.6 mm aft of
      the limit, note), B 24.7 % MAC. Fuselage RF forward 6.562, rear
      1.724.
- [ ] Open: POH % MAC reference — the sample sheet's % MAC imply LEMAC
      FS 84.58, the CG limits (LE + 5.98 / + 12 in, LEMAC = LE + 1.96)
      FS 83.78 = the project wing; case A 25.8 % MAC in the project
      frame. Clarify with the manufacturer's LE station at BL 27.
- [x] Wing carry-through (2026-12-14): the fuselage between the spar
      frames is a derived segment `carry_through` (deck `_MITTE`): the
      outline clipped at the box top (RUMP floor), closed by the box
      upper skin as a floor without mass and with the stiffness along
      the fuselage (counted once), loads of every forward and rear case
      supported on the two frames; RF, governing case, buckling and ply
      strength like the cantilevers. Stick model: box beam with the root
      section between the fuselage sides, fittings main spar x y z, rear
      spar x z, rigid (MPC in the BDF) or springs.
- [x] Canopy cutout (2026-12-14): `components.fuselage.cutouts`, the
      carry-through sections open above the sill (EINT shell 0,
      Saint-Venant torsion).
- [x] Sill measured, cantilevers opened, sill longerons (2026-12-14):
      sill z = 0.07 ± 0.03 m, x = 2.16 … 3.22 m from [POH] p. I-7 (below
      the local axis: edges on the lower contour half, y-search EINT
      modes); every derived section inside the cutout open (also the
      cantilevers, an open U); `cutouts[].sill_longeron` (a zone on each
      side wall below the sill: sections, mass row, stick model, edge
      support and crippling on the wall foundation); the optimizer
      evaluates the carry-through deck with the owner of its structure
      range (its margins are constraints, no zone kept as input). GUI:
      cutout in the side view, fitting markers, all check findings in the
      status counts, mass-balance labels.
- [x] Torsion in the cutout bay (2026-12-14): open sections carry
      bending and shear; the torque goes through the bounding frames into
      a side-wall couple (differential wall bending, Bruhn/Niu): stresses
      per load case, buckling loads, frame loads (info `cutout_bay`),
      GJ_eq in the stick model (RUMP words 8/9). Legacy RF forward 2.375,
      rear 1.494 (Saint-Venant: 0.078 / 0.104); no soft torsion modes.
- [x] Cutout follow-up (2026-12-14): optimizer constraints = evaluated
      margins (per-ply check, carry-through floor in the wing box-skin
      zone and as foreign shells of the forward fuselage, earlier
      owners' final designs; docs/OPTIMIZER.md); sill crippling as a
      plate strip with a free stiffened edge (wall D66/D11, couple kick
      loads, frame bay of a segment between two frames, wall edge
      support as input; docs/BUCKLING.md); sill cap profile as input
      (rectangle/angle/hat), column buckling with the profile's EI and
      crippling after MIL-HDBK-17-3F §5.7.2 with library curves (two
      checks); torque between the spar
      frames as input shares with the stiffness split of the fitting
      arrangement as check (info `bay_torque`; docs/PROJECT.md).
- [ ] Open: the carry-through stays below 1 before optimizing (RF
      0.298, shear of the floor = box skin at the main spar frame; ply
      RF 0.565); the sill caps (L profile, estimate) stay below 1 in
      column buckling (forward 0.56, carry-through 0.62); the profile's
      flange/legs/crown are not yet in the section stiffness and the
      mass row (they carry the run's strain); the fitting directions are
      input, the load cases still put the side load on the main spar
      frame; frames and
      the canopy frame are not checked; the sloped cutout ends are not
      opened; the box section in the fuselage has no own lay-up input
      yet (the root section).
- [x] Sill cap profile flanges/crown in the section stiffness and the
      mass row (2026-12-15, smeared into the cap shell).
- [x] Bay torque fractions computed on the stick model by default
      (2026-12-15; Legacy 0 / 0.765, the input only overrides).
- [x] Implicit assumptions as documented inputs (2026-12-15):
      `side_load_frame`, `outer_wings_take_fitting_torque`,
      `frames[].bounds_cutout_bays`.
- [x] Control surfaces as beams of their own on the hinge line (EI/GJ of
      the surface sections), spherical hinge links (forces only, every
      rotation released; outer hinge also sliding axially), actuator as
      a rotational spring about the hinge axis
      (`actuator_stiffness_n_m_per_rad`, absent: locked);
      `modes.control_surfaces: hinged|rigid` (default hinged); surface
      rotation modes classified, static moment / hinge inertia / f₀ per
      surface; BDF with CORD2R, RBE2 123/23, CELAS2 for an external
      flutter analysis (none in MULABIT). docs/MODES.md.
- [x] EI_12 and transverse shear flexibility kGA from the sections
      (complementary energy of the unit-force shear flow, coupled
      Timoshenko element, PBAR K1/K2/I12; 2026-12-13). docs/MODES.md.
- [ ] Open: flexible engine mount.
- Decision 2026-12-13: no flutter analysis in MULABIT; flutter is done in
      rust-fea from the exported stick model (BDF).

## Long-term: classic wood construction (stringers and fabric covering)

Not scheduled; noted 2026-12-12. Wooden aircraft rarely use sandwich but
box spars, plywood D-noses, stringers, ribs and fabric covering.

- [ ] Fabric covering as non-structural skin (zone kind `covering`: areal
      mass of fabric + dope, no stiffness); covered cells become open
      (no shear flow, torsion carried by the D-nose); air load to the ribs,
      rib loads and rib-spacing check. Check how the core treats G = 0
      walls (open cell).
- [ ] Stringers per lay-up zone (`stringers{profile: material + b×h,
      pitch_mm | count, side}`): first smeared (extra layer E_L, G = 0,
      thickness A/pitch), later discrete booms with own stresses.
- [ ] Stiffened-skin stability: skin field between stringers and ribs
      (Ritz, plywood: no buckling up to limit), stringer column buckling
      between ribs with effective skin width (wood buckling curves after
      Winter / Natalis), stringer crippling and tripping.
- [ ] Truss fuselage with fabric covering: separate truss module (member
      forces, member buckling).
- [ ] Open question: source for fabric data (Winter only?).

## Smaller open points

- [x] Project V-n: stall speeds from `aerodynamics.cl_max_clean`,
      `cl_max_flaps`, `cl_min` (VS, VSF, VS_neg per mass case); checks
      VA ≥ VS √n_max (23.335(c)(1)), VF ≥ max(1.4 VS, 1.8 VSF) (23.345(b)),
      VB minimum (23.335(d)).
- [x] Cross-section preview: `SectionState::active_boundaries()` returns
      all EINT segments up to the first gap; the preview walk switches
      segments where the contour crosses a boundary in the search
      direction of its mode (`Boundary::search`: x/y, increasing/
      decreasing, as the contour walk) and ends at the trailing edge.

- [x] Inline literal tolerances in tests → `core::tolerance` (FLOAT_EXACT,
      ROUNDING_NOISE, SAME_POINT_CM) or named, commented test constants
      (`project.rs`, wood, layup, library, optimizer, control surfaces,
      `#[cfg(test)]` modules of core and GUI).
- [x] The same in `tests/masses.rs`, `tests/modes.rs`, `modal/*`
      (`project/masses.rs`, `project/modes/` have no test literals).
- [x] The same in `regulation_loads.rs`, `vertical_tail.rs`,
      `regulation/*` (left out while those files were being changed in
      parallel).
- [x] DN/DSS for E = 0 or density 0: SCHALE DN, DSS, EYB, EXB, EBEUL
      `n.a.` / JSON null; the wall line of an E = 0 shell falls back to the
      G-weighted centroid, a massless shell keeps finite (zero) mass terms;
      a section with EA = 0 is a station error. A completely massless
      section (mass 0): mass centre and radius of gyration `n.a.` in the
      mass summary / JSON null (stick model: no offset), test
      `massless_section_has_no_mass_centre`.
- [x] `stress.rs` `EA_*` record-index constants → struct (`FlowColumns`, one
      named column per `FlowIntegrals` field).
- [ ] Core diagnostics and project data names are German only (GUI i18n
      limitation).
- [x] `project run` lists the generated load cases (component, title, mass
      case, n, V, paragraph; JSON `generated_load_cases`).
- [x] Antisymmetric Multhopp kernel verified.
- [ ] A swept regression deck: three landing cases deviate (Q/MB up to 0.09) where the
      deck applies a negative BALL ballast block; cause open.

## Sandwich failure modes (planned 2026-12-14, next after the carry-through fixes)

- [x] Shear crimping as its own mode with RF, also for shear and combined
      loads (docs/BUCKLING.md "Sandwich"); ribbon direction = angle of the
      core layer (2026-12-20).
- [ ] Core shear at load introductions (hinge fittings, wing/fuselage
      fittings, gear attachments, PKTL/RUPL points) over an input
      introduction width, against the strengths along and across the ribbon
      (`shear_strength_xz_mpa`, `shear_strength_yz_mpa`).
- [x] Core shear strength in both directions, L and W (2026-12-20).
- [x] Core thickness in the core shear strength as a table of the core
      material (Hexcel chart, nonmetallic), several cores in a flat pressure
      bulkhead; Starship forward bulkhead 2 x 31 mm (2026-12-20).
- [ ] More than one core in the zones of a shell (buckling, wrinkling,
      crimping know one; input error).
- [ ] Core compression / indentation at the same points against
      `compressive_strength_mpa`.
- [x] Second wrinkling form for honeycombs with the coefficient as input
      (`buckling.honeycomb_wrinkling_coefficient`, 0.60, 2026-12-27);
      antisymmetric wrinkling needs no check on honeycombs (docs/BUCKLING.md).
- [ ] Flatwise tension (debonding) as a further option.

## Faster test suite (done 2026-12-15)

- [x] Optimizer and full Legacy runs in the default test run as reduced
      variants (few iterations / sub-model); the full variants run before
      the GitHub push and at merges: `#[ignore = "slow: ..."]`, full run
      with `-- --include-ignored` (docs/TESTING.md "Quick and full run").
      Wall time (tests compiled): quick 15:20 → 4:17 min, full 13:00 min.

## Analytic sensitivities for the optimizer (planned 2026-12-15)

Today the continuous step uses finite-difference sensitivities: one full
evaluation (decks, sections, all buckling solves) per design variable.

- [x] Buckling eigenvalue sensitivity dλ/dp = φᵀ(∂K/∂p − λ ∂K_G/∂p)φ /
      (φᵀ K_G φ) from the computed mode; the lowest few eigenvalues
      aggregated (p-norm/KS, `aggregate.rs`) against mode switching.
- [ ] Closed-form derivatives of wrinkling, crippling, ply strength
      (not hand-coded: exact re-evaluation in the linearized evaluation).
- [x] dN/dp: the linearized evaluation re-runs the section solve (load
      term λ qᵀdGq of the panels, strength exactly).
- [x] Bug: when `max_evaluations` is reached the report shows an optimized
      mass of 0.000 kg for the owner (e.g. forward fuselage with 300) —
      the last feasible/current design must be reported.
- [ ] `analytic` selectable, `finite_difference` stays the default: with
      the current fuselage model the analytic mode stops the continuous
      stage of the Legacy wing early (27.2 against 23.2 kg) and ends
      1.8 kg heavier (docs/OPTIMIZER.md). Find the cause first.
- [x] Reduced forward-fuselage test feasible in both modes. The infeasible reduced test was not a
      gradient error: the search holds the loads of the initial project,
      the verification regenerates them with the new mass distribution;
      fixed by the load update (docs/OPTIMIZER.md, step 5).
- [ ] Panels appear abruptly at width = 10 stack thicknesses: the
      continuous stage stops at the jump in both modes
      (docs/OPTIMIZER.md "Open points").
- [ ] Discrete stage unchanged (fewer evaluations). Checks: gradients vs.
      finite differences, optimum quality, Legacy optimize wall time.

## Open fuselage sections: finish (planned 2026-12-15)

- [x] Bay torque split computed from the stick model as default
      (input only overrides); the implicit assumptions (side load at the
      main spar frame, outer wings take no fitting torque, bay frames =
      spar-attachment frames) as documented inputs (2026-12-15).
- [x] Sill profile flanges/crown in the section stiffness and the mass row
      (2026-12-15).
- [x] Report column buckling and crippling of caps as separate modes
      (2026-12-15: `zones[].modes`, diagnostics, listing, GUI).
- [x] Legacy optimize re-run (2026-12-15): feasible, 58.40 → 55.83 kg,
      smallest RF 1.0002 (docs/OPTIMIZER.md).
- [ ] Open: the optimizer freezes the bay torque split of the initial
      design (Legacy 0 / 0.765, proposal 0.261 / 0.358: carry-through RF
      1.015 → 1.003); re-evaluate it per owner. The profile flange is
      missing in the zone mass of the objective. Legacy wall time of this
      state: 308 s, every component below the limit of 5 min
      (docs/OPTIMIZER.md). Starship wing (1455 s) and canard (409 s) are
      still above it.
- [ ] Afterwards, separate task: frame check from the sidewall-couple
      frame loads; cutout corners (stress concentration, kick loads).

## Four-seater with V-tail and fixed gear (started 2026-12-15)

Configuration after the Beechcraft V35B Bonanza (user decision 2026-12-15):
low wing, V-tail, tractor engine, utility category, four seats; structure
our own composite design, fixed tricycle gear (the original retracts).
Public data only, every value with source or marked as estimate. Order (user decision): this
aircraft first, then the open VariEze stages (engine point load, winglets,
canard downwash, landing cases), then the Starship.

Sources (cite only): FAA AC 23-9 (1988, loads on T, V, + and Y tails,
means of compliance with 23.427(c)); NACA Report 823 (Purser and Campbell,
1945, simplified vee-tail theory, verified up to about 40 deg dihedral).
AC 23-9 recommends validating V-tail loads by wind tunnel or flight tests:
state it in the output and the docs.

**Stage 1: model and loads**

- [x] Input: `components.horizontal_tail.role = "v_tail"`; the planform is
      the panel in its own plane (true lengths), `placement.dihedral_deg`
      = Gamma; no `vertical_tail` beside it. One control surface per side
      (ruddervator) with separate limits as elevator and as rudder and for
      the combined deflection.
- [x] Aerodynamics (NACA 823 eq. 1-8): alpha_N = alpha cos(Gamma),
      beta_N = +-beta sin(Gamma); lift slope a_N cos^2, side-force slope
      K a_N sin^2; controls tau a_N cos and K tau a_N sin. K from the
      antisymmetric Multhopp solution of the deck, checked against
      NACA 823 fig. 2 (A 5.55, taper 0.39: 0.70; A 3.70, taper 0.56: 0.67).
- [x] Symmetric conditions 23.421, 23.423, 23.425: the vertical tail load
      L gives L / (2 cos(Gamma)) normal to each panel.
- [x] Lateral conditions 23.441, 23.443: the side force Y gives
      +-Y / (2 sin(Gamma)) normal to the panels, ALWAYS combined with the
      1 g balancing load (23.427(c), AC 23-9 par. 5d).
- [x] Supplementary conditions of AC 23-9: +-50 ft/s gust at VC normal to
      one panel with the 1 g balancing load (par. 5d); full elevator and
      rudder input together at VA with the 1 g balancing load (par. 5f).
      The 100/80 % split of 23.427(b) is for conventional tails only.
- [x] Deck: the more loaded panel; symmetric plus antisymmetric alpha
      distribution, so that the outboard shift of the antisymmetric load is
      contained. Both panel signs are cases of their own.
- [x] Rear fuselage: vertical force, side force and torsion of the same
      case acting together; inertia relief per direction.
- [x] Ruddervator loads, hinge moments and control system with
      unreduced pilot forces on both axes (AC 23-9 par. 5f).
- [x] Tests: hand calculation per condition, limits Gamma = 0 (identical
      to the horizontal tail) and force balance deck root vs. fuselage.

Done 2026-12-15 (docs/PROJECT.md "V-tail"). Notes: the deck uses the
symmetric distribution with the same circulation on the shown panel, the
ALA card would add a steady-roll balance. Left for later: 23.399 (dual
controls) for two axes. The rudder-axis pilot force in the GUI and the
dihedral of the stick model came with stage 2.

**Stage 2: stiffness, masses, views**

- [x] Stick model and modes with the dihedral of both panels: beam axes,
      stiffness directions, masses and hinge axes in the panel plane;
      names "V-tail panel bending", symmetric and antisymmetric.
- [x] Mass breakdown: centre of gravity (z) and inertia of the panels.
- [x] Three-view, 3-D stick model, planform, control-surface page, labels
      by the role of the surface (tail, canard, V-tail).
- [x] Optimizer, buckling, ply strength and stiffness targets checked on a
      synthetic V-tail project; nothing needed a change.

Done 2026-12-15 (docs/MODES.md "Surfaces with dihedral"). Notes: on a soft
rear fuselage the antisymmetric panel bending couples with fuselage lateral
bending and may not appear as a mode of its own; the wing keeps its former
rule for the dihedral (stations projected on y).

Data of the V35B from FAA TCDS 3A15 (rev. 98, section XI): 3400 lb, VA 132,
VC 165, VNE 195 kt CAS (VF 122 kt), 285 hp at 2700 rpm, fuel 2 x 40 gal at
+75 in, CG +82.1 to +84.4 in at 3400 lb and +77.0 to +85.7 in up to
2900 lb, seats at +85 and +121 in, baggage +150 in. V-tail travel: elevator
22.5 deg up / 19 down, rudder 23 to 26 deg, combined 35 to 44 deg up and
37 to 40 down. Geometry (J. C. Eckalbar, *Flying the Beech Bonanza*, 1997, ch. 1; the
author calls the measured tail dimensions roughly accurate): wing NACA
23016.5 at the root, 23012 at the tip (also in the UIUC airfoil usage
guide), incidence 4 deg at the root and 1 deg at the tip; V-tail from the
C35 on: dihedral 33 deg, panel span 68 in, chords 50.5 and 35.5 in, i.e.
40.6 sq ft for both panels (check: wetted area 81 sq ft in the source).
Conventional tail of the Model 33 for the comparison: horizontal tail about
68 in half span with 42 and 31.5 in, 38.0 sq ft, vertical tail 15.3 sq ft.
Still to be sourced or estimated: wing planform (span and area differ
between the sources), wing dihedral, fuselage outline, weight breakdown.

Check worth making: the type had in-flight tail failures, and a reinforcement
of the stabilizer root was mandated later. Compare torsion and bending of
the panel with and without a leading-edge extension ahead of the front
spar; qualitative only, the structure is not the original one.

**Stage 3: the aircraft**

- [x] 3a, data: `examples/vtail4/` with SOURCES.md (every value with source
      or marked as estimate), masses and CG inside the certified range,
      fixed gear with landing cases, preliminary lay-ups; test
      `crates/core/tests/example_vtail4.rs`. Fixed gear kept: it stands at
      the extended positions to which the certified CG range refers.
      Smallest RF 0.353, carry-through, section strength (cabin with
      windows and door; 0.544 as an open canopy, 1.911 with a closed
      shell).
- [x] CG limits over the weight (2026-12-15): `cg_limits` as a list of
      {mass_kg, forward, aft} (docs/PROJECT.md "Centre-of-gravity limits").
- [x] Closed cabin (2026-12-15): side openings with a carrying roof,
      posts as a partial shear connection (docs/PROJECT.md "Side openings
      with a carrying roof"). Open: strength of the posts and their joints,
      torsion share of the roof, openings on one side only (computed on
      both), roof-edge longerons, general instability of the shell with
      cutouts; a spar frame inside a post bay (the moment is continued
      linearly).
- [ ] The per-ply check leaves out the normal stress of the side-wall
      couple at a canopy cutout (`sigma_torsion_n_per_cm2`); it is included
      in the window row only. Section strength and buckling contain it.
- [ ] Schema gaps found with it (table in its SOURCES.md): airfoil varying along the span, fixed landing gear, separate up and down rudder travel,
      flap settings with their own speed.
- [ ] 3b: sizing with the optimizer, margins: smallest one with its check.

Closing comparison: the same aircraft with a conventional tail of equal stability
and control, sized with the same rules; mass of tail and rear fuselage.

## Architecture test: Beechcraft Starship (started 2026-12-15)

User decision 2026-12-15: the four-seater rests at stage 3a (calculated, not
sized; comparison with a conventional tail postponed), the Starship comes
next, ahead of the open VariEze stages. What it shares with them (pusher
engines, tip sails, canard downwash) is solved here for both.

Public data only. Purpose: show whether the project/config architecture
carries a demanding configuration without patching. Features it stresses:
canard with variable sweep (modelled at fixed positions per configuration),
aft-swept wing with tip sails (winglets with rudders), twin turboprop
pushers (23.361 turboprop torque, 23.367 engine failure), pressurized
cabin (modelled since 2026-12-16, see below), retractable gear, all-composite (honeycomb/carbon).
Record every schema change the model needed.

Sources: FAA TCDS A38CE rev. 11 (commuter category, 14 900 lb, VA 181, VB
192, VF 180, VMO 245 to 265 kt IAS, MMO 0.60, CG FS 307.0 to 320.0 up to
13 450 lb and FS 310.9 to 320.0 at 14 900 lb, fuel, baggage, control travel,
forward wing from 30 deg aft to 4 deg forward sweep); general
specifications (areas 280.88 and 61.51 sq ft, spans 54 ft 4.7 in and 21 ft
11.5 in / 25 ft 8 in, load share of the forward wing 30 %); J. Tomblin,
L. Salah, Wichita State University, JAMS Technical Review, June 17 2008
(FAA sponsored): plan view of the wing with its three spars and the ribs,
materials AS4/E7K8 and sandwich skins, and the LIMIT bending moment of the
wing against the load station.

**Validation case:** limit condition 4A (largest positive bending moment)
read off the diagram, in 10^6 in-lb at the load station in inches: 2.58 at
0, 2.18 at 66, 1.80 at 98, 1.37 at 130, 1.03 at 157, 0.75 at 183, 0.50 at
211, 0.23 at 258. The generated envelope of the wing is compared with it
without tuning. The stations run along the swept axis (360 in against a half
span of 326 in).

- [x] S1: `examples/starship/` with SOURCES.md in the present format, loads
  and strength run, comparison with condition 4A, list of schema gaps
  (2026-12-15). Result: the model runs without errors, but the bending
  moment is 0.86 (root) to 0.37 (258 in) of condition 4A, mainly since tip
  sails carry no load; part of the difference is not explained. 16 gaps,
  ranked by effect: `examples/starship/SOURCES.md`, "Schema gaps". The three
  largest: tip sails as lifting surfaces on the wing, lift share and
  downwash of the forward wing on the wing, engines on the wing (thrust,
  torque). Fixed on the way: webs along the span, nose-wheel reaction ahead
  of the wheel, fill of concave plan forms.
- [x] shear-centre line computed from the sections for every surface
  instead of an entered chord fraction (2026-12-15; docs/PROJECT.md
  "Shear-centre line"). With a strake the constant fraction bent the beam
  axis with the leading edge.
- [x] sweep in the spanwise lift distribution of every surface (2026-12-15;
  docs/PROJECT.md "Sweep in the lift distribution") and the tip sails of the
  Starship and winglets of the VariEze as lifting surfaces
  (`attachment.wing_tips`). Bending moment of the Starship wing against
  condition 4A: 0.86 to 0.37 before, 0.91 to 0.43 with the sweep, 0.97 (root)
  to 0.75 with the sails, nothing tuned; nearly constant 0.75 to 0.79 outboard
  of 66 in
- [ ] follow-up: the VariEze wing, sized with the entered line and without
  winglet loads, has RF 0.898 (section strength, root) and 0.152 (buckling of
  the spar cap at 3.0 m, yawing condition): size it again
- [x] side force of wing-tip fins no longer on the rear fuselage
- [ ] follow-up: side force and yawing moment of wing-tip fins at the spar
  frames with the lateral inertia of the fuselage masses
- [x] lift of the horizontal surface and wash of a canard in the wing cases
  (23.331(a), (c), 23.301(b); docs/PROJECT.md "Horizontal surface and wing").
  Starship wing against condition 4A now 0.65 to 0.75 (0.83 at the tip), shape unchanged, the
  canard of all examples gets more load
- [x] gusts at altitude: `max_operating_altitude_m`, density and
  compressibility at up to 20 000 ft (23.321(b)(1), (c), 23.333(c)(1))
- [ ] follow-up: the missing part of condition 4A (nearly constant factor):
  commuter-category gusts at VB, landing weight, Mach limit at altitude
- [x] VariEze sized again with winglet loads, canard wash and gusts at 20 000 ft
  (all RF >= 1, examples/varieze/SOURCES.md)
- [x] canard in rolling (23.349) and at landing (23.473) against 23.302:
  estimated for both examples, covered by the symmetric cases (0.78 to 0.87 and
  about 0.1 of them; docs/PROJECT.md); no check by the program
- [x] follow-up: more than two hinges per control surface (2026-12-16, below)
- [ ] follow-up: the discrete search of a web position can stop on a flat
  branch (test `main_spar_reaches_the_enumerated_optimum`: from 33 or 34 % to
  38 %, 0.5 % heavier than the optimum at 35 %; the test accepts that)
- [x] control-surface chord in metres at both ends (`chord_m`) and flaps
  nested under the wing (`nested`); before, only a constant percentage of the
  local chord (2026-12-15)
- [x] slotted flaps: lift and moment of the slot. Split airfoils
      (`fowler_flap`, lower side as the GA(W)-1 Fowler flaps of NASA CR-2443
      and CR-3687, NACA nose as the flaps of NACA Report 664, cove for the
      solver as the effective cove of CR-2833); the
      flap cases take effective angle and moment from the coupled polar
      (RustFoil 1db9bf5). Example `examples/legacy/LEGACY_PROJECT_FOWLER.json`
      (2026-12-22). Open: the coupled solution of RustFoil is sensitive to
      small contour changes; 10° and 30° deflection fail at most angles,
      real (recessed) coves at all
- [x] RustFoil 057aff5 (2026-12-27): turbulent closure aligned to measured lift
      through the stall; computed maximum lift 10 to 15 % lower than before
- [ ] RustFoil: GU25-5(11)8 loses its lift at about 6° with the aligned closure
      (Re 0.8 million); find the cause
- [x] (2026-12-27) Drag of the Legacy fitted to the measured cruise points of its
      handbook, second penalty on the induced drag
- [ ] Climb of the Legacy 13.6 m/s against 10 to 11 m/s published: losses of
      propeller and cooling at low speed
- [x] (2026-12-28) Drag penalty from measured points as a function of the program
      (`project drag-fit`, page "Flugleistungen"), all examples fitted;
      flat-rated engines (`power_lapse.flat_rated`)
- [ ] Nacelles in the computed drag (Starship: penalty 142 % contains them)
- [ ] VariEze geometry after NASA TP-2382 table I: root chord 1.058 m (entered
      0.981), tip 0.405 m (0.490), anhedral 4°, incidence +1.2 to −1.8°; changes
      loads and sizing
- [x] RustFoil c0f24b6 (2026-12-27): it names the method behind every point,
      so the second solution to recognise its simpler coupling is gone. Section
      values and maximum lift of the examples as before. Corrected on the way:
      the search for the first stall took a failed iteration for the stall
- [x] Fowler travel: the flap load of the extended cases goes to the wing
  at the flap leading edge in the extended position (lip − overlap of the
  split airfoil), the larger chord through the values of the split polar;
  example flap on tracks (2026-12-22). Open: drop below the wing,
  kinematics between the positions, extended flap in the stick model
- [ ] S2: close the gaps that matter (candidates: commuter category with VB
  gusts, engines and nacelles on the wing with thrust, torque and engine
  failure, forward wing in two sweep positions, third spar)
- [ ] S3: run again, stick model with tip sails and engines, smallest margins
  per component, short verdict on the format

## Fixed: mixed mode shapes of the sized VariEze (found and fixed 2026-12-15)

`project modes` on the sized `examples/varieze` listed a rigid lateral
translation at 17.4 Hz. Neither the mass matrix nor the frequencies were
wrong: the eigen solver library treats all roots below 1e-9 of the largest
root as rigid-body motions and mixes their shapes; the lighter
lay-ups raised the largest root far enough to include the modes up to
17.4 Hz. The model separated this group again until the library was fixed.

- [x] workaround (`separate_near_zero_modes`) removed, pinned revision with the
  fix of the library (2026-12-17)
- [x] mode labels say "horizontal tail" for a surface with the canard role
  (2026-12-15: names by the role of the surface)

## GUI findings from the VariEze views (2026-12-15)

- [ ] `strength.margin = "mos"` of the project reaches the aircraft page but
  not the cross-section page of a generated deck, which still shows RF
- [ ] labels of the mass-case centres of gravity overlap in the three-view
- [ ] labels of the x grid and of neighbouring reference points overlap in
  the three-view of a long aircraft (Starship, 13 m)
- [x] canard still called "Höhenleitwerk" (navigation, component list, mode
  names), its elevator "Landeklappe" in the planform view (2026-12-15: all
  names from the role, `HorizontalSurfaceRole::label` and
  `control_surface_label`)

## Material data per condition (2026-12-16)

Decision of the user: the environment is no factor. A material has data
sets (`rt_dry`, `hot_wet`, `hot_dry`), zone and load choose; design
temperature of normal structure 75 to 80 °C, hot zones have their own set.

- [x] `conditions` on materials, `environments` in the project, envelope
      with the governing environment, optimizer, GUI and MCP display
- [x] Tested sets in the library: 8552/AS4 tape and plain weave (NCAMP),
      T700/#2510 tape and plain weave, 7781/#2510, wet lay-ups 7781 and 3K
      plain weave with MGS 418 (AGATE); HRH-10 hot/dry
- [x] Starship example evaluated at room temperature dry and 80 °C wet
- [x] PVC foam at 80 °C wet: **assumed** set (ratio of the H100 compressive
      modulus over temperature; strengths halved); no example uses it any more
- [ ] Measured shear data of PVC foam at 80 °C in place of that assumption
- [ ] Wet shear of HRH-10 (NCAMP core report; qualification announced
      2026-09-22, data still "upcoming" on 2026-12-20) in place of the
      assumption in the Starship example
- [x] VariEze, Legacy, VTAIL4: library materials with data sets, room
      temperature dry and 80 °C wet, sized again (2026-12-16), all feasible:
      Legacy 54.21 → 45.12 kg (honeycomb 48 and 32 kg/m³, user
      decision), VariEze 25.77 → 26.53 kg, VTAIL4 95.91 → 88.86 kg
      (SOURCES.md of the examples). VTAIL4 wing: two runs, 517 and 265 s
- [x] The three examples in carbon fabric, carbon UD and honeycomb with
      minimum face thicknesses 0.4 mm outside, 0.2 mm inside (decisions of
      the user), all feasible: Legacy 38.53 kg, VariEze 15.54 kg, VTAIL4
      57.13 kg; fixed on the way: the load-update repair added plies in
      every zone at once (VTAIL4 wing 32.6 instead of 22.0 kg)
- [x] Reinforcement beside the cockpit cutout: the carry-through between the
      spar frames is a structure range of its own in the three examples
      (Legacy 37.53 → 28.87 kg, VTAIL4 56.43 → 52.65 kg, VariEze
      15.43 → 15.41 kg). A doubler over part of the side-wall height
      would save less than 1 kg more in the Legacy; not planned
- [x] Optimized variant of the Starship in the same materials
      (`STARSHIP_OPTIMIZED_PROJECT.json`, 2026-12-16, sized again 2026-12-19): 398 kg with both halves and the pressure bulkheads, every RF at
      least 1
- [x] Cabin pressure (user decision 2026-12-16, replaces "no pressure
      loads"): Δp superposed on every fuselage case and 1.33 Δp alone
      (2 Δp ultimate), vessel formula between the pressure bulkheads, uneven
      strain of inner and outer plies, flat and domed bulkheads
      (docs/PROJECT.md "Cabin pressure"). Open: bending of the shell at
      frames, windows and doors, sections that are not round, floor of the
      carry-through, bulkheads as optimizer variables.
- [x] Optimizer reports the zone mass of the whole aircraft (both halves).
- [x] Optimizer: a carry-through floor named in the input follows its wing
      zone, and its strength is a constraint of the wing again when the
      carry-through has zones of its own (defects found with the Starship).
- [ ] Old DAT card format only as an import (user, 2026-12-27), after the
      definitions rounds and before the stringer package:
  - [ ] 1. GUI, CLI and MCP: import of an old deck, saving only as JSON; the
        raw text, the card list and the writing of decks go, the old input
        pages only display. A deck is one component, not an aircraft: the
        import gives a component document, no project
  - [ ] 2. Core: the project hands its data to the computation directly
        instead of writing and reading card text; the limits of the cards go
        (21 materials, blocks of 14 tail cases, field widths). Small rounding
        differences are accepted by the user; every larger one is explained
  - [ ] 3. The DAT writer goes. The reader stays: for the import and for the
        comparison of the computation with the old decks
- [ ] Idea (user, 2026-12-16): skin with stringers instead of a sandwich.
      Present: buckling of the skin bays, column buckling and crippling of a
      profile, smearing of a profile into a shell. Missing: stringer profile
      and pitch per zone as input, stringer with effective skin as a column
      between the ribs, both as optimizer variables.
      Method: equivalent plate of skin and stringers (A, B, D with the
      eccentricity, transverse shear) for global buckling with the present
      Ritz solver, which takes B already; skin bays, stringer walls and
      crippling stay local checks, since the smeared plate does not see them.
      Literature: Nemeth, NASA/TP-2011-216882 (equivalent-plate stiffnesses,
      survey); Collier, AIAA 93-1569 (stiffened composite panels, method
      behind ST-SIZE/HyperSizer); Jaunky, Knight, Ambur, NASA TM-110162
      (plain smearing can overestimate the buckling load, correction for the
      skin-stiffener interaction).
- [ ] Beaded webs (user, 2026-12-26), part of the stringer package above. NOT
      started; the package waits for the user's word. Vertical beads divide a
      solid web into narrow bays instead of a core. Own construction of a web
      with pitch, depth and width of the bead as input. Checks: buckling
      between the beads, buckling of the whole web across the beads (smeared
      stiffness, same method as the stringers), strength. Limits to name: run-out
      before the caps, flat places for fittings and hinges, hardly any axial
      stiffness along the spar. Then the optimizer chooses per web between
      solid, core and beads.
- [x] Optimizer: a core may also be ADDED to a solid zone, only as an option
      per zone (`optimizer.core_allowed_zones`, `--allow-core`, tick in the
      GUI), OFF by default (user, 2026-12-26): a solid zone is often solid on
      purpose. The report names every zone that got a core.
- [x] Checks corrected and the examples sized again (2026-12-27): web buckling
      as flat plates, loads between the contour ends, panels whose series does
      not converge count with a value from below, wrinkling by direction. Mass
      of both halves: Legacy 51.16 kg, VariEze 28.30 kg, VTAIL4 95.66 kg,
      Starship optimized 489.2 kg (508.5 kg with the pressure bulkheads), every
      RF at least 1. Solid webs that buckled got a core.
- [ ] Optimizer reports "converged" although trades over several plies still
      save mass (found by hand: Legacy 0.4 kg, VariEze 0.08 kg); a wing box
      skin that is also the floor of the carry-through is sized with the
      carry-through as entered (cost 1.7 kg in the Legacy)
- [ ] Optimizer: a component whose plies are all fixed is not optimized, also
      not from the generic start; `--apply` for one component is refused while
      another one is insufficient
- [x] (2026-12-28) Fast search as default: a model proposes many steps at a time,
      pairs clearly outside the constraints are not evaluated
      (`optimizer.confirm_all_neighbours` evaluates them all); 1.2 to 3.6 times
      less CPU, never heavier
- [x] (2026-12-28) Whole Starship wing (110 variables): 302 s for the whole
      command on a free machine with 8 threads (before 1547 s, loaded machine),
      2569 evaluations
- [x] (2026-12-28) Examples sized again with it, both halves: Legacy 51.0 kg,
      VariEze 28.3 kg, VTAIL4 94.2 kg, Starship optimized 476.2 kg (495.5 kg with
      the pressure bulkheads), every RF at least 1
- [ ] VTAIL4: the window post at x = 3.06 m (5 kN) is in no reserve factor
- [ ] Elastic modes quoted in the SOURCES of VTAIL4 and VariEze are of earlier
      lay-ups (first wing bending of VTAIL4 now 7.2 Hz)
- [x] Optimizer: from an infeasible start the continuous stage could end
      after one iteration and leave a heavy design; it starts again from the
      first feasible design by itself (2026-12-17; helps little)
- [x] Optimizer: trades (skin ply against web plies or another core) and
      shortcuts of the discrete search, a quarter to a third less run time
      (2026-12-17)
- **Aerodynamic baseline of projects: vortex lattice with several rows**
  (decision of the user 2026-12-19; plain decks keep Multhopp):
  - [x] kernel `aero/lattice.rs`: rows along the chord, hinge line, camber
        as box angles, section lift slope, Prandtl-Glauert; checked against
        Warren 12 and thin-airfoil theory (2026-12-19)
  - [x] `project/airplane_lattice.rs`: wing, tail / canard / V-tail and tip
        fins in one system (2026-12-19). Not used for loads yet
  - [x] project loads from it, coefficients: lift slopes, aerodynamic
        centre, wash, neutral point; the examples are sized again (2026-12-19)
  - [x] Mach number: the gust loads already have altitude and Mach number
        (`gust_air`); its slope ratio agrees with the lattice within 1 % up
        to M = 0.5 on all four examples, so the formula stays (2026-12-19)
  - [x] place of the load along the chord as moments without a force
        (`LiftPlacement`, wing and horizontal surface; not the antisymmetric
        part of a V-tail, not the fin): the decks put it at the entered
        chord fraction; the lattice gives 28 to 30 % on the strake of the
        Starship (mean 82 mm aft), else up to 18 mm forward: torsion only
  - The span distribution stays as it is (`sweep.rs`, `canard.rs`,
        `tip_fins.rs`): at equal load the root bending moment of the several
        rows differs by less than 1 % from incidence and by up to 3 % for the
        share of a control surface, the outer wing is up to 4 % lighter
        from incidence (measured 2026-12-19)
  - [x] shift of the neutral point by the fuselage (`fuselage_moment.rs`,
        Multhopp with the wash of the lattice): 12.2 / 3.5 / 5.3 / 2.7 % MAC
        for Legacy / V-tail / VariEze / Starship instead of 5 % estimated
  - [x] GUI page "Aero panels": lattice from above with Δcp per degree, load
        across the span, values of a clicked strip, number of strips and rows
        as input `aerodynamics.lattice` (2026-12-19)
  - [x] fuselage in the lattice as slender body with interference tube and
        images (method and input of `rust-fea`), drawn on the GUI page
        (2026-12-19)
  - [ ] nacelles and propellers (not contained)
  - [x] `aero/polar/`: section polar and plain flap with hinge moment from
        the contour, first with NeuralFoil (`bora-foil`), since 2026-12-20
        with RustFoil of the user (pinned revision), held against
        NACA Report 824 and ARR L5F06 (decision of the user 2026-12-19).
        Exchangeable: a solver implements `SectionSolver`, `polar::solver()`
        is the only switch point
  - [x] `mulabit project sections [--apply]`: lift slope, moment and moment of
        the control surfaces from the contour, entered on demand (2026-12-20).
        The moment of the control surfaces was entered 5 to 60 % too high; on
        the Legacy that was on the unsafe side (relief by the flap turned up)
  - [ ] button for it in the GUI, MCP tool
  - [x] airfoils once by name, stations with thickness on the surfaces; GUI page
        "Airfoils" with the polars (2026-12-20)
  - [ ] the same for the other repeated input (asked by the user 2026-12-20):
    - [x] spar lines once (`box_layout`), straight in the planform between
          their kinks, `webs` and `partition` generated (2026-12-20; Starship
          wing: 4 to 6 points in place of 34 repeated groups, 1800 lines less)
    - [x] minimum lay-up as plies of the stack the optimizer leaves alone
          (`fixed`) in place of the `minimum` rules of the zones (idea of the
          user); core: one smallest thickness for the project (3 mm)
          (2026-12-20)
    - [x] adhesive of the core as a film inside the core surface (idea of the
          user; assumption 150 g/m² a side), and a solid laminate tried for
          every sandwich zone: the lighter one that holds is taken
          (2026-12-20)
    - [x] contour of the control surfaces once in `airfoils`, hinge spar by one
      value (`section`)
    - [x] fuselage longerons by two widths (`longerons`) in place of steps
    - [ ] Ritz series of very wide fuselage skins (Starship carry-through, 3 m)
      does not converge: RF 1.24 or 1.56 for the same loads, depending on how the
      contour is divided. Not governing there; flagged as not converged
  - next steps of the aerodynamics (decision of the user 2026-12-20), in this
    order, written new from the literature:
    - [x] 1. coupling of the lattice with the section polars: every strip gets
          an additional angle until lattice and lift curve give the same lift
          (`aero/strip_polars.rs`, 2026-12-20). In the straight part of the
          curves it changes nothing, so the load cases keep the linear lattice
    - [x] 2. maximum lift and the place of the first stall, beside the entered
          `cl_max_clean` and `cl_min`: `mulabit project stall` (2026-12-20)
      - [x] show it in the GUI (lift coefficient along the span)
      - [ ] with flaps (`cl_max_flaps`): needs the coupled multi-element
            solution of RustFoil for slotted flaps
      - [ ] lift of inverted NLF(1)-0215F ends at c_l 0.26 to 0.46 in
            RustFoil; hold it against NASA TP-1865
    - [x] 3. stability derivatives from the lattice: sideslip, roll, pitch,
          yaw, control surfaces (`mulabit project stability`, 2026-12-20);
          centre-line fin in the lattice for antisymmetric flow
      - [ ] instead of the single formulas of the roll and yaw loads. The
            fuselage in sideslip, potential flow, is 0.6 to 1.6 times the
            empirical values (Perkins and Hage, Raymer), within their scatter
      - [ ] fin mirrored in the fuselage under it (end plate); ruddervator in
            both motions
    - [x] 4. flight modes of the rigid aircraft (short period, phugoid, Dutch
          roll, roll, spiral) with the masses and inertias of the stick model
          (`mulabit project stability`, 2026-12-20); drag polar as input
      - [x] drag polar computed from the parts (induced, sections, fuselage),
            entered `aerodynamics.drag` first (2026-12-20)
      - [x] empirical drag penalty for what is not computed
            (`aerodynamics.drag_penalty`: share of the parasite drag, landing
            gear and other drag area), editable on the page
            "Flugleistungen"; examples with assumed values
      - [ ] trimmed load of the horizontal surface in the drag
      - [x] performance of a propeller airplane (`mulabit project performance`,
            GUI page "Flugleistungen", 2026-12-20): power over speed and
            altitude, climb, ceiling, Breguet range and endurance; flight
            modes at the cruise altitude
      - [x] fuel reserve, take-off and landing distance
            (`performance.reserve_min`, `performance.runway`, 2026-12-26)
      - [x] propeller by blade elements and momentum theory, fixed pitch or
            constant speed (`performance.propeller`, 2026-12-26), checked
            against NACA Report 640
      - [ ] propeller: compressibility of the blade tips, 3 and 4 blades and
            the static thrust against more measurements
      - [ ] landing-gear drag from its parts (NACA Report 485 tables);
            take-off flaps; Reynolds number with the speed; MCP tool
      - [ ] damping of the Dutch roll by friction and cross flow of fin and
            fuselage
  - checks of RustFoil: second check (2026-12-19): good on the NACA sections
        and the plain flap, not yet on sharp trailing edges and on sections
        loaded aft (GA(W)-1, GU25-5(11)8). Third check (2026-12-20, 0c7203d
        with Newton coupling): all solved, taken over in place of `bora-foil`.
        Fourth check (2026-12-20, 45af0de): a polar up to 20 deg takes 1 to 8 s
        instead of 60 to 130 s; section values of the examples within 2 %. The
        maximum lift at Re 6e6 is too high: NACA 0012 1.74 (measured 1.61,
        NASA TM 4074), and read from the charts of NACA Report 824 2412 1.84
        (1.66), 4412 1.90 (1.67), 4415 1.87 (1.57), 0009 1.65 (1.32). A maximum
        lift computed from it is an upper estimate, entered values keep
        precedence
        Its silent return to the simpler coupling is recognised in
        `polar/panel.rs`; a field in its result would save that
  - [ ] before the next release: deploy key of the private repository
        `rustfoil` in the workflow, beside the one of `rust-fea`
  - [x] control-surface loads from the rows behind the hinge line compared
        with the thin-airfoil loads (2026-12-19, up to 24 rows): the method
        stays. By deflection the lattice gives 5 to 15 % less load (Starship
        flaps 30 %) further aft (0.28 to 0.30 instead of 0.25 of the surface
        chord): nearly the same hinge moment. By incidence 0 to 25 % less load
        on the wing, up to 75 % less on aft tails, at 0.36 of the chord.
  - [ ] load of the camber on the surface at zero lift: not contained today,
        counts for sections loaded aft; with the section solver
- [x] Large files split by subject (2026-12-26): `project/model/`,
      `project/modes/`, `project/buckling/`, `project/regulation/`;
      `modes/stick.rs` and `buckling/mod.rs` still have over 2000 lines
- [x] Optimizer: for the Legacy wing with the flap turned up it thickened the
      nose skin (+3.2 kg per half) and left the UD of the cap alone. Causes:
      steps cut down to nothing, added plies that fail at once, gradients
      over a whole ply. Fixed 2026-12-19, interior point is the default
      (docs/OPTIMIZER.md "Subproblem")
- [x] Optimizer: the continuous stage stands still on the wings (the dual
      MMA subproblem is not solved with many active taper rules); option
      `subproblem: "interior_point"` (CLI, GUI checkbox), default unchanged
      (2026-12-18, decision of the user; Legacy wing from a thin start
      18.7 -> 11.3 kg, examples and Starship without gain)
- [x] Optimizer: own iteration limit of the discrete search,
      `max_search_iterations` = 100 (2026-12-18)
- [ ] Optimizer: V-tail wing 22.9 kg from the example, 20.4 kg from a thin
      start; find what holds it. Check whether the restart with the
      strongest core and the trades still pay off. Same fix in rust-fea
- [ ] Old optimizer state (before 2026-12-17) failed at the end of the
      Starship run with moving webs: "steps[6]: cannot be written as a
      card: the card reads 12 of its 13 lines"; check with the current one
- [x] Optimizer: convergence criterion, iteration limit for both stages,
      message at a limit and the question whether to go on (2026-12-17,
      decision of the user; `optimizer::resume`)
- [x] Optimizer: start from a generic lay-up instead of the entered one
      (decision of the user 2026-12-20). From a design that is far too thin in
      one zone it thickens the neighbours: Starship wing after the change of its
      structure 254 kg per half and infeasible, 131 kg from a start by hand, 150 kg
      from the generic one (`optimizer.start`, docs/OPTIMIZER.md)
- [x] Optimizer: only the panels of the changed zone are solved, the others follow
      their loads; a component or the construction of a zone can be held
      (2026-12-20, docs/OPTIMIZER.md)
- [x] Optimizer faster: sensitivities reused after a rejected step,
      neighbours in predicted order eight at a time, governing constraints
      once at the end, 8 designs in parallel. Starship 2150 → 645 s, wing
      640 → 327 s, canard 409 → 152 s, feasible (2026-12-23,
      docs/OPTIMIZER.md)
- [x] Shear-centre line: knots from the geometry (planform, spar lines), not
      from the computed sections, so a ply in the lay-up does not move them;
      warning where the shear centre steps by more than 5 % of the chord
      (2026-12-26, docs/PROJECT.md)
- [ ] Review of 2026-12-26 (read only, every finding checked by a second
      reader), confirmed:
  - [x] fuselage: the tail cases are chosen for any weight of the line masses;
        gust cases of the tail carry the load factor of the gust, not n = 1
  - [x] wing: gust cases with flaps extended at VF (CS 23.345(a)(2))
  - [x] planform tables: order, sign and count of the rows are validated
  - [x] tests with an independent value: membrane loads of the ply check,
        sandwich modes of a panel, mass balance of control surfaces, aileron
        and flap load cases, pressure bulkheads, sections of control surfaces,
        range and endurance, `project sections --apply`
  - [x] found by these tests: torsion of the control surfaces entered the
        section with the wrong sign, the radius of the cabin was too small
        between two contour points, faces of different stiffness were mixed in
        the wrinkling and dimpling checks
  - [x] tests: sill longerons with a profile, tip deflection
  - [x] refactoring without a change of results: one lookup of the parts of a
        component instead of eleven, the fuselage part of `generate_cs23`,
        files above 3000 lines, four unused public items
- [x] Wet zones: a compartment between two lines is declared a tank; volume,
      capacity and ballast follow from a volume use, e.g. 80 % (decision of the
      user 2026-12-20)
- [ ] Optimizer: move the frames with the spars, or keep the spars within
      the tolerance of their frames
- [ ] Editing of data sets and environments in the GUI
- [x] Editing of the lay-up in the GUI: stacks and spar cap thickness per
      zone, undo, computation of the changed project in the background
      (2026-12-17, decision of the user; `project::layup_edit`)
- [x] Editing of the geometry in the GUI: planform stations, webs, ribs,
      frames, cutouts; the values appear only after a click on the element
      (2026-12-17, decision of the user; `project::geometry_edit`)
- [x] Geometry editor: control surfaces and their supports, fuselage
      outline; attachment frames, ranges and hinge ribs follow (2026-12-17)
- [x] Geometry editor: dragging in the drawing, dimensions that drive the
      geometry (click, enter a length), cross section of the fuselage per
      station with grips and shape factors per station (2026-12-22, decision
      of the user; `project::geometry_drag`)
- [x] Geometry editor: editable tables of the planform stations, of the
      fuselage outline (the cowling too) and of the frames; adding and
      removing rows (2026-12-22, decision of the user;
      `project::geometry_rows`)
- [ ] Geometry editor: cowling in the fuselage drawing (today in the tables
      and the cross section only); adding cutouts
- [ ] Lay-up editor: structural mass of the component next to the areal mass
      of the zone (the zone areas are known to the optimizer only)
- [ ] Optimizer: search again if another environment governs after the
      search (today it only repairs)
- [ ] The schema of the run document lists fields as required that are
      optional (`slipstream`); Legacy output fails it
- [x] Damage tolerance as a substantiation of its own (decision of the
      user): no-growth strain at limit load, 3000 µm/m for carbon, zones
      marked `pse` only
- [x] Wing box skins and main spar webs of Legacy, VariEze and VTAIL4 marked
      PSE (carbon since 2026-12-16); for glass there is still no no-growth
      strain
- [ ] No-growth strain from tests with damage, per condition; residual
      strength with large damage; bonded joints

## Starship: one model (2026-12-16)

Decision of the user: the documents behind the detailed model are publicly
accessible, evaluated dimensions and lay-ups may be published.

- [x] `examples/starship` is now the detailed model (plan form with strake,
      measured depths, lay-ups of the manual); the rough one is gone
- [x] CG of the wing structure from its lay-ups: the constant 42 % of the
      chord had put two loadings ahead of the forward limit
- [x] More than two supports per control surface and tracks (2026-12-16):
      force method with the compliance and the deflection of the parent from
      the stick model, fitting stiffness as input (docs/PROJECT.md "More than
      two supports"; `control/supports.rs`, `control/parent.rs`,
      `control/system.rs`). Starship: flap divided at BL 139 on tracks,
      elevon, elevator and rudder on three hinges
- [ ] Supports, open: stiffness values of real fittings; flaps extended
      (force along the track, surface turned out of the chord plane)
- [x] List of tanks with walls and capacity (2026-12-20)
- [ ] Enter the CG limits over the mass

## Definitions once, assigned by drop-down (decided 2026-12-26)

Order as agreed; existing projects keep running unchanged.

- [x] 1. (2026-12-27) One manager for named definitions, first stacks and airfoils: new,
      copy, rename (references follow), delete (only if unused), "used by".
      Includes: airfoil deletion must see control-surface sections and Fowler
      flaps; the shared-stack warning must see pressure bulkheads, window
      posts and cap flanges; library import while an optimizer result is open.
- [x] 2. (2026-12-27) Named fuselage cross sections, assigned to stations by drop-down and
      scaled there; own numbers per station stay possible.
      DECIDED by the user (2026-12-26): a change (dragging or typing a
      dimension) at a station whose section is used elsewhere too opens a
      dialog: "for all n stations" (edits the shared section), "only here"
      (clones the section, assigns the clone to this station, applies the
      change there; one undo step) or cancel. The dialog comes when the
      mouse is released, not during dragging; no dialog if only this station
      uses the section. The answer holds while the same station stays
      selected. The scale of a station is changed only in its own field. The
      same rule holds for the other named definitions (stacks, profiles).
- [x] 3. (2026-12-28, caps and frames; no ribs until there is a rib check)
      Named profiles for frames, ribs and caps (section and lay-up).
      DECIDED (2026-12-26): caps of the sill longerons first (already
      computed with); frame profiles only together with ring mass and a
      simple stiffness check (is the frame stiff enough to support the skin
      against buckling; constant to be checked at the source first); no rib
      profiles until there is a rib check.
- [x] 4. (2026-12-27) Drop-downs for existing references: control-surface airfoil, pressure
      bulkhead, window posts, purpose of a frame.
- [x] 4a. (2026-12-27) The limits of the structure ranges follow a spar attachment that is
      moved to another frame; before, the project stayed invalid until they were
      changed in the file
- [x] 5. (2026-12-28) Input of masses, mass cases, speeds and load cases in the GUI; new
      project, "save as".
- [ ] Small things from the reviews: diagnostics button covers the unit switch at
      1100 px; no hint before VC or VF is deleted when performance or section
      values read them; core messages German in the English GUI; the cg of a new
      project can leave its limits (reported as info only)
