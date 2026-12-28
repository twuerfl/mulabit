//! Headless smoke test: draw the complete user interface without a window
//! via `egui::Context::run_ui` (all navigation targets, with computation and
//! reference listing). Checks "no panic" and that the computation arrives.

use mulabit_gui::app::{CalcStatus, MulabitApp, Nav};
use mulabit_gui::deck::Group;
use mulabit_gui::units::UnitSystem;
use mulabit_gui::views::aero_panels::Selection;
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// Logical screen size of the test frames [pt].
const SCREEN_SIZE: egui::Vec2 = egui::vec2(1280.0, 820.0);

/// Maximum wait for a background computation.
const COMPUTE_TIMEOUT: Duration = Duration::from_secs(20);

mod common;

/// Workspace root (`mulabit/`); the public example decks live below it.
fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Directory containing the workspace: the proprietary regression decks of
/// `fixtures/gui_smoke_inputs.txt` are given relative to it.
fn repo() -> PathBuf {
    workspace().join("..")
}

/// Proprietary smoke inputs of one kind (`views <deck>` or
/// `reference <deck> <listing> <minimum cases>`), fields after the kind;
/// empty without the proprietary fixtures (the public decks still run).
fn proprietary_inputs(kind: &str) -> Vec<Vec<String>> {
    common::fixtures::fixture_list("gui_smoke_inputs.txt")
        .iter()
        .filter_map(|line| {
            let mut fields = line.split_whitespace();
            (fields.next() == Some(kind)).then(|| fields.map(String::from).collect())
        })
        .collect()
}

fn frame(ctx: &egui::Context, app: &mut MulabitApp) {
    frame_at(ctx, app, None, false);
}

/// One frame, optionally with the pointer at `pos` (hover) and a click.
fn frame_at(ctx: &egui::Context, app: &mut MulabitApp, pos: Option<egui::Pos2>, click: bool) {
    let mut events = Vec::new();
    if let Some(pointer) = pos {
        events.push(egui::Event::PointerMoved(pointer));
        if click {
            for pressed in [true, false] {
                events.push(egui::Event::PointerButton {
                    pos: pointer,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Default::default(),
                });
            }
        }
    }
    let input = egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, SCREEN_SIZE)),
        events,
        ..Default::default()
    };
    // the deltas are not rendered; clear them (epaint asserts otherwise in
    // debug builds)
    ctx.run_ui(input, |ui| app.draw(ui)).textures_delta.clear();
}

fn wait_for_computation(ctx: &egui::Context, app: &mut MulabitApp) {
    let start = Instant::now();
    loop {
        frame(ctx, app);
        if matches!(
            app.calc_status,
            CalcStatus::Ok { .. } | CalcStatus::Error(_)
        ) {
            break;
        }
        assert!(start.elapsed() < COMPUTE_TIMEOUT, "Rechnung kommt nicht an");
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// Load cases of the public example deck `LEGACY.DAT`.
const LEGACY_CASES: usize = 21;

/// Public decks loaded by the smoke test (workspace-relative): wing with
/// structure, tail; the proprietary regression decks are added from
/// `fixtures/gui_smoke_inputs.txt` when available.
const PUBLIC_INPUTS: [&str; 2] = [
    "examples/legacy/LEGACY.DAT",
    "examples/legacy/LEGACY_HLW.DAT",
];

/// All decks of the smoke test (absolute paths).
fn inputs() -> Vec<PathBuf> {
    let mut inputs: Vec<PathBuf> = PUBLIC_INPUTS.iter().map(|p| workspace().join(p)).collect();
    inputs.extend(
        proprietary_inputs("views")
            .iter()
            .map(|fields| repo().join(&fields[0])),
    );
    inputs
}

/// Every view that draws something; each one is rendered once per input.
const DRAWING_NAVS: [Nav; 13] = [
    Nav::Planform,
    Nav::CrossSection,
    Nav::Materials,
    Nav::Aerodynamics,
    Nav::Masses,
    Nav::VnDiagram,
    Nav::CardList,
    Nav::Overview,
    Nav::Distributions,
    Nav::SectionLoads,
    Nav::LoadCaseTables,
    Nav::Comparison,
    Nav::Parameters,
];

/// Every view for each of the four inputs, light and dark, with hover and
/// click at several positions and with selections set: no panic.
#[test]
fn every_view_every_input_headless() {
    use mulabit_gui::views::{cross_section::SectionKey, planform::PlanformKey};
    for input in inputs() {
        let ctx = egui::Context::default();
        let mut app = MulabitApp::default();
        app.open_path(&input);
        assert!(!app.document.text.is_empty(), "{}", input.display());
        wait_for_computation(&ctx, &mut app);
        for dark in [false, true] {
            ctx.set_visuals(if dark {
                egui::Visuals::dark()
            } else {
                egui::Visuals::light()
            });
            for &nav in &DRAWING_NAVS {
                app.persistent.nav = nav;
                frame(&ctx, &mut app);
                for (x, y) in [(600.0, 400.0), (400.0, 300.0), (900.0, 500.0)] {
                    frame_at(&ctx, &mut app, Some(egui::pos2(x, y)), false);
                    frame_at(&ctx, &mut app, Some(egui::pos2(x, y)), true);
                }
            }
            app.view_state.planform_selection = Some(PlanformKey::StrtStation(0));
            app.view_state.section_selection = Some(SectionKey::Shell(0));
            app.view_state.section_thickness_exaggeration = 10.0;
            app.view_state.material_selection = Some(1);
            app.view_state.aero_selection = Some(1);
            app.view_state.ball_selection = Some(0);
            app.view_state.vn_selection = Some(2);
            app.view_state.show_raw_text_panel = true;
            app.view_state.scroll_to_selection = true;
            for &nav in &DRAWING_NAVS {
                app.persistent.nav = nav;
                frame(&ctx, &mut app);
            }
            app.view_state.show_raw_text_panel = false;
        }
        // step through the stations of the cross-section preview
        app.persistent.nav = Nav::CrossSection;
        for station in app.input.structure.stations() {
            let y = station.y_m;
            app.view_state.section_y_m = y;
            frame(&ctx, &mut app);
        }
    }
}

/// Every view with a reference listing loaded: the public example and the
/// proprietary reference decks of `fixtures/gui_smoke_inputs.txt`. The
/// example's reference listing is not public: without it the example
/// renders without a listing.
#[test]
fn all_views_render_headless() {
    let mut cases = vec![(
        workspace().join("examples/legacy/LEGACY.DAT"),
        common::fixtures::workspace_file("examples/legacy/LEGACY.L"),
        LEGACY_CASES,
    )];
    for fields in proprietary_inputs("reference") {
        cases.push((
            repo().join(&fields[0]),
            Some(repo().join(&fields[1])),
            fields[2].parse().unwrap(),
        ));
    }
    for (deck, listing, minimum_cases) in cases {
        render_all_views(&deck, listing.as_deref(), minimum_cases);
    }
}

fn render_all_views(
    deck: &std::path::Path,
    listing: Option<&std::path::Path>,
    minimum_cases: usize,
) {
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    app.open_path(deck);
    if let Some(listing) = listing {
        app.load_reference(listing);
    }
    let start = Instant::now();
    loop {
        frame(&ctx, &mut app);
        if matches!(
            app.calc_status,
            CalcStatus::Ok { .. } | CalcStatus::Error(_)
        ) {
            break;
        }
        assert!(start.elapsed() < COMPUTE_TIMEOUT, "Rechnung kommt nicht an");
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(
        matches!(app.calc_status, CalcStatus::Ok { case_count: cases, .. } if cases >= minimum_cases),
        "{}: {:?}",
        deck.display(),
        app.calc_status
    );
    let mut navs = vec![
        Nav::RawText,
        Nav::Overview,
        Nav::SectionLoads,
        Nav::LoadCaseTables,
        Nav::Comparison,
        Nav::Planform,
        Nav::CrossSection,
    ];
    navs.extend(Group::ALL.iter().map(|&group| Nav::InputGroup(group)));
    for units in [UnitSystem::Original, UnitSystem::Si] {
        app.persistent.units = units;
        for &nav in &navs {
            app.persistent.nav = nav;
            frame(&ctx, &mut app);
            frame(&ctx, &mut app);
        }
    }
    // jump to a line in the raw text
    app.pending_jump_line = Some(40);
    app.persistent.nav = Nav::RawText;
    frame(&ctx, &mut app);
    assert!(app.pending_jump_line.is_none());
    // edit -> debounce -> new computation
    app.document.text.push_str("C neu\n");
    app.on_edit();
    assert!(app.document.dirty);
    std::thread::sleep(mulabit_gui::app::DEBOUNCE + Duration::from_millis(20));
    frame(&ctx, &mut app);
    assert!(matches!(
        app.calc_status,
        CalcStatus::Running | CalcStatus::Ok { .. }
    ));
}

/// Fuselage-only decks (RULA/RUMP): the navigation starts on the fuselage
/// page, every view draws with hover/click, the cross-section shows the
/// RUMP stations (both runs) and the section loads the RULA cases.
#[test]
fn fuselage_decks_headless() {
    use mulabit_gui::views::fuselage::FuselageKey;
    for deck in [
        "examples/legacy/LEGACY_RUMPF.DAT",
        "examples/legacy/LEGACY_RUMPF_VORN.DAT",
    ] {
        let ctx = egui::Context::default();
        let mut app = MulabitApp::default();
        app.persistent.nav = Nav::Planform;
        app.open_path(&workspace().join(deck));
        assert_eq!(app.persistent.nav, Nav::Fuselage, "{deck}");
        wait_for_computation(&ctx, &mut app);
        assert!(!app.rula_cards.is_empty() && !app.rump_results.is_empty());
        assert_eq!(app.fuselage_cases.len(), 2 * app.rula_cards.len());
        // the cross-section starts at the first RUMP card
        assert!(app.view_state.section_fuselage);
        assert_eq!(app.view_state.section_y_m, app.rump_results[0].card.x_m);
        let mut navs = DRAWING_NAVS.to_vec();
        navs.push(Nav::Fuselage);
        for dark in [false, true] {
            ctx.set_visuals(if dark {
                egui::Visuals::dark()
            } else {
                egui::Visuals::light()
            });
            for &nav in &navs {
                app.persistent.nav = nav;
                frame(&ctx, &mut app);
                for (x, y) in [(600.0, 400.0), (400.0, 300.0), (900.0, 500.0)] {
                    frame_at(&ctx, &mut app, Some(egui::pos2(x, y)), false);
                    frame_at(&ctx, &mut app, Some(egui::pos2(x, y)), true);
                }
            }
        }
        app.persistent.nav = Nav::Fuselage;
        for key in [
            FuselageKey::Station(1),
            FuselageKey::Rump(0),
            FuselageKey::LoadPoint {
                card: 1,
                horizontal: true,
            },
        ] {
            app.view_state.fuselage_selection = Some(key);
            app.view_state.fuselage_case = app.rula_cards.len() - 1;
            frame(&ctx, &mut app);
        }
        // every RUMP card, both runs, in the cross-section
        for k in 0..app.rump_results.len() {
            mulabit_gui::views::fuselage::open_cross_section(&mut app, k);
            assert_eq!(app.persistent.nav, Nav::CrossSection);
            for vertical in [false, true] {
                app.view_state.section_fuselage_vertical = vertical;
                frame(&ctx, &mut app);
            }
        }
    }
}

/// Component after component and project after project without waiting for
/// the computation: the views must not draw the new input with the results
/// of the previous deck (planform of another wing: negative chord).
#[test]
fn switching_decks_draws_no_old_results() {
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    for project in [
        "examples/legacy/LEGACY_PROJECT.json",
        "examples/varieze/VARIEZE_PROJECT.json",
    ] {
        app.open_project(&workspace().join(project));
        let decks = app.project.as_ref().unwrap().built.decks.len();
        for from in 0..decks {
            for to in 0..decks {
                app.open_project_deck(from);
                wait_for_computation(&ctx, &mut app);
                app.open_project_deck(to);
                assert!(app.core_planform.is_none() && app.sections.is_empty());
                for nav in DRAWING_NAVS {
                    app.persistent.nav = nav;
                    frame(&ctx, &mut app);
                }
            }
        }
    }
}

/// Stations beyond the tip of the last computed planform (text edited, not
/// yet recomputed): drawing must not panic.
#[test]
fn edited_station_beyond_the_tip() {
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    app.open_project(&workspace().join("examples/varieze/VARIEZE_PROJECT.json"));
    let decks = app.project.as_ref().unwrap().built.decks.len();
    let mut beyond_tip = 0;
    for from in 0..decks {
        app.open_project_deck(from);
        wait_for_computation(&ctx, &mut app);
        let before = app.core_planform.clone();
        for to in 0..decks {
            app.open_project_deck(to);
            app.core_planform = before.clone();
            let Some(planform) = app.planform() else {
                continue;
            };
            let stations = app.input.structure.stations();
            beyond_tip += usize::from(stations.iter().any(|s| planform.chord_m(s.y_m) < 0.0));
            app.persistent.nav = Nav::Planform;
            frame(&ctx, &mut app);
        }
    }
    assert!(beyond_tip > 0, "no pair of decks tests the case");
}

/// Canopy and window rows: the fuselage page and the cross-section mark the
/// opening exactly where the section is analysed as open.
#[test]
fn cutouts_are_shown() {
    use mulabit_gui::section::{CoreSource, SectionSource};
    use mulabit_gui::views::fuselage::{open_cross_section, SectionType};
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    let mut seen = Vec::new();
    for project in [
        "examples/legacy/LEGACY_PROJECT.json",
        "examples/vtail4/VTAIL4_PROJECT.json",
    ] {
        app.open_project(&workspace().join(project));
        for deck in 0..app.project.as_ref().unwrap().built.decks.len() {
            app.open_project_deck(deck);
            if app.persistent.nav != Nav::Fuselage {
                continue;
            }
            wait_for_computation(&ctx, &mut app);
            frame(&ctx, &mut app);
            for k in 0..app.rump_results.len() {
                let kind = SectionType::of(&app.rump_results[k]);
                seen.push(kind);
                let x = app.rump_results[k].card.x_m;
                let station = app
                    .sections
                    .iter()
                    .find(|s| (s.card_value_m - x).abs() < 1e-6)
                    .unwrap();
                let source = CoreSource {
                    station,
                    state: &app.input.structure.final_state,
                };
                let open = source.build(x, 0.0, 1.0).unwrap().open_contour();
                assert_eq!(open.is_empty(), kind == SectionType::Closed, "x = {x}");
                open_cross_section(&mut app, k);
                frame(&ctx, &mut app);
            }
        }
    }
    for kind in [
        SectionType::Closed,
        SectionType::Open,
        SectionType::WindowRow,
    ] {
        assert!(seen.contains(&kind), "{kind:?}");
    }
}

/// The Legacy project: three-view, V-n and every control-surface view
/// (each load case selected once, both themes); also a stale surface
/// index (persisted navigation of another project) must not panic.
#[test]
fn project_views_render_headless() {
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    app.open_project(&workspace().join("examples/legacy/LEGACY_PROJECT.json"));
    let surfaces = app.project.as_ref().unwrap().built.surfaces.len();
    assert_eq!(surfaces, 4);
    for dark in [false, true] {
        ctx.set_visuals(if dark {
            egui::Visuals::dark()
        } else {
            egui::Visuals::light()
        });
        for nav in [
            Nav::Aircraft,
            Nav::ProjectVn,
            Nav::AeroPanels,
            Nav::Definitions,
        ] {
            app.persistent.nav = nav;
            frame(&ctx, &mut app);
        }
        for index in 0..=surfaces {
            app.persistent.nav = Nav::ControlSurface(index);
            let cases = app
                .project
                .as_ref()
                .unwrap()
                .built
                .surfaces
                .get(index)
                .map_or(1, |s| s.cases.len());
            for case in 0..cases {
                app.view_state.control_surface_case = case;
                app.view_state.scroll_to_selection = true;
                frame(&ctx, &mut app);
            }
        }
    }
}

/// Airfoils: the polars of a station without and with a deflected flap
/// (computed on request, drawn), a station number beyond the list; a NACA
/// section added to the project.
#[test]
fn airfoils_render() {
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    app.open_project(&workspace().join("examples/vtail4/VTAIL4_PROJECT.json"));
    app.persistent.nav = Nav::Airfoils;
    for (station, deflection_deg) in [(0, 0.0), (1, 5.0), (1000, 0.0)] {
        app.airfoils.station = station;
        app.airfoils.deflection_deg = deflection_deg;
        app.airfoils.compute = true;
        frame(&ctx, &mut app);
        assert!(!app.airfoils.compute, "the request is taken");
    }
    let count = |app: &MulabitApp| {
        let state = app.project.as_ref().unwrap();
        state.built.input_project().airfoils.len()
    };
    let before = count(&app);
    mulabit_gui::views::airfoils::add_naca(&mut app, "4412");
    mulabit_gui::views::airfoils::add_naca(&mut app, "4412");
    assert_eq!(count(&app), before + 2, "the second one under a free name");
    mulabit_gui::views::airfoils::add_naca(&mut app, "44");
    assert_eq!(count(&app), before + 2);
    frame(&ctx, &mut app);
}

/// Panels of the lattice: every load with a selected strip of every surface
/// of the aircraft with tip fins and canard; fewer rows are an edit of the
/// project that can be taken back.
#[test]
fn aero_panels_render_and_edit() {
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    app.open_project(&workspace().join("examples/varieze/VARIEZE_PROJECT.json"));
    app.persistent.nav = Nav::AeroPanels;
    for load in 0..5 {
        for selected in [
            None,
            Some(Selection::Strip(0)),
            Some(Selection::Strip(35)),
            Some(Selection::Strip(50)),
            Some(Selection::Strip(10_000)),
            Some(Selection::Body(12)),
            Some(Selection::Body(10_000)),
        ] {
            app.aero_panels.load = load;
            app.aero_panels.selected = selected;
            frame(&ctx, &mut app);
        }
    }
    let panels = mulabit_core::project::LatticePanels {
        chord_rows: 4,
        ..Default::default()
    };
    assert!(app.edit_project(None, |p| {
        p.aerodynamics.lattice = Some(panels);
        true
    }));
    frame(&ctx, &mut app);
    assert!(app.project_dirty());
    app.undo_project(true);
    frame(&ctx, &mut app);
    let project = app.project.as_ref().unwrap().built.input_project();
    assert!(project.aerodynamics.lattice.is_none());
}
