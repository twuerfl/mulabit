//! What the pages show, read from the drawn texts of headless frames: the
//! configured margin on every page, labels of the three-view that do not
//! cover each other.

use mulabit_gui::app::{CalcStatus, MulabitApp, Nav};
use mulabit_gui::section::Overlay;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// Window sizes [pt]: a small and a usual one.
const SCREEN_SIZES: [egui::Vec2; 2] = [egui::vec2(1100.0, 800.0), egui::vec2(1440.0, 900.0)];

/// Frames until the layout has settled (plots know their scale only after the
/// first one).
const SETTLING_FRAMES: usize = 4;

/// Maximum wait for a background computation.
const COMPUTE_TIMEOUT: Duration = Duration::from_secs(20);

/// Labels may touch: overlaps below this do not count [px].
const TOUCHING_PX: f32 = 0.5;

fn example(file: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file)
}

/// A text of a frame with its place on the screen.
struct DrawnText {
    text: String,
    rect: egui::Rect,
}

fn collect(shape: &egui::Shape, clip: egui::Rect, texts: &mut Vec<DrawnText>) {
    match shape {
        egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| collect(s, clip, texts)),
        egui::Shape::Text(t) => {
            let rect = t.visual_bounding_rect();
            if clip.intersects(rect) {
                texts.push(DrawnText {
                    text: t.galley.text().to_string(),
                    rect,
                });
            }
        }
        _ => {}
    }
}

/// The texts of the page after the layout has settled.
fn texts(ctx: &egui::Context, app: &mut MulabitApp, size: egui::Vec2) -> Vec<DrawnText> {
    let mut texts = Vec::new();
    for _ in 0..SETTLING_FRAMES {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, size)),
            ..Default::default()
        };
        let mut output = ctx.run_ui(input, |ui| app.draw(ui));
        output.textures_delta.clear();
        texts.clear();
        for clipped in &output.shapes {
            collect(&clipped.shape, clipped.clip_rect, &mut texts);
        }
    }
    texts
}

fn wait_for_computation(ctx: &egui::Context, app: &mut MulabitApp) {
    let start = Instant::now();
    loop {
        texts(ctx, app, SCREEN_SIZES[1]);
        match &app.calc_status {
            CalcStatus::Ok { .. } => return,
            CalcStatus::Error(e) => panic!("{e}"),
            _ => assert!(start.elapsed() < COMPUTE_TIMEOUT, "no results"),
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// Does a text name this margin ("RF", "RF_σ", "MoS")?
fn names(texts: &[DrawnText], margin: &str) -> Option<String> {
    let is_margin = |word: &str| {
        word.strip_prefix(margin)
            .is_some_and(|rest| rest.is_empty() || rest.starts_with('_'))
    };
    texts
        .iter()
        .find(|t| {
            t.text
                .split(|c: char| !c.is_alphanumeric() && c != '_')
                .any(is_margin)
        })
        .map(|t| t.text.clone())
}

/// The example with `margin` set, written to a file of its own.
fn legacy_with_margin(margin: mulabit_core::project::MarginSetting, dir: &Path) -> PathBuf {
    let text = std::fs::read_to_string(example("legacy/LEGACY_PROJECT.json")).unwrap();
    let mut project = mulabit_core::project::from_json(&text).unwrap();
    project.strength.margin = margin;
    let file = dir.join("project.json");
    std::fs::write(&file, mulabit_core::project::to_json(&project)).unwrap();
    file
}

/// `strength.margin = "mos"` of the project counts on every page of every
/// generated deck; a deck of its own keeps the loaded parameters.
#[test]
fn every_page_shows_the_margin_of_the_project() {
    use mulabit_core::strength::MarginKind;
    let dir = std::env::temp_dir().join(format!("mulabit-margin-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = legacy_with_margin(mulabit_core::project::MarginSetting::Mos, &dir);
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    app.open_project(&file);
    let (decks, surfaces) = {
        let built = &app.project.as_ref().unwrap().built;
        (built.decks.len(), built.surfaces.len())
    };
    let project_pages = [Nav::Aircraft, Nav::Layup, Nav::Optimizer]
        .into_iter()
        .chain((0..surfaces).map(Nav::ControlSurface));
    for nav in project_pages {
        app.persistent.nav = nav;
        let page = texts(&ctx, &mut app, SCREEN_SIZES[1]);
        assert_eq!(names(&page, "RF"), None, "{nav:?}");
    }
    let mut sections_with_margin = 0;
    for deck in 0..decks {
        app.open_project_deck(deck);
        wait_for_computation(&ctx, &mut app);
        for nav in [
            Nav::CrossSection,
            Nav::Overview,
            Nav::SectionLoads,
            Nav::Fuselage,
            Nav::Planform,
            Nav::Parameters,
        ] {
            app.persistent.nav = nav;
            for overlay in [Overlay::Margin, Overlay::Buckling] {
                app.view_state.section_overlay = overlay;
                let page = texts(&ctx, &mut app, SCREEN_SIZES[1]);
                assert_eq!(names(&page, "RF"), None, "deck {deck}, {nav:?}");
                if nav == Nav::CrossSection && names(&page, "MoS").is_some() {
                    sections_with_margin += 1;
                }
            }
        }
    }
    assert_eq!(sections_with_margin, 2 * decks);

    app.open_path(&example("legacy/LEGACY.DAT"));
    wait_for_computation(&ctx, &mut app);
    assert_eq!(app.strength_params().margin, MarginKind::Rf);
    app.persistent.nav = Nav::CrossSection;
    let page = texts(&ctx, &mut app, SCREEN_SIZES[1]);
    assert!(names(&page, "RF").is_some() && names(&page, "MoS").is_none());
    std::fs::remove_dir_all(&dir).unwrap();
}

/// No text of the three-view covers another one: centres of gravity, points
/// of reference, x grid, view titles; short and long aircraft.
#[test]
fn labels_of_the_three_view_do_not_overlap() {
    for project in [
        "legacy/LEGACY_PROJECT.json",
        "starship/STARSHIP_PROJECT.json",
        "varieze/VARIEZE_PROJECT.json",
        "vtail4/VTAIL4_PROJECT.json",
    ] {
        for size in SCREEN_SIZES {
            let ctx = egui::Context::default();
            ctx.set_fonts(mulabit_gui::views::fonts());
            let mut app = MulabitApp::default();
            app.open_project(&example(project));
            app.persistent.nav = Nav::Aircraft;
            let page = texts(&ctx, &mut app, size);
            let find = |start: &str| page.iter().find(|t| t.text.trim().starts_with(start));
            let top = find("Seitenansicht").expect("side view").rect.top();
            let bottom = find("Zusammenfassung").expect("table").rect.top();
            let drawn: Vec<&DrawnText> = page
                .iter()
                .filter(|t| t.rect.top() >= top - TOUCHING_PX && t.rect.bottom() < bottom)
                .filter(|t| t.rect.left() > find("Zusammenfassung").unwrap().rect.left())
                .collect();
            assert!(find("SP ").is_some() && find("x = ").is_some(), "{project}");
            for (k, a) in drawn.iter().enumerate() {
                for b in &drawn[k + 1..] {
                    let overlap = a.rect.intersect(b.rect);
                    assert!(
                        overlap.width() < TOUCHING_PX || overlap.height() < TOUCHING_PX,
                        "{project} {size:?}: \"{}\" on \"{}\"",
                        a.text,
                        b.text
                    );
                }
            }
        }
    }
}

/// The lay-up editor shows the mass of the component, both halves first; a
/// change of the stack changes it at once, the computed value stays beside it.
#[test]
fn layup_editor_shows_the_mass_of_the_component() {
    use mulabit_core::project::layup_edit::StackEdit;
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    app.open_project(&example("legacy/LEGACY_PROJECT.json"));
    app.persistent.nav = Nav::Layup;
    app.view_state.layup_zone = 0;
    app.view_state.layup_edit = true;
    let line = |page: &[DrawnText]| {
        let found = page.iter().find(|t| t.text.starts_with("Strukturmasse"));
        found.expect("the mass").text.clone()
    };
    let state = app.project.as_ref().unwrap();
    let zone = state.built.layup[0].clone();
    let walls = state.zone_walls.iter();
    let (_, computed) = walls.clone().find(|w| w.0.is_of(&zone.component)).unwrap();
    let total = format!("{:.2} kg gesamt", computed.total_kg());
    assert_eq!(computed.count, 2);
    let before = line(&texts(&ctx, &mut app, SCREEN_SIZES[0]));
    assert!(
        before.contains(&total) && !before.contains("gerechnet"),
        "{before}"
    );

    let edit = StackEdit::Count { layer: 0, count: 9 };
    app.edit_stack(&zone.component, &zone.zone, &edit);
    let after = line(&texts(&ctx, &mut app, SCREEN_SIZES[0]));
    assert!(after.contains(&format!("gerechnet: {total}")), "{after}");
    assert_ne!(before, after);
}

/// Every zone the editor offers has its component mass and its own share in
/// it, also those of control surfaces and fuselage segments. Without a wall
/// are only the centre-line longerons at the canopy opening of the Legacy and
/// the sill longeron behind the end of the sill of the VariEze.
#[test]
fn every_zone_has_a_mass() {
    let mut without_wall = Vec::new();
    for project in [
        "legacy/LEGACY_PROJECT.json",
        "starship/STARSHIP_PROJECT.json",
        "varieze/VARIEZE_PROJECT.json",
        "vtail4/VTAIL4_PROJECT.json",
    ] {
        let mut app = MulabitApp::default();
        app.open_project(&example(project));
        let state = app.project.as_ref().unwrap();
        for zone in &state.built.layup {
            let place = format!("{project}: {}/{}", zone.component, zone.zone);
            let walls = state.zone_walls.iter();
            let (_, mass) = walls
                .clone()
                .find(|w| w.0.is_of(&zone.component))
                .unwrap_or_else(|| panic!("{place}: no walls"));
            let share = mass.zones.iter().find(|z| z.zone == zone.zone);
            let share = share.unwrap_or_else(|| panic!("{place}: no share"));
            assert_eq!(share.mass_kg > 0.0, share.area_m2 > 0.0, "{place}");
            if share.area_m2 <= 0.0 {
                without_wall.push(place);
            }
        }
    }
    assert_eq!(
        without_wall,
        [
            "legacy/LEGACY_PROJECT.json: fuselage/carry_through/longeron",
            "varieze/VARIEZE_PROJECT.json: fuselage/rear/sill_longeron",
        ]
    );
}

/// Lift coefficient at the first stall on the page of the lattice: axes,
/// legend and hints, the numbers only after opening the block; a changed
/// project marks the result as old, another aircraft does not show it.
#[test]
fn lift_coefficient_along_the_span_is_drawn() {
    use mulabit_core::project::maximum_lift::{MaximumLift, MaximumLifts, StallStation};
    use mulabit_core::project::ParentComponent;
    let ctx = egui::Context::default();
    let mut app = MulabitApp::default();
    app.open_project(&example("legacy/LEGACY_PROJECT.json"));
    app.persistent.nav = Nav::AeroPanels;
    app.aero_panels.stall.active = true;
    let shows = |page: &[DrawnText], text: &str| page.iter().any(|t| t.text.contains(text));
    let page = texts(&ctx, &mut app, SCREEN_SIZES[0]);
    assert!(shows(&page, "Noch nicht gerechnet") && !shows(&page, "cl [–]"));

    let stations = (1..=10).map(|k| StallStation {
        y_m: 0.35 * f64::from(k),
        lift_coefficient: 1.6 - 0.01 * f64::from(k * k),
        section_maximum: 1.6,
    });
    let lifts = MaximumLifts {
        found: vec![MaximumLift {
            component: ParentComponent::Wing,
            lift_coefficient: 1.43,
            entered: Some(1.5),
            stall_y_m: 0.35,
            half_span_m: 3.9,
            reynolds: 2.5e6,
            maxima_seen: false,
            stations: stations.collect(),
        }],
        missing: vec!["Flügel: CL_min nicht berechnet".into()],
    };
    let project = app.project.as_ref().unwrap().built.input_project().clone();
    app.aero_panels.stall.set_result(project, Ok(lifts));
    let page = texts(&ctx, &mut app, SCREEN_SIZES[0]);
    for text in [
        "cl [–]",
        "y [m] (eine Hälfte)",
        "Flügel: cl beim Abriss",
        "Flügel: Höchstwert",
        "erster Abriss",
        "gestrichelt: Höchstwert der Profile",
        "Wert unsicher",
        "nicht jede Kurve gefunden",
        "Maximalauftrieb ohne Klappen",
    ] {
        assert!(shows(&page, text), "{text}");
    }
    assert!(!shows(&page, "1.43") && !shows(&page, "anderen Stand"));

    assert!(app.edit_project(None, |p| {
        p.aerodynamics.cl_max_clean = Some(1.4);
        true
    }));
    let page = texts(&ctx, &mut app, SCREEN_SIZES[0]);
    assert!(shows(&page, "anderen Stand") && shows(&page, "Flügel: Höchstwert"));

    app.open_project(&example("varieze/VARIEZE_PROJECT.json"));
    app.persistent.nav = Nav::AeroPanels;
    let page = texts(&ctx, &mut app, SCREEN_SIZES[0]);
    assert!(shows(&page, "Noch nicht gerechnet") && !shows(&page, "Flügel: Höchstwert"));
}

/// Large enough that nothing has to be scrolled [pt].
const TALL_SCREEN: egui::Vec2 = egui::vec2(1600.0, 2400.0);

/// Clicks the topmost text that is exactly `text`, or the one in the row of
/// `row`; the page afterwards.
fn click(ctx: &egui::Context, app: &mut MulabitApp, row: Option<&str>, text: &str) {
    let page = texts(ctx, app, TALL_SCREEN);
    let all = || page.iter().map(|t| &t.text).collect::<Vec<_>>();
    let row_rect = row.map(|row| {
        let found = page.iter().find(|t| t.text == row);
        found.unwrap_or_else(|| panic!("no row {row:?}")).rect
    });
    let in_row = |t: &DrawnText| {
        row_rect.is_none_or(|r| {
            r.y_range().contains(t.rect.center().y) && t.rect.left() > r.right() - TOUCHING_PX
        })
    };
    let found = page.iter().rev().find(|t| t.text == text && in_row(t));
    let found = found.unwrap_or_else(|| panic!("{row:?}: no {text:?} in {:?}", all()));
    let pos = found.rect.center();
    let button = |pressed| egui::Event::PointerButton {
        pos,
        button: egui::PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    for event in [egui::Event::PointerMoved(pos), button(true), button(false)] {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, TALL_SCREEN)),
            events: vec![event],
            ..Default::default()
        };
        let mut output = ctx.run_ui(input, |ui| app.draw(ui));
        output.textures_delta.clear();
    }
}

/// Opens the drop-down with the text `shown` in the row `row` and takes
/// `choice`.
fn choose(ctx: &egui::Context, app: &mut MulabitApp, row: &str, shown: &str, choice: &str) {
    click(ctx, app, Some(row), shown);
    click(ctx, app, None, choice);
}

fn input_project(app: &MulabitApp) -> &mulabit_core::project::Project {
    app.project.as_ref().unwrap().built.input_project()
}

fn fuselage_of(app: &MulabitApp) -> &mulabit_core::project::Fuselage {
    input_project(app).components.fuselage.as_ref().unwrap()
}

/// A project with the computed deck of `component` on the page `nav`; without
/// animations, so that a click acts at once.
fn opened(ctx: &egui::Context, file: &Path, component: &str, nav: Nav) -> MulabitApp {
    ctx.all_styles_mut(|style| style.animation_time = 0.0);
    let mut app = MulabitApp::default();
    app.open_project(file);
    open_deck(ctx, &mut app, component, nav);
    app
}

/// Computes the first deck of `component` and turns to the page `nav`.
fn open_deck(ctx: &egui::Context, app: &mut MulabitApp, component: &str, nav: Nav) {
    let decks = app.project.as_ref().unwrap().built.decks.len();
    let found = (0..decks).any(|deck| {
        app.open_project_deck(deck);
        let owner = app.project.as_ref().unwrap().active_owner();
        owner.is_some_and(|o| o.split('/').next() == Some(component))
    });
    assert!(found, "no deck of {component}");
    wait_for_computation(ctx, app);
    app.persistent.nav = nav;
}

fn is_shown(page: &[DrawnText], text: &str) -> bool {
    page.iter().any(|t| t.text == text)
}

/// Opens the section "Zuweisungen" of the fuselage page.
fn open_assignments(ctx: &egui::Context) {
    use egui::collapsing_header::CollapsingState;
    use mulabit_gui::views::{geometry_editor::ASSIGNMENTS_KEY, geometry_tables::header_id};
    let id = header_id(ASSIGNMENTS_KEY);
    let mut state = CollapsingState::load_with_default_open(ctx, id, false);
    state.set_open(true);
    state.store(ctx);
}

/// "Zuweisungen" of the fuselage page: only what the aircraft has, collapsed
/// at first; every choice is one step.
#[test]
fn fuselage_assignments_are_chosen_from_lists() {
    let ctx = egui::Context::default();
    let mut app = opened(
        &ctx,
        &example("vtail4/VTAIL4_PROJECT.json"),
        "fuselage",
        Nav::Fuselage,
    );
    let original = input_project(&app).clone();
    assert!(!is_shown(
        &texts(&ctx, &mut app, TALL_SCREEN),
        "Fensterstege"
    ));
    open_assignments(&ctx);
    let page = texts(&ctx, &mut app, TALL_SCREEN);
    assert!(is_shown(&page, "Fensterstege") && !is_shown(&page, "Druckspant vorn: Spant"));

    let front = "fuselage_front_longeron";
    choose(&ctx, &mut app, "Fensterstege", front, "tail_box_skin");
    let posts = fuselage_of(&app).window_posts.as_ref().unwrap();
    assert_eq!(posts.stack, "tail_box_skin");
    let none = "keine (Pfosten tragen nichts)";
    choose(&ctx, &mut app, "Fensterstege", "tail_box_skin", none);
    assert_eq!(fuselage_of(&app).window_posts, None);
    app.undo_project(true);
    app.undo_project(true);
    assert_eq!(input_project(&app), &original);

    let floor = "Boden über dem Flügelkasten";
    let automatic = "automatisch (wing_box_skin)";
    choose(&ctx, &mut app, floor, automatic, "wing_nose_skin");
    let wing = |app: &MulabitApp| input_project(app).components.wing.clone();
    let stack = wing(&app).carry_through.unwrap().floor_stack;
    assert_eq!(stack.as_deref(), Some("wing_nose_skin"));
    choose(&ctx, &mut app, floor, "wing_nose_skin", automatic);
    assert_eq!(input_project(&app), &original);

    // neither pressure nor side openings, but the wing box
    let mut app = opened(
        &ctx,
        &example("legacy/LEGACY_PROJECT.json"),
        "fuselage",
        Nav::Fuselage,
    );
    let page = texts(&ctx, &mut app, TALL_SCREEN);
    assert!(is_shown(&page, floor) && !is_shown(&page, "Fensterstege"));
}

/// Frame and stack of the pressure bulkheads of the Starship.
#[test]
fn pressure_bulkheads_are_assigned() {
    let ctx = egui::Context::default();
    let file = "starship/STARSHIP_PROJECT.json";
    let mut app = opened(&ctx, &example(file), "fuselage", Nav::Fuselage);
    open_assignments(&ctx);
    // the wide tables of the load cases leave a small window half for the
    // drawing
    let narrow = egui::vec2(SCREEN_SIZES[0].x, TALL_SCREEN.y);
    let page = texts(&ctx, &mut app, narrow);
    let label = page.iter().find(|t| t.text == "Druckspant vorn: Spant");
    assert!(label.unwrap().rect.left() > 0.5 * narrow.x);
    let not_checked = "keiner (nicht nachgewiesen)";
    let stack_row = "Druckspant hinten: Stapel";
    choose(&ctx, &mut app, stack_row, not_checked, "control_web");
    choose(
        &ctx,
        &mut app,
        "Druckspant vorn: Spant",
        "Vorderer Druckspant, x = 2.413 m",
        "Vorflügel Hinterholm, x = 2.494 m",
    );
    let pressurization = fuselage_of(&app).pressurization.as_ref().unwrap();
    let [forward, aft] = pressurization.bulkheads();
    assert_eq!(aft.stack.as_deref(), Some("control_web"));
    assert_eq!(
        (forward.frame.as_str(), &forward.stack),
        ("canard_rear", &None)
    );
}

/// VTAIL4 with one structure range for the wing box and the rear fuselage, so
/// that the rear spar can move, written to a file of its own.
fn vtail4_with_one_range_behind_the_main_spar(dir: &Path) -> PathBuf {
    let text = std::fs::read_to_string(example("vtail4/VTAIL4_PROJECT.json")).unwrap();
    let mut project = mulabit_core::project::from_json(&text).unwrap();
    let fuselage = project.components.fuselage.as_mut().unwrap();
    let ranges = &mut fuselage.structure.as_mut().unwrap().ranges;
    let start_m = ranges[1].x_start_m;
    ranges.remove(1);
    ranges[1].x_start_m = start_m;
    let file = dir.join("project.json");
    std::fs::write(&file, mulabit_core::project::to_json(&project)).unwrap();
    file
}

/// The purpose at a selected frame: moving a spar attachment takes two
/// choices; in between the message stands there and nothing can be computed.
#[test]
fn spar_attachment_moves_to_another_frame() {
    use mulabit_core::project::{validate, FramePurpose};
    use mulabit_gui::views::fuselage::FuselageKey;
    let ctx = egui::Context::default();
    let dir = std::env::temp_dir().join(format!("mulabit-spar-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = vtail4_with_one_range_behind_the_main_spar(&dir);
    let mut app = opened(&ctx, &file, "fuselage", Nav::Fuselage);
    let frames = &fuselage_of(&app).frames;
    let index = |name: &str| frames.iter().position(|f| f.name == name).unwrap();
    let (old, new) = (index("rear_spar"), index("rear_seat_back"));

    app.view_state.fuselage_selection = Some(FuselageKey::Frame(new));
    choose(&ctx, &mut app, "Zweck", "Spant", "Holmanschluss");
    assert_eq!(
        fuselage_of(&app).frames[new].purpose,
        FramePurpose::SparAttachment
    );
    let problems = validate(input_project(&app));
    assert!(!problems.is_empty());
    let page = texts(&ctx, &mut app, TALL_SCREEN);
    assert!(is_shown(&page, &problems[0].to_string()));
    click(&ctx, &mut app, None, "Neu rechnen");
    assert!(app.project_editor.outdated && app.project_editor.error.is_none());

    app.view_state.fuselage_selection = Some(FuselageKey::Frame(old));
    choose(&ctx, &mut app, "Zweck", "Holmanschluss", "Spant");
    assert_eq!(fuselage_of(&app).frames[old].purpose, FramePurpose::Other);
    let problems = validate(input_project(&app));
    assert!(problems.is_empty(), "{problems:?}");
    click(&ctx, &mut app, None, "Neu rechnen");
    assert_eq!(app.project_editor.error, None);
    assert!(!app.project_editor.outdated);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The flange stack stands at the cutout whose longeron has a flange, the
/// airfoil at the control surface.
#[test]
fn definition_of_a_selected_element_is_chosen() {
    use mulabit_gui::views::{fuselage::FuselageKey, planform::PlanformKey};
    let ctx = egui::Context::default();
    let file = "vtail4/VTAIL4_PROJECT.json";
    let mut app = opened(&ctx, &example(file), "fuselage", Nav::Fuselage);
    let original = input_project(&app).clone();
    app.view_state.fuselage_selection = Some(FuselageKey::Cutout(1));
    let page = texts(&ctx, &mut app, TALL_SCREEN);
    assert!(is_shown(&page, "Ausschnitt entfernen") && !is_shown(&page, "Flanschstapel"));
    app.view_state.fuselage_selection = Some(FuselageKey::Cutout(0));
    choose(&ctx, &mut app, "Flanschstapel", "wie Zone", "tail_box_skin");
    let flange = |app: &MulabitApp| {
        let sill = fuselage_of(app).cutouts[0].sill_longeron.clone();
        sill.unwrap().profile.unwrap().flange_stack
    };
    assert_eq!(flange(&app).as_deref(), Some("tail_box_skin"));
    choose(&ctx, &mut app, "Flanschstapel", "tail_box_skin", "wie Zone");
    assert_eq!(input_project(&app), &original);

    open_deck(&ctx, &mut app, "wing", Nav::Planform);
    app.view_state.planform_selection = Some(PlanformKey::Surface(1));
    choose(&ctx, &mut app, "Profil", "control_surface", "NACA 0010");
    let surfaces = &input_project(&app).components.wing.control_surfaces;
    let airfoil = |k: usize| surfaces[k].section.as_ref().unwrap().airfoil.as_str();
    assert_eq!((airfoil(0), airfoil(1)), ("control_surface", "NACA 0010"));
}
