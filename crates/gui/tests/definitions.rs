//! Definitions with several uses, operated with the mouse and keyboard in
//! headless frames: the question for the scope of a change in the lay-up
//! editor, at a fuselage station and at a sill longeron, the page
//! "Definitionen" and the list on "Profile".

#[path = "common/window.rs"]
mod window;

use mulabit_core::project::definition_edit::{self, DefinitionKind, Scope};
use mulabit_core::project::layup_edit::{zone_stack, StackEdit};
use mulabit_core::project::{
    cross_section_edit, geometry_drag, geometry_rows, profile_edit, CapProfile,
    FuselageCrossSection, ProfileShape, Project, Stack,
};
use mulabit_gui::app::{CalcStatus, Nav};
use mulabit_gui::i18n::Lang;
use mulabit_gui::views::fuselage::FuselageKey;
use std::sync::{Mutex, MutexGuard};
use window::Window;

/// Two zones of the wing; the tests give the second the stack of the first.
const ZONES: [&str; 2] = ["box_skin", "nose_skin"];

/// Plies added by [`Window::drag_count`].
const DRAGGED_PLIES: u32 = 4;

/// The display language belongs to the process: one test at a time.
static LANGUAGE: Mutex<()> = Mutex::new(());

fn alone() -> MutexGuard<'static, ()> {
    LANGUAGE.lock().unwrap_or_else(|e| e.into_inner())
}

impl Window {
    /// The ply count of the outermost layer: below its column head.
    fn count_field(&self) -> egui::Pos2 {
        let head = self.texts.iter().find(|(t, _)| t == "Lagen");
        let head = head.expect("the layer table").1;
        let below = self.texts.iter().filter(|(t, rect)| {
            t.parse::<u32>().is_ok()
                && rect.top() > head.bottom()
                && (rect.left() - head.left()).abs() < head.width()
        });
        let first = below.min_by(|a, b| a.1.top().total_cmp(&b.1.top()));
        first.expect("a ply count").1.center()
    }

    /// Drags the count to the right, still pressed.
    fn drag_count(&mut self) -> egui::Pos2 {
        self.drag(self.count_field(), RIGHT)
    }

    fn drag_count_and_release(&mut self) {
        let pos = self.drag_count();
        self.button(pos, false);
        self.settle();
    }

    fn stack(&self, zone: usize) -> &Stack {
        zone_stack(self.project(), "wing", ZONES[zone]).unwrap()
    }

    fn show_zone(&mut self, zone: usize) {
        let layup = &self.app.project.as_ref().unwrap().built.layup;
        let found = layup
            .iter()
            .position(|z| z.component == "wing" && z.zone == ZONES[zone]);
        self.app.view_state.layup_zone = found.unwrap();
        self.settle();
    }

    /// The Legacy with one stack for both zones, the first one opened in the
    /// lay-up editor.
    fn with_shared_stack() -> Window {
        let mut window = Window::open("legacy/LEGACY_PROJECT.json");
        assert!(window.app.edit_project(None, |p| {
            let zones = &mut p.components.wing.layup_zones;
            let find = |name| zones.iter().position(|z| z.name == name).unwrap();
            let (first, second) = (find(ZONES[0]), find(ZONES[1]));
            zones[second].stack = zones[first].stack.clone();
            true
        }));
        window.app.persistent.nav = Nav::Layup;
        window.app.view_state.layup_edit = true;
        window.show_zone(0);
        window
    }
}

/// Step of a pointer that moves to the right [px].
const RIGHT: egui::Vec2 = egui::vec2(10.0, 0.0);
const QUESTION: &str = "wird an 2 Stellen verwendet";

/// Dragging a number of a shared stack: a preview while the button is down,
/// the question after its release, one step to undo, the answer kept until
/// another zone is selected.
#[test]
fn dragging_asks_after_release() {
    let _alone = alone();
    let mut window = Window::with_shared_stack();
    let original = window.project().clone();
    let shared = window.stack(0).clone();
    assert!(window.shows("Auch verwendet von:"));

    let end = window.drag_count();
    assert!(window.app.edit_scope.is_open());
    assert_eq!(*window.project(), original, "nothing before the answer");
    assert!(!window.shows(QUESTION), "not while dragging");
    let preview = window.app.element_preview("wing/box_skin").unwrap();
    let dragged = zone_stack(&preview, "wing", ZONES[0]).unwrap().clone();
    let count = dragged.layers[0].count.unwrap();
    assert!(count > shared.layers[0].count.unwrap());
    window.button(end, false);
    window.settle();
    assert!(window.shows(QUESTION));
    assert_eq!(*window.project(), original);

    // cancelled: the old state, no step
    window.click("Abbrechen");
    assert!(!window.shows(QUESTION) && !window.app.edit_scope.is_open());
    assert_eq!(*window.project(), original);

    // only here: a copy for this zone
    window.drag_count_and_release();
    window.click("nur hier");
    assert_eq!(*window.stack(1), shared, "the other zone keeps its stack");
    assert_ne!(window.stack(0).name, shared.name);
    assert_eq!(window.stack(0).layers, dragged.layers);
    let own = window.project().clone();

    // now used once: no question; the undo goes back past the copy in one step
    window.drag_count_and_release();
    assert!(!window.shows(QUESTION));
    assert_ne!(*window.project(), own);
    window.app.undo_project(true);
    assert_eq!(*window.project(), own);
    window.app.undo_project(true);
    assert_eq!(*window.project(), original, "one step");

    // the answer holds, also while dragging
    window.settle();
    assert!(window.shows("Änderungen gelten nur hier"));
    window.drag_count_and_release();
    assert!(!window.shows(QUESTION));
    assert_eq!(*window.stack(1), shared);
    assert_eq!(window.stack(0).layers, dragged.layers);
    window.app.undo_project(true);
    assert_eq!(*window.project(), original, "one step");

    // another zone and back: asked again, now for all
    window.show_zone(1);
    window.show_zone(0);
    window.drag_count_and_release();
    assert!(window.shows(QUESTION));
    window.click("für alle 2 Stellen");
    assert_eq!(window.stack(0), window.stack(1));
    assert_eq!(window.stack(0).layers, dragged.layers);
    assert!(window.shows("Änderungen gelten auch für:"));
    window.app.undo_project(true);
    assert_eq!(*window.project(), original);
}

/// A typed number asks when the field is left, not at the first key; a
/// number typed as it was asks nothing.
#[test]
fn typing_asks_after_entry() {
    let _alone = alone();
    let mut window = Window::with_shared_stack();
    let original = window.project().clone();
    let count = window.stack(0).layers[0].count.unwrap();

    let field = window.count_field();
    window.click_at(field);
    window.type_text(&count.to_string());
    window.enter();
    assert!(!window.app.edit_scope.is_open());

    let field = window.count_field();
    window.click_at(field);
    window.type_text("1");
    window.type_text("17");
    assert!(!window.app.edit_scope.is_open(), "still typing");
    window.enter();
    assert!(window.shows(QUESTION));
    assert_eq!(*window.project(), original);
    window.click("für alle 2 Stellen");
    assert_eq!(window.stack(1).layers[0].count, Some(17));
    window.app.undo_project(true);
    assert_eq!(*window.project(), original);
}

/// An entry completed by selecting another zone is not lost: the question
/// comes, its answer does not count for the other zone.
#[test]
fn selecting_another_zone_keeps_the_question() {
    let _alone = alone();
    let mut window = Window::with_shared_stack();
    let edit = StackEdit::Count { layer: 0, count: 9 };
    window.app.edit_stack("wing", ZONES[0], &edit);
    window.show_zone(1);
    assert!(window.shows(QUESTION));
    window.app.answer_scope(Some(Scope::OnlyHere));
    assert_eq!(window.stack(0).layers[0].count, Some(9));
    assert_ne!(window.stack(1).layers[0].count, Some(9));
    let other = window.stack(1).name.clone();
    assert_eq!(window.app.edit_scope.answer(&other), None);

    // undo takes back a change that waits, not the step before it
    window.app.undo_project(true);
    let before = window.project().clone();
    window.app.edit_stack("wing", ZONES[0], &edit);
    window.app.undo_project(true);
    assert!(!window.app.edit_scope.is_open());
    assert_eq!(*window.project(), before);
}

/// The answer for one stack does not count for another shared one that the
/// same zone gets afterwards.
#[test]
fn another_shared_stack_is_asked_again() {
    let _alone = alone();
    let mut window = Window::with_shared_stack();
    let edit = StackEdit::Count { layer: 0, count: 9 };
    window.app.edit_stack("wing", ZONES[0], &edit);
    window.settle();
    window.click("für alle 2 Stellen");
    let first = window.stack(0).name.clone();
    assert_eq!(window.app.edit_scope.answer(&first), Some(Scope::All));

    let zones = &window.project().components.wing.layup_zones;
    let mut others = zones.iter().map(|z| z.stack.clone());
    let other = others.find(|s| *s != first).expect("a second stack");
    let name = other.clone();
    window
        .app
        .edit_stack("wing", ZONES[0], &StackEdit::UseStack { name });
    window.settle();
    assert_eq!(window.stack(0).name, other);
    assert!(window.shows("Auch verwendet von:"));
    let before = window.project().clone();
    let edit = StackEdit::Duplicate { layer: 0 };
    window.app.edit_stack("wing", ZONES[0], &edit);
    window.settle();
    assert!(window.shows(QUESTION));
    assert_eq!(*window.project(), before);
}

/// The page: every kind in both languages, copying, renaming and deleting
/// with undo; a stack edited there changes everywhere without a question.
#[test]
fn page_of_the_definitions() {
    let _alone = alone();
    let mut window = Window::open("legacy/LEGACY_PROJECT.json");
    // the example has no named cross section and no named cap profile
    window.app.edit_project(None, |p| {
        profile_edit::add_from_sill(p, 0, "sill_angle").unwrap();
        let fuselage = p.components.fuselage.as_mut().unwrap();
        fuselage.cross_sections.push(FuselageCrossSection {
            name: "cabin".into(),
            label: None,
            half_width_m: 0.5,
            upper_m: 0.5,
            lower_m: 0.5,
            upper_shape_factor: None,
            lower_shape_factor: None,
            note: None,
        });
        true
    });
    window.app.persistent.nav = Nav::Definitions;
    for (lang, title, copy) in [
        (Lang::En, "Click a definition", "Copy"),
        (Lang::De, "Definition anklicken", "Kopieren"),
    ] {
        window.app.persistent.lang = lang;
        for &kind in DefinitionKind::MANAGED {
            window.app.definitions = Default::default();
            window.app.definitions.kind = kind;
            window.settle();
            assert!(window.shows(title), "{lang:?} {kind:?}");
            let name = definition_edit::names(window.project(), kind)[0].to_string();
            window.app.definitions.select(kind, name.clone());
            window.settle();
            assert!(!window.shows(title) && window.shows(copy) && window.shows(&name));
        }
    }

    window.app.definitions.kind = DefinitionKind::Stack;
    let original = window.project().clone();
    let old = window.stack(0).name.clone();
    window.app.definitions.select(DefinitionKind::Stack, old);
    window.settle();
    window.click("Umbenennen");
    window.type_text("  outer skin ");
    window.enter();
    assert_eq!(window.stack(0).name, "outer skin");
    assert!(window.shows("outer skin"));
    // refused: an existing name
    window.click("Umbenennen");
    let taken = window.stack(1).name.clone();
    window.type_text(&taken);
    window.enter();
    assert!(window.shows("gibt es schon"));
    assert_eq!(window.stack(0).name, "outer skin");

    // used: the button does nothing; the copy is selected and deleted
    window.click("Löschen");
    assert_eq!(window.stack(0).name, "outer skin");
    window.click("Kopieren");
    let stacks = |w: &Window| w.project().laminates.as_ref().unwrap().stacks.len();
    let count = stacks(&window);
    assert!(window.shows("outer skin_2") && window.shows("nicht verwendet"));
    window.click("Löschen");
    assert_eq!(stacks(&window), count - 1);
    window.click("Neuer Stapel");
    assert_eq!(stacks(&window), count);
    for _ in 0..4 {
        window.app.undo_project(true);
    }
    assert_eq!(*window.project(), original);

    // the shared definition itself
    let mut window = Window::with_shared_stack();
    let shared = window.stack(0).clone();
    // as saved and computed: the command bar comes with the first change
    window.app.project_editor = Default::default();
    window.app.persistent.nav = Nav::Definitions;
    let name = shared.name.clone();
    window.app.definitions.select(DefinitionKind::Stack, name);
    window.settle();
    assert!(window.shows("Änderungen gelten für alle 2 Stellen."));
    window.drag_count_and_release();
    assert!(!window.app.edit_scope.is_open());
    assert!(window.app.project_editor.active());
    let count = |stack: &Stack| stack.layers[0].count.unwrap();
    let dragged = count(window.stack(0)) - count(&shared);
    assert_eq!(dragged, DRAGGED_PLIES, "not ended by the command bar");
    assert_eq!(window.stack(0), window.stack(1));
}

/// An airfoil that only a control surface uses cannot be deleted, neither on
/// the page nor on "Profile"; without the use it can.
#[test]
fn airfoil_of_a_control_surface_stays() {
    use mulabit_core::project::definition_edit::DefinitionError;
    let _alone = alone();
    let mut window = Window::open("starship/STARSHIP_PROJECT.json");
    window.app.edit_project(None, |p| {
        let base = p.airfoils[0].name.clone();
        let copy = definition_edit::copy(p, DefinitionKind::Airfoil, &base).unwrap();
        let surfaces = p.components.wing.control_surfaces.iter_mut();
        let mut sections = surfaces.filter_map(|s| s.section.as_mut());
        sections.next().expect("a section").airfoil = copy;
        true
    });
    let project = window.project().clone();
    let name = project.airfoils.last().unwrap().name.clone();
    let kind = DefinitionKind::Airfoil;
    for nav in [Nav::Airfoils, Nav::Definitions] {
        window.app.persistent.nav = nav;
        window.app.definitions.kind = kind;
        window.app.definitions.select(kind, name.clone());
        window.settle();
        if nav == Nav::Airfoils {
            window.click("Profile des Projekts");
        }
        window.click("Löschen");
        assert_eq!(*window.project(), project, "{nav:?}");
    }
    window.app.remove_definition(kind, &name);
    assert_eq!(*window.project(), project);
    window.settle();
    assert!(window.shows("wird verwendet von"));
    assert!(matches!(
        definition_edit::remove(&mut project.clone(), kind, &name),
        Err(DefinitionError::InUse { .. })
    ));

    window.app.edit_project(None, |p| {
        for surface in &mut p.components.wing.control_surfaces {
            if let Some(section) = &mut surface.section {
                section.airfoil = p.airfoils[0].name.clone();
            }
        }
        true
    });
    window.settle();
    window.click("Löschen");
    assert_eq!(window.project().airfoils.len(), project.airfoils.len() - 1);
}

/// Stations of the Starship that get one cross section; the third with
/// scales, the size it has.
const CABIN: [usize; 3] = [5, 6, 7];
const SECTION_QUESTION: &str = "wird an 3 Stellen verwendet";

/// The size of the station [m]: a, b, b'.
fn size(project: &Project, index: usize) -> [f64; 3] {
    let values = geometry_drag::section_values(project, index).unwrap();
    [values.half_width_m, values.upper_m, values.lower_m]
}

impl Window {
    /// The computed fuselage page of the Starship with one cross section at
    /// [`CABIN`], its first station selected.
    fn with_shared_section() -> Window {
        let mut window = Window::open("starship/STARSHIP_PROJECT.json");
        window
            .ctx
            .all_styles_mut(|style| style.animation_time = 0.0);
        window.app.edit_project(None, |p| {
            use cross_section_edit::{add_from_station, assign, StationSize};
            // the same start, whether or not the example has cross sections
            for index in CABIN {
                assign(p, index, None, StationSize::Definition).unwrap();
            }
            p.components
                .fuselage
                .as_mut()
                .unwrap()
                .cross_sections
                .clear();
            let name = add_from_station(p, CABIN[0], "cabin").unwrap();
            for index in &CABIN[1..] {
                let kept = assign(p, *index, Some(&name), StationSize::Station);
                assert_eq!(kept, Some(StationSize::Station));
            }
            true
        });
        window.show_fuselage();
        window.select_station(CABIN[0]);
        window
    }

    /// The computed fuselage page, the project as saved.
    fn show_fuselage(&mut self) {
        let window = self;
        window.app.project_editor = Default::default();
        let decks = window.app.project.as_ref().unwrap().built.decks.len();
        let found = (0..decks).any(|deck| {
            window.app.open_project_deck(deck);
            let owner = window.app.project.as_ref().unwrap().active_owner();
            owner.is_some_and(|o| o.split('/').next() == Some("fuselage"))
        });
        assert!(found);
        let start = std::time::Instant::now();
        while !matches!(window.app.calc_status, CalcStatus::Ok { .. }) {
            assert!(start.elapsed().as_secs() < 120, "no results");
            window.frame(Vec::new());
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        window.app.persistent.nav = Nav::Fuselage;
        window.settle();
    }

    fn select_station(&mut self, index: usize) {
        self.app.view_state.fuselage_selection = Some(FuselageKey::Height(index));
        self.settle();
    }

    fn sections(&self) -> &[FuselageCrossSection] {
        let fuselage = self.project().components.fuselage.as_ref();
        &fuselage.unwrap().cross_sections
    }
}

/// A grip, a number and a dimension of a station with a shared cross section:
/// each asks after the entry, cancelled it leaves the old state, "only here"
/// leaves the other stations, undo takes one step.
#[test]
fn station_of_a_shared_cross_section_asks() {
    let _alone = alone();
    let mut window = Window::with_shared_section();
    let original = window.project().clone();
    let before: Vec<_> = CABIN.iter().map(|k| size(&original, *k)).collect();
    assert!(window.shows("Auch verwendet von: Rumpfstation x = 8.23 m; Rumpfstation x = 9.106 m"));
    assert!(!window.app.project_editor.active());

    // the upper grip of the drawing
    let top = |w: &Window| {
        let grips = w.grips.iter().copied();
        grips.min_by(|a, b| a.y.total_cmp(&b.y)).expect("grips")
    };
    let grip = top(&window);
    let end = window.drag(grip, egui::vec2(0.0, -2.0));
    assert!(!window.shows(SECTION_QUESTION), "not while dragging");
    assert_eq!(*window.project(), original, "nothing before the answer");
    let preview = size(window.app.edit_scope.preview().unwrap(), CABIN[0]);
    assert!(preview[1] > before[0][1] + 0.01, "{preview:?}");
    let dimension = format!("{:.3} m", preview[1]);
    assert!(window.shows(&dimension), "the drawing follows");
    window.button(end, false);
    window.settle();
    assert!(window.shows(SECTION_QUESTION));
    window.click("Abbrechen");
    assert_eq!(*window.project(), original);

    let grip = top(&window);
    window.drag_and_release(grip, egui::vec2(0.0, -2.0));
    window.click("nur hier");
    assert_eq!(window.sections().len(), 2);
    assert!(size(window.project(), CABIN[0])[1] > before[0][1] + 0.01);
    for k in 1..3 {
        assert_eq!(size(window.project(), CABIN[k]), before[k]);
    }
    // now the only use of the copy: no question
    let one = window.project().clone();
    window.enter_number("Halbe Breite", "0.8");
    assert!(!window.app.edit_scope.is_open());
    assert_eq!(size(window.project(), CABIN[0])[0], 0.8);
    window.app.undo_project(true);
    assert_eq!(*window.project(), one);
    window.app.undo_project(true);
    assert_eq!(*window.project(), original, "one step");

    // a number for all, the scaled station in proportion; the answer of this
    // station holds until another one is selected
    window.select_station(CABIN[1]);
    window.select_station(CABIN[0]);
    window.enter_number("Höhe über der Achse", "0.9");
    assert!(window.shows(SECTION_QUESTION));
    window.click("für alle 3 Stellen");
    assert_eq!(window.sections()[0].upper_m, 0.9);
    let scaled = size(window.project(), CABIN[2])[1];
    assert!((scaled - 0.9 * before[2][1] / before[0][1]).abs() < 1e-5);
    assert!(window.shows("Änderungen gelten auch für:"));
    window.enter_number("Höhe über der Achse", "0.91");
    assert_eq!(window.sections()[0].upper_m, 0.91);
    window.app.undo_project(true);
    window.app.undo_project(true);
    assert_eq!(*window.project(), original);

    // the width as a dimension: the lowest one of the drawing
    window.select_station(CABIN[2]);
    let width = format!("{:.3} m", 2.0 * before[2][0]);
    window.click(&width);
    window.type_text("1.7");
    window.enter();
    assert!(window.shows(SECTION_QUESTION));
    window.click("nur hier");
    assert_eq!(size(window.project(), CABIN[2])[0], 0.85);
    for k in 0..2 {
        assert_eq!(size(window.project(), CABIN[k]), before[k]);
    }
    let fuselage = window.project().components.fuselage.as_ref().unwrap();
    let scale = original.components.fuselage.as_ref().unwrap().height[CABIN[2]].width_scale;
    assert_eq!(fuselage.height[CABIN[2]].width_scale, scale);
}

/// What does not change the cross section asks nothing: the axis, the scales,
/// a field left as it was.
#[test]
fn moving_a_station_asks_nothing() {
    let _alone = alone();
    let mut window = Window::with_shared_section();
    let section = window.sections()[0].clone();
    window.enter_number("Achse z", "0.05");
    assert!(!window.shows(SECTION_QUESTION) && !window.app.edit_scope.is_open());
    let height = |w: &Window, k: usize| {
        let fuselage = w.project().components.fuselage.as_ref().unwrap();
        fuselage.height[k].clone()
    };
    assert_eq!(height(&window, CABIN[0]).axis_z_m, 0.05);
    window.enter_number("Höhenfaktor", "0.9");
    assert_eq!(height(&window, CABIN[0]).height_scale, Some(0.9));
    let before = window.project().clone();
    for label in ["Halbe Breite", "Form oben", "Breitenfaktor"] {
        let field = window.field(label);
        window.click_at(field);
        window.enter();
        assert!(!window.app.edit_scope.is_open(), "{label}");
        assert_eq!(*window.project(), before, "{label}");
    }
    assert_eq!(window.sections(), [section]);
}

/// An entry in the table completed by a click on the button that inserts a
/// row: the question comes first, the row is not inserted.
#[test]
fn question_comes_before_a_new_row() {
    let _alone = alone();
    let mut window = Window::with_shared_section();
    let original = window.project().clone();
    open_heading(&window.ctx, "top");
    window.settle();
    let field = window.field("Höhe über der Achse");
    window.click_at(field);
    window.type_text("0.95");
    let plus = window.texts.iter().filter(|(t, _)| t == "+");
    let first = plus.min_by(|a, b| a.1.top().total_cmp(&b.1.top()));
    let first = first.unwrap().1.center();
    window.click_at(first);
    assert!(window.shows(SECTION_QUESTION));
    assert_eq!(*window.project(), original);
    window.click("für alle 3 Stellen");
    assert_eq!(size(window.project(), CABIN[0])[1], 0.95);
}

fn open_heading(ctx: &egui::Context, key: &str) {
    use egui::collapsing_header::CollapsingState;
    let id = mulabit_gui::views::geometry_tables::header_id(key);
    let mut state = CollapsingState::load_with_default_open(ctx, id, false);
    state.set_open(true);
    state.store(ctx);
}

/// A cross section made from a station, chosen for another one with the size
/// of the definition or its own, and given up again; the list on the page
/// edits the definition, also the first drag that brings the command bar.
#[test]
fn cross_section_is_made_and_assigned() {
    let _alone = alone();
    let mut window = Window::with_shared_section();
    window.app.edit_project(None, |p| {
        for index in CABIN {
            let size = cross_section_edit::StationSize::Definition;
            cross_section_edit::assign(p, index, None, size).unwrap();
        }
        p.components
            .fuselage
            .as_mut()
            .unwrap()
            .cross_sections
            .clear();
        true
    });
    window.settle();
    let original = window.project().clone();
    assert!(!window.shows("Querschnitt:"), "nothing to choose");
    window.click("Als Querschnitt anlegen …");
    window.frame(vec![egui::Event::Text("cabin".into())]);
    window.enter();
    assert_eq!(window.sections()[0].name, "cabin");
    assert_eq!(size(window.project(), CABIN[0]), size(&original, CABIN[0]));
    let made = window.project().clone();

    window.select_station(CABIN[2]);
    let choose = |w: &mut Window, from: &str, to: &str| {
        let field = w.field("Querschnitt:");
        assert!(w.shows(from));
        w.click_at(field);
        w.click(to);
    };
    choose(&mut window, "eigene Zahlen", "cabin");
    assert_eq!(size(window.project(), CABIN[2]), size(&made, CABIN[0]));
    window.app.undo_project(true);
    assert_eq!(*window.project(), made);
    window.settle();
    window.click("Maße der Station behalten");
    choose(&mut window, "eigene Zahlen", "cabin");
    assert_eq!(size(window.project(), CABIN[2]), size(&made, CABIN[2]));
    choose(&mut window, "cabin", "eigene Zahlen");
    let fuselage = window.project().components.fuselage.as_ref().unwrap();
    assert_eq!(fuselage.height[CABIN[2]].cross_section, None);
    assert_eq!(size(window.project(), CABIN[2]), size(&made, CABIN[2]));

    // the definition itself, as saved and computed
    window.app.project_editor = Default::default();
    window.app.view_state.fuselage_selection = None;
    open_heading(
        &window.ctx,
        mulabit_gui::views::cross_sections::SECTIONS_KEY,
    );
    window.settle();
    assert!(!window.app.project_editor.active());
    let start = window.field("Halbe Breite");
    let step = -RIGHT;
    window.drag_and_release(start, step);
    assert!(!window.app.edit_scope.is_open());
    let changed = made.components.fuselage.as_ref().unwrap().cross_sections[0].half_width_m
        - window.sections()[0].half_width_m;
    assert!(changed > 0.1, "{changed}: ended by the command bar");
    window.click("eigener Wert");
    assert_eq!(window.sections()[0].lower_shape_factor.is_some(), {
        window.sections()[0].upper_shape_factor.is_none()
    });
}

/// The answer for a station does not pass to another one that gets its number
/// when an undo takes a station away.
#[test]
fn undo_of_a_new_station_forgets_the_answer() {
    let _alone = alone();
    let mut window = Window::with_shared_section();
    let stations = |w: &Window| {
        let fuselage = w.project().components.fuselage.as_ref();
        fuselage.unwrap().height.len()
    };
    let count = stations(&window);
    assert!(window.app.edit_project(None, |p| {
        geometry_rows::add_outline_point(p, geometry_rows::Outline::Side, 0).is_some()
    }));
    assert_eq!(stations(&window), count + 1);
    let selected = CABIN[0] + 1;
    window.select_station(selected);
    window.enter_number("Höhe über der Achse", "0.9");
    window.click("für alle 3 Stellen");
    let answer = |w: &Window| w.app.edit_scope.answer("cabin");
    assert_eq!(answer(&window), Some(Scope::All));
    window.app.undo_project(true);
    window.settle();
    assert_eq!(answer(&window), Some(Scope::All), "the same stations");
    window.app.undo_project(true);
    window.settle();
    assert_eq!(stations(&window), count);
    assert_eq!(answer(&window), None);
    assert!(window.shows("Auch verwendet von:"));
}

/// A refused name is reported on the page where it was entered only.
#[test]
fn refusal_stays_on_its_page() {
    let _alone = alone();
    let mut window = Window::with_shared_section();
    window.app.edit_project(None, |p| {
        definition_edit::copy(p, DefinitionKind::CrossSection, "cabin").is_some()
    });
    open_heading(
        &window.ctx,
        mulabit_gui::views::cross_sections::SECTIONS_KEY,
    );
    let refused = "gibt es schon";
    let kind = DefinitionKind::CrossSection;
    window.app.definitions.kind = kind;
    window.app.definitions.select(kind, "cabin".into());
    window.app.persistent.nav = Nav::Definitions;
    window.app.rename_definition(kind, "cabin", "cabin_2");
    window.settle();
    assert!(window.shows(refused));
    window.app.persistent.nav = Nav::Fuselage;
    window.settle();
    assert!(window.shows("Umbenennen") && !window.shows(refused));
    window.app.rename_definition(kind, "cabin", "cabin_2");
    window.settle();
    assert!(window.shows(refused));
}

const PROFILE_QUESTION: &str = "Gurt- oder Spantprofil „rail“ wird an 2 Stellen verwendet";

impl Window {
    /// The computed fuselage page of the Legacy; `shared`: its sill profile
    /// as the definition "rail", also at a second opening.
    fn with_sill(shared: bool) -> Window {
        let mut window = Window::open("legacy/LEGACY_PROJECT.json");
        window
            .ctx
            .all_styles_mut(|style| style.animation_time = 0.0);
        if shared {
            window.app.edit_project(None, |p| {
                profile_edit::add_from_sill(p, 0, "rail").unwrap();
                let cutouts = &mut p.components.fuselage.as_mut().unwrap().cutouts;
                let mut second = cutouts[0].clone();
                second.name = "second".into();
                second.label = Some("zweite Haube".into());
                cutouts.push(second);
                true
            });
        }
        window.show_fuselage();
        window.select_cutout(0);
        window
    }

    fn select_cutout(&mut self, index: usize) {
        self.app.view_state.fuselage_selection = Some(FuselageKey::Cutout(index));
        self.settle();
    }

    fn cap_profile(&self, cutout: usize) -> CapProfile {
        profile_edit::at_sill(self.project(), cutout).unwrap()
    }

    fn choose(&mut self, label: &str, name: &str) {
        self.click_at(self.field(label));
        self.click(name);
    }
}

/// A shared cap profile changed at one opening: the question after the entry,
/// "only here" leaves the other one, one step to undo; the answer holds while
/// the opening stays selected.
#[test]
fn shared_cap_profile_asks() {
    let _alone = alone();
    let mut window = Window::with_sill(true);
    let original = window.project().clone();
    let old = window.cap_profile(1);
    assert!(window.shows("Auch verwendet von: Brüstungsgurt „zweite Haube“"));

    let end = window.drag(window.field("Flanschbreite"), RIGHT);
    assert!(window.app.edit_scope.is_open());
    assert!(!window.shows(PROFILE_QUESTION), "not while dragging");
    assert_eq!(*window.project(), original, "nothing before the answer");
    window.button(end, false);
    window.settle();
    assert!(window.shows(PROFILE_QUESTION));
    assert!(window.shows("• Brüstungsgurt „zweite Haube“"));
    window.click("Abbrechen");
    assert_eq!(*window.project(), original);

    window.enter_number("Flanschbreite", "31.5");
    window.click("nur hier");
    assert_eq!(window.cap_profile(0).flange_width_m, Some(0.0315));
    assert_eq!(window.cap_profile(1), old);
    window.app.undo_project(true);
    window.settle();
    assert_eq!(*window.project(), original, "one step");

    // for all, with a drop-down; then without a question
    window.select_cutout(1);
    window.select_cutout(0);
    window.choose("Form", "Hut");
    assert!(window.shows(PROFILE_QUESTION));
    window.click("für alle 2 Stellen");
    for cutout in 0..2 {
        assert_eq!(window.cap_profile(cutout).shape, ProfileShape::Hat);
    }
    assert!(window.shows("Änderungen gelten auch für:"));
    window.enter_number("Flanschbreite", "0");
    assert!(!window.app.edit_scope.is_open());
    let width = window.cap_profile(1).flange_width_m.unwrap();
    assert!(width > 0.0, "the smallest width, not 0");
    // left as it was: nothing changes
    let before = window.project().clone();
    let field = window.field("Flanschbreite");
    window.click_at(field);
    window.enter();
    assert_eq!(*window.project(), before);
}

/// An own profile is edited without a question, becomes a definition, is
/// given up again; the page "Definitionen" edits the definition.
#[test]
fn cap_profile_is_made_and_assigned() {
    let _alone = alone();
    let mut window = Window::with_sill(false);
    let own = window.cap_profile(0);
    assert!(!window.shows("Gurtprofil:"), "nothing to choose");
    window.enter_number("Flanschbreite", "30");
    assert!(!window.app.edit_scope.is_open());
    assert_eq!(window.cap_profile(0).flange_width_m, Some(0.03));
    window.app.undo_project(true);
    assert_eq!(window.cap_profile(0), own);
    window.settle();

    window.click("Als Gurtprofil anlegen …");
    window.frame(vec![egui::Event::Text("rail".into())]);
    window.enter();
    let kind = DefinitionKind::SectionProfile;
    let names = |w: &Window| -> Vec<String> {
        let names = definition_edit::names(w.project(), kind);
        names.into_iter().map(String::from).collect()
    };
    let sill_name = |w: &Window| {
        let fuselage = w.project().components.fuselage.as_ref().unwrap();
        let sill = fuselage.cutouts[0].sill_longeron.clone();
        sill.unwrap().profile_name
    };
    assert_eq!(names(&window), ["rail"]);
    assert_eq!(sill_name(&window).as_deref(), Some("rail"));
    assert_eq!(window.cap_profile(0), own);
    window.choose("Gurtprofil:", "eigene Werte");
    assert_eq!(sill_name(&window), None);
    assert_eq!(window.cap_profile(0), own);
    window.choose("Gurtprofil:", "rail");
    assert_eq!(sill_name(&window).as_deref(), Some("rail"));

    // the definition itself, as saved and computed
    window.app.project_editor = Default::default();
    window.app.persistent.nav = Nav::Definitions;
    window.app.definitions.kind = kind;
    window.app.definitions.select(kind, "rail".into());
    window.settle();
    assert!(window.shows("Brüstungsgurt „"));
    let old = window.cap_profile(0).flange_width_m.unwrap();
    window.drag_and_release(window.field("Flanschbreite"), RIGHT);
    assert!(!window.app.edit_scope.is_open());
    let change = window.cap_profile(0).flange_width_m.unwrap() - old;
    assert!(change > 0.01, "{change}: ended by the command bar");
    window.choose("Form", "Hut");
    window.enter_number("Mittragende Wandhöhe", "40");
    window.choose("Crippling-Kurve", "keine (nicht nachgewiesen)");
    let now = window.cap_profile(0);
    assert_eq!(now.shape, ProfileShape::Hat);
    assert_eq!(now.effective_wall_height_m, Some(0.04));
    assert_eq!(now.crippling_curve, None);
    assert!(window.shows("wie Gurtbreite"));

    // a faulty own profile stays where it is
    window.app.edit_project(None, |p| {
        profile_edit::assign(p, 0, None);
        let fuselage = p.components.fuselage.as_mut().unwrap();
        let sill = fuselage.cutouts[0].sill_longeron.as_mut().unwrap();
        sill.profile.as_mut().unwrap().flange_width_m = None;
        true
    });
    window.app.persistent.nav = Nav::Fuselage;
    window.settle();
    let before = window.project().clone();
    assert!(window.shows("fehlt: ohne Flansch gerechnet"));
    window.click("Als Gurtprofil anlegen …");
    assert!(!window.shows("Abbrechen"), "no field for a name");
    assert_eq!(*window.project(), before);
}

/// A frame gets a new profile with start values; its values change at the
/// frame, with the question once another frame uses it; the page
/// "Definitionen" shows both uses.
#[test]
fn frame_profile_is_made_assigned_and_changed() {
    let _alone = alone();
    let mut window = Window::with_sill(false);
    let select = |w: &mut Window, index: usize| {
        w.app.view_state.fuselage_selection = Some(FuselageKey::Frame(index));
        w.settle();
    };
    let width_mm = |w: &Window, index: usize| {
        let p = w.project();
        let frame = &p.components.fuselage.as_ref().unwrap().frames[index];
        let profiles = &p.laminates.as_ref().unwrap().profiles;
        let mut profiles = profiles.iter();
        let used = profiles.find(|d| Some(&d.name) == frame.profile_name.as_ref());
        used.map(|d| 1000.0 * d.width_m.unwrap())
    };
    select(&mut window, 3);
    assert!(!window.shows("Spantprofil:"), "nothing to choose");
    window.click("Neues Spantprofil …");
    window.frame(vec![egui::Event::Text("ring".into())]);
    window.enter();
    window.settle();
    assert!(width_mm(&window, 3).is_some());
    assert!(window.shows("Ringmasse") && window.shows("Biegesteifigkeit"));
    assert!(window.shows("Startwerte"), "its values are assumptions");
    assert!(!window.shows("Crippling-Kurve"), "for caps only");
    window.enter_number("Breite an der Haut", "42");
    assert!(!window.app.edit_scope.is_open());
    assert!((width_mm(&window, 3).unwrap() - 42.0).abs() < 1e-9);

    select(&mut window, 5);
    window.choose("Spantprofil:", "ring");
    let shared = window.project().clone();
    window.enter_number("Breite an der Haut", "55");
    assert!(window.shows("„ring“ wird an 2 Stellen verwendet"));
    window.click("nur hier");
    assert!((width_mm(&window, 5).unwrap() - 55.0).abs() < 1e-9);
    assert!((width_mm(&window, 3).unwrap() - 42.0).abs() < 1e-9);
    window.app.undo_project(true);
    window.settle();
    assert_eq!(*window.project(), shared, "one step");
    window.choose("Spantprofil:", "ohne Profil");
    assert_eq!(width_mm(&window, 5), None);

    let kind = DefinitionKind::SectionProfile;
    window.app.project_editor = Default::default();
    window.app.persistent.nav = Nav::Definitions;
    window.app.definitions.kind = kind;
    window.app.definitions.select(kind, "ring".into());
    window.settle();
    assert!(window.shows("Spant „"));
    assert!(window.shows("Stapel an der Haut") && window.shows("Crippling-Kurve"));
}
