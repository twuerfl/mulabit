//! The input tables on the page of the V-n diagram, operated with the mouse
//! and keyboard in headless frames.

#[path = "common/window.rs"]
mod window;

use mulabit_core::project::table_edit::{self, Table};
use mulabit_core::project::{LoadCases, LoadSource};
use mulabit_gui::app::Nav;
use window::Window;

const LEGACY: &str = "legacy/LEGACY_PROJECT.json";
const EXPLICIT: &str = "legacy/LEGACY_PROJECT_EXPLICIT.json";
const NEEDED: &str =
    "Die Lastfallerzeugung braucht diesen Wert: Ohne ihn bricht die Berechnung ab.";

/// The page with the input tables.
fn vn(file: &str) -> Window {
    let mut window = Window::open(file);
    window.app.persistent.nav = Nav::ProjectVn;
    window.settle();
    assert!(!window.shows("Geschwindigkeiten ("));
    window.click("Bearbeiten");
    window
}

/// Heading of a table with its number of rows.
fn heading(window: &Window, table: Table) -> String {
    let count = table_edit::rows(window.project(), table).len();
    format!("{} ({count})", table.label())
}

/// Middle of a text in the tables below a heading.
fn below(window: &Window, heading: &str, text: &str) -> egui::Pos2 {
    let heading = window.place(heading);
    let below = window.texts.iter().filter(|(t, rect)| {
        t == text && rect.center().y > heading.y && rect.left() < heading.x + 200.0
    });
    let first = below.min_by(|a, b| a.1.top().total_cmp(&b.1.top()));
    first.unwrap_or_else(|| panic!("no {text:?}")).1.center()
}

/// Beside the tables a small window has no room for the diagram and the panel
/// with the envelope side by side: the panel is below, not over the diagram.
#[test]
fn small_window_with_the_tables() {
    let axis = "V [km/h]";
    let envelope = "Hüllkurve (CS 23.333)";
    let mut window = vn(LEGACY);
    assert!(window.place(envelope).x > window.place(axis).x);
    assert!(window.place(envelope).y < window.place(axis).y);
    window.size = egui::vec2(1100.0, 900.0);
    window.settle();
    assert!(window.place(envelope).y > window.place(axis).y);
}

/// The hint stands there before a speed of the load generator is deleted, not
/// for another one; deleting it is possible, computing then not.
#[test]
fn hint_before_a_needed_value_is_deleted() {
    let mut window = vn(LEGACY);
    window.app.edit_project(None, |p| {
        table_edit::add_entry(p, Table::Speeds, "own", 100.0).is_some()
            && table_edit::add_entry(p, Table::Speeds, "VB", 250.0).is_some()
    });
    window.settle();
    let original = window.project().clone();
    let speeds = heading(&window, Table::Speeds);
    window.click(&speeds);
    assert!(!window.shows("Die Lastfallerzeugung"));
    for (name, hint) in [
        ("VC", Some(NEEDED)),
        ("own", None),
        ("VB", Some("Böenlinien")),
    ] {
        window.click_at(below(&window, &speeds, name));
        assert_eq!(window.shows("nicht verwendet"), hint.is_none(), "{name}");
        match hint {
            Some(hint) => assert!(window.shows(hint), "{name}"),
            None => assert!(!window.shows("Die Lastfallerzeugung"), "{name}"),
        }
    }
    window.click_at(below(&window, &speeds, "VC"));
    window.click("Löschen");
    assert!(!window.project().speeds_kmh.contains_key("VC"));
    assert!(!window.shows(NEEDED));
    window.app.recompute_project();
    window.settle();
    assert!(window.app.project_editor.error.is_some());
    window.app.undo_project(true);
    window.settle();
    assert_eq!(*window.project(), original);

    let factors = heading(&window, Table::LoadFactors);
    window.click(&factors);
    window.click_at(below(&window, &factors, "maneuver_negative"));
    assert!(window.shows(NEEDED));
}

/// The VA of a mass case is deleted with the button at the entry: the hint
/// comes when the mouse is on it.
#[test]
fn hint_at_the_speed_of_a_mass_case() {
    let mut window = Window::open(LEGACY);
    window.app.persistent.nav = Nav::ProjectMasses;
    window.app.view_state.project_masses_edit = true;
    let project = window.project().clone();
    let tables = &mut window.app.input_tables;
    tables.open_row(&project, Table::MassCases, 0);
    window.settle();
    let entry = window.place("VA");
    let clear = window.texts.iter().filter(|(t, rect)| {
        t == "✖" && (rect.center().y - entry.y).abs() < 10.0 && rect.left() > entry.x
    });
    let clear = clear.min_by(|a, b| a.1.left().total_cmp(&b.1.left()));
    let clear = clear.expect("a button at the entry").1.center();
    assert!(!window.shows(NEEDED));
    window.frame(vec![egui::Event::PointerMoved(clear)]);
    // the hover text comes after a moment without moving
    for _ in 0..60 {
        window.frame(Vec::new());
    }
    assert!(window.shows(NEEDED));
    assert_eq!(*window.project(), project);
}

/// From entered to generated load cases: asked first, one step, computed.
#[test]
fn load_source_is_changed() {
    let mut window = vn(EXPLICIT);
    let original = window.project().clone();
    assert!(!window.shows("Lastfallerzeugung"), "nothing to enter there");
    window.click("Herkunft der Lastfälle");
    let choose = |window: &mut Window, now: &str, new: &str| {
        window.click(now);
        window.click(new);
    };
    let question = format!(
        "{} + {} + {} eingegebene Lastfälle",
        original.load_cases.wing.len(),
        original.load_cases.horizontal_tail.len(),
        original.load_cases.fuselage.len()
    );
    choose(&mut window, "eingegeben", "nach Bauvorschrift erzeugt");
    assert!(window.shows(&question));
    assert_eq!(*window.project(), original);
    window.click("Abbrechen");
    assert!(!window.shows(&question));
    assert_eq!(*window.project(), original);

    choose(&mut window, "eingegeben", "nach Bauvorschrift erzeugt");
    window.click("Entfernen und erzeugen");
    assert!(!window.shows(&question));
    let load_cases = &window.project().load_cases;
    assert_eq!(load_cases.source, LoadSource::Regulation);
    assert!(load_cases.wing.is_empty() && load_cases.regulation.is_some());
    assert!(window.shows("Lastfallerzeugung"));
    assert!(!window.shows("Lastfälle Flügel"));
    window.app.recompute_project();
    assert_eq!(window.app.project_editor.error, None);
    window.settle();
    assert!(window.shows("Hüllkurve (CS 23.333)"));

    // back: nothing to ask, no cases
    choose(&mut window, "nach Bauvorschrift erzeugt", "eingegeben");
    assert_eq!(window.project().load_cases.source, LoadSource::Explicit);
    assert!(window.shows("Lastfälle Flügel (0)"));
    window.app.undo_project(true);
    window.app.undo_project(true);
    assert_eq!(*window.project(), original);
}

/// Without an elevator the load generator has no start value: refused with a
/// reason, the project stays.
#[test]
fn load_source_without_a_start_value() {
    let mut window = vn(EXPLICIT);
    window.app.edit_project(None, |p| {
        p.load_cases = LoadCases::default();
        let tail = p.components.horizontal_tail.as_mut().unwrap();
        tail.control_surfaces.clear();
        true
    });
    window.settle();
    let before = window.project().clone();
    window.click("Herkunft der Lastfälle");
    window.click("eingegeben");
    window.click("nach Bauvorschrift erzeugt");
    assert!(window.shows("Nicht möglich"));
    assert_eq!(*window.project(), before);
}
