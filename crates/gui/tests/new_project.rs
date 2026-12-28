//! The start form of a new project and the name and description on the page
//! of the aircraft, operated with the mouse and keyboard in headless frames.

#[path = "common/window.rs"]
mod window;

use mulabit_core::project::new_project::Template;
use mulabit_gui::app::Nav;
use std::path::PathBuf;
use window::Window;

const LEGACY: &str = "legacy/LEGACY_PROJECT.json";
const CREATE: &str = "Datei wählen und anlegen…";

fn form() -> Window {
    let mut window = Window::open(LEGACY);
    window.settle();
    window.click("Datei");
    window.click("Neues Projekt…");
    assert!(window.shows("Name fehlt"));
    window
}

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("mulabit-gui-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

/// Template, name and size are entered, the other values follow or are
/// entered after a click; the file is written and opened.
#[test]
fn a_project_is_created_from_a_template() {
    let dir = scratch("new");
    let mut window = form();
    assert!(window.shows("für die neue Größe nicht nachgewiesen"));
    // the name has the keyboard
    window.type_text("Tourer");
    window.settle();
    assert!(!window.shows("Name fehlt"));
    window.click(Template::Vtail4.label());
    window.enter_number("Spannweite [m]", "11");
    window.enter_number("Abflugmasse [kg]", "1600");
    assert!(window.shows("Insassen bis 384 kg"));

    let power = |window: &Window| {
        let texts = window.texts.iter().map(|(t, _)| t.clone());
        texts.into_iter().find(|t| t.starts_with("Dauerleistung"))
    };
    let scaled = power(&window).unwrap();
    window.click(&scaled);
    window.enter_number("Dauerleistung [kW]", "250");
    // another value is selected: the first is a text again
    let speed = window.texts.iter().find(|(t, _)| t.starts_with("Reise"));
    let speed = speed.unwrap().0.clone();
    window.click(&speed);
    assert_eq!(power(&window).unwrap(), "Dauerleistung [kW]: 250.0");
    assert!(window.shows("eingegeben"));

    // refused: an existing file the dialog did not ask about
    let file = dir.join("tourer.json");
    std::fs::write(&file, "own").unwrap();
    window.app.create_project(&dir.join("tourer"));
    window.settle();
    assert!(window.shows("gibt es schon"));
    assert_eq!(std::fs::read_to_string(&file).unwrap(), "own");
    std::fs::remove_file(&file).unwrap();

    window.app.create_project(&dir.join("tourer"));
    window.settle();
    assert!(!window.shows(CREATE), "the form is closed");
    assert_eq!(window.app.persistent.nav, Nav::Aircraft);
    assert!(!window.app.project_dirty());
    assert_eq!(window.app.project.as_ref().unwrap().path, file);
    let project = window.project();
    assert_eq!(project.name, "Tourer");
    assert_eq!(project.components.wing.deck_name, "TOURER");
    let tip = project.components.wing.planform.chord.last().unwrap();
    assert_eq!(tip.y_m, 5.5);
    assert_eq!(project.mass_cases[0].mass_kg, 1600.0);
    assert_eq!(project.mass_cases[0].loading_kg["pilot"], 111.0);
    let regulation = project.load_cases.regulation.as_ref().unwrap();
    assert_eq!(regulation.engine.as_ref().unwrap().power_kw, 250.0);
    let text = std::fs::read_to_string(&file).unwrap();
    let written = mulabit_core::project::from_json(&text).unwrap();
    assert_eq!(&written, project);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A size that cannot be is said at its field; unsaved changes are asked
/// about before a file is chosen; cancelling keeps the opened project.
#[test]
fn problems_and_unsaved_changes_come_before_the_file() {
    let mut window = form();
    window.type_text("Tourer");
    window.settle();
    window.enter_number("Abflugmasse [kg]", "150");
    assert!(window.shows("zu klein: die Insassen wiegen"));
    window.click(CREATE);
    assert!(window.app.pending_action.is_none(), "disabled");
    // possible for the occupants, not for the parts: known after the click
    window.enter_number("Abflugmasse [kg]", "175");
    assert!(!window.shows("zu klein"));
    window.app.edit_project(None, |p| {
        p.name.push('!');
        true
    });
    window.click(CREATE);
    assert!(window.shows("kg Leermasse"));
    assert!(window.app.pending_action.is_none());

    window.enter_number("Abflugmasse [kg]", "900");
    assert!(!window.shows("kg Leermasse"));
    window.click(CREATE);
    assert!(window.app.pending_action.is_some());
    assert!(window.shows("Ungespeicherte Änderungen") && !window.shows(CREATE));
    window.click("Abbrechen");
    assert!(window.shows(CREATE), "back at the form with its entries");
    window.click("Abbrechen");
    assert!(!window.shows(CREATE));
    assert!(window.project().name.ends_with('!') && window.app.project_dirty());
}

/// The window as it opens shows the whole form; in a low one the entries
/// scroll and the buttons stay inside.
#[test]
fn the_form_fits_the_window() {
    let mut window = form();
    window.size = egui::vec2(1280.0, 820.0);
    window.settle();
    let place = |window: &Window, text: &str| {
        let mut texts = window.texts.iter();
        texts.find(|(t, _)| t.contains(text)).expect("a text").1
    };
    let plies = place(&window, "nicht nachgewiesen");
    assert!(plies.bottom() <= place(&window, CREATE).top(), "{plies:?}");
    window.size = egui::vec2(640.0, 400.0);
    window.settle();
    for button in [CREATE, "Abbrechen"] {
        let place = place(&window, button);
        assert!(place.top() > 0.0 && place.bottom() < 400.0, "{place:?}");
    }
    window.click("Abbrechen");
    assert!(!window.shows(CREATE));
}

/// Name and description are fields after a click on the page of the aircraft;
/// each change is one step to undo.
#[test]
fn name_and_description_are_edited() {
    let mut window = Window::open(LEGACY);
    window.app.persistent.nav = Nav::Aircraft;
    window.settle();
    let original = window.project().clone();
    assert!(!window.shows(&original.description.join("\n")));
    window.click("Name und Beschreibung");
    window.click(&original.name);
    window.type_text("Tourer");
    window.enter();
    assert_eq!(window.project().name, "Tourer");
    assert!(window.shows("Flugzeug: Tourer"));

    let shown = original.description.join("\n");
    let place = window.texts.iter().find(|(t, _)| *t == shown);
    let place = place.expect("the description").1.left_top() + egui::vec2(20.0, 8.0);
    window.click_at(place);
    window.type_text("first line\nsecond line\n");
    window.click("Beschreibung");
    assert_eq!(window.project().description, ["first line", "second line"]);

    // no empty name
    window.click("Tourer");
    window.type_text(" ");
    window.enter();
    assert_eq!(window.project().name, "Tourer");
    window.app.undo_project(true);
    assert_eq!(window.project().description, original.description);
    window.app.undo_project(true);
    assert_eq!(window.project(), &original);
}
