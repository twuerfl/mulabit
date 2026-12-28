//! The input tables on the page of the mass breakdown, operated with the
//! mouse and keyboard in headless frames.

#[path = "common/window.rs"]
mod window;

use mulabit_core::project::definition_edit::problems;
use mulabit_core::project::table_edit::{self, CgLimitsForm, Table};
use mulabit_core::project::{FrequencyLimits, OptimizerSettings};
use mulabit_gui::app::Nav;
use window::Window;

const LEGACY: &str = "legacy/LEGACY_PROJECT.json";
const MASS_CASES: &str = "Massenfälle (2)";

/// The page with the input tables.
fn masses(file: &str) -> Window {
    let mut window = Window::open(file);
    window.app.persistent.nav = Nav::ProjectMasses;
    window.settle();
    assert!(!window.shows("Massenfälle ("));
    window.click("Bearbeiten");
    window
}

/// Clicks a text in the tables: left of the results and below the tabs.
fn click_row(window: &mut Window, heading: &str, text: &str) {
    let heading = window.place(heading);
    let below = window.texts.iter().filter(|(t, rect)| {
        t == text && rect.center().y > heading.y && rect.left() < heading.x + 60.0
    });
    let row = below.min_by(|a, b| a.1.top().total_cmp(&b.1.top()));
    let row = row.unwrap_or_else(|| panic!("no row {text:?}")).1.center();
    window.click_at(row);
}

/// A number is a text until it is clicked; the sum of the mass case is
/// compared at once and can be taken.
#[test]
fn mass_of_a_case_is_entered() {
    let mut window = masses(LEGACY);
    let original = window.project().clone();
    assert!(!window.shows("Kraftstoff im Flügel [kg]"));
    window.click(MASS_CASES);
    assert!(window.shows("Kraftstoff im Flügel [kg]"), "a column");
    assert!(!window.shows("Zuladung [kg]"), "fields after a click");
    click_row(&mut window, MASS_CASES, "B");
    assert!(window.shows("Zuladung [kg]"));
    assert!(window.shows("Summe 998.00 kg, Massenfall 998.00 kg"));
    assert!(window.shows("Verwendet von") || window.shows("nicht verwendet"));

    let fields = window.place("Zuladung [kg]").y;
    let mass = window.texts.iter().filter(|(t, _)| t == "998");
    let mass = mass.max_by(|a, b| a.1.top().total_cmp(&b.1.top()));
    let mass = mass.unwrap().1.center();
    assert!(mass.y < fields);
    window.click_at(mass);
    window.type_text("990.5");
    window.enter();
    assert_eq!(window.project().mass_cases[1].mass_kg, 990.5);
    assert!(window.shows("Summe 998.00 kg, Massenfall 990.50 kg"));
    window.click("Summe übernehmen");
    assert_eq!(*window.project(), original);
    window.app.undo_project(true);
    assert_eq!(window.project().mass_cases[1].mass_kg, 990.5);
    window.app.undo_project(true);
    assert_eq!(*window.project(), original);
}

/// A new mass case and a copy get a free letter. The missing VA stands at the
/// case before and after computing, until it is entered.
#[test]
fn new_mass_case_needs_its_speed() {
    let mut window = masses(LEGACY);
    window.click(MASS_CASES);
    window.click("Neu");
    assert_eq!(window.project().mass_cases[2].name, "C");
    let missing = "unknown speed \"VA\" for mass case \"C\"";
    // the status bar and the command bar name the path before the message
    let at_field = |window: &Window| window.texts.iter().any(|(t, _)| t.starts_with(missing));
    assert!(at_field(&window));
    window.app.recompute_project();
    window.settle();
    assert!(window.app.project_editor.error.is_some());
    assert!(at_field(&window));

    // the second drop-down: the speeds; left without a value there is none
    let entry = |window: &Window| window.texts.iter().any(|(t, _)| t == "VA");
    window.click("hinzufügen");
    window.click("VA");
    assert!(entry(&window));
    window.click("Beschreibung");
    assert!(!entry(&window));
    assert!(window.project().mass_cases[2].speeds_kmh.is_empty());
    window.click("hinzufügen");
    window.click("VA");
    assert!(window.project().mass_cases[2].speeds_kmh.is_empty());
    window.type_text("300");
    window.enter();
    assert_eq!(window.project().mass_cases[2].speeds_kmh["VA"], 300.0);
    assert!(!at_field(&window));
    window.app.recompute_project();
    assert_eq!(window.app.project_editor.error, None);

    window.settle();
    window.click("Kopieren");
    assert_eq!(window.project().mass_cases[3].name, "D");
    window.click("Löschen");
    assert_eq!(window.project().mass_cases.len(), 3);
}

/// Renaming a mass case that the frequency limits of the optimizer name, and
/// taking it back: the other optimizer settings stay as they are now.
#[test]
fn undo_of_a_renamed_mass_case() {
    let mut window = masses(LEGACY);
    window.app.edit_project(None, |p| {
        let settings = p.optimizer.get_or_insert_with(OptimizerSettings::default);
        settings.frequency_limits = Some(FrequencyLimits {
            mass_case: Some("B".into()),
            ..Default::default()
        });
        true
    });
    window.settle();
    window.click(MASS_CASES);
    click_row(&mut window, MASS_CASES, "B");
    let field = window.field("Name");
    window.click_at(field);
    window.type_text("MTOW");
    window.enter();
    let limits = |window: &Window| {
        let settings = window.project().optimizer.clone().unwrap();
        settings.frequency_limits.unwrap().mass_case.unwrap()
    };
    assert_eq!(window.project().mass_cases[1].name, "MTOW");
    assert_eq!(limits(&window), "MTOW");
    assert!(window.shows("Umbenannt, Verweise geändert: 1"));
    assert!(window.shows("Optimierer: Frequenzgrenzen"));

    // a setting of the optimizer page is no step
    let project = window.app.project.as_mut().unwrap();
    let project = project.built.input_project_mut();
    let present = project.optimizer.as_mut().unwrap();
    present.max_plies_per_group += 1;
    let plies = present.max_plies_per_group;
    for (back, name) in [(true, "B"), (false, "MTOW"), (true, "B")] {
        window.app.undo_project(back);
        assert_eq!(window.project().mass_cases[1].name, name);
        assert_eq!(limits(&window), name);
        assert!(problems(window.project()).is_empty());
        let settings = window.project().optimizer.as_ref().unwrap();
        assert_eq!(settings.max_plies_per_group, plies);
    }
}

/// A used point is not deleted; the limits get another form and back by undo;
/// a message of the validation marks its field.
#[test]
fn points_limits_and_items() {
    let mut window = masses(LEGACY);
    let original = window.project().clone();
    let points = format!("Bezugspunkte ({})", original.reference_points.len());
    window.click(&points);
    click_row(&mut window, &points, "nose_wheel");
    window.click("Löschen");
    assert_eq!(*window.project(), original, "it is used");
    assert!(window.shows("Aufstandspunkt Bugrad"), "by the nose gear");
    window.click(&points);

    window.click("Schwerpunktgrenzen (1)");
    window.click("je Masse");
    let form = table_edit::cg_limits_form(window.project());
    assert_eq!(form, CgLimitsForm::ByMass);
    window.app.undo_project(true);
    assert_eq!(*window.project(), original);

    let step = |p: &mut _| table_edit::set(p, Table::MassItems, 0, "mass_kg", (-1.0).into());
    window.app.edit_project(None, step);
    window.settle();
    let items = original.mass_breakdown.as_ref().unwrap().items.len();
    let items = format!("Posten der Massenaufstellung ({items})");
    assert!(
        !window.shows("mass_breakdown.items[0]"),
        "not above the tables"
    );
    window.click(&items);
    click_row(&mut window, &items, "engine_group");
    let errors = mulabit_core::project::validate(window.project());
    assert!(!errors.is_empty());
    for error in errors {
        assert!(window.shows(&error.message), "{}", error.message);
    }
}

/// Without a mass breakdown the page offers one; it starts with an
/// assumption that its note names.
#[test]
fn new_mass_breakdown() {
    let mut window = masses("legacy/LEGACY_PROJECT_EXPLICIT.json");
    assert!(window.project().mass_breakdown.is_none());
    assert!(window.shows("Keine Massenaufstellung im Projekt"));
    assert!(!window.shows("Posten der Massenaufstellung"));
    window.click("Leermasse");
    window.click("Massenaufstellung anlegen");
    let breakdown = window.project().mass_breakdown.as_ref().unwrap();
    assert!(breakdown.note.as_ref().unwrap().contains("Annahme"));
    assert!(window.shows("Posten der Massenaufstellung"));
}
