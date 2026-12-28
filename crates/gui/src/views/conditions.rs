//! Material data sets and environments of the opened project: lists of
//! names; the values appear after a click on a data set or an environment.
//! Changes: [`mulabit_core::project::condition_edit`]; undo, computation and
//! saving: [`super::project_editor`]. The messages of the validation stand
//! at the field they name.

use super::layup::owner_label;
use super::project_editor::{command_bar, Problems};
use super::{status_critical, status_warning};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::{DragValue, RichText};
use mulabit_core::project::condition_edit::{
    self as edit, DataSetEdit, EnvironmentEdit, MaterialRef,
};
use mulabit_core::project::{HorizontalSurfaceRole, MoistureState, Project, BASE_CONDITION};

/// Relative change of a number per pixel of dragging [-].
const DRAG_SHARE: f64 = 0.002;
/// Smallest change of a number per pixel.
const DRAG_MIN: f64 = 0.001;
/// Largest number that can be entered [MPa]: above every modulus.
const LARGEST_VALUE: f64 = 1e7;
/// Decimals shown at most.
const DECIMALS: usize = 4;
/// Entered test temperatures [deg C].
const TEMPERATURE_RANGE_C: std::ops::RangeInclusive<f64> = -100.0..=300.0;
/// Width of the lists and of the text fields [px].
const LIST_WIDTH_PX: f32 = 430.0;
const TEXT_WIDTH_PX: f32 = 320.0;
/// Distance of the values from the list [px].
const EDITOR_MARGIN_PX: f32 = 8.0;

/// What the page shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Selection {
    /// A material and one of its data sets; None: the base values.
    DataSet(MaterialRef, Option<usize>),
    Environment(usize),
}

/// State of the page.
#[derive(Default)]
pub struct State {
    /// This page instead of the cards of the deck.
    pub active: bool,
    pub selection: Option<Selection>,
}

/// Start of the paths with a field on this page.
const SHOWN_PATHS: [&str; 3] = [
    "laminates.ply_materials[",
    "laminates.core_materials[",
    "environments[",
];

/// The switch between the cards of the deck and this page; true: this page.
pub fn tabs(app: &mut MulabitApp, ui: &mut egui::Ui) -> bool {
    let laminates = app
        .project
        .as_ref()
        .and_then(|p| p.built.input_project().laminates.as_ref());
    if laminates.is_none() {
        return false;
    }
    ui.horizontal(|ui| {
        let active = &mut app.conditions.active;
        ui.selectable_value(active, false, tr("Karten des Bauteils"));
        ui.selectable_value(active, true, tr("Datensätze und Umgebungen"));
    });
    ui.separator();
    app.conditions.active
}

/// Id of the typed text of a [`text_field`]; the field itself has "field"
/// below it.
fn text_id(id: &str) -> egui::Id {
    egui::Id::unique(("conditions_text", id))
}

/// Id of the field of a [`text_field`], to give it the keyboard focus.
pub(super) fn text_field_id(id: &str) -> egui::Id {
    text_id(id).with("field")
}

/// A text field that reports its text when it is left.
pub(super) fn text_field(
    ui: &mut egui::Ui,
    id: &str,
    now: &str,
    multiline: bool,
) -> Option<String> {
    wide_text_field(ui, id, now, multiline, TEXT_WIDTH_PX)
}

/// A [`text_field`] of this width [px].
pub(super) fn wide_text_field(
    ui: &mut egui::Ui,
    id: &str,
    now: &str,
    multiline: bool,
    width: f32,
) -> Option<String> {
    let field_id = text_field_id(id);
    let id = text_id(id);
    let mut text = ui
        .data(|d| d.get_temp::<String>(id))
        .unwrap_or_else(|| now.to_string());
    let field = if multiline {
        egui::TextEdit::multiline(&mut text).desired_rows(2)
    } else {
        egui::TextEdit::singleline(&mut text)
    };
    let field = field.id(field_id).desired_width(width);
    // a grid gives its column only the width of the last frame
    let cell = ui.scope(|ui| {
        ui.set_min_width(width);
        ui.add(field)
    });
    let response = cell.inner;
    if response.has_focus() {
        ui.data_mut(|d| d.insert_temp(id, text));
        return None;
    }
    ui.data_mut(|d| d.remove::<String>(id));
    (response.lost_focus() && text != now).then_some(text)
}

/// Label of a number of a data set.
fn value_label(key: &str) -> &str {
    match key {
        "e1_mpa" => "E1 [MPa]",
        "e2_mpa" => "E2 [MPa]",
        "g12_mpa" => "G12 [MPa]",
        "nu12" => "ν12",
        "strength.tension_1_mpa" => "X_t [MPa]",
        "strength.compression_1_mpa" => "X_c [MPa]",
        "strength.tension_2_mpa" => "Y_t [MPa]",
        "strength.compression_2_mpa" => "Y_c [MPa]",
        "strength.shear_12_mpa" => "S [MPa]",
        "shear_modulus_xz_mpa" => "G_xz [MPa]",
        "shear_modulus_yz_mpa" => "G_yz [MPa]",
        "e_in_plane_mpa" => tr("E in der Ebene [MPa]"),
        "g_in_plane_mpa" => tr("G in der Ebene [MPa]"),
        "shear_strength_xz_mpa" => tr("Schubfestigkeit L, τ_xz [MPa]"),
        "shear_strength_yz_mpa" => tr("Schubfestigkeit W, τ_yz [MPa]"),
        "compressive_strength_mpa" => tr("Druckfestigkeit [MPa]"),
        "e_through_thickness_mpa" => "E_z [MPa]",
        other => other,
    }
}

fn moisture_label(moisture: MoistureState) -> &'static str {
    tr(moisture.label())
}

/// The materials with their names.
fn materials(project: &Project) -> Vec<(MaterialRef, &str)> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let plies = laminates.ply_materials.iter().enumerate();
    let cores = laminates.core_materials.iter().enumerate();
    plies
        .map(|(i, m)| (MaterialRef::Ply(i), m.name.as_str()))
        .chain(cores.map(|(i, m)| (MaterialRef::Core(i), m.name.as_str())))
        .collect()
}

/// What a click asks for; applied after drawing.
enum Action {
    Select(Option<Selection>),
    Value(MaterialRef, Option<usize>, &'static str, f64),
    DataSet(MaterialRef, usize, DataSetEdit),
    AddDataSet(MaterialRef),
    RemoveDataSet(MaterialRef, usize),
    Environment(usize, EnvironmentEdit),
    AddEnvironment,
    RemoveEnvironment(usize),
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(project) = app
        .project
        .as_ref()
        .map(|p| p.built.input_project().clone())
    else {
        return;
    };
    let problems = Problems::of(app, &project);
    let free = app.project_locked().is_none();
    let selection = app.conditions.selection;
    let role = project.horizontal_surface_role();
    let mut action = None;
    if app.project_editor.active() {
        problems.show_elsewhere(ui, &SHOWN_PATHS);
        command_bar(app, ui, problems.valid());
        ui.separator();
    } else if let Some(reason) = app.project_locked() {
        ui.colored_label(status_warning(ui.visuals().dark_mode), reason);
    }
    egui::Panel::left("conditions_list")
        .resizable(true)
        .default_size(LIST_WIDTH_PX)
        .show(ui, |ui| {
            let area = egui::ScrollArea::both().auto_shrink(false);
            area.show(ui, |ui| {
                lists(ui, &project, &problems, selection, free, &mut action);
            });
        });
    egui::ScrollArea::both()
        .id_salt("conditions_editor")
        .show(ui, |ui| {
            let margin = egui::Frame::NONE.inner_margin(EDITOR_MARGIN_PX);
            margin.show(ui, |ui| {
                ui.add_enabled_ui(free, |ui| match selection {
                    Some(Selection::DataSet(material, set)) => {
                        data_set(ui, &project, &problems, material, set, &mut action);
                    }
                    Some(Selection::Environment(index)) => {
                        environment(ui, &project, &problems, index, role, &mut action);
                    }
                    None => {
                        ui.weak(tr("Datensatz oder Umgebung anklicken: Werte bearbeiten"));
                    }
                })
            });
        });
    if let Some(action) = action {
        apply(app, action);
    }
}

/// Name of a data set or environment, marked when a message belongs to it.
fn entry(
    ui: &mut egui::Ui,
    selected: bool,
    name: &str,
    problems: &Problems,
    path: &str,
) -> egui::Response {
    let mut text = RichText::new(name);
    if problems.within(path) {
        text = text.color(status_critical(ui.visuals().dark_mode)).strong();
    }
    ui.selectable_label(selected, text)
}

fn lists(
    ui: &mut egui::Ui,
    project: &Project,
    problems: &Problems,
    selection: Option<Selection>,
    free: bool,
    action: &mut Option<Action>,
) {
    ui.strong(tr("Datensätze der Werkstoffe"));
    egui::Grid::new("condition_materials")
        .striped(true)
        .show(ui, |ui| {
            for (material, name) in materials(project) {
                ui.label(name);
                ui.horizontal(|ui| {
                    let sets = edit::data_sets(project, material);
                    let base = Selection::DataSet(material, None);
                    // messages at the data sets belong to those
                    let base_problem = edit::values(project, material, None)
                        .iter()
                        .any(|(key, _)| problems.within(&format!("{}.{key}", material.path(None))));
                    let mut text = RichText::new(BASE_CONDITION);
                    if base_problem {
                        text = text.color(status_critical(ui.visuals().dark_mode)).strong();
                    }
                    if ui
                        .selectable_label(selection == Some(base), text)
                        .on_hover_text(tr("Grundwerte des Werkstoffs"))
                        .clicked()
                    {
                        *action = Some(Action::Select(Some(base)));
                    }
                    for (k, set) in sets.iter().enumerate() {
                        let own = Selection::DataSet(material, Some(k));
                        let path = material.path(Some(k));
                        let hover = format!(
                            "{} °C, {}\n{}",
                            set.temperature_c,
                            moisture_label(set.moisture),
                            set.source
                        );
                        if entry(ui, selection == Some(own), set.condition, problems, &path)
                            .on_hover_text(hover)
                            .clicked()
                        {
                            *action = Some(Action::Select(Some(own)));
                        }
                    }
                    if ui
                        .add_enabled(free, egui::Button::new("+").small())
                        .on_hover_text(tr("Datensatz hinzufügen (Kopie der Grundwerte)"))
                        .clicked()
                    {
                        *action = Some(Action::AddDataSet(material));
                    }
                });
                ui.end_row();
            }
        });
    ui.add_space(10.0);
    ui.strong(tr("Umgebungen"));
    if project.environments.is_empty() {
        ui.weak(tr("keine: gerechnet wird mit den Grundwerten"));
    }
    for (i, e) in project.environments.iter().enumerate() {
        ui.horizontal(|ui| {
            let own = Selection::Environment(i);
            let path = edit::environment_path(i);
            if entry(ui, selection == Some(own), &e.name, problems, &path).clicked() {
                *action = Some(Action::Select(Some(own)));
            }
            let mut text = e.condition.clone();
            if !e.zones.is_empty() {
                text += &trf!(", {} Zonen anders", ", {} zones differ", e.zones.len());
            }
            if let Some(cases) = &e.load_cases {
                text += &trf!(", nur {}", ", only {}", cases.join(", "));
            }
            ui.weak(text);
            if i == 0 {
                ui.weak(tr("(Detailansichten)"))
                    .on_hover_text(tr("Die erste Umgebung gibt die ausführlichen Ergebnisse."));
            }
        });
    }
    if ui
        .add_enabled(free, egui::Button::new(tr("Umgebung hinzufügen")))
        .clicked()
    {
        *action = Some(Action::AddEnvironment);
    }
}

fn data_set(
    ui: &mut egui::Ui,
    project: &Project,
    problems: &Problems,
    material: MaterialRef,
    set: Option<usize>,
    action: &mut Option<Action>,
) {
    let values = edit::values(project, material, set);
    let name = materials(project)
        .into_iter()
        .find(|m| m.0 == material)
        .map(|m| m.1);
    let (Some(name), false) = (name, values.is_empty()) else {
        return;
    };
    let path = material.path(set);
    let id = |field: &str| format!("{path}.{field}");
    if let Some(k) = set {
        let head = edit::data_sets(project, material)[k];
        ui.strong(format!("{name}: {}", head.condition));
        egui::Grid::new("data_set_head").show(ui, |ui| {
            ui.label(tr("Bedingung"));
            if let Some(text) = text_field(ui, &id("condition"), head.condition, false) {
                *action = Some(Action::DataSet(material, k, DataSetEdit::Condition(text)));
            }
            problems.show(ui, &id("condition"));
            ui.end_row();
            ui.label("T [°C]");
            let mut temperature = head.temperature_c;
            let field = DragValue::new(&mut temperature)
                .range(TEMPERATURE_RANGE_C)
                .clamp_existing_to_range(false)
                .max_decimals(1)
                .update_while_editing(false);
            if ui.add(field).changed() {
                let edit = DataSetEdit::Temperature(temperature);
                *action = Some(Action::DataSet(material, k, edit));
            }
            problems.show(ui, &id("temperature_c"));
            ui.end_row();
            ui.label(tr("Feuchte"));
            ui.horizontal(|ui| {
                for state in [MoistureState::Dry, MoistureState::Wet] {
                    if ui
                        .selectable_label(head.moisture == state, moisture_label(state))
                        .clicked()
                    {
                        *action = Some(Action::DataSet(material, k, DataSetEdit::Moisture(state)));
                    }
                }
            });
            ui.end_row();
            ui.label(tr("Quelle"));
            if let Some(text) = text_field(ui, &id("source"), head.source, true) {
                *action = Some(Action::DataSet(material, k, DataSetEdit::Source(text)));
            }
            problems.show(ui, &id("source"));
            ui.end_row();
        });
    } else {
        ui.strong(format!("{name}: {BASE_CONDITION}"));
        ui.weak(tr("Grundwerte des Werkstoffs"));
    }
    ui.add_space(6.0);
    let base = edit::values(project, material, None);
    egui::Grid::new("data_set_values")
        .striped(true)
        .show(ui, |ui| {
            if set.is_some() {
                ui.label("");
                ui.label("");
                ui.weak(BASE_CONDITION);
                ui.end_row();
            }
            for ((key, value), (_, reference)) in values.iter().zip(&base) {
                ui.label(value_label(key));
                match value {
                    Some(value) => {
                        let mut new = *value;
                        let field = DragValue::new(&mut new)
                            .range(0.0..=LARGEST_VALUE)
                            .clamp_existing_to_range(false)
                            .speed((value.abs() * DRAG_SHARE).max(DRAG_MIN))
                            .max_decimals(DECIMALS)
                            .update_while_editing(false);
                        if ui.add(field).changed() {
                            *action = Some(Action::Value(material, set, key, new));
                        }
                    }
                    None => {
                        ui.weak("–");
                    }
                }
                if set.is_some() {
                    ui.weak(reference.map_or("–".into(), |v| format!("{v}")));
                }
                problems.show(ui, &id(key));
                ui.end_row();
            }
        });
    if let Some(k) = set {
        ui.add_space(6.0);
        if ui
            .button(tr("Datensatz entfernen"))
            .on_hover_text(tr(
                "Umgebungen, die ihn brauchen, melden danach den Fehler.",
            ))
            .clicked()
        {
            *action = Some(Action::RemoveDataSet(material, k));
        }
    }
}

/// Choice of a condition; those a material lacks are marked.
fn condition_box(ui: &mut egui::Ui, id: &str, project: &Project, now: &str) -> Option<String> {
    let mut chosen = now.to_string();
    egui::ComboBox::from_id_salt(("condition_box", id))
        .selected_text(now)
        .show_ui(ui, |ui| {
            for name in edit::conditions(project) {
                let without = edit::materials_without(project, &name);
                let text = if without.is_empty() {
                    RichText::new(&name)
                } else {
                    RichText::new(&name).weak()
                };
                let response = ui.selectable_value(&mut chosen, name, text);
                if !without.is_empty() {
                    response.on_hover_text(trf!(
                        "ohne Datensatz: {}",
                        "without a data set: {}",
                        without.join(", ")
                    ));
                }
            }
        });
    (chosen != now).then_some(chosen)
}

fn environment(
    ui: &mut egui::Ui,
    project: &Project,
    problems: &Problems,
    index: usize,
    role: HorizontalSurfaceRole,
    action: &mut Option<Action>,
) {
    let Some(e) = project.environments.get(index) else {
        return;
    };
    let path = edit::environment_path(index);
    let id = |field: &str| format!("{path}.{field}");
    let mut change = None;
    ui.strong(trf!("Umgebung {}", "Environment {}", e.name));
    problems.show(ui, &path);
    egui::Grid::new("environment_head").show(ui, |ui| {
        ui.label(tr("Name"));
        if let Some(text) = text_field(ui, &id("name"), &e.name, false) {
            change = Some(EnvironmentEdit::Name(text));
        }
        problems.show(ui, &id("name"));
        ui.end_row();
        ui.label(tr("Bedingung aller übrigen Zonen"));
        if let Some(name) = condition_box(ui, &path, project, &e.condition) {
            change = Some(EnvironmentEdit::Condition(name));
        }
        problems.show(ui, &id("condition"));
        ui.end_row();
        ui.label(tr("Nur Lastfälle")).on_hover_text(tr(
            "Je Zeile ein Paragraph der Bauvorschrift (23.473 schließt 23.473(d) ein) oder ein genauer Lastfalltitel; leer: alle Lastfälle",
        ));
        let cases = e.load_cases.clone().unwrap_or_default();
        if let Some(text) = text_field(ui, &id("load_cases"), &cases.join("\n"), true) {
            let lines = text.lines().map(str::trim).filter(|l| !l.is_empty());
            change = Some(EnvironmentEdit::LoadCases(lines.map(String::from).collect()));
        }
        ui.vertical(|ui| {
            problems.show(ui, &id("load_cases"));
            for k in 0..cases.len() {
                problems.show(ui, &id(&format!("load_cases[{k}]")));
            }
        });
        ui.end_row();
    });
    ui.add_space(6.0);
    ui.strong(tr("Zonen mit anderer Bedingung"));
    problems.show(ui, &id("zones"));
    let zone_text = |component: &str, zone: &str| {
        let owner = if component == "fuselage" {
            tr("Rumpf, alle Abschnitte").to_string()
        } else {
            owner_label(component, role)
        };
        format!("{owner}: {zone}")
    };
    egui::Grid::new("environment_zones")
        .striped(true)
        .show(ui, |ui| {
            for (k, z) in e.zones.iter().enumerate() {
                ui.label(zone_text(&z.component, &z.zone));
                let at = id(&format!("zones[{k}]"));
                if let Some(condition) = condition_box(ui, &at, project, &z.condition) {
                    change = Some(EnvironmentEdit::ZoneCondition {
                        index: k,
                        condition,
                    });
                }
                if ui.small_button("−").clicked() {
                    change = Some(EnvironmentEdit::RemoveZone { index: k });
                }
                problems.show(ui, &at);
                ui.end_row();
            }
        });
    egui::ComboBox::from_id_salt("environment_add_zone")
        .selected_text(tr("Zone hinzufügen"))
        .show_ui(ui, |ui| {
            for (component, zone) in edit::zones(project) {
                let listed = e.zones.iter().any(|z| {
                    z.zone == zone
                        && (z.component == component
                            || z.component == "fuselage" && component.starts_with("fuselage/")
                            || component == "fuselage" && z.component.starts_with("fuselage/"))
                });
                if listed {
                    continue;
                }
                if ui
                    .selectable_label(false, zone_text(&component, &zone))
                    .clicked()
                {
                    // the entry is there to differ
                    let condition = edit::conditions(project)
                        .into_iter()
                        .find(|c| *c != e.condition)
                        .unwrap_or_else(|| e.condition.clone());
                    change = Some(EnvironmentEdit::AddZone {
                        component,
                        zone,
                        condition,
                    });
                }
            }
        });
    ui.add_space(6.0);
    if ui.button(tr("Umgebung entfernen")).clicked() {
        *action = Some(Action::RemoveEnvironment(index));
    }
    if let Some(change) = change {
        *action = Some(Action::Environment(index, change));
    }
}

fn apply(app: &mut MulabitApp, action: Action) {
    match action {
        Action::Select(selection) => app.conditions.selection = selection,
        Action::Value(material, set, key, value) => {
            let step = format!("{}.{key}", material.path(set));
            app.edit_project(Some(step), |p| {
                edit::set_value(p, material, set, key, value)
            });
        }
        Action::DataSet(material, set, change) => {
            // dragging the temperature is one step
            let step = matches!(change, DataSetEdit::Temperature(_))
                .then(|| format!("{}.temperature_c", material.path(Some(set))));
            app.edit_project(step, |p| edit::edit_data_set(p, material, set, &change));
        }
        Action::AddDataSet(material) => {
            let mut new = None;
            app.edit_project(None, |p| {
                new = edit::add_data_set(p, material);
                new.is_some()
            });
            if new.is_some() {
                app.conditions.selection = Some(Selection::DataSet(material, new));
            }
        }
        Action::RemoveDataSet(material, set) => {
            app.edit_project(None, |p| edit::remove_data_set(p, material, set));
            app.conditions.selection = None;
        }
        Action::Environment(index, change) => {
            app.edit_project(None, |p| edit::edit_environment(p, index, &change));
        }
        Action::AddEnvironment => {
            let mut new = 0;
            if app.edit_project(None, |p| {
                new = edit::add_environment(p);
                true
            }) {
                app.conditions.selection = Some(Selection::Environment(new));
            }
        }
        Action::RemoveEnvironment(index) => {
            app.edit_project(None, |p| edit::remove_environment(p, index));
            app.conditions.selection = None;
        }
    }
}
