//! Named cross sections of the fuselage: the cross section of a selected
//! station (choosing, scaling, making one from the numbers of the station),
//! changes at a station through the question for the scope
//! ([`super::edit_scope`]), and the values and shape of a definition for the
//! page "Definitionen" and the fuselage page. Changes of the project:
//! [`mulabit_core::project::cross_section_edit`].

use super::definitions;
use super::edit_scope::SharedEdit;
use super::geometry_editor::{edited, field_hint, field_label};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::DragValue;
use egui_plot::{Line, Plot, PlotPoints};
use mulabit_core::project::cross_section_edit::{self, SectionScale, StationChange, StationSize};
use mulabit_core::project::definition_edit::{self, DefinitionKind, Scope};
use mulabit_core::project::derive::SECTION_SCALE_RANGE;
use mulabit_core::project::geometry_drag::{self, SectionValues};
use mulabit_core::project::geometry_edit::GeometryField;
use mulabit_core::project::{FuselageCrossSection, Project};

/// Key of the heading of the cross sections on the fuselage page
/// ([`super::geometry_tables::header_id`]).
pub const SECTIONS_KEY: &str = "cross_sections";
/// Width of the drop-down and of the field for a new name [px].
const CHOICE_WIDTH_PX: f32 = 180.0;
/// Change per pixel while dragging a length [m].
const DRAG_M: f64 = 0.002;
/// Change per pixel while dragging a shape factor or a scale.
const DRAG_FACTOR: f64 = 0.002;
/// Decimals of a length [m], a shape factor and a scale.
const DECIMALS: usize = 3;
/// Height of the drawing of a definition [px].
const DRAWING_HEIGHT_PX: f32 = 220.0;
/// Shape factor of an ellipse: the start of an own factor of a cross section
/// that no station uses.
const ELLIPSE_FACTOR: f64 = 1.0;

/// A station of the side outline as the element of [`super::edit_scope`].
pub fn station_element(index: usize) -> String {
    format!("fuselage/height/{index}")
}

/// Is the entered value another one at the shown decimals? A field that is
/// left as it was reports its rounded text.
pub fn differs(entered: f64, shown: f64, decimals: usize) -> bool {
    format!("{entered:.decimals$}") != format!("{shown:.decimals$}")
}

impl MulabitApp {
    /// Changes a station of the fuselage outline. A size or shape factor of a
    /// cross section that other stations use too: the dialog asks first.
    /// `key`: the value that changes, as in [`MulabitApp::edit_project`].
    pub fn edit_station(&mut self, index: usize, key: Option<String>, change: StationChange) {
        let Some(state) = self.project.as_ref() else {
            return;
        };
        let project = state.built.input_project();
        let Some(section) = cross_section_edit::station_section(project, index) else {
            self.edit_project(key, |project| {
                cross_section_edit::edit_station(project, index, &change, Scope::All)
            });
            return;
        };
        let edit = SharedEdit {
            element: station_element(index),
            kind: DefinitionKind::CrossSection,
            name: section.name.clone(),
            // a change that only moves the station asks nothing: both scopes
            // give the same project
            other_places: cross_section_edit::other_uses(project, index),
            key,
            change: Box::new(move |project, scope| {
                cross_section_edit::edit_station(project, index, &change, scope)
            }),
        };
        self.edit_shared(edit);
    }

    /// Gives a station a cross section, None: its own numbers. Says so if the
    /// size of the station could not be kept.
    pub fn assign_cross_section(&mut self, index: usize, name: Option<&str>, size: StationSize) {
        let mut result = None;
        self.edit_project(None, |project| {
            result = cross_section_edit::assign(project, index, name, size);
            result.is_some()
        });
        if size == StationSize::Station && result == Some(StationSize::Definition) {
            self.message = Some((
                tr("Die Maße der Station lassen sich nicht mit je einem Faktor für Breite und Höhe halten: Es gelten die Maße des Querschnitts.").into(),
                false,
            ));
        }
    }

    /// Makes a cross section from a station and assigns it there.
    pub fn add_cross_section(&mut self, index: usize, name: &str) {
        let mut new = None;
        self.edit_project(None, |project| {
            new = cross_section_edit::add_from_station(project, index, name);
            new.is_some()
        });
        match new {
            Some(name) => self.definitions.select(DefinitionKind::CrossSection, name),
            None => {
                self.message = Some((
                    tr("Eine Station ohne Breite oder Höhe (Bug, Heck) gibt keinen Querschnitt.")
                        .into(),
                    true,
                ));
            }
        }
    }
}

/// What was chosen for a station.
enum Choice {
    /// Another cross section, None: own numbers.
    Assign(Option<String>, StationSize),
    Add(String),
    Scale(SectionScale, f64),
}

/// The cross section of the selected station: which one, where else it is
/// used, its scales; own numbers can become a cross section.
pub fn station_choice(app: &mut MulabitApp, ui: &mut egui::Ui, index: usize) {
    let Some(project) = edited(app) else { return };
    let free = app.project_locked().is_none();
    let mut choice = None;
    ui.add_enabled_ui(free, |ui| {
        let section = cross_section_edit::station_section(project, index);
        choice = section_combo(ui, project, index);
        match section {
            Some(section) => {
                let answer = app.edit_scope.answer(&section.name);
                other_stations(ui, project, index, answer);
                choice = scale_fields(ui, project, index).or(choice.take());
            }
            None => choice = new_section(ui, index).or(choice.take()),
        }
    });
    // an entry that waits for the answer comes first
    let Some(choice) = choice.filter(|_| !app.edit_scope.is_open()) else {
        return;
    };
    match choice {
        Choice::Assign(name, size) => app.assign_cross_section(index, name.as_deref(), size),
        Choice::Add(name) => app.add_cross_section(index, &name),
        Choice::Scale(scale, value) => {
            app.edit_project(Some(format!("station {index} {scale:?}")), |project| {
                cross_section_edit::set_scale(project, index, scale, value)
            });
        }
    }
}

/// Name of the cross section a station refers to, also an unknown one.
pub fn station_section_name(project: &Project, index: usize) -> Option<&str> {
    let fuselage = project.components.fuselage.as_ref()?;
    fuselage.height.get(index)?.cross_section.as_deref()
}

fn section_combo(ui: &mut egui::Ui, project: &Project, index: usize) -> Option<Choice> {
    let names = definition_edit::names(project, DefinitionKind::CrossSection);
    let current = station_section_name(project, index);
    if names.is_empty() && current.is_none() {
        return None;
    }
    let keep_id = egui::Id::unique("cross_section_keep_size");
    let mut keep = ui.data(|d| d.get_temp::<bool>(keep_id)).unwrap_or(false);
    let mut chosen = None;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Querschnitt:"));
        egui::ComboBox::from_id_salt("station_cross_section")
            .width(CHOICE_WIDTH_PX)
            .selected_text(current.unwrap_or(tr("eigene Zahlen")))
            .show_ui(ui, |ui| {
                let own = ui.selectable_label(current.is_none(), tr("eigene Zahlen"));
                if own.clicked() && current.is_some() {
                    chosen = Some(None);
                }
                for name in names {
                    let same = current == Some(name);
                    if ui.selectable_label(same, name).clicked() && !same {
                        chosen = Some(Some(name.to_string()));
                    }
                }
            });
        let keep_box = ui.checkbox(&mut keep, tr("Maße der Station behalten"));
        if keep_box
            .on_hover_text(tr(
                "Beim Zuweisen je einen Faktor für Breite und Höhe setzen, sodass die Station so groß bleibt, wie sie ist",
            ))
            .changed()
        {
            ui.data_mut(|d| d.insert_temp(keep_id, keep));
        }
    });
    let size = if keep {
        StationSize::Station
    } else {
        StationSize::Definition
    };
    chosen.map(|name| Choice::Assign(name, size))
}

/// The other stations with the same cross section and whether a change
/// applies to them.
fn other_stations(ui: &mut egui::Ui, project: &Project, index: usize, answer: Option<Scope>) {
    let uses = cross_section_edit::other_uses(project, index);
    if uses.is_empty() {
        return;
    }
    let labels: Vec<String> = uses
        .iter()
        .map(|place| definitions::place_label(project, place))
        .collect();
    let text = definitions::scope_text(&labels.join("; "), answer);
    ui.colored_label(super::status_warning(ui.visuals().dark_mode), text);
}

fn scale_fields(ui: &mut egui::Ui, project: &Project, index: usize) -> Option<Choice> {
    let fuselage = project.components.fuselage.as_ref()?;
    let station = fuselage.height.get(index)?;
    let mut choice = None;
    ui.horizontal(|ui| {
        for (scale, label, now) in [
            (
                SectionScale::Width,
                tr("Breitenfaktor"),
                station.width_scale,
            ),
            (
                SectionScale::Height,
                tr("Höhenfaktor"),
                station.height_scale,
            ),
        ] {
            let hint = tr("Maß dieser Station geteilt durch das des Querschnitts; Ziehen und Maße ändern den Querschnitt, nicht den Faktor.");
            ui.label(label).on_hover_text(hint);
            let now = now.unwrap_or(1.0);
            let mut value = now;
            let field = DragValue::new(&mut value)
                .range(SECTION_SCALE_RANGE)
                .speed(DRAG_FACTOR)
                .fixed_decimals(DECIMALS)
                .update_while_editing(false);
            if ui.add(field).changed() && differs(value, now, DECIMALS) {
                choice = Some(Choice::Scale(scale, value));
            }
        }
    });
    choice
}

/// The button that makes a cross section from the station.
fn new_section(ui: &mut egui::Ui, index: usize) -> Option<Choice> {
    let id = egui::Id::unique(("new_cross_section", index));
    let hint = tr("Aus den Zahlen dieser Station eine benannte Definition machen, die andere Stationen auch verwenden können; der Umriss bleibt.");
    name_after_click(ui, id, tr("Als Querschnitt anlegen …"), hint).map(Choice::Add)
}

/// A button that asks for the name of a new definition: after a click a field
/// for it. Some once the name is entered.
pub(super) fn name_after_click(
    ui: &mut egui::Ui,
    id: egui::Id,
    button: &str,
    hint: &str,
) -> Option<String> {
    let field_id = id.with("field");
    let Some(mut name) = ui.data(|d| d.get_temp::<String>(id)) else {
        if ui.button(button).on_hover_text(hint).clicked() {
            ui.data_mut(|d| d.insert_temp(id, String::new()));
            ui.memory_mut(|m| m.request_focus(field_id));
        }
        return None;
    };
    let mut done = None;
    ui.horizontal(|ui| {
        let field = ui.add(
            egui::TextEdit::singleline(&mut name)
                .id(field_id)
                .hint_text(tr("Name"))
                .desired_width(CHOICE_WIDTH_PX),
        );
        let enter = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        let named = !name.trim().is_empty();
        let add = ui.add_enabled(named, egui::Button::new(tr("anlegen")));
        if named && (enter || add.clicked()) {
            done = Some(Some(name.clone()));
        } else if ui.button(tr("Abbrechen")).clicked() {
            done = Some(None);
        }
    });
    match done {
        Some(name) => {
            ui.data_mut(|d| d.remove::<String>(id));
            name
        }
        None => {
            ui.data_mut(|d| d.insert_temp(id, name));
            None
        }
    }
}

/// The cross sections of the project on the fuselage page, collapsed: the
/// list, and after a click on one its uses, values and shape.
pub fn collapsed_list(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let kind = DefinitionKind::CrossSection;
    let Some(project) = edited(app) else { return };
    if definition_edit::names(project, kind).is_empty() {
        return;
    }
    let project = project.clone();
    // ids of their own, as the tables above
    let builder = egui::UiBuilder::new().scope_id(egui::Id::unique(SECTIONS_KEY));
    ui.scope_builder(builder, |ui| {
        egui::collapsing_header::CollapsingState::load_with_default_open(
            ui.ctx(),
            super::geometry_tables::header_id(SECTIONS_KEY),
            false,
        )
        .show_header(ui, |ui| ui.strong(definitions::kind_title(kind)))
        .body(|ui| {
            definitions::list(ui, app, &project, kind);
            ui.separator();
            definitions::selected_definition(ui, app, &project, kind);
        });
    });
}

/// Values and shape of a definition; a change applies to all its stations.
pub fn content(ui: &mut egui::Ui, app: &mut MulabitApp, project: &Project, name: &str) {
    let fuselage = project.components.fuselage.as_ref();
    let Some(section) = fuselage.and_then(|f| f.cross_section(name)) else {
        return;
    };
    for text in [&section.label, &section.note].into_iter().flatten() {
        ui.weak(text);
    }
    let (upper_factor, lower_factor) = shown_factors(project, section);
    drawing(ui, section, (upper_factor, lower_factor));
    let mut change = None;
    let free = app.project_locked().is_none();
    ui.add_enabled_ui(free, |ui| {
        egui::Grid::new("cross_section_values").show(ui, |ui| {
            for (field, value) in [
                (GeometryField::HalfWidth, section.half_width_m),
                (GeometryField::Upper, section.upper_m),
                (GeometryField::Lower, section.lower_m),
            ] {
                ui.label(field_label(field));
                if let Some(value) = value_field(ui, field, value) {
                    change = Some((field, Some(value)));
                }
                ui.end_row();
            }
            for (field, own, shown) in [
                (
                    GeometryField::UpperShape,
                    section.upper_shape_factor,
                    upper_factor,
                ),
                (
                    GeometryField::LowerShape,
                    section.lower_shape_factor,
                    lower_factor,
                ),
            ] {
                let label = ui.label(field_label(field));
                if let Some(hint) = field_hint(field) {
                    label.on_hover_text(hint);
                }
                match own {
                    Some(value) => {
                        if let Some(value) = value_field(ui, field, value) {
                            change = Some((field, Some(value)));
                        }
                        if ui
                            .small_button("−")
                            .on_hover_text(tr(
                                "ohne eigenen Wert: es gilt der des Strukturbereichs",
                            ))
                            .clicked()
                        {
                            change = Some((field, None));
                        }
                    }
                    None => {
                        ui.weak(tr("wie Strukturbereich"));
                        if ui.small_button(tr("eigener Wert")).clicked() {
                            change = Some((field, Some(shown)));
                        }
                    }
                }
                ui.end_row();
            }
        });
    });
    if let Some((field, value)) = change {
        let key = value.map(|_| format!("cross section {name} {field:?}"));
        app.edit_project(key, |project| {
            cross_section_edit::set(project, name, field, value)
        });
    }
}

/// A number of a definition; Some after a change.
fn value_field(ui: &mut egui::Ui, field: GeometryField, now: f64) -> Option<f64> {
    let range = cross_section_edit::value_range(field)?;
    let is_factor = matches!(field, GeometryField::UpperShape | GeometryField::LowerShape);
    let (speed, unit) = if is_factor {
        (DRAG_FACTOR, "")
    } else {
        (DRAG_M, " m")
    };
    let mut value = now;
    let input = DragValue::new(&mut value)
        .range(range)
        .speed(speed)
        .fixed_decimals(DECIMALS)
        .suffix(unit)
        .update_while_editing(false);
    (ui.add(input).changed() && differs(value, now, DECIMALS)).then_some(value)
}

/// The shape factors (upper, lower) for the drawing: without own ones those
/// at the first station that uses the cross section.
fn shown_factors(project: &Project, section: &FuselageCrossSection) -> (f64, f64) {
    let stations = project.components.fuselage.iter().flat_map(|f| &f.height);
    let used = stations
        .enumerate()
        .find(|(_, s)| s.cross_section.as_ref() == Some(&section.name))
        .and_then(|(index, _)| geometry_drag::section_values(project, index));
    let (upper, lower) = used.map_or((ELLIPSE_FACTOR, ELLIPSE_FACTOR), |s| {
        (s.upper_factor, s.lower_factor)
    });
    (
        section.upper_shape_factor.unwrap_or(upper),
        section.lower_shape_factor.unwrap_or(lower),
    )
}

fn drawing(ui: &mut egui::Ui, section: &FuselageCrossSection, (upper, lower): (f64, f64)) {
    let values = SectionValues {
        x_m: 0.0,
        axis_z_m: 0.0,
        half_width_m: section.half_width_m,
        upper_m: section.upper_m,
        lower_m: section.lower_m,
        upper_factor: upper,
        lower_factor: lower,
    };
    let Some(contour) = geometry_drag::contour_of(&values) else {
        return;
    };
    let color = ui.visuals().text_color();
    Plot::new("definition_cross_section")
        .height(DRAWING_HEIGHT_PX)
        .data_aspect(1.0)
        .allow_scroll(false)
        .x_axis_label("y [m]")
        .y_axis_label("z [m]")
        .show(ui, |plot_ui| {
            plot_ui.line(
                Line::new(tr("Kontur"), PlotPoints::new(contour))
                    .color(color)
                    .width(2.0),
            );
        });
}

/// The cross section by its name, for hover texts.
pub fn hover_text(name: &str) -> String {
    trf!("Querschnitt „{name}“", "Cross section “{name}”")
}
