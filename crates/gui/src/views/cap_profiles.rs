//! Named profiles of caps and frames: the profile of the sill longeron of a
//! selected cutout (choosing, making a definition from the values entered
//! there) and of a selected frame (choosing, making one with start values),
//! changes there through the question for the scope ([`super::edit_scope`]),
//! and the values and sketch of a definition for the page "Definitionen".
//! Changes of the project: [`mulabit_core::project::profile_edit`].

use super::cross_sections::{differs, name_after_click};
use super::definitions;
use super::edit_scope::SharedEdit;
use super::geometry_editor::edited;
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::DragValue;
use egui_plot::{Line, Plot, PlotPoints};
use mulabit_core::project::definition_edit::{self, DefinitionKind, Place, Scope};
use mulabit_core::project::profile_edit::{
    self, ProfileEdit, NEW_FLANGE_WIDTH_M, NEW_FRAME_WIDTH_M,
};
use mulabit_core::project::{
    frame_rings, layup, CapProfile, Frame, ProfileShape, Project, SectionProfile,
    DEFAULT_EFFECTIVE_WALL_HEIGHT_M,
};
use std::ops::RangeInclusive;

/// Width of the drop-downs [px].
const CHOICE_WIDTH_PX: f32 = 200.0;
/// Change per pixel while dragging a width [mm].
const DRAG_MM: f64 = 0.2;
/// Decimals of a width [mm].
const DECIMALS: usize = 1;
/// Limits of the fields for the widths, the smallest one they show and more
/// than any cap of a light aircraft [mm].
const WIDTH_RANGE_MM: RangeInclusive<f64> = 0.1..=500.0;
/// Limits of the field for the wall height [mm].
const WALL_RANGE_MM: RangeInclusive<f64> = 0.0..=1000.0;
/// Height of the sketch [px].
const SKETCH_HEIGHT_PX: f32 = 150.0;
/// Wall drawn beyond each edge of the cap, relative to the cap width.
const WALL_BEYOND_CAP: f64 = 0.5;
/// Line width of the elements of the profile and of the wall [px].
const ELEMENT_WIDTH_PX: f32 = 3.0;
const WALL_WIDTH_PX: f32 = 1.0;
const MM_PER_M: f64 = 1000.0;
const SHAPES: [ProfileShape; 3] = [
    ProfileShape::Rectangle,
    ProfileShape::Angle,
    ProfileShape::Hat,
];

/// The sill longeron of a cutout as the element of [`super::edit_scope`].
pub fn sill_element(cutout: usize) -> String {
    format!("fuselage/sill_longeron/{cutout}")
}

/// A frame as the element of [`super::edit_scope`].
pub fn frame_element(index: usize) -> String {
    format!("fuselage/frame/{index}")
}

/// The value an edit changes; None: always a step of its own.
fn value_key(element: &str, edit: &ProfileEdit) -> Option<String> {
    let what = match edit {
        ProfileEdit::FlangeWidth(_) => "flange width",
        ProfileEdit::CrownWidth(Some(_)) => "crown width",
        ProfileEdit::EffectiveWallHeight(_) => "wall height",
        ProfileEdit::Width(_) => "width on the skin",
        _ => return None,
    };
    Some(format!("{element} {what}"))
}

impl MulabitApp {
    /// Changes the profile at the sill longeron of a cutout. A named one that
    /// other sill longerons use too: the dialog asks first.
    pub fn edit_sill_profile(&mut self, cutout: usize, edit: ProfileEdit) {
        let Some(state) = self.project.as_ref() else {
            return;
        };
        let project = state.built.input_project();
        let element = sill_element(cutout);
        let key = value_key(&element, &edit);
        let Some(name) = profile_name(project, cutout).map(String::from) else {
            self.edit_project(key, |project| {
                profile_edit::edit_sill(project, cutout, &edit, Scope::All)
            });
            return;
        };
        self.edit_shared(SharedEdit {
            element,
            kind: DefinitionKind::SectionProfile,
            name,
            other_places: profile_edit::other_uses(project, cutout),
            key,
            change: Box::new(move |project, scope| {
                profile_edit::edit_sill(project, cutout, &edit, scope)
            }),
        });
    }

    /// Changes the profile of a frame. One that is used elsewhere too: the
    /// dialog asks first.
    pub fn edit_frame_profile(&mut self, index: usize, edit: ProfileEdit) {
        let Some(state) = self.project.as_ref() else {
            return;
        };
        let project = state.built.input_project();
        let Some(name) = frame(project, index).and_then(|f| f.profile_name.clone()) else {
            return;
        };
        let element = frame_element(index);
        let key = value_key(&element, &edit);
        self.edit_shared(SharedEdit {
            element,
            kind: DefinitionKind::SectionProfile,
            name,
            other_places: profile_edit::other_uses_of_frame(project, index),
            key,
            change: Box::new(move |project, scope| {
                profile_edit::edit_frame(project, index, &edit, scope)
            }),
        });
    }

    /// Makes a definition from the profile of the sill longeron of a cutout
    /// and assigns it there.
    pub fn add_cap_profile(&mut self, cutout: usize, name: &str) {
        let mut new = None;
        self.edit_project(None, |project| {
            new = profile_edit::add_from_sill(project, cutout, name);
            new.is_some()
        });
        if let Some(name) = new {
            self.definitions
                .select(DefinitionKind::SectionProfile, name);
        }
    }
}

/// Name of the profile a sill longeron refers to, also an unknown one.
fn profile_name(project: &Project, cutout: usize) -> Option<&str> {
    let fuselage = project.components.fuselage.as_ref()?;
    let sill = fuselage.cutouts.get(cutout)?.sill_longeron.as_ref()?;
    sill.profile_name.as_deref()
}

/// What was chosen at a sill longeron.
enum Choice {
    /// Another definition, None: own values.
    Assign(Option<String>),
    Add(String),
    Edit(ProfileEdit),
}

/// The profile of the sill longeron of the selected cutout; nothing for a
/// cutout without one.
pub fn at_sill(app: &mut MulabitApp, ui: &mut egui::Ui, cutout: usize) {
    let Some(project) = edited(app) else { return };
    let Some(width_m) = profile_edit::cap_width_m(project, cutout) else {
        return;
    };
    let free = app.project_locked().is_none();
    let mut choice = None;
    ui.add_enabled_ui(free, |ui| {
        choice = profile_combo(ui, project, cutout);
        match profile_name(project, cutout) {
            Some(name) => {
                let uses = profile_edit::other_uses(project, cutout);
                other_uses(ui, project, &uses, app.edit_scope.answer(name));
            }
            None => choice = new_definition(ui, project, cutout).or(choice.take()),
        }
        if let Some(profile) = profile_edit::at_sill(project, cutout) {
            sketch(ui, &profile, width_m, false);
            let edit = values(ui, project, &profile, width_m, Rows::Cap);
            choice = edit.map(Choice::Edit).or(choice.take());
        }
    });
    match choice {
        Some(Choice::Edit(edit)) => app.edit_sill_profile(cutout, edit),
        // an entry that waits for the answer comes first
        _ if app.edit_scope.is_open() => {}
        Some(Choice::Assign(name)) => {
            app.edit_project(None, |project| {
                profile_edit::assign(project, cutout, name.as_deref())
            });
        }
        Some(Choice::Add(name)) => app.add_cap_profile(cutout, &name),
        None => {}
    }
}

fn frame(project: &Project, index: usize) -> Option<&Frame> {
    project.components.fuselage.as_ref()?.frames.get(index)
}

/// The profile of the selected frame, with the mass and the bending stiffness
/// of its ring.
pub fn at_frame(app: &mut MulabitApp, ui: &mut egui::Ui, index: usize) {
    let Some(project) = edited(app) else { return };
    let Some(frame) = frame(project, index) else {
        return;
    };
    let free = app.project_locked().is_none();
    let current = frame.profile_name.as_deref();
    let mut choice = None;
    ui.add_enabled_ui(free, |ui| {
        let names = profile_edit::frame_choices(project);
        if !names.is_empty() || current.is_some() {
            ui.horizontal(|ui| {
                ui.label(tr("Spantprofil:")).on_hover_text(frame_hint());
                let none = tr("ohne Profil");
                choice = name_combo(ui, "frame_profile", none, names, current).map(Choice::Assign);
            });
        }
        let Some(name) = current else {
            // the stack of a new profile is one of the project
            if !profile_edit::flange_stack_choices(project).is_empty() {
                let id = egui::Id::unique(("new_frame_profile", index));
                let new = name_after_click(ui, id, tr("Neues Spantprofil …"), frame_hint());
                choice = new.map(Choice::Add).or(choice.take());
            }
            return;
        };
        let uses = profile_edit::other_uses_of_frame(project, index);
        other_uses(ui, project, &uses, app.edit_scope.answer(name));
        let laminates = project.laminates.as_ref();
        let Some(definition) = laminates.and_then(|l| layup::section_profile(l, name)) else {
            return;
        };
        for text in [&definition.label, &definition.note].into_iter().flatten() {
            ui.weak(text);
        }
        ring_text(ui, project, frame, definition);
        let width_m = definition.width_m.unwrap_or(NEW_FRAME_WIDTH_M);
        sketch(ui, &definition.profile, width_m, true);
        let rows = Rows::Frame(definition);
        let edit = values(ui, project, &definition.profile, width_m, rows);
        choice = edit.map(Choice::Edit).or(choice.take());
    });
    match choice {
        Some(Choice::Edit(edit)) => app.edit_frame_profile(index, edit),
        // an entry that waits for the answer comes first
        _ if app.edit_scope.is_open() => {}
        Some(Choice::Assign(name)) => {
            app.edit_project(None, |project| {
                profile_edit::assign_frame(project, index, name.as_deref())
            });
        }
        Some(Choice::Add(name)) => {
            app.edit_project(None, |project| {
                profile_edit::add_for_frame(project, index, &name).is_some()
            });
        }
        None => {}
    }
}

/// What a profile of a frame does, and the trap of the double mass.
fn frame_hint() -> &'static str {
    tr("Mit Profil bekommt der Spant eine eigene Ringmasse (über den ganzen Umfang, aus der abgeleiteten Rumpfstruktur herausgenommen) und einen Anhalt für seine Biegesteifigkeit. Steckt er schon in einem Massenposten, dort abziehen.")
}

/// Mass and bending stiffness of the ring; the criterion for the stiffness
/// needs the loads and stands in the messages of the run.
fn ring_text(ui: &mut egui::Ui, project: &Project, frame: &Frame, definition: &SectionProfile) {
    if let Some(ring) = frame_rings::ring(project, frame) {
        ui.label(trf!(
            "Ringmasse {:.2} kg bei {:.2} m Umfang",
            "Ring mass {:.2} kg at a perimeter of {:.2} m",
            ring.mass_kg,
            ring.perimeter_m
        ));
    }
    let laminates = project.laminates.as_ref();
    if let Some(stiffness) =
        laminates.and_then(|l| frame_rings::bending_stiffness_n_m2(l, definition))
    {
        ui.label(trf!(
            "Biegesteifigkeit {stiffness:.0} N m²",
            "Bending stiffness {stiffness:.0} N m²"
        ))
        .on_hover_text(tr("Profil allein, ohne Haut; der Vergleich mit dem Richtwert nach Shanley steht nach der Rechnung in den Meldungen"));
    }
}

fn profile_combo(ui: &mut egui::Ui, project: &Project, cutout: usize) -> Option<Choice> {
    let names = definition_edit::names(project, DefinitionKind::SectionProfile);
    let current = profile_name(project, cutout);
    if names.is_empty() && current.is_none() {
        return None;
    }
    let names = names.into_iter().map(String::from).collect();
    ui.horizontal(|ui| {
        ui.label(tr("Gurtprofil:"));
        name_combo(ui, "sill_profile", tr("eigene Werte"), names, current)
    })
    .inner
    .map(Choice::Assign)
}

/// A drop-down of names with a text for none; Some after another choice.
fn name_combo(
    ui: &mut egui::Ui,
    id: &str,
    none: &str,
    mut names: Vec<String>,
    current: Option<&str>,
) -> Option<Option<String>> {
    // a name that could not be chosen here is shown all the same
    if let Some(name) = current.filter(|c| !names.iter().any(|n| n == c)) {
        names.insert(0, name.to_string());
    }
    let mut chosen = None;
    egui::ComboBox::from_id_salt(id)
        .width(CHOICE_WIDTH_PX)
        .selected_text(current.unwrap_or(none))
        .show_ui(ui, |ui| {
            if ui.selectable_label(current.is_none(), none).clicked() {
                chosen = Some(None);
            }
            for name in names {
                let same = current == Some(name.as_str());
                if ui.selectable_label(same, &name).clicked() {
                    chosen = Some(Some(name));
                }
            }
        });
    chosen.filter(|name| name.as_deref() != current)
}

/// The other places with the same profile and whether a change applies to
/// them.
fn other_uses(ui: &mut egui::Ui, project: &Project, uses: &[Place], answer: Option<Scope>) {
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

/// The button that makes a definition from the own profile; locked with the
/// reason while its values are not allowed in one.
fn new_definition(ui: &mut egui::Ui, project: &Project, cutout: usize) -> Option<Choice> {
    let errors = profile_edit::own_profile_errors(project, cutout);
    let text = tr("Als Gurtprofil anlegen …");
    if !errors.is_empty() {
        let list: Vec<String> = errors.iter().map(ToString::to_string).collect();
        ui.add_enabled(false, egui::Button::new(text))
            .on_disabled_hover_text(trf!(
                "Erst die Werte berichtigen:\n{}",
                "Correct the values first:\n{}",
                list.join("\n")
            ));
        return None;
    }
    let hint = tr("Aus den Werten dieses Brüstungsgurts eine benannte Definition machen, die andere Brüstungsgurte auch verwenden können; die Rechnung bleibt gleich.");
    let id = egui::Id::unique(("new_cap_profile", cutout));
    name_after_click(ui, id, text, hint).map(Choice::Add)
}

fn shape_label(shape: ProfileShape) -> &'static str {
    match shape {
        ProfileShape::Rectangle => tr("flach"),
        ProfileShape::Angle => tr("Winkel"),
        ProfileShape::Hat => tr("Hut"),
    }
}

/// Which values of a profile [`values`] shows besides the shape.
#[derive(Clone, Copy)]
enum Rows<'a> {
    /// Those of a cap.
    Cap,
    /// Those a frame uses.
    Frame(&'a SectionProfile),
    /// All values of a definition.
    All(&'a SectionProfile),
}

/// Width and stack on the skin, for frames.
fn frame_rows(
    ui: &mut egui::Ui,
    project: &Project,
    definition: &SectionProfile,
    edit: &mut Option<ProfileEdit>,
) {
    ui.label(tr("Breite an der Haut")).on_hover_text(tr(
        "nur für Spante: ein Brüstungsgurt hat seine eigene Breite",
    ));
    match definition.width_m {
        Some(now) => {
            let new = length_field(ui, now, WIDTH_RANGE_MM);
            *edit = new.map(ProfileEdit::Width).or(edit.take());
        }
        None => {
            if ui.small_button(tr("eigener Wert")).clicked() {
                *edit = Some(ProfileEdit::Width(NEW_FRAME_WIDTH_M));
            }
        }
    }
    ui.end_row();
    ui.label(tr("Stapel an der Haut")).on_hover_text(tr(
        "nur für Spante: Richtung 0° läuft um den Rumpf; ein Brüstungsgurt hat den Stapel seiner Zone",
    ));
    let names = profile_edit::flange_stack_choices(project);
    let current = definition.stack.as_deref();
    egui::ComboBox::from_id_salt("frame_stack")
        .width(CHOICE_WIDTH_PX)
        .selected_text(current.unwrap_or(tr("keiner")))
        .show_ui(ui, |ui| {
            for name in names {
                let same = current == Some(name.as_str());
                if ui.selectable_label(same, &name).clicked() && !same {
                    *edit = Some(ProfileEdit::Stack(name));
                }
            }
        });
    ui.end_row();
}

/// The values of a profile, those its shape uses; the change made in this
/// frame. `cap_width_m`: the crown width without a value of its own.
fn values(
    ui: &mut egui::Ui,
    project: &Project,
    profile: &CapProfile,
    cap_width_m: f64,
    rows: Rows,
) -> Option<ProfileEdit> {
    let mut edit = None;
    let has_flange = profile.shape != ProfileShape::Rectangle;
    // ids of their own: a line that appears above with the first change must
    // not end the dragging of a number
    let builder = egui::UiBuilder::new().scope_id(egui::Id::unique("cap_profile_values"));
    ui.scope_builder(builder, |ui| {
        egui::Grid::new("cap_profile_grid").show(ui, |ui| {
            ui.label(tr("Form"));
            let mut shape = profile.shape;
            egui::ComboBox::from_id_salt("cap_profile_shape")
                .width(CHOICE_WIDTH_PX)
                .selected_text(shape_label(shape))
                .show_ui(ui, |ui| {
                    for other in SHAPES {
                        ui.selectable_value(&mut shape, other, shape_label(other));
                    }
                });
            if shape != profile.shape {
                edit = Some(ProfileEdit::Shape(shape));
            }
            ui.end_row();
            if let Rows::Frame(definition) | Rows::All(definition) = rows {
                frame_rows(ui, project, definition, &mut edit);
            }
            if has_flange {
                ui.label(tr("Flanschbreite"))
                    .on_hover_text(tr("Winkel: der Flansch quer zur Wand; Hut: jeder der beiden Schenkel"));
                match profile.flange_width_m {
                    Some(now) => {
                        let new = length_field(ui, now, WIDTH_RANGE_MM);
                        edit = new.map(ProfileEdit::FlangeWidth).or(edit.take());
                    }
                    None => {
                        ui.horizontal(|ui| {
                            ui.weak(tr("fehlt: ohne Flansch gerechnet"));
                            if ui.small_button(tr("eigener Wert")).clicked() {
                                edit = Some(ProfileEdit::FlangeWidth(NEW_FLANGE_WIDTH_M));
                            }
                        });
                    }
                }
                ui.end_row();
            }
            if profile.shape == ProfileShape::Hat {
                ui.label(tr("Rückenbreite"))
                    .on_hover_text(tr("Hut: das Blech gegenüber der Wand"));
                ui.horizontal(|ui| match profile.crown_width_m {
                    Some(now) => {
                        let new = length_field(ui, now, WIDTH_RANGE_MM);
                        edit = new.map(|w| ProfileEdit::CrownWidth(Some(w))).or(edit.take());
                        let remove = ui.small_button("−");
                        if remove
                            .on_hover_text(tr("ohne eigenen Wert: so breit wie der Gurt"))
                            .clicked()
                        {
                            edit = Some(ProfileEdit::CrownWidth(None));
                        }
                    }
                    None => {
                        ui.weak(match rows {
                            Rows::Frame(_) => tr("wie an der Haut"),
                            Rows::Cap | Rows::All(_) => tr("wie Gurtbreite"),
                        });
                        if ui.small_button(tr("eigener Wert")).clicked() {
                            edit = Some(ProfileEdit::CrownWidth(Some(cap_width_m)));
                        }
                    }
                });
                ui.end_row();
            }
            if has_flange || profile.flange_stack.is_some() {
                ui.label(tr("Flanschstapel"));
                let names = profile_edit::flange_stack_choices(project);
                let current = profile.flange_stack.as_deref();
                let none = match rows {
                    Rows::Frame(_) => tr("wie an der Haut"),
                    Rows::Cap | Rows::All(_) => tr("wie Zone"),
                };
                let chosen = name_combo(ui, "cap_flange_stack", none, names, current);
                edit = chosen.map(ProfileEdit::FlangeStack).or(edit.take());
                ui.end_row();
            }
            if matches!(rows, Rows::Frame(_)) {
                return; // the rest is for caps in column buckling
            }
            ui.label(tr("Mittragende Wandhöhe")).on_hover_text(tr(
                "Seitenwand neben dem Gurt, die beim Gurtknicken mitträgt; 0: keine (sichere Seite)",
            ));
            let now = profile
                .effective_wall_height_m
                .unwrap_or(DEFAULT_EFFECTIVE_WALL_HEIGHT_M);
            let new = length_field(ui, now, WALL_RANGE_MM);
            edit = new
                .map(|h| ProfileEdit::EffectiveWallHeight(Some(h)))
                .or(edit.take());
            ui.end_row();
            ui.label(tr("Crippling-Kurve"));
            let names = definition_edit::names(project, DefinitionKind::CripplingCurve);
            let names = names.into_iter().map(String::from).collect();
            let current = profile.crippling_curve.as_deref();
            let none = tr("keine (nicht nachgewiesen)");
            let chosen = name_combo(ui, "cap_crippling_curve", none, names, current);
            edit = chosen.map(ProfileEdit::CripplingCurve).or(edit.take());
            ui.end_row();
        });
    });
    edit
}

/// A length in millimetres; Some [m] after a change. A value outside the
/// range is shown as it is.
fn length_field(ui: &mut egui::Ui, now_m: f64, range: RangeInclusive<f64>) -> Option<f64> {
    let now = now_m * MM_PER_M;
    let mut value = now;
    let input = DragValue::new(&mut value)
        .range(range)
        .clamp_existing_to_range(false)
        .speed(DRAG_MM)
        .fixed_decimals(DECIMALS)
        .suffix(" mm")
        // a question for the scope comes after the entry
        .update_while_editing(false);
    (ui.add(input).changed() && differs(value, now, DECIMALS)).then_some(value / MM_PER_M)
}

/// The middle lines of the elements outside the wall [mm]: across the wall,
/// along it with the free edge of the cap at 0. An angle has its flange at
/// the free edge; the crown of a hat is drawn centred on the cap.
fn outside_elements(profile: &CapProfile, cap_width_m: f64) -> Vec<Vec<[f64; 2]>> {
    let cap = cap_width_m * MM_PER_M;
    let widths = profile.outside_widths_m(cap_width_m);
    match widths.as_slice() {
        [flange] => vec![vec![[0.0, 0.0], [flange * MM_PER_M, 0.0]]],
        [leg, _, crown] => {
            let (depth, half) = (leg * MM_PER_M, 0.5 * crown * MM_PER_M);
            let middle = -0.5 * cap;
            vec![
                vec![[0.0, 0.0], [depth, 0.0]],
                vec![[0.0, -cap], [depth, -cap]],
                vec![[depth, middle + half], [depth, middle - half]],
            ]
        }
        _ => Vec::new(),
    }
}

/// `at_frame`: the profile lies on the skin, not in a wall.
fn sketch(ui: &mut egui::Ui, profile: &CapProfile, cap_width_m: f64, at_frame: bool) {
    let cap = cap_width_m * MM_PER_M;
    let beyond = WALL_BEYOND_CAP * cap;
    let wall = vec![[0.0, 0.0], [0.0, -cap - beyond]];
    let text_color = ui.visuals().text_color();
    let weak_color = ui.visuals().weak_text_color();
    let (across, along) = if at_frame {
        (tr("quer zur Haut [mm]"), tr("Haut [mm]"))
    } else {
        (tr("quer zur Wand [mm]"), tr("Wand [mm]"))
    };
    Plot::new("cap_profile_sketch")
        .height(SKETCH_HEIGHT_PX)
        .data_aspect(1.0)
        .allow_scroll(false)
        .allow_drag(false)
        .allow_zoom(false)
        .show_x(false)
        .show_y(false)
        .x_axis_label(across)
        .y_axis_label(along)
        .show(ui, |plot_ui| {
            plot_ui.line(
                Line::new(tr("Wand"), PlotPoints::new(wall))
                    .color(weak_color)
                    .width(WALL_WIDTH_PX)
                    .allow_hover(false),
            );
            let in_wall = vec![[0.0, 0.0], [0.0, -cap]];
            let outside = outside_elements(profile, cap_width_m);
            for element in std::iter::once(in_wall).chain(outside) {
                plot_ui.line(
                    Line::new(tr("Gurt- oder Spantprofil"), PlotPoints::new(element))
                        .color(text_color)
                        .width(ELEMENT_WIDTH_PX)
                        .allow_hover(false),
                );
            }
        });
}

/// Values and sketch of a definition; a change applies everywhere it is used.
pub fn content(ui: &mut egui::Ui, app: &mut MulabitApp, project: &Project, name: &str) {
    let laminates = project.laminates.as_ref();
    let Some(definition) = laminates.and_then(|l| layup::section_profile(l, name)) else {
        return;
    };
    for text in [&definition.label, &definition.note].into_iter().flatten() {
        ui.weak(text);
    }
    let profile = &definition.profile;
    // the width on the wall belongs to the sill longeron, for frames to the
    // profile
    let used = profile_edit::first_use(project, name);
    let at_sill = used.and_then(|cutout| profile_edit::cap_width_m(project, cutout));
    let width_m = match (at_sill, definition.width_m) {
        (Some(width_m), _) => {
            ui.weak(trf!(
                "Skizze mit der Gurtbreite der ersten Verwendung: {:.1} mm",
                "Sketch with the cap width of the first use: {:.1} mm",
                width_m * MM_PER_M
            ));
            width_m
        }
        (None, Some(width_m)) => width_m,
        (None, None) => {
            ui.weak(tr(
                "Skizze mit angenommener Gurtbreite: sie steht am Brüstungsgurt",
            ));
            let widths = profile.crown_width_m.or(profile.flange_width_m);
            widths.unwrap_or(NEW_FLANGE_WIDTH_M)
        }
    };
    let at_frame = at_sill.is_none() && definition.width_m.is_some();
    sketch(ui, profile, width_m, at_frame);
    let free = app.project_locked().is_none();
    let edit = ui
        .add_enabled_ui(free, |ui| {
            values(ui, project, profile, width_m, Rows::All(definition))
        })
        .inner;
    if let Some(edit) = edit {
        let key = value_key(&format!("cap profile {name}"), &edit);
        app.edit_project(key, |project| profile_edit::set(project, name, &edit));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sketch has the widths of the computation.
    #[test]
    fn sketch_shows_every_element() {
        const CAP_M: f64 = 0.04;
        let mut profile = CapProfile {
            shape: ProfileShape::Rectangle,
            flange_width_m: Some(0.025),
            crown_width_m: None,
            flange_stack: None,
            effective_wall_height_m: None,
            crippling_curve: None,
        };
        for shape in SHAPES {
            for crown in [None, Some(0.03)] {
                profile.shape = shape;
                profile.crown_width_m = crown;
                let drawn = outside_elements(&profile, CAP_M);
                let lengths = drawn.iter().map(|line| {
                    let ([x0, y0], [x1, y1]) = (line[0], line[1]);
                    (x1 - x0).hypot(y1 - y0) / MM_PER_M
                });
                let expected = profile.outside_widths_m(CAP_M);
                assert_eq!(drawn.len(), expected.len());
                for (length, width) in lengths.zip(expected) {
                    assert!((length - width).abs() < 1e-12);
                }
            }
        }
    }
}
