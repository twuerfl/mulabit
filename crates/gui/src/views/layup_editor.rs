//! Editing the stack of a lay-up zone: layers, spar cap thickness over the
//! span, stack of the zone. The changes go into the opened project (one
//! [`StackEdit`] at a time, with undo); the results stay those of the last
//! computation until "compute" runs the project again in the background.
//! Shown on the lay-up page and beside the cross-section.

use super::layup::{number, owner_label, zone_label};
use super::project_editor::{command_bar, margins};
use super::status_critical;
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::DragValue;
use mulabit_core::project::layup::{self, ZoneReport};
use mulabit_core::project::layup_edit::{self, StackEdit, StackUse};
use mulabit_core::project::{Project, Stack};

/// Largest ply count that can be entered for one group.
const MAX_PLIES: u32 = 200;
/// Largest core and cap thickness that can be entered [mm].
const MAX_THICKNESS_MM: f64 = 200.0;
/// Smallest core thickness that can be entered [mm].
const MIN_CORE_MM: f64 = 0.5;
/// Thickness of an added core [mm].
const NEW_CORE_MM: f64 = 5.0;
/// Width of the material selection [px].
const MATERIAL_WIDTH: f32 = 150.0;

/// Buttons of a layer: outwards, inwards, duplicate, remove.
const SYMBOLS: [&str; 4] = ["⬆", "⬇", "+", "✖"];

/// The value an edit changes; `None`: always a step of its own.
fn value_key(component: &str, zone: &str, edit: &StackEdit) -> Option<String> {
    let what = match edit {
        StackEdit::Angle { layer, .. } => format!("angle {layer}"),
        StackEdit::Count { layer, .. } => format!("count {layer}"),
        StackEdit::CoreThickness { layer, .. } => format!("core {layer}"),
        StackEdit::Distribution { number, point, .. } => format!("distribution {number} {point}"),
        _ => return None,
    };
    Some(format!("{component}/{zone} {what}"))
}

impl MulabitApp {
    /// Applies a change to the stack of a zone of the opened project.
    pub fn edit_stack(&mut self, component: &str, zone: &str, edit: &StackEdit) {
        self.edit_project(value_key(component, zone, edit), |project| {
            layup_edit::apply(project, component, zone, edit)
        });
    }
}

/// Validation messages of the lay-up of the changed project.
fn problems(project: &Project) -> Vec<String> {
    let mut errors = Vec::new();
    layup::validate(project, &mut errors);
    errors.iter().map(ToString::to_string).collect()
}

/// The zone of a wall of the open component: shell number of the section
/// and owner key of the deck; None for a shell without a lay-up zone or a
/// deck changed as text.
pub fn zone_of_shell(app: &MulabitApp, shell: i64) -> Option<(String, String)> {
    let state = app.project.as_ref()?;
    if app.document.dirty || app.document.path.is_some() {
        return None;
    }
    let component = state.active_owner()?;
    let owner = layup::zone_owners(state.built.input_project())
        .into_iter()
        .find(|o| o.key == component)?;
    let zone = owner.zones.iter().find(|z| z.shell == shell)?;
    Some((component, zone.name.clone()))
}

/// The layers of the stack; returns the change made in this frame.
fn layers(
    ui: &mut egui::Ui,
    project: &Project,
    stack: &Stack,
    component: &str,
) -> Option<StackEdit> {
    let laminates = project.laminates.as_ref()?;
    let mut edit = None;
    let last = stack.layers.len().saturating_sub(1);
    egui::Grid::new("layup_editor_layers")
        .striped(true)
        .show(ui, |ui| {
            for head in [
                tr("Lage"),
                tr("Werkstoff"),
                tr("Winkel [°]"),
                tr("Lagen"),
                tr("Dicke [mm]"),
                tr("Lage fest"),
                "",
            ] {
                ui.strong(head);
            }
            ui.end_row();
            for (layer, entry) in stack.layers.iter().enumerate() {
                ui.label(match layer {
                    0 => trf!("{} außen", "{} outside", 1),
                    k if k == last => trf!("{} innen", "{} inside", k + 1),
                    k => (k + 1).to_string(),
                });
                let is_ply = entry.ply.is_some();
                let current = entry
                    .ply
                    .as_ref()
                    .or(entry.core.as_ref())
                    .cloned()
                    .unwrap_or_default();
                let names: Vec<&String> = if is_ply {
                    laminates.ply_materials.iter().map(|m| &m.name).collect()
                } else {
                    laminates.core_materials.iter().map(|m| &m.name).collect()
                };
                egui::ComboBox::from_id_salt(("layup_editor_material", layer))
                    .width(MATERIAL_WIDTH)
                    .selected_text(&current)
                    .show_ui(ui, |ui| {
                        for name in names {
                            if ui.selectable_label(*name == current, name).clicked()
                                && *name != current
                            {
                                edit = Some(StackEdit::Material {
                                    layer,
                                    name: name.clone(),
                                });
                            }
                        }
                    });
                match entry.angle_deg.or((!is_ply).then_some(0.0)) {
                    Some(mut angle_deg) => {
                        let mut field = ui.add(
                            DragValue::new(&mut angle_deg)
                                .range(-90.0..=90.0)
                                .speed(1.0)
                                .max_decimals(1),
                        );
                        if !is_ply {
                            field = field.on_hover_text(tr(
                                "Bändchenrichtung der Wabe (0° = Spannweite, beim Rumpf längs)",
                            ));
                        }
                        if field.changed() {
                            edit = Some(StackEdit::Angle { layer, angle_deg });
                        }
                    }
                    None => {
                        ui.weak("–");
                    }
                }
                match (entry.count, entry.thickness_distribution) {
                    (Some(mut count), _) => {
                        if ui
                            .add(DragValue::new(&mut count).range(1..=MAX_PLIES).speed(0.05))
                            .changed()
                        {
                            edit = Some(StackEdit::Count { layer, count });
                        }
                    }
                    (None, Some(_)) => {
                        ui.weak(tr("über y"))
                            .on_hover_text(tr("Dicke über die Spannweite, Tabelle unten"));
                    }
                    _ => {
                        ui.weak("–");
                    }
                }
                if let Some(mut thickness_mm) = entry.thickness_mm {
                    if ui
                        .add(
                            DragValue::new(&mut thickness_mm)
                                .range(MIN_CORE_MM..=MAX_THICKNESS_MM)
                                .speed(0.05)
                                .max_decimals(2),
                        )
                        .changed()
                    {
                        edit = Some(StackEdit::CoreThickness {
                            layer,
                            thickness_mm,
                        });
                    }
                } else {
                    let ply_mm = entry
                        .ply
                        .as_deref()
                        .and_then(|n| layup::ply_index(laminates, n))
                        .map(|i| laminates.ply_materials[i].ply_thickness_mm);
                    let thickness = ply_mm.zip(entry.count).map(|(t, n)| t * f64::from(n));
                    ui.label(number(thickness, 3));
                }
                let mut fixed = entry.fixed;
                if ui
                    .checkbox(&mut fixed, "")
                    .on_hover_text(tr("Der Optimierer lässt die Lage, wie sie ist."))
                    .changed()
                {
                    edit = Some(StackEdit::Fixed { layer, fixed });
                }
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    if ui
                        .add_enabled(layer > 0, egui::Button::new(SYMBOLS[0]).small())
                        .on_hover_text(tr("nach außen"))
                        .clicked()
                    {
                        edit = Some(StackEdit::Move {
                            layer,
                            outward: true,
                        });
                    }
                    if ui
                        .add_enabled(layer < last, egui::Button::new(SYMBOLS[1]).small())
                        .on_hover_text(tr("nach innen"))
                        .clicked()
                    {
                        edit = Some(StackEdit::Move {
                            layer,
                            outward: false,
                        });
                    }
                    if ui
                        .small_button("+")
                        .on_hover_text(tr("Lage verdoppeln"))
                        .clicked()
                    {
                        edit = Some(StackEdit::Duplicate { layer });
                    }
                    if ui
                        .add_enabled(last > 0, egui::Button::new(SYMBOLS[3]).small())
                        .on_hover_text(tr("Lage entfernen"))
                        .clicked()
                    {
                        edit = Some(StackEdit::Remove { layer });
                    }
                });
                ui.end_row();
            }
        });
    let has_core = stack.layers.iter().any(|l| l.core.is_some());
    if let (false, Some(core)) = (has_core, laminates.core_materials.first()) {
        if ui
            .button(tr("Kern hinzufügen"))
            .on_hover_text(tr(
                "als innerste Lage; danach Decklage darunter verschieben",
            ))
            .clicked()
        {
            edit = Some(StackEdit::AddCore {
                name: core.name.clone(),
                thickness_mm: NEW_CORE_MM,
            });
        }
    }
    for (layer, entry) in stack.layers.iter().enumerate() {
        let Some(number) = entry.thickness_distribution else {
            continue;
        };
        let Some(points) = layup_edit::distribution(project, component, number) else {
            continue;
        };
        let ply_mm = entry
            .ply
            .as_deref()
            .and_then(|n| layup::ply_index(laminates, n))
            .map(|i| laminates.ply_materials[i].ply_thickness_mm);
        ui.label(trf!(
            "Lage {}: Dicke über die Spannweite",
            "Layer {}: thickness over the span",
            layer + 1
        ));
        egui::Grid::new(("layup_editor_distribution", number))
            .striped(true)
            .show(ui, |ui| {
                for head in ["y [m]", tr("Dicke [mm]"), tr("Lagen")] {
                    ui.weak(head);
                }
                ui.end_row();
                for (point, value) in points.iter().enumerate() {
                    ui.label(format!("{:.3}", value.y_m));
                    let mut thickness_mm = value.value;
                    if ui
                        .add(
                            DragValue::new(&mut thickness_mm)
                                .range(0.0..=MAX_THICKNESS_MM)
                                .speed(ply_mm.unwrap_or(0.1) * 0.1)
                                .max_decimals(3),
                        )
                        .changed()
                    {
                        edit = Some(StackEdit::Distribution {
                            number,
                            point,
                            thickness_mm,
                        });
                    }
                    let plies = ply_mm.map(|t| value.value / t);
                    ui.label(super::layup::number(plies, 2));
                    ui.end_row();
                }
            });
    }
    edit
}

/// Other places that change with the stack, and the stack of the zone.
fn stack_choice(
    ui: &mut egui::Ui,
    project: &Project,
    component: &str,
    zone: &str,
    stack: &Stack,
) -> Option<StackEdit> {
    let mut edit = None;
    let role = project.horizontal_surface_role();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Stapel:"));
        egui::ComboBox::from_id_salt("layup_editor_stack")
            .width(MATERIAL_WIDTH)
            .selected_text(&stack.name)
            .show_ui(ui, |ui| {
                for other in project.laminates.iter().flat_map(|l| &l.stacks) {
                    if ui
                        .selectable_label(other.name == stack.name, &other.name)
                        .clicked()
                        && other.name != stack.name
                    {
                        edit = Some(StackEdit::UseStack {
                            name: other.name.clone(),
                        });
                    }
                }
            });
    });
    let uses = layup_edit::other_uses(project, component, zone);
    if !uses.is_empty() {
        let list: Vec<String> = uses
            .iter()
            .map(|usage| match usage {
                StackUse::Zone { component, zone } => {
                    format!("{}: {zone}", owner_label(component, role))
                }
                StackUse::CarryThroughFloor => tr("Boden über dem Flügelkasten").to_string(),
            })
            .collect();
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(
                super::status_warning(ui.visuals().dark_mode),
                trf!(
                    "Änderungen gelten auch für: {}",
                    "Changes also apply to: {}",
                    list.join("; ")
                ),
            );
            if ui.button(tr("Eigenen Stapel anlegen")).clicked() {
                edit = Some(StackEdit::OwnStack);
            }
        });
    }
    edit
}

/// Thickness and areal mass now and in the computed results.
fn summary(ui: &mut egui::Ui, now: &ZoneReport, computed: Option<&ZoneReport>) {
    let values = |z: &ZoneReport| {
        trf!(
            "{:.2} mm, {:.3} kg/m²",
            "{:.2} mm, {:.3} kg/m²",
            z.thickness_mm,
            z.areal_mass_kg_per_m2
        )
    };
    let mut text = values(now);
    if let Some(computed) = computed.filter(|c| c.plies != now.plies) {
        text += &trf!(" (gerechnet: {})", " (computed: {})", values(computed));
    }
    ui.label(text);
}

/// The editor of one zone: values, commands and margins above the layers,
/// which can be many rows with a thickness over the span.
pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui, component: &str, zone_name: &str) {
    let Some(state) = app.project.as_ref() else {
        return;
    };
    let project = state.built.input_project();
    let same = |z: &&ZoneReport| z.component == component && z.zone == zone_name;
    if let Some(now) = layup::zone_reports(project).iter().find(same) {
        ui.strong(zone_label(now, project.horizontal_surface_role()));
        summary(ui, now, state.built.layup.iter().find(same));
    }
    let problems = problems(project);
    for problem in &problems {
        ui.colored_label(status_critical(ui.visuals().dark_mode), problem);
    }
    command_bar(app, ui, problems.is_empty());
    margins(app, ui, component);
    ui.add_space(6.0);

    let free = app.project_locked().is_none();
    let Some(project) = app.project.as_ref().map(|p| p.built.input_project()) else {
        return;
    };
    let Some(stack) = layup_edit::zone_stack(project, component, zone_name) else {
        return;
    };
    let edit = ui
        .add_enabled_ui(free, |ui| {
            let choice = stack_choice(ui, project, component, zone_name, stack);
            let layer = layers(ui, project, stack, component);
            choice.or(layer)
        })
        .inner;
    if let Some(edit) = edit {
        app.edit_stack(component, zone_name, &edit);
    }
}
