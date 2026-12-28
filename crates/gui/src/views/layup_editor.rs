//! Editing the stack of a lay-up zone: layers, spar cap thickness over the
//! span, stack of the zone. The changes go into the opened project (one
//! [`StackEdit`] at a time, with undo); the results stay those of the last
//! computation until "compute" runs the project again in the background.
//! Shown on the lay-up page and beside the cross-section.

use super::edit_scope::SharedEdit;
use super::layup::{number, zone_label};
use super::project_editor::{command_bar, margins};
use super::status_critical;
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::DragValue;
use mulabit_core::project::definition_edit::{DefinitionKind, Scope};
use mulabit_core::project::layup::{self, ZoneReport};
use mulabit_core::project::layup_edit::{self, StackEdit};
use mulabit_core::project::optimizer::zone_walls::StructuralMass;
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

/// A smaller change of the component mass is not shown [kg]: two decimals.
const SHOWN_MASS_CHANGE_KG: f64 = 0.005;

/// Buttons of a layer: outwards, inwards, duplicate, remove.
const SYMBOLS: [&str; 4] = ["⬆", "⬇", "+", "✖"];

/// The value an edit changes; `None`: always a step of its own.
fn value_key(element: &str, edit: &StackEdit) -> Option<String> {
    let what = match edit {
        StackEdit::Angle { layer, .. } => format!("angle {layer}"),
        StackEdit::Count { layer, .. } => format!("count {layer}"),
        StackEdit::CoreThickness { layer, .. } => format!("core {layer}"),
        StackEdit::Distribution { number, point, .. } => format!("distribution {number} {point}"),
        _ => return None,
    };
    Some(format!("{element} {what}"))
}

/// The zone as the element of [`super::edit_scope`].
fn element(component: &str, zone: &str) -> String {
    format!("{component}/{zone}")
}

impl MulabitApp {
    /// Applies a change to the stack of a zone of the opened project. Layers
    /// of a stack that is used elsewhere too: the dialog asks first
    /// ([`super::edit_scope`]).
    pub fn edit_stack(&mut self, component: &str, zone: &str, edit: &StackEdit) {
        let Some(state) = self.project.as_ref() else {
            return;
        };
        let project = state.built.input_project();
        let Some(stack) = layup_edit::zone_stack(project, component, zone) else {
            return;
        };
        let other_places = if edit.changes_layers() {
            layup_edit::other_uses(project, component, zone)
        } else {
            Vec::new()
        };
        let element = element(component, zone);
        let key = value_key(&element, edit);
        let name = stack.name.clone();
        let (component, zone, edit) = (component.to_string(), zone.to_string(), edit.clone());
        self.edit_shared(SharedEdit {
            element,
            kind: DefinitionKind::Stack,
            name,
            other_places,
            key,
            change: Box::new(move |project, scope| {
                layup_edit::apply_in_scope(project, &component, &zone, &edit, scope)
            }),
        });
    }

    /// Applies a change to a stack itself, for everything that uses it.
    pub fn edit_stack_definition(&mut self, stack: &str, edit: &StackEdit) {
        let key = value_key(&format!("definition {stack}"), edit);
        self.edit_project(key, |project| {
            layup_edit::apply_to_stack(project, stack, edit)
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

/// The layers of the stack; returns the change made in this frame. Typed
/// numbers count when the field is left. `component`: owner of the zone, with
/// the thicknesses over the span; None: the stack by itself.
pub(super) fn layers(
    ui: &mut egui::Ui,
    project: &Project,
    stack: &Stack,
    component: Option<&str>,
) -> Option<StackEdit> {
    // ids of their own: a line that appears above with the first change must
    // not end the dragging of a number
    let id = egui::Id::unique("layup_editor_stack_layers");
    let builder = egui::UiBuilder::new().scope_id(id);
    ui.scope_builder(builder, |ui| layer_table(ui, project, stack, component))
        .inner
}

fn layer_table(
    ui: &mut egui::Ui,
    project: &Project,
    stack: &Stack,
    component: Option<&str>,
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
                                .max_decimals(1)
                                .update_while_editing(false),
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
                        let field = DragValue::new(&mut count)
                            .range(1..=MAX_PLIES)
                            .speed(0.05)
                            .update_while_editing(false);
                        if ui.add(field).changed() {
                            edit = Some(StackEdit::Count { layer, count });
                        }
                    }
                    (None, Some(_)) => {
                        ui.weak(tr("über y")).on_hover_text(if component.is_some() {
                            tr("Dicke über die Spannweite, Tabelle unten")
                        } else {
                            tr("Dicke über y: im Lagenaufbau der Zone")
                        });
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
                                .max_decimals(2)
                                .update_while_editing(false),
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
        let points = component.and_then(|c| layup_edit::distribution(project, c, number));
        let Some(points) = points else {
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

/// The stack of the zone and what else uses it; `scope`: the answer whether
/// changes apply there too.
fn stack_choice(
    ui: &mut egui::Ui,
    project: &Project,
    component: &str,
    zone: &str,
    stack: &Stack,
    scope: Option<Scope>,
) -> Option<StackEdit> {
    let mut edit = None;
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
            .map(|place| super::definitions::place_label(project, place))
            .collect();
        let list = list.join("; ");
        let text = super::definitions::scope_text(&list, scope);
        ui.colored_label(super::status_warning(ui.visuals().dark_mode), text);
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

/// Structural mass of the component, both halves first, and the share of the
/// zone: with the stacks as edited, and as computed when that differs.
fn component_mass(ui: &mut egui::Ui, now: &StructuralMass, computed: &StructuralMass, zone: &str) {
    let both = now.count > 1;
    let mut text = if both {
        trf!(
            "Strukturmasse des Bauteils: {:.2} kg gesamt (beide Seiten), {:.2} kg je Seite",
            "Structural mass of the component: {:.2} kg in total (both sides), {:.2} kg per side",
            now.total_kg(),
            now.part_kg()
        )
    } else {
        trf!(
            "Strukturmasse des Bauteils: {:.2} kg",
            "Structural mass of the component: {:.2} kg",
            now.total_kg()
        )
    };
    if (now.total_kg() - computed.total_kg()).abs() > SHOWN_MASS_CHANGE_KG {
        text += &trf!(
            " (gerechnet: {:.2} kg gesamt)",
            " (computed: {:.2} kg in total)",
            computed.total_kg()
        );
    }
    let note = tr(
        "Häute, Stege und Gurte der Lagenzonen: Wandflächen der gerechneten Querschnitte mal Flächenmasse mit den Klebefilmen der Kerne; ohne Rippen, Spante, Profilflansche der Brüstungsgurte, Klebeverbindungen der Bauteile, Beschläge und Lackierung",
    );
    ui.label(text).on_hover_text(note);
    if let Some(z) = now.zones.iter().find(|z| z.zone == zone) {
        if z.area_m2 <= 0.0 {
            // a sill longeron beside its range, a longeron cut by an opening
            ui.weak(tr(
                "keine Wand dieser Zone in den gerechneten Querschnitten",
            ));
            return;
        }
        let total_kg = now.count as f64 * z.mass_kg;
        ui.label(if both {
            trf!(
                "davon diese Zone: {total_kg:.2} kg gesamt, {:.2} m² je Seite",
                "of it this zone: {total_kg:.2} kg in total, {:.2} m² per side",
                z.area_m2
            )
        } else {
            trf!(
                "davon diese Zone: {total_kg:.2} kg, {:.2} m²",
                "of it this zone: {total_kg:.2} kg, {:.2} m²",
                z.area_m2
            )
        })
        .on_hover_text(note);
    }
}

/// The editor of one zone: values, commands and margins above the layers,
/// which can be many rows with a thickness over the span.
pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui, component: &str, zone_name: &str) {
    let element = element(component, zone_name);
    app.select_element(&element);
    let preview = app.element_preview(&element);
    let Some(state) = app.project.as_ref() else {
        return;
    };
    let project = preview.as_ref().unwrap_or(state.built.input_project());
    let same = |z: &&ZoneReport| z.component == component && z.zone == zone_name;
    if let Some(now) = layup::zone_reports(project).iter().find(same) {
        ui.strong(zone_label(now, project.horizontal_surface_role()));
        summary(ui, now, state.built.layup.iter().find(same));
        if let Some((walls, computed)) = state.zone_walls.iter().find(|w| w.0.is_of(component)) {
            component_mass(ui, &walls.mass(project), computed, zone_name);
        }
    }
    let problems = problems(project);
    for problem in &problems {
        ui.colored_label(status_critical(ui.visuals().dark_mode), problem);
    }
    command_bar(app, ui, problems.is_empty());
    margins(app, ui, component);
    ui.add_space(6.0);

    let free = app.project_locked().is_none();
    // the buttons above can have dropped the waiting change
    let preview = preview.filter(|_| app.edit_scope.is_open());
    let opened = app.project.as_ref().map(|p| p.built.input_project());
    let Some(project) = preview.as_ref().or(opened) else {
        return;
    };
    let Some(stack) = layup_edit::zone_stack(project, component, zone_name) else {
        return;
    };
    let scope = app.edit_scope.answer(&stack.name);
    let edit = ui
        .add_enabled_ui(free, |ui| {
            let choice = stack_choice(ui, project, component, zone_name, stack, scope);
            let layer = layers(ui, project, stack, Some(component));
            choice.or(layer)
        })
        .inner;
    if let Some(edit) = edit {
        app.edit_stack(component, zone_name, &edit);
    }
}
