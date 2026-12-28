//! Named definitions of the project (stacks, airfoils, materials): the page
//! that lists, copies, renames and deletes them, and where one is used, in
//! words. A stack edited here is plainly the shared one, so no dialog asks
//! for the scope. Changes: [`mulabit_core::project::definition_edit`].

use super::conditions::{self, text_field, text_field_id};
use super::layup::owner_label;
use super::{cap_profiles, cross_sections, layup_editor, library, status_critical, status_warning};
use crate::app::{MulabitApp, Nav};
use crate::i18n::tr;
use crate::trf;
use egui_plot::{Line, Plot, PlotPoints};
use mulabit_core::project::condition_edit::MaterialRef;
use mulabit_core::project::definition_edit::{
    self, DefinitionError, DefinitionKind, Place, Reference, Scope,
};
use mulabit_core::project::table_edit::{self, Field, Table};
use mulabit_core::project::{layup, ControlSurface, FuselageCutout, ParentComponent, Project};
use std::collections::BTreeMap;

/// Width of the list relative to the page [-] and its limits [px]: beside it
/// the layers of a stack need the rest of a narrow window.
const LIST_WIDTH_SHARE: f32 = 0.26;
const LIST_WIDTH_RANGE_PX: std::ops::RangeInclusive<f32> = 230.0..=330.0;
/// Height of the list of uses, longer lists scroll [px].
const USES_HEIGHT_PX: f32 = 180.0;
/// Distance of the content from the list [px].
const CONTENT_MARGIN_PX: f32 = 8.0;
/// The list of the stations of the fuselage outline in [`Place::Row`].
const OUTLINE_STATIONS: &str = "components.fuselage.height";
/// The list of the cutouts, there the sill longeron, in [`Place::Row`].
const CUTOUTS: &str = "components.fuselage.cutouts";
/// The list of the frames in [`Place::Row`].
const FRAMES: &str = "components.fuselage.frames";
/// The list of the named profiles of caps and frames in [`Place::Row`].
const CAP_PROFILES: &str = "laminates.profiles";
/// Height of the contour of an airfoil [px].
const CONTOUR_HEIGHT_PX: f32 = 220.0;

/// State of the page.
pub struct State {
    pub kind: DefinitionKind,
    /// The selected definition of each kind. A name the project does not have
    /// (after an undo) selects nothing.
    selected: BTreeMap<DefinitionKind, String>,
    /// The name of the selected definition is being edited.
    renaming: bool,
    /// Why the last change was refused.
    refusal: Option<Refusal>,
}

/// A refused change, shown where it was made.
struct Refusal {
    page: Nav,
    kind: DefinitionKind,
    error: DefinitionError,
}

impl Default for State {
    fn default() -> State {
        State {
            kind: DefinitionKind::Stack,
            selected: BTreeMap::new(),
            renaming: false,
            refusal: None,
        }
    }
}

impl State {
    pub fn select(&mut self, kind: DefinitionKind, name: String) {
        self.selected.insert(kind, name);
        self.renaming = false;
        self.refusal = None;
    }

    /// The selected definition, if the project has it.
    pub fn selected(&self, project: &Project, kind: DefinitionKind) -> Option<String> {
        let name = self.selected.get(&kind)?;
        let names = definition_edit::names(project, kind);
        names.contains(&name.as_str()).then(|| name.clone())
    }
}

impl MulabitApp {
    fn note_refusal(&mut self, kind: DefinitionKind, result: Result<(), DefinitionError>) {
        let page = self.persistent.nav;
        self.definitions.refusal = result.err().map(|error| Refusal { page, kind, error });
    }

    /// Copies a definition and selects the copy.
    pub fn copy_definition(&mut self, kind: DefinitionKind, name: &str) {
        let mut copy = None;
        self.edit_project(None, |project| {
            copy = definition_edit::copy(project, kind, name);
            copy.is_some()
        });
        if let Some(copy) = copy {
            self.definitions.select(kind, copy);
        }
    }

    /// Adds a stack of one ply and selects it.
    pub fn new_stack_definition(&mut self) {
        let mut new = None;
        self.edit_project(None, |project| {
            new = definition_edit::new_stack(project);
            new.is_some()
        });
        if let Some(new) = new {
            self.definitions.select(DefinitionKind::Stack, new);
        }
    }

    /// Renames a definition and everything that refers to it.
    pub fn rename_definition(&mut self, kind: DefinitionKind, old: &str, new: &str) {
        let mut result = Ok(());
        let changed = self.edit_project(None, |project| {
            result = definition_edit::rename(project, kind, old, new);
            result.is_ok()
        });
        if changed {
            self.definitions.select(kind, new.trim().to_string());
        }
        self.note_refusal(kind, result);
    }

    /// Deletes a definition that nothing uses.
    pub fn remove_definition(&mut self, kind: DefinitionKind, name: &str) {
        let mut result = Ok(());
        let changed = self.edit_project(None, |project| {
            result = definition_edit::remove(project, kind, name);
            result.is_ok()
        });
        if changed && matches!(kind, DefinitionKind::Ply | DefinitionKind::Core) {
            // that page selects by number
            self.conditions.selection = None;
        }
        self.note_refusal(kind, result);
    }
}

/// Plural for the tabs.
pub fn kind_title(kind: DefinitionKind) -> String {
    match kind {
        DefinitionKind::Stack => trf!("Stapel", "Stacks"),
        DefinitionKind::Airfoil => trf!("Profile", "Airfoils"),
        DefinitionKind::Ply => trf!("Lagenwerkstoffe", "Ply materials"),
        DefinitionKind::Core => trf!("Kernwerkstoffe", "Core materials"),
        DefinitionKind::CrossSection => trf!("Rumpfquerschnitte", "Fuselage cross sections"),
        DefinitionKind::SectionProfile => trf!("Gurt- und Spantprofile", "Cap and frame profiles"),
        // no tab here
        _ => tr(kind.label()).to_string(),
    }
}

/// The uses in words. A row that names the definition in several fields (both
/// forces of a fuselage load case at one point) is one place.
pub(super) fn use_labels(project: &Project, uses: &[Reference]) -> Vec<String> {
    let mut labels: Vec<String> = uses
        .iter()
        .map(|r| place_label(project, &r.place))
        .collect();
    labels.dedup();
    labels
}

/// Why a change was refused, in the display language.
pub(super) fn error_text(project: &Project, error: &DefinitionError) -> String {
    match error {
        DefinitionError::MissingName => tr("Der Name fehlt.").to_string(),
        DefinitionError::NameTaken { name } => {
            trf!("„{name}“ gibt es schon.", "“{name}” exists already.")
        }
        DefinitionError::NameTooLong { max_characters } => trf!(
            "Der Name ist zu lang: höchstens {max_characters} Zeichen.",
            "The name is too long: at most {max_characters} characters."
        ),
        DefinitionError::InUse { uses } => {
            let list = use_labels(project, uses).join("; ");
            trf!("wird verwendet von: {list}", "is used by: {list}")
        }
        DefinitionError::Unknown { name } => {
            trf!("„{name}“ gibt es nicht.", "“{name}” does not exist.")
        }
        DefinitionError::NotManaged { .. } => tr("hier nicht änderbar").to_string(),
        DefinitionError::FixedName { name } => trf!(
            "„{name}“ ist ein fester Name des Programms.",
            "“{name}” is a fixed name of the program."
        ),
    }
}

/// The definitions of a kind with the number of their uses, copying and
/// deleting. Also on the page "Profile".
pub fn list(ui: &mut egui::Ui, app: &mut MulabitApp, project: &Project, kind: DefinitionKind) {
    let free = app.project_locked().is_none();
    let selected = app.definitions.selected(project, kind);
    let mut references = definition_edit::references(project);
    references.retain(|r| r.kind == kind);
    let uses = |name: &str| -> Vec<Reference> {
        let found = references.iter().filter(|r| r.name == name);
        found.cloned().collect()
    };
    let selected_uses = selected.as_deref().map(uses).unwrap_or_default();
    ui.horizontal(|ui| {
        let copy = ui.add_enabled(
            free && selected.is_some(),
            egui::Button::new(tr("Kopieren")),
        );
        let copy = if kind == DefinitionKind::Core {
            copy.on_hover_text(tr(
                "Der Optimierer kann jeden Kern des Projekts wählen, auch die Kopie.",
            ))
        } else {
            copy
        };
        if let (true, Some(name)) = (copy.clicked(), &selected) {
            app.copy_definition(kind, name);
        }
        let mut delete = ui.add_enabled(
            free && selected.is_some() && selected_uses.is_empty(),
            egui::Button::new(tr("Löschen")),
        );
        if !selected_uses.is_empty() {
            let list = use_labels(project, &selected_uses).join("\n");
            delete = delete
                .on_disabled_hover_text(trf!("wird verwendet von:\n{list}", "is used by:\n{list}"));
        }
        if let (true, Some(name)) = (delete.clicked(), &selected) {
            app.remove_definition(kind, name);
        }
    });
    egui::Grid::new(("definitions_list", kind.label()))
        .striped(true)
        .show(ui, |ui| {
            ui.weak(tr("Name"));
            ui.weak(tr("verwendet"));
            ui.end_row();
            for name in definition_edit::names(project, kind) {
                let own = selected.as_deref() == Some(name);
                if ui.selectable_label(own, name).clicked() {
                    app.definitions.select(kind, name.to_string());
                }
                let uses = uses(name);
                if uses.is_empty() {
                    ui.weak("–").on_hover_text(tr("nicht verwendet"));
                } else {
                    ui.label(uses.len().to_string())
                        .on_hover_text(use_labels(project, &uses).join("\n"));
                }
                ui.end_row();
            }
        });
}

/// New definitions of a kind.
fn new_definition(ui: &mut egui::Ui, app: &mut MulabitApp, project: &Project) {
    let free = app.project_locked().is_none();
    match app.definitions.kind {
        DefinitionKind::Stack => {
            let laminates = project.laminates.as_ref();
            let has_ply = laminates.is_some_and(|l| !l.ply_materials.is_empty());
            let button = ui.add_enabled(free && has_ply, egui::Button::new(tr("Neuer Stapel")));
            let button = if has_ply {
                button.on_hover_text(tr(
                    "eine Lage aus einem Werkstoff, den das Projekt schon hat",
                ))
            } else {
                button.on_disabled_hover_text(tr("Das Projekt hat keinen Lagenwerkstoff."))
            };
            if button.clicked() {
                app.new_stack_definition();
            }
        }
        DefinitionKind::Airfoil => {
            ui.add_enabled_ui(free, |ui| super::airfoils::new_airfoil(ui, app));
        }
        DefinitionKind::Ply | DefinitionKind::Core => {
            if ui
                .button(tr("Aus der Werkstoffbibliothek …"))
                .on_hover_text(tr("Zur Seite „Werkstoffbibliothek“: Einträge übernehmen"))
                .clicked()
            {
                app.persistent.nav = Nav::Library;
            }
        }
        DefinitionKind::CrossSection => {
            ui.weak(tr(
                "Neu: auf der Seite „Rumpf“ eine Station wählen, „Als Querschnitt anlegen“",
            ));
        }
        DefinitionKind::SectionProfile => {
            ui.weak(tr(
                "Neu: auf der Seite „Rumpf“ einen Ausschnitt mit Brüstungsgurt wählen, „Als Gurtprofil anlegen“, oder einen Spant, „Neues Spantprofil“",
            ));
        }
        // no tab here
        _ => {}
    }
}

/// The name, changed after a click on "Umbenennen".
fn name_row(ui: &mut egui::Ui, app: &mut MulabitApp, kind: DefinitionKind, name: &str) {
    let free = app.project_locked().is_none();
    let field = format!("definition {} {name}", kind.label());
    let field_id = text_field_id(&field);
    let mut new_name = None;
    ui.horizontal(|ui| {
        if app.definitions.renaming && free {
            new_name = text_field(ui, &field, name, false);
            if !ui.memory(|m| m.has_focus(field_id)) {
                app.definitions.renaming = false;
            }
        } else {
            ui.heading(name);
            if ui
                .add_enabled(free, egui::Button::new(tr("Umbenennen")))
                .on_hover_text(tr("Alle Verweise auf den Namen folgen."))
                .clicked()
            {
                app.definitions.renaming = true;
                app.definitions.refusal = None;
                ui.memory_mut(|m| m.request_focus(field_id));
            }
        }
    });
    if let Some(new) = new_name {
        app.rename_definition(kind, name, &new);
    }
}

/// The places that use the definition.
pub(super) fn used_by(ui: &mut egui::Ui, project: &Project, kind: DefinitionKind, name: &str) {
    let uses = definition_edit::used_by(project, kind, name);
    if uses.is_empty() {
        ui.weak(tr("nicht verwendet"));
        return;
    }
    let labels = use_labels(project, &uses);
    let title = trf!("Verwendet von ({})", "Used by ({})", labels.len());
    egui::CollapsingHeader::new(title)
        .id_salt(("definition_uses", kind.label()))
        .default_open(true)
        .show(ui, |ui| {
            egui::ScrollArea::vertical()
                .max_height(USES_HEIGHT_PX)
                .show(ui, |ui| {
                    for label in &labels {
                        ui.label(label);
                    }
                });
        });
    let is_edited_here = matches!(
        kind,
        DefinitionKind::Stack | DefinitionKind::CrossSection | DefinitionKind::SectionProfile
    );
    if is_edited_here && labels.len() > 1 {
        ui.colored_label(
            status_warning(ui.visuals().dark_mode),
            trf!(
                "Änderungen gelten für alle {} Stellen.",
                "Changes apply to all {} places.",
                labels.len()
            ),
        );
    }
}

/// The layers of a stack, to be edited.
fn stack_content(ui: &mut egui::Ui, app: &mut MulabitApp, project: &Project, name: &str) {
    let laminates = project.laminates.as_ref();
    let Some(stack) = laminates.and_then(|l| layup::stack(l, name)) else {
        return;
    };
    for text in [&stack.label, &stack.source].into_iter().flatten() {
        ui.weak(text);
    }
    let free = app.project_locked().is_none();
    let edit = ui
        .add_enabled_ui(free, |ui| layup_editor::layers(ui, project, stack, None))
        .inner;
    if let Some(edit) = edit {
        app.edit_stack_definition(name, &edit);
    }
    if stack
        .layers
        .iter()
        .any(|l| l.thickness_distribution.is_some())
    {
        ui.weak(tr("Dicke über y: im Lagenaufbau der Zone"));
    }
}

/// Contour and source of an airfoil; a split one shows the airfoil it is
/// split from.
fn airfoil_content(ui: &mut egui::Ui, project: &Project, name: &str) {
    let find = |name: &str| project.airfoils.iter().find(|a| a.name == name);
    let Some(airfoil) = find(name) else {
        return;
    };
    if let Some(source) = &airfoil.source {
        ui.weak(source);
    }
    let mut contour = airfoil;
    if let Some(flap) = &airfoil.fowler_flap {
        ui.label(trf!(
            "mit Fowlerklappe, geteilt aus „{}“ (gezeigt)",
            "with Fowler flap, split from “{}” (shown)",
            flap.airfoil
        ));
        contour = find(&flap.airfoil).unwrap_or(airfoil);
    }
    let points: Vec<[f64; 2]> = contour.points.iter().map(|p| [p.x, p.y]).collect();
    let color = super::entity_color(ui.visuals().dark_mode, 1);
    Plot::new("definition_contour")
        .height(CONTOUR_HEIGHT_PX)
        .data_aspect(1.0)
        .x_axis_label("x/c")
        .y_axis_label("z/c")
        .show(ui, |plot_ui| {
            plot_ui.line(Line::new(&contour.name, PlotPoints::new(points)).color(color));
        });
}

/// The way to the values of a material.
fn material_content(
    ui: &mut egui::Ui,
    app: &mut MulabitApp,
    project: &Project,
    kind: DefinitionKind,
    name: &str,
) {
    let names = definition_edit::names(project, kind);
    let Some(index) = names.iter().position(|n| *n == name) else {
        return;
    };
    if ui
        .button(tr("Werte: Datensätze und Umgebungen"))
        .on_hover_text(tr("Zur Seite, auf der die Kennwerte bearbeitet werden"))
        .clicked()
    {
        let material = if kind == DefinitionKind::Ply {
            MaterialRef::Ply(index)
        } else {
            MaterialRef::Core(index)
        };
        app.conditions.selection = Some(conditions::Selection::DataSet(material, None));
        app.conditions.active = true;
        app.persistent.nav = Nav::Materials;
    }
}

/// The selected definition: name, uses and content.
pub fn selected_definition(
    ui: &mut egui::Ui,
    app: &mut MulabitApp,
    project: &Project,
    kind: DefinitionKind,
) {
    // a copy or deletion of this frame is drawn in the next one
    let Some(name) = app.definitions.selected(project, kind) else {
        ui.weak(tr("Definition anklicken: Verwendung und Inhalt"));
        return;
    };
    name_row(ui, app, kind, &name);
    // a message of another page is out of date here and there
    let page = app.persistent.nav;
    let refusal = &mut app.definitions.refusal;
    refusal.take_if(|r| r.page != page || r.kind != kind);
    if let Some(refusal) = refusal {
        let color = status_critical(ui.visuals().dark_mode);
        ui.colored_label(color, error_text(project, &refusal.error));
    }
    used_by(ui, project, kind, &name);
    ui.add_space(6.0);
    match kind {
        DefinitionKind::Stack => stack_content(ui, app, project, &name),
        DefinitionKind::Airfoil => airfoil_content(ui, project, &name),
        DefinitionKind::CrossSection => cross_sections::content(ui, app, project, &name),
        DefinitionKind::SectionProfile => cap_profiles::content(ui, app, project, &name),
        _ => material_content(ui, app, project, kind, &name),
    }
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(project) = app
        .project
        .as_ref()
        .map(|p| p.built.input_project().clone())
    else {
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    ui.horizontal(|ui| {
        for &kind in DefinitionKind::MANAGED {
            let shown = app.definitions.kind == kind;
            if ui.selectable_label(shown, kind_title(kind)).clicked() && !shown {
                app.definitions.kind = kind;
                app.definitions.renaming = false;
                app.definitions.refusal = None;
            }
        }
    });
    ui.separator();
    library::project_changes(app, ui);
    let kind = app.definitions.kind;
    let share = LIST_WIDTH_SHARE * ui.available_width();
    egui::Panel::left("definitions_list")
        .resizable(true)
        .default_size(share.clamp(*LIST_WIDTH_RANGE_PX.start(), *LIST_WIDTH_RANGE_PX.end()))
        .show(ui, |ui| {
            new_definition(ui, app, &project);
            egui::ScrollArea::both()
                .auto_shrink(false)
                .show(ui, |ui| list(ui, app, &project, kind));
        });
    egui::ScrollArea::both()
        .id_salt("definitions_content")
        .show(ui, |ui| {
            let margin = egui::Frame::NONE.inner_margin(CONTENT_MARGIN_PX);
            margin.show(ui, |ui| {
                selected_definition(ui, app, &project, kind);
            });
        });
}

/// Where a shared definition is used besides the selected element, and
/// whether a change applies there, by the answer given.
pub fn scope_text(other_uses: &str, answer: Option<Scope>) -> String {
    match answer {
        None => trf!(
            "Auch verwendet von: {other_uses}",
            "Also used by: {other_uses}"
        ),
        Some(Scope::All) => trf!(
            "Änderungen gelten auch für: {other_uses}",
            "Changes also apply to: {other_uses}"
        ),
        Some(Scope::OnlyHere) => trf!(
            "Änderungen gelten nur hier; auch verwendet von: {other_uses}",
            "Changes apply only here; also used by: {other_uses}"
        ),
    }
}

/// Name of a cutout; its number if the project has no such cutout.
fn cutout_name(project: &Project, index: usize) -> String {
    let cutouts = project.components.fuselage.iter().flat_map(|f| &f.cutouts);
    let name = |c: &FuselageCutout| c.label.clone().unwrap_or_else(|| c.name.clone());
    cutouts
        .clone()
        .nth(index)
        .map_or_else(|| (index + 1).to_string(), name)
}

/// The control surface `index` of a lifting surface.
fn control_surface(
    project: &Project,
    component: ParentComponent,
    index: usize,
) -> Option<&ControlSurface> {
    let lists = project.components.control_surface_lists();
    let (_, surfaces) = lists.into_iter().find(|(parent, _)| *parent == component)?;
    surfaces.get(index)
}

/// Span position of an airfoil station [m].
fn station_y_m(project: &Project, component: ParentComponent, index: usize) -> Option<f64> {
    let c = &project.components;
    let stations = match component {
        ParentComponent::Wing => &c.wing.airfoil_stations,
        ParentComponent::HorizontalTail => &c.horizontal_tail.as_ref()?.airfoil_stations,
        ParentComponent::VerticalTail => &c.vertical_tail.as_ref()?.airfoil_stations,
    };
    stations.get(index).map(|s| s.y_m)
}

/// Label of a field of an input table that has only one row.
fn field_label(table: Table, key: &str) -> &'static str {
    let mut fields = table_edit::fields(table).iter();
    let of_forms = |f: &'static Field| f.forms.iter().flat_map(|form| form.fields);
    let found = fields
        .clone()
        .find(|f| f.key == key)
        .or_else(|| fields.find(|f| of_forms(f).any(|part| part.key == key)));
    tr(found.map_or(table.label(), |f| f.label))
}

/// A row of the input tables (masses, load cases) that names a definition.
fn input_row_label(project: &Project, list: &str, name: &str) -> String {
    let generator = |what: &str| trf!("Lastfallerzeugung: {what}", "Load generator: {what}");
    match list {
        "load_cases.wing" => trf!("Lastfall Flügel „{name}“", "Wing load case “{name}”"),
        "load_cases.horizontal_tail" => {
            let tail = tr(project.horizontal_surface_role().label());
            trf!("Lastfall {tail} „{name}“", "Load case {tail} “{name}”")
        }
        "load_cases.fuselage" => trf!("Lastfall Rumpf „{name}“", "Fuselage load case “{name}”"),
        "load_cases.regulation.wing" => {
            // "base_distributions[0]" is an entry of that field
            let field = name.split('[').next().unwrap_or(name);
            generator(field_label(Table::Regulation, &format!("wing.{field}")))
        }
        "load_cases.regulation.engine" => generator(tr(match name {
            "mass" => Table::Engine.label(),
            _ => Table::Propeller.label(),
        })),
        "load_cases.regulation.nose_gear" => generator(field_label(Table::NoseGear, name)),
        "load_cases.regulation.concentrated_masses" => {
            trf!("Einzelmasse „{name}“", "Concentrated mass “{name}”")
        }
        "mass_breakdown.items" => trf!("Massenposten „{name}“", "Mass item “{name}”"),
        "mass_cases" => trf!("Massenfall „{name}“", "Mass case “{name}”"),
        "environments" => trf!("Umgebung „{name}“", "Environment “{name}”"),
        "stiffness_targets" => trf!("Steifigkeitsziel „{name}“", "Stiffness target “{name}”"),
        "optimizer.frequency_limits" => {
            trf!("Optimierer: Frequenzgrenzen", "Optimizer: frequency limits")
        }
        _ => format!("{list}: {name}"),
    }
}

/// A place that uses a definition, in the display language.
pub fn place_label(project: &Project, place: &Place) -> String {
    let owner = |key: &str| owner_label(key, project.horizontal_surface_role());
    let bulkhead = |aft: bool| {
        if aft {
            tr("Druckspant hinten")
        } else {
            tr("Druckspant vorn")
        }
    };
    match place {
        Place::Zone { component, zone } => format!("{}: {zone}", owner(component)),
        Place::RangeZone { range, zone } => {
            let structure = project
                .components
                .fuselage
                .iter()
                .flat_map(|f| &f.structure);
            let found = structure.flat_map(|s| &s.ranges).nth(*range);
            match found {
                Some(r) => trf!(
                    "Rumpf x = {:.2} … {:.2} m: {}",
                    "Fuselage x = {:.2} … {:.2} m: {}",
                    r.x_start_m,
                    r.x_end_m,
                    zone
                ),
                None => format!("{}: {zone}", owner("fuselage")),
            }
        }
        Place::CarryThroughFloor => tr("Boden über dem Flügelkasten").to_string(),
        Place::WindowPosts => tr("Fensterstege").to_string(),
        Place::BulkheadStack { aft } | Place::BulkheadFrame { aft } => bulkhead(*aft).to_string(),
        Place::CapFlange { cutout } => trf!(
            "Flansche des Brüstungsgurts „{}“",
            "Flanges of the sill longeron “{}”",
            cutout_name(project, *cutout)
        ),
        Place::CapCripplingCurve { cutout } => trf!(
            "Brüstungsgurt „{}“",
            "Sill longeron “{}”",
            cutout_name(project, *cutout)
        ),
        Place::AirfoilStation { component, index } => {
            let component_label = owner(component.key());
            match station_y_m(project, *component, *index) {
                Some(y_m) => format!("{component_label}: y = {y_m:.2} m"),
                None => component_label,
            }
        }
        Place::ControlSurfaceSection { component, index } => {
            match control_surface(project, *component, *index) {
                Some(surface) => owner(&format!("{}/{}", component.key(), surface.name)),
                None => owner(component.key()),
            }
        }
        Place::FowlerBase { airfoil } => trf!(
            "Profil „{airfoil}“ mit Fowlerklappe",
            "Airfoil “{airfoil}” with Fowler flap"
        ),
        Place::StackLayer { stack, layer } => trf!(
            "Stapel „{stack}“, Lage {}",
            "Stack “{stack}”, layer {}",
            layer + 1
        ),
        Place::Row { list, name } if *list == OUTLINE_STATIONS => {
            trf!("Rumpfstation {name}", "Fuselage station {name}")
        }
        Place::Row { list, name } if *list == CUTOUTS => {
            let mut cutouts = project.components.fuselage.iter().flat_map(|f| &f.cutouts);
            let index = cutouts.position(|c| c.name == *name);
            let shown = index.map_or_else(|| name.clone(), |k| cutout_name(project, k));
            trf!("Brüstungsgurt „{shown}“", "Sill longeron “{shown}”")
        }
        Place::Row { list, name } if *list == FRAMES => {
            let mut frames = project.components.fuselage.iter().flat_map(|f| &f.frames);
            let frame = frames.find(|f| f.name == *name);
            let shown = frame.and_then(|f| f.label.as_ref()).unwrap_or(name);
            trf!("Spant „{shown}“", "Frame “{shown}”")
        }
        Place::Row { list, name } if *list == CAP_PROFILES => {
            trf!(
                "Gurt- oder Spantprofil „{name}“",
                "Cap or frame profile “{name}”"
            )
        }
        Place::Row { list, name } => input_row_label(project, list, name),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::project::{self, definition_edit};
    use std::path::PathBuf;

    /// Every use in the examples has a label of its own within its
    /// definition, except the frame and the stack of the same bulkhead,
    /// which are uses of different definitions.
    #[test]
    fn places_are_told_apart() {
        for file in [
            "legacy/LEGACY_PROJECT.json",
            "legacy/LEGACY_PROJECT_EXPLICIT.json",
            "legacy/LEGACY_PROJECT_FOWLER.json",
            "vtail4/VTAIL4_PROJECT.json",
            "starship/STARSHIP_PROJECT.json",
        ] {
            let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples")
                .join(file);
            let project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
            let references = definition_edit::references(&project);
            assert!(!references.is_empty());
            for (i, a) in references.iter().enumerate() {
                let label = place_label(&project, &a.place);
                assert!(!label.is_empty(), "{}", a.path);
                if let Place::Row { list, .. } = a.place {
                    assert!(!label.contains(list), "{label}");
                }
                let two_forces = |b: &Reference| {
                    let list = "load_cases.fuselage";
                    a.place == b.place && matches!(a.place, Place::Row { list: l, .. } if l == list)
                };
                for b in references[i + 1..].iter().filter(|b| !two_forces(b)) {
                    if (a.kind, &a.name) == (b.kind, &b.name) {
                        let other = place_label(&project, &b.place);
                        assert_ne!(label, other, "{file}: {} and {}", a.path, b.path);
                    }
                }
            }
        }
    }
}
