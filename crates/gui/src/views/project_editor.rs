//! Editing of the opened project: undo, computation in the background,
//! saving, margins before and after. The changes go into the opened
//! project; the results stay those of the last computation until "compute"
//! runs the project again. Used by [`super::layup_editor`] and
//! [`super::geometry_editor`].

use super::status_critical;
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::RichText;
use mulabit_core::project::critical::{self, ComponentMargins, MarginRecord};
use mulabit_core::project::{self, definition_edit, table_edit, Project};
use std::time::{Duration, Instant};

/// Number of steps that can be undone.
const UNDO_STEPS: usize = 50;
/// Changes of one value within this time count as one step (dragging).
const SAME_STEP: Duration = Duration::from_millis(1000);
/// State of the editing of the opened project.
#[derive(Default)]
pub struct ProjectEditor {
    undo: Vec<Project>,
    redo: Vec<Project>,
    /// Value changed last and when (dragging is one step).
    last: Option<(String, Instant)>,
    /// The project differs from the one the results belong to.
    pub outdated: bool,
    /// The project the results belong to, while the opened one differs.
    computed: Option<Project>,
    /// Smallest margins before the last computation.
    before: Vec<ComponentMargins>,
    /// Why the last computation failed.
    pub error: Option<String>,
}

impl ProjectEditor {
    /// Is there anything to show: a change, or margins to compare?
    pub fn active(&self) -> bool {
        self.outdated || self.error.is_some() || !self.before.is_empty() || !self.redo.is_empty()
    }

    /// The opened project changed from `before` to `now`.
    fn changed(&mut self, before: Project, now: &Project) {
        let computed = self.computed.take().unwrap_or(before);
        self.outdated = computed != *now;
        self.computed = self.outdated.then_some(computed);
        self.error = None;
    }

    /// The project was computed again with the changes.
    pub fn computed(&mut self, before: Vec<ComponentMargins>) {
        self.before = before;
        self.outdated = false;
        self.computed = None;
        self.error = None;
        self.last = None;
    }
}

impl MulabitApp {
    /// Why the project cannot be edited now; None: it can.
    pub fn project_locked(&self) -> Option<&'static str> {
        if self.optimizer.running.is_some() {
            Some(tr("Der Optimierer läuft: Änderungen danach"))
        } else if matches!(self.optimizer.result, Some(Ok(_))) {
            Some(tr(
                "Ergebnis des Optimierers erst übernehmen oder verwerfen",
            ))
        } else {
            None
        }
    }

    /// Applies a change to the opened project; false: nothing changed.
    /// `key`: the value that changes (dragging it is one step); None: always
    /// a step of its own.
    pub fn edit_project(
        &mut self,
        key: Option<String>,
        change: impl FnOnce(&mut Project) -> bool,
    ) -> bool {
        if self.project_locked().is_some() {
            return false;
        }
        let Some(state) = self.project.as_mut() else {
            return false;
        };
        let project = state.built.input_project_mut();
        let before = project.clone();
        if !change(project) || *project == before {
            return false;
        }
        state.dirty = true;
        let editor = &mut self.project_editor;
        let continued = matches!((&editor.last, &key), (Some((last, at)), Some(key))
            if last == key && at.elapsed() < SAME_STEP);
        if !continued {
            if editor.undo.len() == UNDO_STEPS {
                editor.undo.remove(0);
            }
            editor.undo.push(before.clone());
        }
        editor.redo.clear();
        editor.last = key.map(|key| (key, Instant::now()));
        editor.changed(before, project);
        true
    }

    /// One step back (`back`) or forward again.
    pub fn undo_project(&mut self, back: bool) {
        if self.project_locked().is_some() {
            return;
        }
        // a change that waits for its scope is the last one
        if back && self.edit_scope.cancel() {
            return;
        }
        let editor = &mut self.project_editor;
        let Some(state) = self.project.as_mut() else {
            return;
        };
        let (from, to) = if back {
            (&mut editor.undo, &mut editor.redo)
        } else {
            (&mut editor.redo, &mut editor.undo)
        };
        let Some(mut other) = from.pop() else { return };
        // the settings of the optimizer page are not part of these steps, but
        // its frequency limits name a mass case, which a step can rename
        let project = state.built.input_project_mut();
        let settings = std::mem::replace(&mut other.optimizer, project.optimizer.clone());
        if let Some(kept) = &mut other.optimizer {
            kept.frequency_limits = settings.and_then(|s| s.frequency_limits);
        }
        let before = std::mem::replace(project, other);
        to.push(before.clone());
        if numbered_elements(&before) != numbered_elements(project) {
            self.edit_scope.forget_answer();
        }
        state.dirty = true;
        editor.last = None;
        editor.changed(before, project);
    }

    /// The project the shown results belong to.
    pub fn computed_project(&self) -> Option<&Project> {
        let state = self.project.as_ref()?;
        let computed = self.project_editor.computed.as_ref();
        Some(computed.unwrap_or(state.built.input_project()))
    }
}

/// Messages of the validation and of the last computation: path in the
/// project file and text.
pub(super) struct Problems {
    list: Vec<(String, String)>,
    /// So many of them, the first ones, block computing and saving.
    blocking: usize,
}

impl Problems {
    pub fn of(app: &MulabitApp, project: &Project) -> Problems {
        let editor = &app.project_editor;
        let mut errors = Vec::new();
        if editor.outdated {
            errors = project::validate(project);
        }
        let blocking = errors.len();
        errors.extend(definition_edit::problems(project));
        errors.extend(table_edit::hints(project));
        let mut list: Vec<(String, String)> =
            errors.into_iter().map(|e| (e.path, e.message)).collect();
        // what only the computation finds, e.g. a load case no one has
        for line in editor.error.iter().flat_map(|e| e.lines()) {
            if let Some((path, message)) = line.split_once(": ") {
                let entry = (path.to_string(), message.to_string());
                if !list.contains(&entry) {
                    list.push(entry);
                }
            }
        }
        Problems { list, blocking }
    }

    /// Can the project be computed and saved?
    pub fn valid(&self) -> bool {
        self.blocking == 0
    }

    pub fn all(&self) -> impl Iterator<Item = (&str, &str)> {
        let list = self.list.iter();
        list.map(|(path, message)| (path.as_str(), message.as_str()))
    }

    /// Messages at exactly this path.
    fn at<'a>(&'a self, path: &'a str) -> impl Iterator<Item = &'a str> {
        let list = self.all().filter(move |(p, _)| *p == path);
        list.map(|(_, message)| message)
    }

    /// A message at the path or below it.
    pub fn within(&self, path: &str) -> bool {
        self.all().any(|(p, _)| is_within(p, path))
    }

    pub fn show(&self, ui: &mut egui::Ui, path: &str) {
        for message in self.at(path) {
            ui.colored_label(status_critical(ui.visuals().dark_mode), message);
        }
    }

    /// The messages that block computing and saving but have no field on the
    /// page, whose fields have paths that start with one of `shown`.
    pub fn show_elsewhere(&self, ui: &mut egui::Ui, shown: &[&str]) {
        for (path, message) in self.all().take(self.blocking) {
            if !shown.iter().any(|s| path.starts_with(s)) {
                let color = status_critical(ui.visuals().dark_mode);
                ui.colored_label(color, format!("{path}: {message}"));
            }
        }
    }
}

/// Is `path` the field `outer` or a part of it?
pub(super) fn is_within(path: &str, outer: &str) -> bool {
    path.strip_prefix(outer)
        .is_some_and(|rest| rest.is_empty() || rest.starts_with(['.', '[']))
}

/// How many stations of the side outline and cutouts there are: the elements
/// of [`super::edit_scope`] that are known by their number.
fn numbered_elements(project: &Project) -> Option<[usize; 2]> {
    let fuselage = project.components.fuselage.as_ref()?;
    Some([fuselage.height.len(), fuselage.cutouts.len()])
}

/// Undo, compute, save; shown with every editor.
pub fn command_bar(app: &mut MulabitApp, ui: &mut egui::Ui, valid: bool) {
    let locked = app.project_locked();
    let dirty = app.project_dirty();
    let editor = &app.project_editor;
    let (can_undo, can_redo) = (!editor.undo.is_empty(), !editor.redo.is_empty());
    let outdated = editor.outdated;
    let free = locked.is_none();
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(free && can_undo, egui::Button::new(tr("Rückgängig")))
            .clicked()
        {
            app.undo_project(true);
        }
        if ui
            .add_enabled(free && can_redo, egui::Button::new(tr("Wiederholen")))
            .clicked()
        {
            app.undo_project(false);
        }
        ui.separator();
        if ui
            .add_enabled(
                free && outdated && valid,
                egui::Button::new(RichText::new(tr("Neu rechnen")).strong()),
            )
            .on_hover_text(tr(
                "Das geänderte Projekt im Hintergrund rechnen (ohne es zu speichern)",
            ))
            .clicked()
        {
            app.recompute_project();
        }
        if ui
            .add_enabled(dirty && valid, egui::Button::new(tr("Projekt speichern")))
            .on_hover_text(tr("In die Projektdatei schreiben, vorige Fassung als .bak"))
            .clicked()
        {
            app.save_project();
        }
    });
    let dark = ui.visuals().dark_mode;
    if let Some(reason) = locked {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(super::status_warning(dark), reason);
            if app.optimizer.running.is_none() && ui.button(tr("Ergebnis verwerfen")).clicked() {
                app.optimizer.discard();
            }
        });
    } else if outdated {
        ui.colored_label(
            super::status_warning(dark),
            tr("Geändert: Die angezeigten Ergebnisse gehören noch zum vorigen Stand."),
        );
    }
    if let Some(error) = &app.project_editor.error {
        ui.colored_label(status_critical(dark), error);
    }
}

/// "0.958 (panel buckling, box_skin)".
fn margin_text(record: Option<&MarginRecord>) -> String {
    record.map_or("–".into(), |m| {
        let zone = m
            .zone
            .as_ref()
            .map_or(String::new(), |zone| format!(", {zone}"));
        format!("{:.3} ({}{zone})", m.margin, tr(m.check.label()))
    })
}

/// Smallest margins of the component, with those before the last
/// computation.
pub fn margins(app: &MulabitApp, ui: &mut egui::Ui, component: &str) {
    let Some(state) = &app.project else { return };
    let of = |list: &'_ [ComponentMargins]| list.iter().find(|m| m.component == component).cloned();
    let Some(now) = of(&state.run.critical_margins) else {
        return;
    };
    let before = of(&app.project_editor.before);
    let label = critical::margin_label(&state.run.margin_kind);
    ui.label(RichText::new(trf!(
        "Kleinste {label} des Bauteils",
        "Smallest {label} of the component"
    )));
    let row =
        |ui: &mut egui::Ui, name: &str, pick: fn(&ComponentMargins) -> Option<&MarginRecord>| {
            let record = pick(&now);
            ui.label(name);
            let color = match record {
                Some(m) if !m.sufficient => status_critical(ui.visuals().dark_mode),
                _ => ui.visuals().text_color(),
            };
            ui.colored_label(color, margin_text(record));
            if let Some(before) = &before {
                ui.weak(margin_text(pick(before)));
            }
            ui.end_row();
        };
    egui::Grid::new(("project_editor_margins", component))
        .striped(true)
        .show(ui, |ui| {
            if before.is_some() {
                ui.weak("");
                ui.weak(tr("jetzt gerechnet"));
                ui.weak(tr("vorher gerechnet"));
                ui.end_row();
            }
            row(ui, tr("Festigkeit"), |m| m.strength.as_ref());
            row(ui, tr("Stabilität"), |m| m.stability.as_ref());
            if now.damage_tolerance.is_some() {
                row(ui, tr("Schadenstoleranz"), |m| m.damage_tolerance.as_ref());
            }
        });
}
