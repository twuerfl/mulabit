//! Section values from the contours of the project
//! ([`mulabit_core::project::section_values`], on the command line
//! `mulabit project sections`): computed on demand outside the drawing, the
//! entered values beside the computed ones, taken over after a
//! confirmation as one step of the undo.

use super::control_surface::parent_label_with_role;
use crate::app::MulabitApp;
use crate::background;
use crate::i18n::tr;
use crate::trf;
use mulabit_core::input::json::model::CmHalf;
use mulabit_core::project::section_values::{self, Quantity, SurfaceResult, ValueChange};
use mulabit_core::project::{HorizontalSurfaceRole, Project};
use std::sync::mpsc::{Receiver, TryRecvError};

type Computed = Result<Vec<SurfaceResult>, String>;

/// Job and result of the section values.
#[derive(Default)]
pub struct State {
    /// The project computed and its result.
    running: Option<(Project, Receiver<Computed>)>,
    result: Option<(Project, Computed)>,
    /// Values left as entered ([`ValueChange::id`]).
    pub kept: Vec<String>,
}

/// Values not ticked at first: not reliable, or far from the entered one.
fn doubtful(result: &Computed) -> Vec<String> {
    let changes = result.as_ref().map(|r| section_values::changes(r));
    changes
        .unwrap_or_default()
        .iter()
        .filter(|c| c.applied && (!c.reliable || c.differs_strongly()))
        .map(ValueChange::id)
        .collect()
}

impl State {
    /// Computes the values of `project`; without a window directly.
    pub fn start(&mut self, project: &Project, window: Option<&egui::Context>) {
        let copy = project.clone();
        self.result = None;
        self.running = None;
        match background::run(window, move || section_values::compute(&copy)) {
            Ok(receiver) => self.running = Some((project.clone(), receiver)),
            Err(result) => self.finish(project.clone(), result),
        }
    }

    fn finish(&mut self, project: Project, result: Computed) {
        self.kept = doubtful(&result);
        self.result = Some((project, result));
    }

    /// Takes a finished computation.
    fn poll(&mut self) {
        let Some((project, receiver)) = self.running.take() else {
            return;
        };
        match receiver.try_recv() {
            Ok(result) => self.finish(project, result),
            Err(TryRecvError::Empty) => self.running = Some((project, receiver)),
            Err(TryRecvError::Disconnected) => {
                let message = tr("Rechnung abgebrochen").to_string();
                self.finish(project, Err(message));
            }
        }
    }

    pub fn waiting(&self) -> bool {
        self.running.is_some()
    }

    /// The values to confirm.
    pub fn changes(&self) -> Option<Vec<ValueChange>> {
        let (_, result) = self.result.as_ref()?;
        Some(section_values::changes(result.as_ref().ok()?))
    }
}

impl MulabitApp {
    /// Enters the computed section values into the project they were computed
    /// for; false: there are none or the project changed since.
    pub fn apply_section_values(&mut self) -> bool {
        let Some((project, Ok(results))) = &self.section_values.result else {
            return false;
        };
        let now = self.project.as_ref().map(|p| p.built.input_project());
        if now != Some(project) || self.project_locked().is_some() {
            return false;
        }
        let results = results.clone();
        let kept = std::mem::take(&mut self.section_values.kept);
        self.section_values.result = None;
        self.edit_project(None, |project| {
            section_values::apply_except(project, &results, &kept);
            true
        });
        true
    }
}

fn quantity_label(quantity: Quantity) -> &'static str {
    match quantity {
        Quantity::LiftSlope => tr("Auftriebsanstieg / 2π"),
        Quantity::Moment => tr("Nullmoment cm"),
        Quantity::ControlMoment => tr("Rudermoment −dcm/dα [1/°]"),
        Quantity::FlapAngle => tr("wirksamer Klappenwinkel [°]"),
        Quantity::FlapMoment => tr("Klappenmoment −dcm/dα [1/°]"),
    }
}

/// A value with the decimals it is entered with; a table with its stations.
fn value_text(quantity: Quantity, value: &CmHalf) -> String {
    let decimals = match quantity {
        Quantity::LiftSlope => 3,
        Quantity::FlapAngle => 2,
        _ => 4,
    };
    match value {
        CmHalf::Constant(v) => format!("{v:.decimals$}"),
        CmHalf::Table(points) => points
            .iter()
            .map(|p| format!("{:.decimals$} (y {:.2} m)", p.value, p.y_m))
            .collect::<Vec<_>>()
            .join("\n"),
    }
}

/// Button, progress and, once computed, the window with old and new values.
pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui, project: &Project) {
    app.section_values.poll();
    let window = app.background.window.clone();
    ui.horizontal(|ui| {
        let state = &mut app.section_values;
        if ui
            .add_enabled(
                !state.waiting(),
                egui::Button::new(tr("Werte aus der Kontur …")),
            )
            .on_hover_text(tr(
                "Auftriebsanstieg, Nullmoment und Rudermomente aller Flächen aus den Konturen rechnen und mit den eingetragenen vergleichen; eingetragen wird erst nach Bestätigung.",
            ))
            .clicked()
        {
            state.start(project, window.as_ref());
        }
        if state.waiting() {
            ui.spinner();
            ui.label(tr("Profilwerte werden gerechnet …"));
        }
    });
    if app.section_values.result.is_some() {
        confirm(app, ui, project);
    }
}

fn confirm(app: &mut MulabitApp, ui: &mut egui::Ui, project: &Project) {
    let dark = ui.visuals().dark_mode;
    let locked = app.project_locked();
    let mut kept = app.section_values.kept.clone();
    let Some((computed, result)) = &app.section_values.result else {
        return;
    };
    let same = computed == project;
    let (mut take, mut close, mut any) = (false, false, false);
    egui::Window::new(tr("Profilwerte aus der Kontur"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ui.ctx(), |ui| {
            match result {
                Err(message) => {
                    ui.colored_label(super::status_critical(dark), message);
                }
                Ok(results) => {
                    let role = computed.horizontal_surface_role();
                    let changes = section_values::changes(results);
                    table(ui, &changes, role, &mut kept);
                    any = changes.iter().any(|c| c.applied && !kept.contains(&c.id()));
                }
            }
            if !same {
                ui.colored_label(
                    super::status_warning(dark),
                    tr("Das Projekt wurde seitdem geändert: neu rechnen."),
                );
            }
            if let Some(reason) = locked {
                ui.colored_label(super::status_warning(dark), reason);
            }
            ui.horizontal(|ui| {
                let possible = same && locked.is_none() && any;
                take = ui
                    .add_enabled(possible, egui::Button::new(tr("Ins Projekt eintragen")))
                    .clicked();
                close = ui.button(tr("Verwerfen")).clicked();
            });
        });
    app.section_values.kept = kept;
    if take {
        // refused if another view changed the project in this frame: the
        // window stays and says so
        if app.apply_section_values() {
            app.message = Some((
                tr("Profilwerte eingetragen; neu rechnen und speichern stehen aus.").into(),
                false,
            ));
        }
    } else if close {
        app.section_values.result = None;
    }
}

/// Old and new values, each with a tick for entering it.
fn table(
    ui: &mut egui::Ui,
    changes: &[ValueChange],
    role: HorizontalSurfaceRole,
    kept: &mut Vec<String>,
) {
    let dark = ui.visuals().dark_mode;
    egui::Grid::new("section_values")
        .striped(true)
        .show(ui, |ui| {
            for header in ["", "", tr("Größe"), tr("eingetragen"), tr("berechnet"), ""] {
                ui.weak(header);
            }
            ui.end_row();
            let mut last = None;
            for change in changes {
                let component = Some(change.component);
                ui.strong(if component == last {
                    ""
                } else {
                    parent_label_with_role(change.component, role)
                });
                last = component;
                let id = change.id();
                let mut take = change.applied && !kept.contains(&id);
                let tick = egui::Checkbox::without_text(&mut take);
                if ui.add_enabled(change.applied, tick).changed() {
                    kept.retain(|k| *k != id);
                    if !take {
                        kept.push(id);
                    }
                }
                ui.label(match &change.part {
                    Some(part) => format!("{part}: {}", quantity_label(change.quantity)),
                    None => quantity_label(change.quantity).to_string(),
                });
                let entered = change.entered.as_ref();
                ui.monospace(entered.map_or("–".into(), |v| value_text(change.quantity, v)));
                ui.monospace(value_text(change.quantity, &change.computed));
                if !change.reliable {
                    ui.colored_label(super::status_warning(dark), tr("nicht verlässlich"));
                } else if !change.applied {
                    ui.weak(tr("wird nicht eingetragen"))
                        .on_hover_text(tr("Das Projekt gibt diesen Wert nicht an."));
                } else if change.differs_strongly() {
                    ui.colored_label(super::status_warning(dark), tr("weicht stark ab"))
                        .on_hover_text(tr(
                            "Der eingetragene Wert kann eine bewusste Schätzung sein; zum Übernehmen anhaken.",
                        ));
                } else {
                    ui.label("");
                }
                ui.end_row();
            }
        });
    if changes.iter().any(|c| !c.reliable) {
        ui.label(trf!(
            "{} Werte nicht verlässlich: vor dem Eintragen prüfen",
            "{} values not reliable: check before entering them",
            changes.iter().filter(|c| !c.reliable).count()
        ));
    }
}
