//! Optimizer view (project): start the lay-up optimizer
//! ([`mulabit_core::project::optimizer`]) in the background, show its
//! progress, the results per component and zone (lay-up before -> after,
//! mass, margins, governing constraint), the proposed web positions and
//! spar-cap tapers, and apply the proposal to the project file
//! (validated, `.bak`). The design-variable selection
//! (`optimizer.inactive_variables`, docs/OPTIMIZER.md) is edited as a tree
//! of checkboxes; it marks the project modified and is saved with it.

use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::RichText;
use egui_plot::{Legend, Line, MarkerShape, Plot, PlotPoints, Points};
use mulabit_core::project::critical::MarginCheck;
use mulabit_core::project::optimizer::selection::{self, SelectionEntry, SelectionKind};
use mulabit_core::project::optimizer::{
    self, Governing, Optimization, OptimizationReport, Progress,
};
use mulabit_core::project::{layup, Project, StartDesign, SubproblemMethod};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// Reserve factor whose margin colour marks a feasible proposal (the
/// green end of the margin scale; display only).
const FEASIBLE_RF: f64 = 1e3;
/// Repaint interval while the optimizer runs [s] (progress display only).
const PROGRESS_REPAINT_S: f64 = 0.25;
/// Height of a taper plot [points] (display only).
const TAPER_PLOT_HEIGHT: f32 = 130.0;
/// Width of a taper plot [points] (display only; several side by side).
const TAPER_PLOT_WIDTH: f32 = 300.0;
/// Largest height of the design-variable tree next to a result [points]
/// (display only; it scrolls, the results stay visible below).
const SELECTION_TREE_HEIGHT: f32 = 340.0;
/// Space kept below the tree without a result [points] (display only:
/// the "no optimization yet" line).
const SELECTION_TREE_MARGIN: f32 = 40.0;

/// A running optimization.
pub struct Running {
    pub progress: Arc<Mutex<Option<Progress>>>,
    pub cancel: Arc<AtomicBool>,
    pub result: Arc<Mutex<Option<Result<Optimization, String>>>>,
    /// The result this run goes on from; shown again when it is cancelled.
    pub previous: Option<Optimization>,
}

/// State of the optimizer page.
#[derive(Default)]
pub struct OptimizerState {
    pub running: Option<Running>,
    pub result: Option<Result<Optimization, String>>,
}

impl OptimizerState {
    /// Start the optimizer on a copy of the project in a thread.
    pub fn start(&mut self, project: Project, file: String) {
        self.spawn(None, move |observer| {
            optimizer::optimize(&project, &file, observer)
        });
    }

    /// Go on with the components that ended at a limit.
    pub fn resume(&mut self) {
        if let Some(Ok(result)) = self.result.take() {
            let from = result.clone();
            self.spawn(Some(result), move |observer| {
                optimizer::resume(&from, observer)
            });
        }
    }

    fn spawn(
        &mut self,
        previous: Option<Optimization>,
        job: impl FnOnce(&mut dyn FnMut(&Progress) -> bool) -> Result<Optimization, String>
            + Send
            + 'static,
    ) {
        let progress = Arc::new(Mutex::new(None));
        let cancel = Arc::new(AtomicBool::new(false));
        let result = Arc::new(Mutex::new(None));
        let (p, c, r) = (progress.clone(), cancel.clone(), result.clone());
        std::thread::spawn(move || {
            let mut observer = |step: &Progress| {
                if let Ok(mut slot) = p.lock() {
                    *slot = Some(step.clone());
                }
                !c.load(Ordering::Relaxed)
            };
            let outcome = job(&mut observer);
            if let Ok(mut slot) = r.lock() {
                *slot = Some(outcome);
            }
        });
        self.result = None;
        self.running = Some(Running {
            progress,
            cancel,
            result,
            previous,
        });
    }

    /// Stop a running optimization and drop its result: they belong to the
    /// project that was open, not to the one opened now.
    pub fn discard(&mut self) {
        if let Some(running) = self.running.take() {
            running.cancel.store(true, Ordering::Relaxed);
        }
        self.result = None;
    }

    /// Take a finished result; true while still running.
    pub fn poll(&mut self) -> bool {
        let Some(running) = &self.running else {
            return false;
        };
        let finished = running.result.lock().ok().and_then(|mut r| r.take());
        match finished {
            Some(result) => {
                let cancelled = running.cancel.load(Ordering::Relaxed);
                let previous = self.running.take().and_then(|r| r.previous);
                self.result = Some(match previous {
                    Some(previous) if cancelled && result.is_err() => Ok(previous),
                    _ => result,
                });
                false
            }
            None => true,
        }
    }
}

/// Governing constraint in the display language.
fn governing_label(governing: Governing) -> &'static str {
    tr(governing.label())
}

fn number(value: Option<f64>, decimals: usize) -> String {
    super::layup::number(value, decimals)
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.heading(tr("Optimierer"));
    if app.project.is_none() {
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    }
    let running = app.optimizer.poll();
    let mut start = false;
    let mut action = None;
    ui.label(tr(
        "Lagenzahlen, Lagengruppen, Kerndicken und Kernwerkstoffe je Zone, Gurtverjüngung und Stegpositionen für minimale Masse; Nebenbedingungen: Festigkeit, Beulen, Mindestaufbau, Steifigkeitsziele, Frequenzgrenzen, Fertigungsregeln (sichere Lasten, j nur in der Bewertung). Das Ergebnis ist ein Vorschlag – das Projekt ändert sich erst mit „Übernehmen“.",
    ));
    ui.horizontal(|ui| {
        if ui
            .add_enabled(!running, egui::Button::new(tr("Optimierung starten")))
            .clicked()
        {
            start = true;
        }
        if running {
            if ui.button(tr("Abbrechen")).clicked() {
                if let Some(r) = &app.optimizer.running {
                    r.cancel.store(true, Ordering::Relaxed);
                }
            }
            ui.spinner();
            let progress = app
                .optimizer
                .running
                .as_ref()
                .and_then(|r| r.progress.lock().ok().and_then(|p| p.clone()));
            match progress {
                Some(p) => ui.label(trf!(
                    "{} – {} {}, {} Auswertungen, Masse {:.3} kg",
                    "{} – {} {}, {} evaluations, mass {:.3} kg",
                    if p.component.is_empty() {
                        "–"
                    } else {
                        &p.component
                    },
                    tr(p.stage),
                    p.iteration,
                    p.evaluations,
                    p.mass_kg
                )),
                None => ui.label(tr("Ausgangsentwurf wird gerechnet …")),
            };
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_secs_f64(PROGRESS_REPAINT_S));
        }
    });
    if let Some(state) = app.project.as_mut() {
        if method_section(ui, state.built.input_project_mut()) {
            state.dirty = true;
        }
        if checks_section(ui, state.built.input_project_mut()) {
            state.dirty = true;
        }
        if selection_section(
            ui,
            state.built.input_project_mut(),
            app.optimizer.result.is_none(),
        ) {
            state.dirty = true;
        }
    }
    let Some(state) = app.project.as_ref() else {
        return;
    };
    let file = state
        .path
        .file_name()
        .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
    let project = state.built.input_project().clone();
    if start {
        app.optimizer.start(project, file);
        return;
    }
    match &app.optimizer.result {
        None => {
            if !running {
                ui.weak(tr("Noch keine Optimierung gerechnet."));
            }
        }
        Some(Err(e)) => {
            ui.colored_label(super::status_critical(ui.visuals().dark_mode), e);
        }
        Some(Ok(result)) => {
            action = results(ui, result);
        }
    }
    match action {
        Some(Action::Apply) => apply_result(app),
        Some(Action::Resume) => app.optimizer.resume(),
        None => {}
    }
}

/// Write the proposal into the project file and reload it.
fn apply_result(app: &mut MulabitApp) {
    let (Some(Ok(result)), Some(state)) = (&app.optimizer.result, &app.project) else {
        return;
    };
    let path = state.path.clone();
    match mulabit_core::project::save(&result.project, &path) {
        Ok(backup) => {
            let text = trf!(
                "Optimierten Lagenaufbau übernommen: {}{}",
                "Optimized lay-up applied: {}{}",
                path.display(),
                backup.map_or(String::new(), |b| trf!(
                    " (vorher: {})",
                    " (previous: {})",
                    b.display()
                ))
            );
            app.optimizer.result = None;
            app.reload_project(Some((text, false)));
        }
        Err(e) => app.message = Some((e, true)),
    }
}

/// What was clicked on the result page.
enum Action {
    Apply,
    Resume,
}

/// The search ended at a limit: say where and ask whether to go on.
/// Returns true for yes.
fn limit_question(ui: &mut egui::Ui, report: &OptimizationReport) -> bool {
    let limited = report.limited_components();
    if limited.is_empty() {
        return false;
    }
    let names: Vec<String> = limited
        .iter()
        .map(|(component, limits)| format!("{component} ({})", limits.join(", ")))
        .collect();
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(
            super::status_warning(ui.visuals().dark_mode),
            trf!(
                "Nicht konvergiert, Grenze erreicht: {}. Weiterrechnen?",
                "Not converged, limit reached: {}. Go on?",
                names.join(", ")
            ),
        );
        ui.button(tr("Weiterrechnen"))
            .on_hover_text(tr(
                "Rechnet nur diese Bauteile vom erreichten Entwurf aus weiter, noch einmal bis zur selben Grenze",
            ))
            .clicked()
    })
    .inner
}

/// The result tables; returns the button clicked.
fn results(ui: &mut egui::Ui, result: &Optimization) -> Option<Action> {
    let report = &result.report;
    let margin = mulabit_core::project::critical::margin_label(&report.margin_kind);
    let to_rf = |m: f64| {
        if report.margin_kind == "mos" {
            m + 1.0
        } else {
            m
        }
    };
    let mut action = None;
    ui.add_space(6.0);
    let change = if report.mass_initial_kg > 0.0 {
        100.0 * (report.mass_optimized_kg / report.mass_initial_kg - 1.0)
    } else {
        0.0
    };
    ui.label(
        RichText::new(trf!(
            "Zonenmasse, ganzes Flugzeug {:.3} kg -> {:.3} kg ({:+.1} %), {} Auswertungen, {:.1} s",
            "Zone mass, whole aircraft {:.3} kg -> {:.3} kg ({:+.1} %), {} evaluations, {:.1} s",
            report.mass_initial_kg,
            report.mass_optimized_kg,
            change,
            report.evaluations,
            report.runtime_s
        ))
        .strong(),
    );
    let dark = ui.visuals().dark_mode;
    if report.feasible {
        ui.colored_label(
            super::margin_color(FEASIBLE_RF),
            if report.excluded_checks.is_empty() {
                tr("Alle Nebenbedingungen erfüllt (Nachrechnung des ganzen Projekts)")
            } else {
                tr("Erfüllt, außer ausgenommene Nachweise (Nachrechnung des ganzen Projekts)")
            },
        );
    } else {
        ui.colored_label(
            super::status_critical(dark),
            tr("Nicht alle Nebenbedingungen erfüllt – Übernehmen nicht möglich"),
        );
    }
    if limit_question(ui, report) {
        action = Some(Action::Resume);
    }
    for e in report.excluded_checks.iter().filter(|e| !e.sufficient) {
        ui.colored_label(
            super::status_critical(dark),
            trf!(
                "{} nicht berücksichtigt: {} {} ({}{})",
                "{} not considered: {} {} ({}{})",
                tr(e.check.label()),
                if report.margin_kind == "mos" {
                    "MoS"
                } else {
                    "RF"
                },
                number(e.margin_optimized, 3),
                e.component,
                e.zone.as_ref().map_or(String::new(), |z| format!("/{z}"))
            ),
        );
    }
    // web positions and tapers that differ from the input
    let geometry_changes = report
        .webs
        .iter()
        .filter(|w| (w.position_optimized_pct - w.position_initial_pct).abs() > 1e-9)
        .count()
        + report
            .tapers
            .iter()
            .filter(|t| {
                t.plies_optimized
                    .iter()
                    .zip(&t.plies_initial)
                    .any(|(a, b)| (f64::from(*a) - b).abs() > 1e-9)
            })
            .count();
    ui.horizontal(|ui| {
        if ui
            .add_enabled(
                report.feasible && (!report.stacks.is_empty() || geometry_changes > 0),
                egui::Button::new(trf!(
                    "Übernehmen ({} Stapel, {} Geometrieänderungen)",
                    "Apply ({} stacks, {} geometry changes)",
                    report.stacks.len(),
                    geometry_changes
                )),
            )
            .on_hover_text(tr(
                "Schreibt die optimierten Stapel, Stegpositionen und Gurtverjüngungen in die Projektdatei (geprüft, vorherige Datei als .bak) und rechnet neu",
            ))
            .clicked()
        {
            action = Some(Action::Apply);
        }
    });
    for note in &report.notes {
        ui.weak(note);
    }
    ui.add_space(6.0);
    egui::ScrollArea::both().show(ui, |ui| {
        if !report.webs.is_empty() {
            ui.add_space(6.0);
            ui.strong(tr("Stegpositionen [% Tiefe]"));
            egui::Grid::new("optimizer_webs")
                .striped(true)
                .show(ui, |ui| {
                    for head in [
                        tr("Bauteil"),
                        tr("Steg"),
                        tr("Art"),
                        tr("vorher"),
                        tr("nachher"),
                        tr("Bereich"),
                    ] {
                        ui.strong(head);
                    }
                    ui.end_row();
                    for w in &report.webs {
                        ui.label(&w.component);
                        ui.label(w.zone.clone().unwrap_or_else(|| w.number.to_string()));
                        ui.label(if w.main_spar {
                            tr("Hauptholm")
                        } else {
                            tr("Hilfssteg")
                        });
                        ui.label(format!("{:.1}", w.position_initial_pct));
                        let label =
                            if (w.position_optimized_pct - w.position_initial_pct).abs() < 1e-9 {
                                ui.weak(tr("unverändert"))
                            } else {
                                ui.label(format!("{:.1}", w.position_optimized_pct))
                            };
                        if !w.governing_detail.is_empty() {
                            label.on_hover_text(w.governing_detail.join("\n"));
                        }
                        ui.label(format!("{:.1} … {:.1}", w.lower_pct, w.upper_pct));
                        ui.end_row();
                    }
                });
        }
        if !report.tapers.is_empty() {
            ui.add_space(6.0);
            ui.strong(tr(
                "Gurtverjüngung: Lagen je Station (Lagenabfall endet an der Station)",
            ));
        }
        // plots side by side, as many per row as the view is wide
        let per_row = ((ui.clip_rect().width() / (TAPER_PLOT_WIDTH + ui.spacing().item_spacing.x))
            as usize)
            .max(1);
        for row in report.tapers.chunks(per_row) {
            ui.horizontal(|ui| {
                for t in row {
                    ui.vertical(|ui| taper_plot(ui, t));
                }
            });
        }
        egui::Grid::new("optimizer_zones")
            .striped(true)
            .show(ui, |ui| {
                for head in [
                    tr("Zone"),
                    tr("Masse [kg]"),
                    &format!("{} {}", tr("Festigkeit"), margin),
                    &format!("{} {}", tr("Beulen"), margin),
                    tr("maßgebend"),
                    tr("maßgebender Lastfall"),
                    tr("Lagenaufbau vorher"),
                    tr("Lagenaufbau nachher"),
                ] {
                    ui.strong(head);
                }
                ui.end_row();
                for z in &report.zones {
                    ui.label(format!("{}/{}", z.component, z.zone));
                    ui.label(format!(
                        "{:.3} -> {:.3}",
                        z.mass_initial_kg, z.mass_optimized_kg
                    ));
                    ui.colored_label(
                        super::margin_color(z.strength_margin_optimized.map(to_rf)),
                        format!(
                            "{} -> {}",
                            number(z.strength_margin_initial, 3),
                            number(z.strength_margin_optimized, 3)
                        ),
                    );
                    ui.colored_label(
                        super::margin_color(z.buckling_margin_optimized.map(to_rf)),
                        format!(
                            "{} -> {}",
                            number(z.buckling_margin_initial, 3),
                            number(z.buckling_margin_optimized, 3)
                        ),
                    );
                    let label = if z.feasible {
                        ui.label(governing_label(z.governing))
                    } else {
                        ui.colored_label(super::status_critical(dark), governing_label(z.governing))
                    };
                    let mut hover = z.governing_detail.clone();
                    hover.extend(z.notes.iter().cloned());
                    if !hover.is_empty() {
                        label.on_hover_text(hover.join("\n"));
                    }
                    let case = match z.governing {
                        Governing::Buckling => z.buckling_load_case.as_deref(),
                        _ => z.strength_load_case.as_deref(),
                    };
                    ui.label(case.unwrap_or("–"));
                    ui.label(&z.layup_initial);
                    if z.layup_optimized == z.layup_initial {
                        ui.weak(tr("unverändert"));
                    } else {
                        ui.label(&z.layup_optimized);
                    }
                    ui.end_row();
                }
            });
        if !report.frequency_limits.is_empty() {
            ui.add_space(6.0);
            ui.strong(tr("Frequenzgrenzen (Wert ≥ Grenze erfüllt)"));
            for f in &report.frequency_limits {
                ui.label(format!(
                    "{} ≥ {}: {} -> {}",
                    f.name,
                    f.limit,
                    number(f.value_initial, 3),
                    number(f.value_optimized, 3)
                ));
            }
        }
        if !report.stiffness_targets.is_empty() {
            ui.add_space(6.0);
            ui.strong(tr("Steifigkeitsziele (Verhältnis ≥ 1 erfüllt)"));
            for t in &report.stiffness_targets {
                ui.label(format!(
                    "{} ({}): {} -> {}",
                    t.name,
                    t.component,
                    number(t.ratio_initial, 3),
                    number(t.ratio_optimized, 3)
                ));
            }
        }
    });
    action
}

/// Plot of one taper: plies per station before (input distribution) and
/// after (whole plies; the drop ends at the station).
fn taper_plot(ui: &mut egui::Ui, t: &optimizer::TaperOptimization) {
    ui.label(format!(
        "{}/{} (LIVT {}, {})",
        t.component, t.zone, t.distribution, t.ply
    ))
    .on_hover_text(t.governing_detail.join("\n"));
    let before: Vec<[f64; 2]> = t
        .stations_m
        .iter()
        .zip(&t.plies_initial)
        .map(|(y, n)| [*y, *n])
        .collect();
    let after: Vec<[f64; 2]> = t
        .stations_m
        .iter()
        .zip(&t.plies_optimized)
        .map(|(y, n)| [*y, f64::from(*n)])
        .collect();
    Plot::new(format!("taper_{}_{}", t.component, t.distribution))
        .height(TAPER_PLOT_HEIGHT)
        .width(TAPER_PLOT_WIDTH)
        .legend(Legend::default())
        .x_axis_label(tr("y [m]"))
        .y_axis_label(tr("Lagen"))
        .allow_scroll(false)
        .show(ui, |plot_ui| {
            plot_ui.line(Line::new(tr("vorher"), PlotPoints::new(before)).width(1.5));
            plot_ui.line(Line::new(tr("nachher"), PlotPoints::new(after.clone())).width(1.5));
            plot_ui.points(
                Points::new(tr("nachher"), PlotPoints::new(after))
                    .shape(MarkerShape::Circle)
                    .radius(2.5),
            );
        });
}

/// Collapsing id of a component or zone of the selection tree (stable, so
/// the open state is kept and can be set from outside).
pub fn selection_id(component: &str, zone: Option<&str>) -> egui::Id {
    egui::Id::unique(("optimizer_selection", component, zone))
}

/// The display label of a selectable variable.
fn entry_label(e: &SelectionEntry) -> String {
    let layer = |text: &str| match e.number {
        Some(n) => trf!("{} {} · Lage {}", "{} {} · layer {}", text, e.detail, n),
        None => text.to_string(),
    };
    match e.kind {
        SelectionKind::Plies => layer(tr("Lagenzahl")),
        SelectionKind::Taper => layer(tr("Verjüngung")),
        SelectionKind::CoreThickness => layer(tr("Kerndicke")),
        SelectionKind::CoreMaterial => layer(tr("Kernwerkstoff")),
        SelectionKind::Topology => tr("Topologie (Lagengruppen hinzufügen/entfernen)").into(),
        SelectionKind::Construction => tr("Volllaminat statt Sandwich prüfen").into(),
        SelectionKind::Web => {
            let kind = if e.hinge_spar() {
                tr("Scharnierholm")
            } else if e.main_spar {
                tr("Hauptholm")
            } else {
                tr("Hilfssteg")
            };
            let number = e.number.unwrap_or(0);
            if e.detail.is_empty() {
                trf!("{}, Steg {}", "{}, web {}", kind, number)
            } else {
                trf!(
                    "{}, Steg {} ({})",
                    "{}, web {} ({})",
                    kind,
                    number,
                    e.detail
                )
            }
        }
    }
}

/// Why a variable cannot be switched on (tooltip).
fn blocked_reason(e: &SelectionEntry, project: &Project) -> String {
    let settings = project.optimizer.clone().unwrap_or_default();
    match e.kind {
        SelectionKind::Web if e.hinge_spar() => tr("Lage = Drehachse, nicht variabel").into(),
        SelectionKind::Web => tr("Hauptschalter „Stegpositionen“ aus").into(),
        SelectionKind::Taper => tr("Hauptschalter „Verjüngung“ aus").into(),
        SelectionKind::CoreMaterial if settings.change_topology => {
            tr("nur ein Kernwerkstoff im Projekt").into()
        }
        _ => tr("Hauptschalter „Topologie“ aus").into(),
    }
}

/// Selectable (not blocked) entries.
fn switchable(entries: &[&SelectionEntry]) -> Vec<String> {
    entries
        .iter()
        .filter(|e| e.blocked.is_none())
        .map(|e| e.id.clone())
        .collect()
}

/// Header checkbox of a group: all switchable entries on or off.
fn group_checkbox(
    ui: &mut egui::Ui,
    entries: &[&SelectionEntry],
    text: String,
    toggles: &mut Vec<(Vec<String>, bool)>,
) {
    let ids = switchable(entries);
    let active = entries.iter().filter(|e| e.active()).count();
    let mut all = !ids.is_empty() && active == ids.len();
    let response = ui.add_enabled(
        !ids.is_empty(),
        egui::Checkbox::new(&mut all, text).indeterminate(active > 0 && active < ids.len()),
    );
    if response
        .on_hover_text(tr("alle / keine Entwurfsvariablen dieser Gruppe"))
        .changed()
    {
        toggles.push((ids, all));
    }
}

/// One variable checkbox.
fn entry_checkbox(
    ui: &mut egui::Ui,
    e: &SelectionEntry,
    project: &Project,
    toggles: &mut Vec<(Vec<String>, bool)>,
) {
    let mut active = e.active();
    let enabled = e.blocked.is_none();
    let response = ui.add_enabled(enabled, egui::Checkbox::new(&mut active, entry_label(e)));
    let reason = format!("{}\n{}", blocked_reason(e, project), e.id);
    if response
        .on_hover_text(&e.id)
        .on_disabled_hover_text(reason)
        .changed()
    {
        toggles.push((vec![e.id.clone()], active));
    }
}

/// Set the variables `ids` active or inactive in the project's optimizer
/// settings. A zone listed in `fixed_zones` is first converted into the
/// ids of all its variables (inactive); unknown ids already listed stay.
pub fn set_active(project: &mut Project, ids: &[String], active: bool) {
    let catalog = selection::catalog(project);
    let settings = project.optimizer.get_or_insert_with(Default::default);
    // a component listed as a whole is first written as its zones
    let touched: Vec<&str> = catalog
        .iter()
        .filter(|e| ids.contains(&e.id))
        .map(|e| e.component.as_str())
        .collect();
    for component in touched {
        if !settings.fixed_zones.iter().any(|z| z == component) {
            continue;
        }
        settings.fixed_zones.retain(|z| z != component);
        for e in catalog.iter().filter(|e| e.component == component) {
            let key = format!("{component}/{}", e.zone.as_deref().unwrap_or_default());
            if e.kind != SelectionKind::Web && !settings.fixed_zones.contains(&key) {
                settings.fixed_zones.push(key);
            }
        }
    }
    let mut inactive: std::collections::BTreeSet<String> =
        settings.inactive_variables.iter().cloned().collect();
    for e in catalog
        .iter()
        .filter(|e| ids.contains(&e.id) && e.zone_fixed)
    {
        let Some(zone) = &e.zone else { continue };
        let key = format!("{}/{}", e.component, zone);
        settings.fixed_zones.retain(|z| z != &key);
        for other in catalog.iter().filter(|o| {
            o.component == e.component && o.zone.as_ref() == Some(zone) && !o.hinge_spar()
        }) {
            inactive.insert(other.id.clone());
        }
    }
    for id in ids {
        if active {
            inactive.remove(id);
        } else {
            inactive.insert(id.clone());
        }
    }
    // catalog order, then ids the catalog does not know (reported by the
    // validation)
    let mut list: Vec<String> = catalog
        .iter()
        .filter(|e| inactive.remove(&e.id))
        .map(|e| e.id.clone())
        .collect();
    list.extend(
        settings
            .inactive_variables
            .iter()
            .filter(|id| inactive.contains(*id))
            .cloned(),
    );
    settings.inactive_variables = list;
}

/// Is the zone "<component>/<zone>" a solid laminate? None: no such zone.
fn is_solid(project: &Project, component: &str, zone: &str) -> Option<bool> {
    let owners = layup::zone_owners(project);
    let owner = owners.iter().find(|o| o.key == component)?;
    let zone = owner.zones.iter().find(|z| z.name == zone)?;
    let stack = layup::stack(project.laminates.as_ref()?, &zone.stack)?;
    Some(stack.layers.iter().all(|l| l.core.is_none()))
}

/// Let the optimizer add a core to a solid zone, or not
/// (`optimizer.core_allowed_zones`).
fn set_core_allowed(project: &mut Project, zone: &str, allowed: bool) {
    let settings = project.optimizer.get_or_insert_with(Default::default);
    settings.core_allowed_zones.retain(|z| z != zone);
    if allowed {
        settings.core_allowed_zones.push(zone.to_string());
    }
}

/// The tick "may get a core" of a solid zone (off by default); also shown for
/// a listed zone that has a core by now, to take the entry back.
fn core_checkbox(
    ui: &mut egui::Ui,
    project: &Project,
    (component, zone, fixed): (&str, &str, bool),
    cores: &mut Vec<(String, bool)>,
) {
    let key = format!("{component}/{zone}");
    let settings = project.optimizer.as_ref();
    let mut allowed = settings.is_some_and(|o| o.core_allowed_zones.contains(&key));
    let possible = is_solid(project, component, zone) == Some(true);
    if !possible && !allowed {
        return;
    }
    let topology = settings.is_none_or(|o| o.change_topology);
    let text = RichText::new(tr("Kern erlaubt")).small().weak();
    let enabled = allowed || topology && !fixed;
    let response = ui.add_enabled(enabled, egui::Checkbox::new(&mut allowed, text));
    if response
        .on_hover_text(tr(
            "Der Optimierer darf in diesem Volllaminat einen Kern vorsehen, wenn es dadurch leichter wird oder erst trägt. Ohne Haken bleibt die Zone massiv. Gespeichert als optimizer.core_allowed_zones.",
        ))
        .changed()
    {
        cores.push((key, allowed));
    }
}

/// The checks that are constraints of the optimization, one checkbox each
/// (unchecked: `optimizer.excluded_checks`). Returns true when the project
/// changed.
/// Solver of the continuous stage and starting design; returns true when one
/// was changed.
fn method_section(ui: &mut egui::Ui, project: &mut Project) -> bool {
    let current = project
        .optimizer
        .as_ref()
        .map(|o| o.subproblem)
        .unwrap_or_default();
    let mut interior = current == SubproblemMethod::InteriorPoint;
    let changed = ui
        .checkbox(
            &mut interior,
            tr("Innere-Punkte-Löser für die kontinuierliche Stufe"),
        )
        .on_hover_text(tr(
            "Löst das Teilproblem jedes MMA-Schritts auch dann, wenn viele Verjüngungs- und Fertigungsregeln gleichzeitig greifen. Standard; ohne Haken rechnet das frühere duale Verfahren. Gespeichert als optimizer.subproblem.",
        ))
        .changed();
    if changed {
        project
            .optimizer
            .get_or_insert_with(Default::default)
            .subproblem = if interior {
            SubproblemMethod::InteriorPoint
        } else {
            SubproblemMethod::Dual
        };
    }
    let mut generic = project
        .optimizer
        .as_ref()
        .map(|o| o.start)
        .unwrap_or_default()
        == StartDesign::Generic;
    let start_changed = ui
        .checkbox(&mut generic, tr("Von einer generischen Belegung starten"))
        .on_hover_text(tr(
            "Beginnt mit gleich vielen Lagen und gleichem Kern in allen Zonen statt mit dem eingegebenen Aufbau; sinnvoll, wenn dieser weit von einer tragfähigen Auslegung entfernt ist. Gespeichert als optimizer.start.",
        ))
        .changed();
    if start_changed {
        project.optimizer.get_or_insert_with(Default::default).start = if generic {
            StartDesign::Generic
        } else {
            StartDesign::Input
        };
    }
    let mut confirm = project
        .optimizer
        .as_ref()
        .is_some_and(|o| o.confirm_all_neighbours);
    let confirm_changed = ui
        .checkbox(&mut confirm, tr("Alle Nachbarentwürfe bestätigen"))
        .on_hover_text(tr(
            "Rechnet am Ende jeden Nachbarentwurf (ein Schritt weniger oder ein Tausch zweier Schritte) nach, auch die, die das Modell der Suche deutlich außerhalb der Nebenbedingungen sieht; dauert länger. Der Endentwurf wird immer vollständig gerechnet. Gespeichert als optimizer.confirm_all_neighbours.",
        ))
        .changed();
    if confirm_changed {
        project
            .optimizer
            .get_or_insert_with(Default::default)
            .confirm_all_neighbours = confirm;
    }
    changed || start_changed || confirm_changed
}

fn checks_section(ui: &mut egui::Ui, project: &mut Project) -> bool {
    let excluded = project
        .optimizer
        .as_ref()
        .map_or(Vec::new(), |o| o.excluded_checks.clone());
    let mut toggled = None;
    let title = trf!(
        "Berücksichtigte Nachweise – {}/{}",
        "Checks considered – {}/{}",
        MarginCheck::ALL.len() - excluded.len(),
        MarginCheck::ALL.len()
    );
    egui::CollapsingHeader::new(title)
        .id_salt("optimizer_checks")
        .default_open(true)
        .show(ui, |ui| {
            type Member = fn(MarginCheck) -> bool;
            let groups: [(&str, Member); 3] = [
                (tr("Festigkeit"), |c| {
                    !c.is_stability() && c != MarginCheck::DamageTolerance
                }),
                (tr("Stabilität"), MarginCheck::is_stability),
                (tr("Schadenstoleranz"), |c| {
                    c == MarginCheck::DamageTolerance
                }),
            ];
            egui::Grid::new("optimizer_checks_grid").show(ui, |ui| {
                for (group, member) in groups {
                    ui.label(group);
                    ui.horizontal(|ui| {
                        for check in MarginCheck::ALL.into_iter().filter(|c| member(*c)) {
                            let mut on = !excluded.contains(&check);
                            // the only check of the last group has its name
                            let label = if check == MarginCheck::DamageTolerance {
                                tr("nur PSE-Zonen")
                            } else {
                                tr(check.label())
                            };
                            if ui.checkbox(&mut on, label).changed() {
                                toggled = Some((check, on));
                            }
                        }
                    });
                    ui.end_row();
                }
            });
            ui.weak(tr(
                "Abgewählte Nachweise sind keine Nebenbedingungen der Optimierung. Nachrechnung und Projektübersicht zeigen sie weiterhin. Gespeichert als optimizer.excluded_checks.",
            ));
        });
    let Some((check, on)) = toggled else {
        return false;
    };
    let target = project.optimizer.get_or_insert_with(Default::default);
    target.excluded_checks.retain(|c| *c != check);
    if !on {
        target.excluded_checks.push(check);
    }
    true
}

/// The design-variable selection: master switches and the tree
/// component -> zone -> variable. Returns true when the project changed.
fn selection_section(ui: &mut egui::Ui, project: &mut Project, open: bool) -> bool {
    let catalog = selection::catalog(project);
    let components: Vec<&str> = catalog.iter().fold(Vec::new(), |mut list, e| {
        if !list.contains(&e.component.as_str()) {
            list.push(e.component.as_str());
        }
        list
    });
    let (active, total) = components.iter().fold((0, 0), |(a, t), c| {
        let (ca, ct) = selection::component_counts(&catalog, c);
        (a + ca, t + ct)
    });
    let mut toggles: Vec<(Vec<String>, bool)> = Vec::new();
    let mut cores: Vec<(String, bool)> = Vec::new();
    let mut settings = project.optimizer.clone().unwrap_or_default();
    let mut masters_changed = false;
    egui::CollapsingHeader::new(trf!(
        "Entwurfsvariablen – aktiv {}/{}",
        "Design variables – active {}/{}",
        active,
        total
    ))
    .id_salt("optimizer_selection")
    .default_open(open)
    .show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label(tr("Hauptschalter:"));
            masters_changed |= ui
                .checkbox(&mut settings.move_webs, tr("Stegpositionen"))
                .on_hover_text("optimizer.move_webs")
                .changed();
            masters_changed |= ui
                .checkbox(&mut settings.change_topology, tr("Topologie"))
                .on_hover_text(tr(
                    "optimizer.change_topology: Lagengruppen hinzufügen/entfernen, Kernwerkstoff wechseln",
                ))
                .changed();
            masters_changed |= ui
                .checkbox(&mut settings.taper, tr("Verjüngung"))
                .on_hover_text("optimizer.taper")
                .changed();
        });
        ui.weak(tr(
            "Abgewählte Variablen behalten ihren Eingabewert; ihre Zonen zählen weiter in Nebenbedingungen und Masse. Gespeichert als optimizer.inactive_variables.",
        ));
        egui::ScrollArea::vertical()
            .id_salt("optimizer_selection_scroll")
            .max_height(if open {
                (ui.available_height() - SELECTION_TREE_MARGIN).max(SELECTION_TREE_HEIGHT)
            } else {
                SELECTION_TREE_HEIGHT
            })
            .show(ui, |ui| {
                for component in &components {
                    let entries: Vec<&SelectionEntry> = catalog
                        .iter()
                        .filter(|e| e.component == *component)
                        .collect();
                    let (ca, ct) = selection::component_counts(&catalog, component);
                    egui::collapsing_header::CollapsingState::load_with_default_open(
                        ui.ctx(),
                        selection_id(component, None),
                        false,
                    )
                    .show_header(ui, |ui| {
                        group_checkbox(
                            ui,
                            &entries,
                            trf!("{} – aktiv {}/{}", "{} – active {}/{}", component, ca, ct),
                            &mut toggles,
                        );
                    })
                    .body(|ui| {
                        let zones: Vec<&str> = entries
                            .iter()
                            .filter(|e| e.kind != SelectionKind::Web)
                            .filter_map(|e| e.zone.as_deref())
                            .fold(Vec::new(), |mut list, z| {
                                if !list.contains(&z) {
                                    list.push(z);
                                }
                                list
                            });
                        for zone in zones {
                            let zone_entries: Vec<&SelectionEntry> = entries
                                .iter()
                                .copied()
                                .filter(|e| {
                                    e.kind != SelectionKind::Web && e.zone.as_deref() == Some(zone)
                                })
                                .collect();
                            let za = zone_entries.iter().filter(|e| e.active()).count();
                            let fixed = zone_entries.iter().any(|e| e.zone_fixed);
                            egui::collapsing_header::CollapsingState::load_with_default_open(
                                ui.ctx(),
                                selection_id(component, Some(zone)),
                                false,
                            )
                            .show_header(ui, |ui| {
                                group_checkbox(
                                    ui,
                                    &zone_entries,
                                    trf!(
                                        "{} – aktiv {}/{}",
                                        "{} – active {}/{}",
                                        zone,
                                        za,
                                        zone_entries.len()
                                    ),
                                    &mut toggles,
                                );
                                if fixed {
                                    ui.weak(tr("(optimizer.fixed_zones)"));
                                }
                            })
                            .body(|ui| {
                                for e in &zone_entries {
                                    entry_checkbox(ui, e, project, &mut toggles);
                                }
                                core_checkbox(ui, project, (component, zone, fixed), &mut cores);
                            });
                        }
                        let webs: Vec<&SelectionEntry> = entries
                            .iter()
                            .copied()
                            .filter(|e| e.kind == SelectionKind::Web)
                            .collect();
                        if !webs.is_empty() {
                            ui.label(tr("Stegpositionen"));
                            ui.indent("webs", |ui| {
                                for e in &webs {
                                    entry_checkbox(ui, e, project, &mut toggles);
                                }
                            });
                        }
                    });
                }
            });
    });
    if masters_changed {
        let target = project.optimizer.get_or_insert_with(Default::default);
        target.move_webs = settings.move_webs;
        target.change_topology = settings.change_topology;
        target.taper = settings.taper;
    }
    for (ids, active) in &toggles {
        set_active(project, ids, *active);
    }
    for (zone, allowed) in &cores {
        set_core_allowed(project, zone, *allowed);
    }
    masters_changed || !toggles.is_empty() || !cores.is_empty()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn legacy() -> Project {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/legacy/LEGACY_PROJECT.json");
        mulabit_core::project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
    }

    /// The tick of a solid zone writes the setting and takes it back; the
    /// file keeps it.
    #[test]
    fn a_core_is_allowed_per_solid_zone() {
        let mut project = legacy();
        assert_eq!(is_solid(&project, "wing/aileron", "hinge_spar"), Some(true));
        assert_eq!(is_solid(&project, "wing", "box_skin"), Some(false));
        set_core_allowed(&mut project, "wing/aileron/hinge_spar", true);
        assert!(mulabit_core::project::validate(&project).is_empty());
        let text = mulabit_core::project::to_json(&project);
        let mut saved = mulabit_core::project::from_json(&text).unwrap();
        let zones = |p: &Project| p.optimizer.as_ref().unwrap().core_allowed_zones.clone();
        assert_eq!(zones(&saved), ["wing/aileron/hinge_spar"]);
        set_core_allowed(&mut saved, "wing/aileron/hinge_spar", false);
        assert!(zones(&saved).is_empty());
    }

    #[test]
    fn a_fixed_zone_becomes_ids_when_one_variable_is_switched_on() {
        let mut project = legacy();
        project.optimizer = Some(mulabit_core::project::OptimizerSettings {
            fixed_zones: vec!["wing/rear_web".into()],
            ..Default::default()
        });
        set_active(&mut project, &["wing/rear_web/plies/1".into()], true);
        let settings = project.optimizer.as_ref().unwrap();
        assert!(settings.fixed_zones.is_empty());
        let catalog = selection::catalog(&project);
        let rear: Vec<&SelectionEntry> = catalog
            .iter()
            .filter(|e| e.zone.as_deref() == Some("rear_web") && e.component == "wing")
            .collect();
        for e in &rear {
            assert_eq!(
                e.deselected,
                e.id != "wing/rear_web/plies/1",
                "{}: {:?}",
                e.id,
                settings.inactive_variables
            );
        }
        // the rear web position belongs to the zone
        assert!(settings
            .inactive_variables
            .contains(&"wing/web/2".to_string()));
        assert!(mulabit_core::project::validate(&project).is_empty());
        // the same from the whole component: the other zones stay fixed
        let mut whole = legacy();
        whole.optimizer = Some(mulabit_core::project::OptimizerSettings {
            fixed_zones: vec!["wing".into()],
            ..Default::default()
        });
        set_active(&mut whole, &["wing/rear_web/core_thickness/2".into()], true);
        assert!(mulabit_core::project::validate(&whole).is_empty());
        let active: Vec<String> = selection::catalog(&whole)
            .into_iter()
            .filter(|e| e.component == "wing" && e.active())
            .map(|e| e.id)
            .collect();
        assert_eq!(active, ["wing/rear_web/core_thickness/2"]);
        // all on again: the list is empty and not written
        let ids: Vec<String> = rear.iter().map(|e| e.id.clone()).collect();
        set_active(&mut project, &ids, true);
        assert!(project
            .optimizer
            .as_ref()
            .unwrap()
            .inactive_variables
            .is_empty());
    }

    /// Wait for the running optimization.
    fn finish(state: &mut OptimizerState) {
        while state.poll() {
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
    }

    fn report(state: &OptimizerState) -> &OptimizationReport {
        &state.result.as_ref().unwrap().as_ref().unwrap().report
    }

    /// A run that ended at a limit can go on; cancelling the continuation
    /// brings back the result it started from.
    #[test]
    fn limited_run_goes_on_or_keeps_its_result() {
        let path = format!(
            "{}/../../examples/legacy/LEGACY_PROJECT.json",
            env!("CARGO_MANIFEST_DIR")
        );
        let mut p =
            mulabit_core::project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        // one zone of a control surface only (fast)
        let free = "wing/flap/skin";
        let zones: Vec<String> = optimizer::selection::catalog(&p)
            .iter()
            .filter_map(|e| Some(format!("{}/{}", e.component, e.zone.as_ref()?)))
            .filter(|z| z != free)
            .collect();
        let settings = p.optimizer.get_or_insert_default();
        settings.move_webs = false;
        settings.max_iterations = 1;
        settings.fixed_zones = zones;
        settings.fixed_zones.sort();
        settings.fixed_zones.dedup();

        let mut state = OptimizerState::default();
        state.start(p, "test.json".into());
        finish(&mut state);
        assert_eq!(report(&state).limited_components()[0].0, "wing/flap");
        let evaluations = report(&state).evaluations;

        state.resume();
        assert!(state.result.is_none());
        state
            .running
            .as_ref()
            .unwrap()
            .cancel
            .store(true, Ordering::Relaxed);
        finish(&mut state);
        assert_eq!(report(&state).evaluations, evaluations);

        state.resume();
        finish(&mut state);
        assert!(report(&state).evaluations > evaluations);
    }
}
