//! Performance of the project ([`mulabit_core::project::performance`]):
//! computed on a click in the background, then the key values, the power
//! required and available over the true speed at some altitudes and the
//! table over the altitude.

use crate::app::MulabitApp;
use crate::background;
use crate::i18n::tr;
use crate::trf;
use egui_plot::{HLine, Legend, Line, LineStyle, Plot, PlotPoints};
use mulabit_core::project::performance::{self, Performance};
use mulabit_core::project::Project;
use std::sync::mpsc::{Receiver, TryRecvError};

/// Height of the plot relative to the rest of the page [-].
const PLOT_SHARE: f32 = 0.55;

type Answer = Result<Performance, String>;

/// State of the page.
#[derive(Default)]
pub struct State {
    /// Index of the mass case.
    pub mass_case: usize,
    /// Project and mass case of the shown result, and the result.
    shown: Option<(Project, usize, Answer)>,
    running: Option<(Project, usize, Receiver<Answer>)>,
}

impl State {
    fn update(&mut self) {
        let Some((project, case, receiver)) = self.running.take() else {
            return;
        };
        match receiver.try_recv() {
            Ok(answer) => self.shown = Some((project, case, answer)),
            Err(TryRecvError::Empty) => self.running = Some((project, case, receiver)),
            Err(TryRecvError::Disconnected) => {
                self.shown = Some((project, case, Err(tr("Rechnung abgebrochen").into())))
            }
        }
    }

    /// Starts the computation of the mass case `case` (the button); without
    /// a window it runs at once.
    pub fn start(&mut self, project: Project, case: usize, window: Option<&egui::Context>) {
        let asked = project.clone();
        match background::run(window, move || performance::compute(&asked, case)) {
            Ok(receiver) => self.running = Some((project, case, receiver)),
            Err(answer) => self.shown = Some((project, case, answer)),
        }
    }
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.heading(tr("Flugleistungen"));
    let Some(project) = app
        .project
        .as_ref()
        .map(|s| s.built.input_project().clone())
    else {
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    if project.performance.is_none() {
        ui.label(tr(
            "Das Projekt hat keine Eingabe performance (Propellerwirkungsgrad, Verbrauch, Leistungsabfall, Reiseflughöhe).",
        ));
        return;
    }
    inputs(app, ui, &project);
    let Some(project) = app
        .project
        .as_ref()
        .map(|s| s.built.input_project().clone())
    else {
        return;
    };
    let window = app.background.window.clone();
    let state = &mut app.performance;
    state.update();
    let dark = ui.visuals().dark_mode;
    state.mass_case = state
        .mass_case
        .min(project.mass_cases.len().saturating_sub(1));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Massenfall"));
        let name = |k: usize| {
            project.mass_cases.get(k).map_or(String::new(), |c| {
                format!("{} ({:.0} kg)", c.name, c.mass_kg)
            })
        };
        egui::ComboBox::from_id_salt("performance_mass_case")
            .selected_text(name(state.mass_case))
            .show_ui(ui, |ui| {
                for k in 0..project.mass_cases.len() {
                    ui.selectable_value(&mut state.mass_case, k, name(k));
                }
            });
        if state.running.is_some() {
            ui.spinner();
            ui.label(tr("Flugleistungen werden gerechnet …"));
        } else if ui.button(tr("Rechnen")).clicked() {
            state.start(project.clone(), state.mass_case, window.as_ref());
        }
    });
    let Some((used, case, answer)) = &state.shown else {
        ui.weak(tr(
            "Widerstand aus den Teilen und Profilpolaren; die Rechnung dauert einige Sekunden.",
        ));
        return;
    };
    if *used != project || *case != state.mass_case {
        ui.colored_label(
            super::status_warning(dark),
            tr("Ergebnis gehört zu einem anderen Stand oder Massenfall – neu rechnen."),
        );
    }
    let p = match answer {
        Ok(p) => p,
        Err(message) => {
            ui.colored_label(super::status_critical(dark), message);
            return;
        }
    };
    summary(ui, p, dark);
    let rest = ui.available_height();
    Plot::new("performance_power")
        .height(rest * PLOT_SHARE)
        .legend(Legend::default())
        .x_axis_label(tr("wahre Geschwindigkeit [km/h]"))
        .y_axis_label(tr("Leistung [kW]"))
        .include_y(0.0)
        .show(ui, |plot_ui| {
            for (k, curve) in p.curves.iter().enumerate() {
                let color = super::case_color(dark, k);
                let name = trf!(
                    "{} m: erforderlich",
                    "{} m: required",
                    format!("{:.0}", curve.altitude_m)
                );
                plot_ui.line(
                    Line::new(name, PlotPoints::new(curve.required.clone()))
                        .color(color)
                        .width(2.0),
                );
                let name = trf!(
                    "{} m: verfügbar",
                    "{} m: available",
                    format!("{:.0}", curve.altitude_m)
                );
                plot_ui.hline(
                    HLine::new(name, curve.available_kw)
                        .color(color)
                        .width(2.0)
                        .style(LineStyle::dashed_loose()),
                );
            }
        });
    table(ui, p);
}

/// The entered drag penalty and performance values, editable; folded up
/// until opened.
fn inputs(app: &mut MulabitApp, ui: &mut egui::Ui, project: &Project) {
    let Some(performance) = &project.performance else {
        return;
    };
    let penalty = project
        .aerodynamics
        .drag_penalty
        .clone()
        .unwrap_or_default();
    let mut values = [
        100.0 * penalty.fraction,
        penalty.landing_gear_area_m2,
        penalty.other_area_m2,
        performance.propeller_efficiency,
        performance.fuel_consumption_kg_per_kwh,
        performance.cruise_altitude_m,
    ];
    let before = values;
    egui::CollapsingHeader::new(tr("Widerstandszuschlag und Triebwerk"))
        .default_open(false)
        .show(ui, |ui| {
            egui::Grid::new("performance_inputs")
                .num_columns(2)
                .show(ui, |ui| {
                    let rows: [(&str, f64, std::ops::RangeInclusive<f64>, &str); 6] = [
                        (tr("Zuschlag auf den Profil- und Rumpfwiderstand"), 0.5, 0.0..=200.0, " %"),
                        (tr("Fahrwerk D/q"), 0.002, 0.0..=5.0, " m²"),
                        (tr("Sonstiges D/q"), 0.002, 0.0..=5.0, " m²"),
                        (tr("Propellerwirkungsgrad"), 0.005, 0.1..=1.0, ""),
                        (tr("Spezifischer Verbrauch"), 0.005, 0.05..=1.0, " kg/kWh"),
                        (tr("Reiseflughöhe"), 100.0, 0.0..=11000.0, " m"),
                    ];
                    for (value, (label, speed, range, suffix)) in values.iter_mut().zip(rows) {
                        ui.label(label);
                        ui.add(
                            egui::DragValue::new(value)
                                .speed(speed)
                                .range(range)
                                .max_decimals(3)
                                .update_while_editing(false)
                                .suffix(suffix),
                        );
                        ui.end_row();
                    }
                });
            ui.weak(tr(
                "Feste Fahrwerke eines Flugzeugs von 1360 kg: D/q 0,05 bis 0,36 m² (NACA Report 485). Der Zuschlag deckt Interferenz, Kühlung, Spalte, Leckage und Anbauteile.",
            ));
        });
    if values == before {
        return;
    }
    app.edit_project(Some("performance_inputs".into()), |p| {
        let penalty = p
            .aerodynamics
            .drag_penalty
            .get_or_insert_with(Default::default);
        penalty.fraction = values[0] / 100.0;
        penalty.landing_gear_area_m2 = values[1];
        penalty.other_area_m2 = values[2];
        let Some(performance) = p.performance.as_mut() else {
            return false;
        };
        performance.propeller_efficiency = values[3];
        performance.fuel_consumption_kg_per_kwh = values[4];
        performance.cruise_altitude_m = values[5];
        true
    });
}

fn summary(ui: &mut egui::Ui, p: &Performance, dark: bool) {
    let opt =
        |v: Option<f64>, digits: usize| v.map_or("–".to_string(), |v| format!("{v:.digits$}"));
    if p.drag_penalty.is_none() {
        ui.colored_label(
            super::status_warning(dark),
            tr("Ohne Zuschlag für Fahrwerk, Kühlung und Interferenz (aerodynamics.drag_penalty): Geschwindigkeiten und Reichweiten zu hoch."),
        );
    }
    ui.label(trf!(
        "Beste Gleitzahl {} bei CL {}, Dienstgipfelhöhe {}",
        "Best glide ratio {} at CL {}, service ceiling {}",
        format!("{:.1}", p.best_glide),
        format!("{:.2}", p.best_glide_lift),
        p.ceiling_m
            .map_or(tr("über 11000 m").to_string(), |h| format!("{h:.0} m"))
    ));
    ui.label(trf!(
        "In {} m: V max {} km/h; Reichweite {} km bei bester Gleitzahl, {} km bei V max; Flugdauer {} h ({} kg Kraftstoff, ohne Reserve)",
        "At {} m: V max {} km/h; range {} km at best glide, {} km at V max; endurance {} h ({} kg fuel, no reserve)",
        format!("{:.0}", p.cruise_altitude_m),
        opt(p.cruise_speed_kmh, 0),
        opt(p.range_km, 0),
        opt(p.range_fast_km, 0),
        opt(p.endurance_h, 1),
        format!("{:.0}", p.fuel_kg)
    ));
}

fn table(ui: &mut egui::Ui, p: &Performance) {
    egui::ScrollArea::vertical().show(ui, |ui| {
        egui::Grid::new("performance_rows")
            .striped(true)
            .num_columns(8)
            .show(ui, |ui| {
                for head in [
                    tr("Höhe [m]"),
                    tr("P verfügbar [kW]"),
                    tr("V max [km/h]"),
                    tr("V Abriss [km/h]"),
                    tr("V geringste Leistung [km/h]"),
                    tr("P geringste [kW]"),
                    tr("V beste Gleitzahl [km/h]"),
                    tr("Steigen [m/s]"),
                ] {
                    ui.strong(head);
                }
                ui.end_row();
                for r in &p.rows {
                    let cells = [
                        format!("{:.0}", r.altitude_m),
                        format!("{:.1}", r.power_available_kw),
                        r.largest_speed_kmh
                            .map_or("–".to_string(), |v| format!("{v:.0}")),
                        format!("{:.0}", r.stall_speed_kmh),
                        format!("{:.0}", r.least_power_speed_kmh),
                        format!("{:.1}", r.least_power_kw),
                        format!("{:.0}", r.best_glide_speed_kmh),
                        format!("{:.2}", r.climb_m_s),
                    ];
                    for cell in cells {
                        ui.label(cell);
                    }
                    ui.end_row();
                }
            });
    });
}
