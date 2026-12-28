//! Measured drag points of the project on the page "Flugleistungen": tables
//! of the points, and on a click the shares of the drag penalty that
//! describe them ([`mulabit_core::project::drag_fit`]).

use crate::app::MulabitApp;
use crate::background;
use crate::i18n::tr;
use crate::trf;
use mulabit_core::project::drag_fit::{self, DragFit};
use mulabit_core::project::{DragMeasurements, MeasuredFlight, MeasuredPolarPoint, Project};
use std::sync::mpsc::{Receiver, TryRecvError};

type Answer = Result<DragFit, String>;

/// State of the section.
#[derive(Default)]
pub struct State {
    /// Project of the shown fit, and the fit.
    shown: Option<(Project, Answer)>,
    running: Option<(Project, Receiver<Answer>)>,
}

impl State {
    fn update(&mut self) {
        let Some((project, receiver)) = self.running.take() else {
            return;
        };
        match receiver.try_recv() {
            Ok(answer) => self.shown = Some((project, answer)),
            Err(TryRecvError::Empty) => self.running = Some((project, receiver)),
            Err(TryRecvError::Disconnected) => {
                self.shown = Some((project, Err(tr("Rechnung abgebrochen").into())))
            }
        }
    }

    /// Starts the fit (the button); without a window it runs at once.
    pub fn start(&mut self, project: Project, window: Option<&egui::Context>) {
        let asked = project.clone();
        match background::run(window, move || drag_fit::compute(&asked)) {
            Ok(receiver) => self.running = Some((project, receiver)),
            Err(answer) => self.shown = Some((project, answer)),
        }
    }
}

/// One number of a table.
fn number(ui: &mut egui::Ui, value: &mut f64, speed: f64, range: std::ops::RangeInclusive<f64>) {
    ui.add(
        egui::DragValue::new(value)
            .speed(speed)
            .range(range)
            .max_decimals(5)
            .update_while_editing(false),
    );
}

/// Table of the polar points.
fn polar_table(ui: &mut egui::Ui, points: &mut Vec<MeasuredPolarPoint>) {
    let mut removed = None;
    egui::Grid::new("measured_polar")
        .striped(true)
        .show(ui, |ui| {
            ui.strong("CL");
            ui.strong("CD");
            ui.end_row();
            for (k, p) in points.iter_mut().enumerate() {
                number(ui, &mut p.lift_coefficient, 0.01, 0.01..=3.0);
                number(ui, &mut p.drag_coefficient, 0.0005, 0.001..=1.0);
                if ui
                    .small_button("×")
                    .on_hover_text(tr("Punkt löschen"))
                    .clicked()
                {
                    removed = Some(k);
                }
                ui.end_row();
            }
        });
    if let Some(k) = removed {
        points.remove(k);
    }
}

/// Table of the level flights.
fn flight_table(ui: &mut egui::Ui, flights: &mut Vec<MeasuredFlight>) {
    let mut removed = None;
    egui::Grid::new("measured_flights")
        .striped(true)
        .show(ui, |ui| {
            for name in [
                tr("Druckhöhe [m]"),
                tr("wahre Geschwindigkeit [km/h]"),
                tr("Masse [kg]"),
                tr("Wellenleistung gesamt [kW]"),
                tr("Temperatur [°C]"),
            ] {
                ui.strong(name);
            }
            ui.end_row();
            for (k, f) in flights.iter_mut().enumerate() {
                number(ui, &mut f.altitude_m, 50.0, 0.0..=11000.0);
                number(ui, &mut f.true_speed_kmh, 1.0, 20.0..=1500.0);
                number(ui, &mut f.mass_kg, 5.0, 10.0..=1e6);
                number(ui, &mut f.shaft_power_kw, 1.0, 1.0..=1e5);
                ui.horizontal(|ui| {
                    let mut entered = f.temperature_c.is_some();
                    ui.checkbox(&mut entered, "")
                        .on_hover_text(tr("ohne Haken: Normatmosphäre"));
                    match (&mut f.temperature_c, entered) {
                        (Some(t), true) => number(ui, t, 0.5, -90.0..=60.0),
                        (t, true) => *t = Some(15.0),
                        (t, false) => {
                            *t = None;
                            ui.weak("ISA");
                        }
                    }
                });
                if ui
                    .small_button("×")
                    .on_hover_text(tr("Punkt löschen"))
                    .clicked()
                {
                    removed = Some(k);
                }
                ui.end_row();
            }
        });
    if let Some(k) = removed {
        flights.remove(k);
    }
}

/// Buttons for a new point, like the last one; `mass_kg` for the first
/// flight.
fn new_points(ui: &mut egui::Ui, m: &mut DragMeasurements, mass_kg: f64) {
    let DragMeasurements {
        polar: points,
        flights,
        ..
    } = m;
    if ui.button(tr("Polarenpunkt anlegen")).clicked() {
        points.push(points.last().copied().unwrap_or(MeasuredPolarPoint {
            lift_coefficient: 0.3,
            drag_coefficient: 0.03,
        }));
    }
    if ui.button(tr("Messflug anlegen")).clicked() {
        flights.push(flights.last().copied().unwrap_or(MeasuredFlight {
            altitude_m: 2000.0,
            temperature_c: None,
            true_speed_kmh: 300.0,
            mass_kg,
            shaft_power_kw: 100.0,
        }));
    }
}

/// The section, folded up until opened.
pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui, project: &Project) {
    let window = app.background.window.clone();
    app.drag_measurements.update();
    let entered = project.aerodynamics.drag_measurements.clone();
    let mut m = entered.clone().unwrap_or_default();
    let mut enter = None;
    egui::CollapsingHeader::new(tr("Zuschlag aus Messpunkten"))
        .default_open(app.drag_measurements.shown.is_some())
        .show(ui, |ui| {
            ui.weak(tr(
                "Gemessene Polare oder Reiseflüge mit bekannter Leistung, vom Flugzeug selbst oder einem ähnlichen. Daraus folgen beide Zuschläge.",
            ));
            egui::ScrollArea::vertical()
                .id_salt("drag_measurements")
                .max_height(260.0)
                .show(ui, |ui| {
                    if !m.polar.is_empty() {
                        polar_table(ui, &mut m.polar);
                    }
                    if !m.flights.is_empty() {
                        flight_table(ui, &mut m.flights);
                    }
                });
            let mass_kg = project.mass_cases.first().map_or(1000.0, |c| c.mass_kg);
            ui.horizontal(|ui| new_points(ui, &mut m, mass_kg));
            ui.horizontal(|ui| {
                ui.label(tr("Mitgemessen und getrennt bekannt, D/q [m²]"));
                number(ui, &mut m.known_area_m2, 0.002, 0.0..=5.0);
            });
            if let Some(note) = &m.note {
                ui.weak(note);
            }
            let state = &mut app.drag_measurements;
            ui.horizontal(|ui| {
                if state.running.is_some() {
                    ui.spinner();
                } else {
                    let ready = !(m.polar.is_empty() && m.flights.is_empty());
                    let button = egui::Button::new(tr("Zuschläge bestimmen"));
                    if ui.add_enabled(ready, button).clicked() {
                        state.start(project.clone(), window.as_ref());
                    }
                }
            });
            enter = result(ui, state, project);
        });
    if m != entered.clone().unwrap_or_default() {
        app.edit_project(Some("drag_measurements".into()), |p| {
            p.aerodynamics.drag_measurements = (m != DragMeasurements::default()).then_some(m);
            true
        });
    } else if let Some(fit) = enter {
        app.edit_project(None, |p| {
            drag_fit::apply(p, &fit);
            true
        });
    }
}

/// The result; the fit to enter after a click.
fn result(ui: &mut egui::Ui, state: &State, project: &Project) -> Option<DragFit> {
    let (used, answer) = state.shown.as_ref()?;
    let dark = ui.visuals().dark_mode;
    let fit = match answer {
        Ok(fit) => fit,
        Err(message) => {
            ui.colored_label(super::status_critical(dark), message);
            return None;
        }
    };
    if used.aerodynamics.drag_measurements != project.aerodynamics.drag_measurements {
        ui.colored_label(
            super::status_warning(dark),
            tr("Die Messpunkte sind geändert – neu bestimmen."),
        );
        return None;
    }
    ui.label(trf!(
        "Profil und Rumpf {} %, induziert {} %; Abweichung im Mittel {} %, größte {} %",
        "sections and fuselage {} %, induced {} %; mean deviation {} %, largest {} %",
        format!("{:.1}", 100.0 * fit.fraction),
        format!("{:.1}", 100.0 * fit.induced_fraction),
        format!("{:.1}", 100.0 * fit.deviation),
        format!("{:+.1}", 100.0 * fit.largest_deviation)
    ));
    if !fit.induced_found {
        ui.weak(tr(
            "Der induzierte Zuschlag bleibt wie eingetragen: zu wenige Punkte oder zu kleiner Auftriebsbereich.",
        ));
    }
    if fit.limited {
        ui.weak(tr(
            "Ein Zuschlag wäre negativ geworden und ist auf 0 gesetzt.",
        ));
    }
    ui.button(tr("Zuschläge übernehmen"))
        .clicked()
        .then(|| fit.clone())
}
