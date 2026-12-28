//! Performance of the project ([`mulabit_core::project::performance`]):
//! computed on a click in the background, then the key values, the power
//! required and available over the true speed at some altitudes and the
//! table over the altitude.

use crate::app::MulabitApp;
use crate::background;
use crate::i18n::tr;
use crate::trf;
use egui_plot::{Legend, Line, LineStyle, Plot, PlotPoints};
use mulabit_core::project::performance::{self, Performance, PropellerPoint, TIP_MACH_LIMIT};
use mulabit_core::project::{PitchControl, Project, PropellerModelInput, RunwayInput};
use std::sync::mpsc::{Receiver, TryRecvError};

/// Height of the plot relative to the rest of the page [-].
const PLOT_SHARE: f32 = 0.55;
/// Least braking friction coefficient that can be entered [-].
const LEAST_BRAKING: f64 = 0.05;

type Answer = Result<Performance, String>;

/// What the plot shows; the propeller values over the speed at the cruise
/// altitude.
#[derive(Clone, Copy, Default, PartialEq)]
pub enum Shown {
    #[default]
    Power,
    Efficiency,
    BladeAngle,
    PropellerSpeed,
    Thrust,
}

impl Shown {
    const ALL: [Shown; 5] = [
        Shown::Power,
        Shown::Efficiency,
        Shown::BladeAngle,
        Shown::PropellerSpeed,
        Shown::Thrust,
    ];

    /// Name and axis label.
    fn label(self) -> &'static str {
        match self {
            Shown::Power => tr("Leistung [kW]"),
            Shown::Efficiency => tr("Wirkungsgrad des Propellers [-]"),
            Shown::BladeAngle => tr("Blattwinkel bei 0,75 R [°]"),
            Shown::PropellerSpeed => tr("Propellerdrehzahl [1/min]"),
            Shown::Thrust => tr("Schub [N]"),
        }
    }

    fn value(self, p: &PropellerPoint) -> f64 {
        match self {
            Shown::Power => p.thrust_n * p.speed_kmh / 3600.0,
            Shown::Efficiency => p.efficiency,
            Shown::BladeAngle => p.angle_deg,
            Shown::PropellerSpeed => p.speed_rpm,
            Shown::Thrust => p.thrust_n,
        }
    }
}

/// State of the page.
#[derive(Default)]
pub struct State {
    /// Index of the mass case.
    pub mass_case: usize,
    /// Quantity of the plot.
    pub quantity: Shown,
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
    super::drag_measurements::show(app, ui, &project);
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
    let quantity = if p.propeller.is_empty() {
        Shown::Power
    } else {
        egui::ComboBox::from_id_salt("performance_quantity")
            .selected_text(state.quantity.label())
            .show_ui(ui, |ui| {
                for q in Shown::ALL {
                    ui.selectable_value(&mut state.quantity, q, q.label());
                }
            });
        state.quantity
    };
    let rest = ui.available_height();
    Plot::new("performance_power")
        .height(rest * PLOT_SHARE)
        .legend(Legend::default())
        .x_axis_label(tr("wahre Geschwindigkeit [km/h]"))
        .y_axis_label(quantity.label())
        .include_y(0.0)
        .show(ui, |plot_ui| {
            if quantity != Shown::Power {
                let points: Vec<[f64; 2]> = p
                    .propeller
                    .iter()
                    .map(|s| [s.speed_kmh, quantity.value(s)])
                    .collect();
                let name = trf!(
                    "{} m, Dauerleistung",
                    "{} m, maximum continuous power",
                    format!("{:.0}", p.cruise_altitude_m)
                );
                plot_ui.line(
                    Line::new(name, PlotPoints::new(points))
                        .color(super::case_color(dark, 0))
                        .width(2.0),
                );
                return;
            }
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
                plot_ui.line(
                    Line::new(name, PlotPoints::new(curve.available.clone()))
                        .color(color)
                        .width(2.0)
                        .style(LineStyle::dashed_loose()),
                );
            }
        });
    pitch_table(ui, p);
    table(ui, p);
}

/// The entered drag penalty and performance values, editable; folded up
/// until opened.
fn inputs(app: &mut MulabitApp, ui: &mut egui::Ui, project: &Project) {
    let Some(performance) = &project.performance else {
        return;
    };
    let mut reserve_min = performance.reserve_min.unwrap_or(0.0);
    let mut runway = performance.runway.clone();
    let mut propeller = performance.propeller.clone();
    let has_propeller = (project.load_cases.regulation.as_ref())
        .and_then(|r| r.engine.as_ref())
        .is_some_and(|e| e.propeller.is_some());
    let has_blades = (project.load_cases.regulation.as_ref())
        .and_then(|r| r.engine.as_ref()?.propeller.as_ref()?.blades)
        .is_some_and(|n| n > 0);
    let penalty = project
        .aerodynamics
        .drag_penalty
        .clone()
        .unwrap_or_default();
    let mut values = [
        100.0 * penalty.fraction,
        100.0 * penalty.induced_fraction.unwrap_or(0.0),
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
                    let rows: [(&str, f64, std::ops::RangeInclusive<f64>, &str); 7] = [
                        (tr("Zuschlag auf den Profil- und Rumpfwiderstand"), 0.5, 0.0..=200.0, " %"),
                        (tr("Zuschlag auf den induzierten Widerstand"), 0.5, 0.0..=400.0, " %"),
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
                "Feste Fahrwerke eines Flugzeugs von 1360 kg: D/q 0,05 bis 0,36 m² (NACA Report 485). Der erste Zuschlag deckt Interferenz, Kühlung, Spalte, Leckage, Anbauteile und turbulente Strömung, der zweite Trimmung und Interferenz, die mit dem Auftrieb wachsen.",
            ));
        });
    egui::CollapsingHeader::new(tr("Reserve und Flugplatz"))
        .default_open(false)
        .show(ui, |ui| {
            egui::Grid::new("performance_runway")
                .num_columns(2)
                .show(ui, |ui| {
                    let mut row = |label: &str, value: &mut f64, speed, end, suffix| {
                        ui.label(label);
                        ui.add(
                            egui::DragValue::new(value)
                                .speed(speed)
                                .range(0.0..=end)
                                .max_decimals(3)
                                .update_while_editing(false)
                                .suffix(suffix),
                        );
                        ui.end_row();
                    };
                    row(tr("Kraftstoffreserve"), &mut reserve_min, 1.0, 600.0, " min");
                    if let Some(r) = &mut runway {
                        row(tr("Platzhöhe"), &mut r.altitude_m, 10.0, 5000.0, " m");
                        row(tr("Rollreibung"), &mut r.rolling_friction, 0.005, 1.0, "");
                        row(tr("Bremsreibung"), &mut r.braking_friction, 0.01, 1.0, "");
                        row(
                            tr("Fahrwerk und Klappen ausgefahren D/q"),
                            &mut r.extended_drag_area_m2,
                            0.01,
                            10.0,
                            " m²",
                        );
                        // a landing without brakes has no braked roll
                        r.braking_friction = r.braking_friction.max(LEAST_BRAKING);
                    }
                });
            let mut wanted = runway.is_some();
            ui.add_enabled_ui(has_propeller, |ui| {
                ui.checkbox(&mut wanted, tr("Start- und Landestrecke rechnen"))
                    .on_disabled_hover_text(tr(
                        "Braucht den Propellerdurchmesser (load_cases.regulation.engine.propeller).",
                    ));
            });
            if wanted != runway.is_some() {
                runway = wanted.then(RunwayInput::dry_paved);
            }
        });
    egui::CollapsingHeader::new(tr("Propeller"))
        .default_open(false)
        .show(ui, |ui| propeller_inputs(ui, &mut propeller, has_blades));
    if values == before
        && propeller == performance.propeller
        && reserve_min == performance.reserve_min.unwrap_or(0.0)
        && runway == performance.runway
    {
        return;
    }
    app.edit_project(Some("performance_inputs".into()), |p| {
        let penalty = p
            .aerodynamics
            .drag_penalty
            .get_or_insert_with(Default::default);
        penalty.fraction = values[0] / 100.0;
        penalty.induced_fraction = (values[1] > 0.0).then_some(values[1] / 100.0);
        penalty.landing_gear_area_m2 = values[2];
        penalty.other_area_m2 = values[3];
        let Some(performance) = p.performance.as_mut() else {
            return false;
        };
        performance.propeller_efficiency = values[4];
        performance.fuel_consumption_kg_per_kwh = values[5];
        performance.cruise_altitude_m = values[6];
        performance.reserve_min = (reserve_min > 0.0).then_some(reserve_min);
        performance.runway = runway;
        performance.propeller = propeller;
        true
    });
}

/// Blade data of the propeller: switch, fixed or constant speed, angles.
fn propeller_inputs(
    ui: &mut egui::Ui,
    propeller: &mut Option<PropellerModelInput>,
    has_blades: bool,
) {
    let mut wanted = propeller.is_some();
    ui.add_enabled_ui(has_blades || wanted, |ui| {
        ui.checkbox(&mut wanted, tr("Schub und Wirkungsgrad aus den Blättern rechnen"))
            .on_disabled_hover_text(tr(
                "Braucht Durchmesser und Blattzahl des Propellers (load_cases.regulation.engine.propeller).",
            ));
    });
    if wanted != propeller.is_some() {
        *propeller = wanted.then(PropellerModelInput::assumed);
    }
    let Some(p) = propeller else {
        return;
    };
    egui::Grid::new("performance_propeller")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label(tr("Bauart"));
            ui.horizontal(|ui| {
                let fixed = matches!(p.pitch, PitchControl::Fixed { .. });
                if ui.radio(fixed, tr("starrer Propeller")).clicked() && !fixed {
                    p.pitch = PitchControl::ASSUMED_FIXED;
                }
                if ui.radio(!fixed, tr("Verstellpropeller")).clicked() && fixed {
                    p.pitch = PitchControl::ASSUMED_CONSTANT_SPEED;
                }
            });
            ui.end_row();
            let mut row = |label: &str, value: &mut f64, speed, range, suffix| {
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
            };
            match &mut p.pitch {
                PitchControl::Fixed { angle_deg } => {
                    row(
                        tr("Blattwinkel bei 0,75 R"),
                        angle_deg,
                        0.2,
                        5.0..=60.0,
                        "°",
                    );
                }
                PitchControl::ConstantSpeed {
                    least_deg,
                    largest_deg,
                } => {
                    let top = *largest_deg - 1.0;
                    row(tr("Kleinster Blattwinkel"), least_deg, 0.2, 1.0..=top, "°");
                    let bottom = *least_deg + 1.0;
                    row(
                        tr("Größter Blattwinkel"),
                        largest_deg,
                        0.2,
                        bottom..=80.0,
                        "°",
                    );
                }
            }
            if let Some(chord) = &mut p.chord_diameter_ratio {
                row(
                    tr("Blatttiefe bei 0,75 R durch Durchmesser"),
                    chord,
                    0.001,
                    0.02..=0.2,
                    "",
                );
            }
            let factor = &mut p.installation_factor;
            row(tr("Einbaufaktor des Schubs"), factor, 0.005, 0.5..=1.0, "");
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
        "In {} m: V max {} km/h; Reichweite {} km bei bester Gleitzahl, {} km bei V max; Flugdauer {} h ({} kg Kraftstoff, davon {} kg Reserve)",
        "At {} m: V max {} km/h; range {} km at best glide, {} km at V max; endurance {} h ({} kg fuel, {} kg of it reserve)",
        format!("{:.0}", p.cruise_altitude_m),
        opt(p.cruise_speed_kmh, 0),
        opt(p.range_km, 0),
        opt(p.range_fast_km, 0),
        opt(p.endurance_h, 1),
        format!("{:.0}", p.fuel_kg),
        format!("{:.0}", p.reserve_kg)
    ));
    if p.propeller.iter().any(|s| s.tip_mach > TIP_MACH_LIMIT) {
        ui.colored_label(
            super::status_warning(dark),
            trf!(
                "Blattspitze über Mach {}: der Schub ist dort zu hoch gerechnet (ohne Kompressibilität).",
                "Blade tip above Mach {}: the thrust there is too high (no compressibility).",
                format!("{TIP_MACH_LIMIT}")
            ),
        );
    }
    if let Some(r) = &p.runway {
        ui.label(trf!(
            "Platzhöhe {} m: Startstrecke bis 15 m Höhe {} m (Rollen {} m); Landestrecke aus 15 m Höhe {} m (Rollen {} m)",
            "Airfield at {} m: take-off distance to 15 m {} m (roll {} m); landing distance from 15 m {} m (roll {} m)",
            format!("{:.0}", r.altitude_m),
            opt(r.takeoff_m, 0),
            opt(r.takeoff_roll_m, 0),
            format!("{:.0}", r.landing_m),
            format!("{:.0}", r.landing_roll_m)
        ));
    }
}

/// The fixed propeller with other blade angles, folded up until opened.
fn pitch_table(ui: &mut egui::Ui, p: &Performance) {
    if p.pitch_rows.is_empty() {
        return;
    }
    let opt = |v: Option<f64>| v.map_or("–".to_string(), |v| format!("{v:.0}"));
    egui::CollapsingHeader::new(tr("Wahl des Blattwinkels (Start gegen Reise)"))
        .default_open(false)
        .show(ui, |ui| {
            egui::Grid::new("performance_pitch")
                .striped(true)
                .num_columns(4)
                .show(ui, |ui| {
                    ui.strong(tr("Blattwinkel bei 0,75 R [°]"));
                    ui.strong(tr("V max in Reiseflughöhe [km/h]"));
                    ui.strong(tr("Steigen am Boden [m/s]"));
                    ui.strong(tr("Startstrecke bis 15 m Höhe [m]"));
                    ui.end_row();
                    for r in &p.pitch_rows {
                        ui.label(format!("{:.1}", r.angle_deg));
                        ui.label(opt(r.largest_speed_kmh));
                        ui.label(format!("{:.2}", r.climb_m_s));
                        ui.label(opt(r.takeoff_m));
                        ui.end_row();
                    }
                });
        });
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
