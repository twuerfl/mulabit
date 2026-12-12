//! Airfoils of the project: contour at the stations of the surfaces and the
//! computed polars (lift, moment, drag), without and with a deflected plain
//! flap ([`mulabit_core::aero::polar`]). Angles without a reliable state are
//! drawn as crosses beside the line.

use crate::app::MulabitApp;
use crate::background;
use crate::i18n::tr;
use crate::trf;
use egui_plot::{Legend, Line, MarkerShape, Plot, PlotPoints, Points};
use mulabit_core::aero::polar::cache::{self, Coefficients, KeptPolar};
use mulabit_core::aero::polar::{self, Contour, Flap, Flow};
use mulabit_core::project::airfoils::{self, thickness_ratio, Use};
use mulabit_core::project::section_values;
use mulabit_core::project::Project;
use std::sync::mpsc::{Receiver, TryRecvError};

/// Angles of attack of the polars [deg].
const ANGLES_DEG: std::ops::RangeInclusive<i32> = -8..=16;
/// Threads of one polar [-].
const THREADS: usize = 4;
/// Polars kept for going back to them [-]; the oldest is dropped.
const KEPT_POLARS: usize = 60;
/// Reynolds number without a speed VC in the project [-].
const DEFAULT_REYNOLDS: f64 = 3e6;
/// Limits of the Reynolds number field [millions].
const REYNOLDS_RANGE: std::ops::RangeInclusive<f64> = 0.1..=200.0;
/// Hinge line shown first [chord].
const DEFAULT_HINGE: f64 = 0.75;
/// Largest deflection offered [deg]: above it the solver is mostly not
/// reliable.
const LARGEST_DEFLECTION_DEG: f64 = 25.0;
/// Height of the contour plot relative to the page [-].
const CONTOUR_SHARE: f32 = 0.35;

/// What a polar belongs to.
#[derive(Clone, Debug, PartialEq)]
struct Question {
    points: Vec<[f64; 2]>,
    reynolds: f64,
    hinge: f64,
    deflection_deg: f64,
}

/// One state per angle, None: no solution; or why there is no polar.
type Curve = Result<Vec<Option<Coefficients>>, String>;

/// State of the page.
pub struct State {
    /// Index of the shown station.
    pub station: usize,
    /// Entered Reynolds number; None: that of the station at VC.
    reynolds: Option<f64>,
    pub hinge: f64,
    pub deflection_deg: f64,
    polars: Vec<(Question, Curve)>,
    running: Option<(Question, Receiver<Curve>)>,
    /// Kept polars ticked for the plots: key of the contour and the polar.
    compared: Vec<(u64, KeptPolar)>,
}

/// Same contour, flow and control surface.
fn same_polar(a: &(u64, KeptPolar), b: &(u64, KeptPolar)) -> bool {
    a.0 == b.0 && a.1.reynolds == b.1.reynolds && a.1.mach == b.1.mach && a.1.flap == b.1.flap
}

/// Points of a curve: angle of attack [deg] and the coefficients.
type Drawn = Vec<(f64, Coefficients)>;

impl Default for State {
    fn default() -> State {
        State {
            station: 0,
            reynolds: None,
            hinge: DEFAULT_HINGE,
            deflection_deg: 0.0,
            polars: Vec::new(),
            running: None,
            compared: Vec::new(),
        }
    }
}

fn angles() -> Vec<f64> {
    ANGLES_DEG.map(f64::from).collect()
}

fn solve(question: &Question) -> Curve {
    let contour = Contour::new(question.points.clone()).map_err(|e| e.to_string())?;
    let flap = (question.deflection_deg != 0.0).then_some(Flap {
        hinge: question.hinge,
        deflection_rad: question.deflection_deg.to_radians(),
    });
    let flow = Flow {
        reynolds: question.reynolds,
        mach: 0.0,
    };
    let angles = angles();
    let solver = polar::solver();
    let one = |alpha: f64| {
        cache::coefficients(solver, &contour, flap, &[alpha], flow)
            .ok()
            .and_then(|mut s| s.pop())
    };
    let states = std::thread::scope(|scope| {
        let parts: Vec<_> = angles
            .chunks(angles.len().div_ceil(THREADS))
            .map(|part| scope.spawn(move || part.iter().map(|a| one(*a)).collect::<Vec<_>>()))
            .collect();
        parts
            .into_iter()
            .flat_map(|h| h.join().unwrap_or_default())
            .collect::<Vec<_>>()
    });
    if states.len() != angles.len() || states.iter().all(Option::is_none) {
        return Err(polar::PolarError("no lift curve".into()).to_string());
    }
    Ok(states)
}

impl State {
    /// Takes a finished polar and starts the first one that is missing.
    fn update(&mut self, wanted: &[Question], window: Option<&egui::Context>) {
        if let Some((question, receiver)) = self.running.take() {
            match receiver.try_recv() {
                Ok(curve) => self.keep(question, curve),
                Err(TryRecvError::Empty) => {
                    self.running = Some((question, receiver));
                    return;
                }
                Err(TryRecvError::Disconnected) => {
                    self.keep(question, Err(tr("Rechnung abgebrochen").into()))
                }
            }
        }
        for question in wanted {
            if self.curve(question).is_some() {
                continue;
            }
            let asked = question.clone();
            match background::run(window, move || solve(&asked)) {
                Ok(receiver) => {
                    self.running = Some((question.clone(), receiver));
                    return;
                }
                Err(curve) => self.keep(question.clone(), curve),
            }
        }
    }

    /// Ticks every kept polar of the contour of station `station` for the
    /// plots, or none.
    pub fn tick_all(&mut self, project: &Project, station: usize, on: bool) {
        let Some(used) = airfoils::uses(project).into_iter().nth(station) else {
            return;
        };
        let Ok(contour) = Contour::new(used.contour.points) else {
            return;
        };
        let key = cache::contour_key(&contour);
        self.compared.retain(|c| c.0 != key);
        if on {
            let kept = cache::kept_of(polar::solver(), &contour);
            self.compared.extend(kept.into_iter().map(|p| (key, p)));
        }
    }

    fn keep(&mut self, question: Question, curve: Curve) {
        if self.polars.len() >= KEPT_POLARS {
            drop(self.polars.remove(0));
        }
        self.polars.push((question, curve));
    }

    fn curve(&self, question: &Question) -> Option<&Curve> {
        self.polars
            .iter()
            .find(|(q, _)| q == question)
            .map(|(_, c)| c)
    }
}

fn surface_label(project: &Project, used: &Use) -> &'static str {
    use mulabit_core::project::ParentComponent;
    match (used.component, &project.components.horizontal_tail) {
        (ParentComponent::HorizontalTail, Some(tail)) => tr(tail.role.label()),
        _ => tr(used.component.label()),
    }
}

/// Reynolds number and control surface of a kept polar.
fn polar_label(polar: &KeptPolar) -> String {
    let flap = polar.flap.map_or_else(
        || tr("ohne Ausschlag").to_string(),
        |f| {
            trf!(
                "Klappe {}° bei {} c",
                "flap {}° at {} c",
                format!("{:+.1}", f.deflection_rad.to_degrees()),
                format!("{:.3}", f.hinge)
            )
        },
    );
    format!("Re {:.2} · 10⁶, {flap}", polar.reynolds / 1e6)
}

/// The polars computed for the shown contour (this session or kept in the
/// project file); the ticked ones are drawn as well.
fn kept_list(ui: &mut egui::Ui, state: &mut State, used: &Use) {
    ui.strong(tr("Gerechnete Polaren"));
    let Ok(contour) = Contour::new(used.contour.points.clone()) else {
        return;
    };
    let kept = cache::kept_of(polar::solver(), &contour);
    if kept.is_empty() {
        ui.weak(tr("noch keine"));
        return;
    }
    ui.weak(tr("werden mit dem Projekt gespeichert"));
    let key = cache::contour_key(&contour);
    ui.horizontal(|ui| {
        if ui.small_button(tr("alle")).clicked() {
            state.compared.retain(|c| c.0 != key);
            state.compared.extend(kept.iter().map(|p| (key, *p)));
        }
        if ui.small_button(tr("keine")).clicked() {
            state.compared.retain(|c| c.0 != key);
        }
    });
    egui::ScrollArea::vertical().show(ui, |ui| {
        for polar in &kept {
            let text = trf!(
                "{}, {} Winkel ({} zuverlässig)",
                "{}, {} angles ({} reliable)",
                polar_label(polar),
                polar.angles,
                polar.reliable
            );
            let entry = (key, *polar);
            let at = state.compared.iter().position(|c| same_polar(c, &entry));
            let mut on = at.is_some();
            if ui
                .checkbox(&mut on, text)
                .on_hover_text(tr("im Diagramm zusätzlich zeigen"))
                .changed()
            {
                match at {
                    Some(k) => drop(state.compared.remove(k)),
                    None => state.compared.push(entry),
                }
            }
        }
    });
}

/// The stations of the surfaces, under the name of their airfoil.
fn list(ui: &mut egui::Ui, project: &Project, uses: &[Use], shown: &mut usize) {
    let (mut surface, mut airfoil) = ("", "");
    for (k, used) in uses.iter().enumerate() {
        let label = surface_label(project, used);
        if label != surface {
            if k > 0 {
                ui.add_space(6.0);
            }
            ui.strong(label);
            (surface, airfoil) = (label, "");
        }
        if used.airfoil != airfoil {
            ui.weak(&used.airfoil);
            airfoil = &used.airfoil;
        }
        let thickness = 100.0 * thickness_ratio(&used.contour.points);
        let text = format!("y = {:.2} m   {thickness:.1} %", used.y_m);
        if ui.selectable_label(*shown == k, text).clicked() {
            *shown = k;
        }
    }
}

/// A polar drawn over `x`: the reliable states as a line, the others as
/// crosses.
fn draw(
    plot_ui: &mut egui_plot::PlotUi,
    curve: &[(f64, Coefficients)],
    name: &str,
    color: egui::Color32,
    value: impl Fn(f64, &Coefficients) -> [f64; 2],
) {
    let points = |reliable: bool| -> Vec<[f64; 2]> {
        curve
            .iter()
            .filter(|(_, s)| s.reliable == reliable)
            .map(|(a, s)| value(*a, s))
            .collect()
    };
    plot_ui.line(
        Line::new(name.to_string(), PlotPoints::new(points(true)))
            .color(color)
            .width(2.0),
    );
    plot_ui.points(
        Points::new(name.to_string(), PlotPoints::new(points(true)))
            .color(color)
            .radius(2.5),
    );
    let doubtful = points(false);
    if !doubtful.is_empty() {
        plot_ui.points(
            Points::new(tr("nicht verlässlich"), PlotPoints::new(doubtful))
                .color(color)
                .shape(MarkerShape::Cross)
                .radius(4.0),
        );
    }
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.heading(tr("Profile"));
    let Some(project) = app
        .project
        .as_ref()
        .map(|s| s.built.input_project().clone())
    else {
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    let uses = airfoils::uses(&project);
    let mut shown = app.airfoils.station.min(uses.len().saturating_sub(1));
    let before = shown;
    egui::Panel::left("airfoils_list")
        .resizable(true)
        .default_size(240.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| list(ui, &project, &uses, &mut shown));
        });
    let Some(used) = uses.get(shown) else {
        ui.label(tr("Das Projekt enthält keine Profile."));
        return;
    };
    egui::Panel::right("airfoils_kept")
        .resizable(true)
        .default_size(220.0)
        .show(ui, |ui| kept_list(ui, &mut app.airfoils, used));
    if shown != before {
        app.airfoils.reynolds = None;
    }
    app.airfoils.station = shown;

    let at_vc = section_values::reynolds(&project, used.chord_m);
    let own = at_vc.unwrap_or(DEFAULT_REYNOLDS);
    let state = &mut app.airfoils;
    ui.horizontal_wrapped(|ui| {
        ui.strong(&used.contour.name);
        ui.label(trf!(
            "Dicke {} %, Tiefe {} m",
            "thickness {} %, chord {} m",
            format!("{:.1}", 100.0 * thickness_ratio(&used.contour.points)),
            format!("{:.3}", used.chord_m)
        ));
    });
    if let Some(source) = &used.contour.source {
        ui.weak(source);
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Reynoldszahl"));
        let mut millions = state.reynolds.unwrap_or(own) / 1e6;
        let field = egui::DragValue::new(&mut millions)
            .speed(0.05)
            .range(REYNOLDS_RANGE)
            .max_decimals(2)
            .update_while_editing(false)
            .suffix(" · 10⁶");
        if ui.add(field).changed() {
            state.reynolds = Some(millions * 1e6);
        }
        if state.reynolds.is_some() {
            if ui.button(tr("Wert bei VC")).clicked() {
                state.reynolds = None;
            }
        } else if at_vc.is_some() {
            ui.weak(tr("bei VC in Meereshöhe"));
        }
        ui.separator();
        ui.label(tr("Klappenausschlag"));
        ui.add(
            egui::DragValue::new(&mut state.deflection_deg)
                .speed(0.2)
                .range(-LARGEST_DEFLECTION_DEG..=LARGEST_DEFLECTION_DEG)
                .max_decimals(1)
                .update_while_editing(false)
                .suffix("°"),
        )
        .on_hover_text(tr("Hinterkante nach unten positiv, ohne Spalt"));
        if state.deflection_deg != 0.0 {
            ui.label(tr("Scharnier bei"));
            ui.add(
                egui::DragValue::new(&mut state.hinge)
                    .speed(0.005)
                    .range(0.5..=0.95)
                    .max_decimals(3)
                    .update_while_editing(false)
                    .suffix(" c"),
            );
        }
    });

    let question = |deflection_deg: f64| Question {
        points: used.contour.points.clone(),
        reynolds: state.reynolds.unwrap_or(own),
        // without a deflection the hinge line does not matter
        hinge: if deflection_deg == 0.0 {
            0.0
        } else {
            state.hinge
        },
        deflection_deg,
    };
    let mut wanted = vec![question(0.0)];
    if state.deflection_deg != 0.0 {
        wanted.push(question(state.deflection_deg));
    }
    // while a value is dragged every step would start a polar
    if !ui.input(|i| i.pointer.any_down()) || state.running.is_some() {
        state.update(&wanted, app.background.window.as_ref());
    }

    let dark = ui.visuals().dark_mode;
    let height = ui.available_height();
    let outline = super::entity_color(dark, 1);
    Plot::new("airfoil_contour")
        .height(height * CONTOUR_SHARE)
        .data_aspect(1.0)
        .x_axis_label("x/c")
        .y_axis_label("z/c")
        .show(ui, |plot_ui| {
            plot_ui.line(
                Line::new(
                    used.contour.name.clone(),
                    PlotPoints::new(used.contour.points.clone()),
                )
                .color(outline)
                .width(2.0),
            );
        });
    if state.running.is_some() {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(tr("Polare wird gerechnet …"));
        });
    } else {
        ui.weak(trf!(
            "{}, inkompressibel, freier Umschlag. Widerstand nur zur Anzeige, nicht in den Lasten.",
            "{}, incompressible, free transition. Drag for display only, not in the loads.",
            polar::solver().name()
        ));
    }
    let mut curves = Vec::new();
    for (k, question) in wanted.iter().enumerate() {
        let label = if question.deflection_deg == 0.0 {
            tr("ohne Ausschlag").to_string()
        } else {
            trf!(
                "Klappe {}°",
                "Flap {}°",
                format!("{:+.1}", question.deflection_deg)
            )
        };
        match state.curve(question) {
            Some(Ok(curve)) => {
                let drawn: Drawn = angles()
                    .into_iter()
                    .zip(curve)
                    .filter_map(|(a, s)| Some((a, (*s)?)))
                    .collect();
                curves.push((label, super::case_color(dark, k), drawn));
            }
            Some(Err(message)) => {
                ui.colored_label(super::status_critical(dark), format!("{label}: {message}"));
            }
            None => {}
        }
    }
    if let Ok(contour) = Contour::new(used.contour.points.clone()) {
        let key = cache::contour_key(&contour);
        let shown_now = |p: &KeptPolar| {
            wanted.iter().any(|q| {
                let flap = (q.deflection_deg != 0.0).then_some(Flap {
                    hinge: q.hinge,
                    deflection_rad: q.deflection_deg.to_radians(),
                });
                q.reynolds == p.reynolds && p.mach == 0.0 && flap == p.flap
            })
        };
        for (_, polar) in state.compared.iter().filter(|c| c.0 == key) {
            if shown_now(polar) {
                continue;
            }
            let flow = Flow {
                reynolds: polar.reynolds,
                mach: polar.mach,
            };
            let drawn = cache::kept_states(polar::solver(), &contour, polar.flap, flow);
            let color = super::case_color(dark, curves.len());
            curves.push((polar_label(polar), color, drawn));
        }
    }
    type Value = fn(f64, &Coefficients) -> [f64; 2];
    use egui_plot::Corner;
    let plots: [(&str, &str, &str, Corner, Value); 3] = [
        ("lift", "α [°]", "cl", Corner::RightBottom, |a, s| {
            [a, s.lift_coefficient]
        }),
        ("moment", "α [°]", "cm c/4", Corner::LeftTop, |a, s| {
            [a, s.moment_coefficient]
        }),
        ("drag", "cd", "cl", Corner::RightBottom, |_, s| {
            [s.drag_coefficient, s.lift_coefficient]
        }),
    ];
    let rest = ui.available_height();
    ui.columns(plots.len(), |columns| {
        for (ui, (id, x, y, corner, value)) in columns.iter_mut().zip(plots) {
            Plot::new(("airfoil_polar", id))
                .height(rest)
                .legend(Legend::default().position(corner))
                .x_axis_label(x)
                .y_axis_label(y)
                .show(ui, |plot_ui| {
                    for (label, color, curve) in &curves {
                        draw(plot_ui, curve, label, *color, value);
                    }
                });
        }
    });
}
