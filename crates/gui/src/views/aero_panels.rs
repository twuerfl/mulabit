//! Panels of the vortex lattice of the project: top view coloured by the
//! pressure difference per degree of angle of attack or of a control
//! surface, the load across the span below. The panels follow the planform
//! and the hinge lines; a click on a surface shows its values and how many
//! strips and rows it has ([`mulabit_core::project::LatticePanels`]).
//!
//! The fuselage is drawn with the elements of the slender body and, dashed,
//! the tube of the interference elements around it; a click shows the element,
//! its cross section and [`mulabit_core::project::SlenderBodyInput`].

use super::canvas::{self, Hit};
use super::project_editor;
use super::stall_plot;
use crate::app::MulabitApp;
use crate::background;
use crate::i18n::tr;
use crate::trf;
use egui::{Color32, Stroke};
use egui_plot::{Legend, Line, Plot, PlotPoints, Points};
use mulabit_core::aero::slender_body::{SlenderBody, SlenderElement};
use mulabit_core::project::airplane_lattice::{AirplaneCoefficients, AirplaneLattice, Surface};
use mulabit_core::project::{
    self, ControlSurface, LatticePanels, Project, SlenderBodyInput, SurfaceMotion,
};
use std::sync::mpsc::{Receiver, TryRecvError};

/// Share of the panels whose value lies inside the colour scale [-]: the
/// peaks at the leading edge and at the hinge lines would leave the rest
/// without colour.
const COLOUR_SHARE: f64 = 0.95;
/// Neutral point of the sections without an entry [chord fraction]: the
/// lattice does not use it.
const NEUTRAL_POINT_FRACTION: f64 = 0.25;
/// Height of the span plot relative to the page [-].
const SPAN_PLOT_SHARE: f32 = 0.3;

/// One panel in the drawing.
struct Panel {
    /// Corners (x, y) of the right half [m].
    corners: [[f64; 2]; 4],
    strip: usize,
}

/// One strip of the right half.
struct Strip {
    surface: Surface,
    /// Span station, fin: height above its root [m].
    station_m: f64,
    /// Middle in the drawing [m].
    drawn_y_m: f64,
    chord_m: f64,
    width_m: f64,
}

/// The solution for one degree of one angle.
struct Load {
    label: String,
    /// On the left half with the opposite sign.
    antisymmetric: bool,
    /// Pressure difference coefficient per panel [1/deg].
    pressure: Vec<f64>,
    /// Section lift coefficient times chord per strip [m/deg].
    chord_lift: Vec<f64>,
    /// Centre of the load per strip [chord fraction].
    center: Vec<f64>,
    /// Lift of the elements of the slender body [m^2/deg].
    body_lift: Vec<f64>,
}

/// What the page draws.
pub struct Drawing {
    panels: Vec<Panel>,
    strips: Vec<Strip>,
    /// Hinge lines of the right half (nested flap: leading edge).
    hinges: Vec<Vec<[f64; 2]>>,
    loads: Vec<Load>,
    coefficients: Option<AirplaneCoefficients>,
    body: Option<SlenderBody>,
}

/// State of the page.
#[derive(Default)]
pub struct State {
    /// The project of `drawing` or of the running computation.
    project: Option<Project>,
    drawing: Option<Drawing>,
    running: Option<Receiver<Option<Drawing>>>,
    /// Index of the shown load.
    pub load: usize,
    pub selected: Option<Selection>,
    /// Lift coefficient at the stall below the drawing.
    pub stall: stall_plot::State,
}

/// What was clicked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Selection {
    /// Strip of a surface.
    Strip(usize),
    /// Element of the slender body.
    Body(usize),
}

/// Area of an element of the slender body seen from above [m^2].
fn area_from_above_m2(element: &SlenderElement) -> f64 {
    2.0 * element.radius() * (element.x1 - element.x0)
}

fn surface_label(project: &Project, surface: Surface) -> &'static str {
    match surface {
        Surface::Wing => tr("Flügel"),
        Surface::TipFin => tr("Winglet"),
        Surface::Fin => tr("Seitenleitwerk"),
        Surface::Horizontal => {
            let tail = project.components.horizontal_tail.as_ref();
            tr(tail.map_or("", |t| t.role.label()))
        }
    }
}

/// Control surfaces of a part of the lattice.
fn controls(project: &Project, surface: Surface) -> &[ControlSurface] {
    let components = &project.components;
    match surface {
        Surface::Wing => &components.wing.control_surfaces,
        Surface::Horizontal => components
            .horizontal_tail
            .as_ref()
            .map_or(&[], |t| &t.control_surfaces),
        Surface::TipFin => components
            .wing_tip_fins()
            .map_or(&[], |(fin, _)| &fin.control_surfaces),
        Surface::Fin => components
            .vertical_tail
            .as_ref()
            .map_or(&[], |fin| &fin.control_surfaces),
    }
}

/// Lattice and loads of a project; None: degenerate.
fn compute(project: &Project) -> Option<Drawing> {
    let derived = project::derive::derive(project, NEUTRAL_POINT_FRACTION);
    let airplane = AirplaneLattice::new(project, &derived, 0.0, |s| s != Surface::Fin)?;
    let lattice = &airplane.lattice;
    let tip_y = derived.wing.global_y(derived.wing.half_span_m);
    let mut strips = Vec::new();
    let mut hinges = Vec::new();
    for part in &airplane.parts {
        for (k, &station) in part.strips.clone().zip(&part.stations) {
            let strip = &lattice.strips[k];
            strips.push(Strip {
                surface: part.surface,
                station_m: station,
                // a fin on the tip is folded out
                drawn_y_m: match part.surface {
                    Surface::TipFin => tip_y + station,
                    _ => strip.point(0.0)[1],
                },
                chord_m: strip.chord_m(),
                width_m: strip.width_m(),
            });
        }
        for control in controls(project, part.surface) {
            let mut line = Vec::new();
            for k in part.strips.clone() {
                let (strip, drawn) = (&lattice.strips[k], &strips[k]);
                if drawn.station_m <= control.y_start_m || drawn.station_m >= control.y_end_m {
                    continue;
                }
                for (edge, side) in [(&strip.a, -0.5), (&strip.b, 0.5)] {
                    let station = drawn.station_m + side * drawn.width_m;
                    let fraction = control.hinge_fraction(station, edge.chord_m);
                    let y = drawn_y(drawn, side, edge.leading_edge[1]);
                    line.push([edge.leading_edge[0] + fraction * edge.chord_m, y]);
                }
            }
            hinges.push(line);
        }
    }
    let panels = (0..lattice.boxes.len())
        .map(|k| {
            let strip = lattice.boxes[k].strip;
            let sides = [-0.5, 0.5, 0.5, -0.5];
            let corners = lattice.corners(k);
            Panel {
                corners: std::array::from_fn(|c| {
                    [
                        corners[c][0],
                        drawn_y(&strips[strip], sides[c], corners[c][1]),
                    ]
                }),
                strip,
            }
        })
        .collect();
    let load = |label: String, antisymmetric: bool, boxes: Vec<f64>| {
        let per_degree = 1f64.to_radians();
        let lift = lattice.strip_loads(&boxes);
        let moments = lattice.strip_moments(&boxes, 0.0);
        Load {
            label,
            antisymmetric,
            pressure: (0..lattice.boxes.len())
                .map(|k| boxes[k] * per_degree / lattice.area_m2(k))
                .collect(),
            chord_lift: (0..lift.len())
                .map(|k| lift[k] * per_degree / strips[k].width_m)
                .collect(),
            center: (0..lift.len())
                .map(|k| -moments[k] / lift[k] / strips[k].chord_m)
                .collect(),
            // antisymmetric flow pushes the body sideways only
            body_lift: boxes[lattice.boxes.len()..]
                .iter()
                .map(|f| if antisymmetric { 0.0 } else { f * per_degree })
                .collect(),
        }
    };
    let mut loads = vec![load(
        tr("Anstellwinkel").into(),
        false,
        airplane.incidence(),
    )];
    for part in &airplane.parts {
        for control in controls(project, part.surface) {
            loads.push(load(
                format!(
                    "{}: {}",
                    surface_label(project, part.surface),
                    control.label.as_ref().unwrap_or(&control.name)
                ),
                control.motion == SurfaceMotion::Antisymmetric,
                airplane.deflection(part.surface, control),
            ));
        }
    }
    Some(Drawing {
        coefficients: AirplaneCoefficients::new(project, &derived, 0.0),
        panels,
        strips,
        hinges,
        loads,
        body: lattice.body().cloned(),
    })
}

/// Span coordinate in the drawing of a point at `side` strip widths from
/// the middle; `global_y`: of the surfaces that are not folded out.
fn drawn_y(strip: &Strip, side: f64, global_y: f64) -> f64 {
    match strip.surface {
        Surface::TipFin => strip.drawn_y_m + side * strip.width_m,
        _ => global_y,
    }
}

impl State {
    /// Starts the computation when the project changed and takes its result.
    fn update(&mut self, project: &Project, window: Option<&egui::Context>) {
        if let Some(receiver) = &self.running {
            match receiver.try_recv() {
                Ok(drawing) => {
                    self.drawing = drawing;
                    self.running = None;
                }
                Err(TryRecvError::Disconnected) => {
                    self.drawing = None;
                    self.running = None;
                }
                Err(TryRecvError::Empty) => return,
            }
        }
        let same = self.project.as_ref().is_some_and(|p| {
            p.components == project.components && p.aerodynamics == project.aerodynamics
        });
        if same {
            return;
        }
        self.project = Some(project.clone());
        let project = project.clone();
        match background::run(window, move || compute(&project)) {
            Ok(receiver) => self.running = Some(receiver),
            Err(drawing) => self.drawing = drawing,
        }
    }
}

/// Colour of a value between -1 and 1: blue below, red above a neutral
/// grey.
fn colour(value: f64, dark: bool) -> Color32 {
    let neutral = if dark {
        [0x38, 0x38, 0x35]
    } else {
        [0xf0, 0xef, 0xec]
    };
    let pole = match (value < 0.0, dark) {
        (true, false) => [0x1c, 0x5c, 0xab],
        (true, true) => [0x39, 0x87, 0xe5],
        (false, false) => [0xc9, 0x2f, 0x2e],
        (false, true) => [0xe6, 0x67, 0x67],
    };
    let t = value.abs().min(1.0);
    let mix = |k: usize| {
        (f64::from(neutral[k]) + t * (f64::from(pole[k]) - f64::from(neutral[k]))).round() as u8
    };
    Color32::from_rgb(mix(0), mix(1), mix(2))
}

/// Largest value of the colour scale.
fn colour_limit(values: &[f64]) -> f64 {
    let mut sizes: Vec<f64> = values.iter().map(|v| v.abs()).collect();
    sizes.sort_by(f64::total_cmp);
    let index = (COLOUR_SHARE * sizes.len() as f64) as usize;
    sizes
        .get(index.min(sizes.len().saturating_sub(1)))
        .copied()
        .unwrap_or(0.0)
        .max(1e-9)
}

fn colour_bar(ui: &mut egui::Ui, limit: f64) {
    const SIZE_PX: egui::Vec2 = egui::vec2(200.0, 12.0);
    const STEPS: usize = 40;
    let dark = ui.visuals().dark_mode;
    ui.label(tr("Δcp je Grad:"));
    ui.label(format!("≤ −{limit:.3}"));
    let (rect, _) = ui.allocate_exact_size(SIZE_PX, egui::Sense::hover());
    let width = rect.width() / STEPS as f32;
    for k in 0..STEPS {
        let from = rect.min + egui::vec2(k as f32 * width, 0.0);
        ui.painter().rect_filled(
            egui::Rect::from_min_size(from, egui::vec2(width + 0.5, rect.height())),
            0.0,
            colour(2.0 * (k as f64 + 0.5) / STEPS as f64 - 1.0, dark),
        );
    }
    ui.label(format!("≥ +{limit:.3}"));
}

/// Values of the clicked strip and the numbers of panels of its surface.
fn selected(app: &mut MulabitApp, ui: &mut egui::Ui, project: &Project, index: usize) {
    let state = &app.aero_panels;
    let Some(drawing) = &state.drawing else {
        return;
    };
    let (Some(strip), Some(load)) = (drawing.strips.get(index), drawing.loads.get(state.load))
    else {
        return;
    };
    let surface = strip.surface;
    ui.strong(surface_label(project, surface));
    egui::Grid::new("aero_panels_strip")
        .striped(true)
        .show(ui, |ui| {
            let mut row = |name: &str, value: String| {
                ui.label(name);
                ui.monospace(value);
                ui.end_row();
            };
            row(tr("Streifen bei"), format!("{:.3} m", strip.station_m));
            row(tr("Profiltiefe"), format!("{:.3} m", strip.chord_m));
            row(
                tr("cl je Grad"),
                format!("{:.4}", load.chord_lift[index] / strip.chord_m),
            );
            row(
                tr("Lastangriff"),
                trf!(
                    "{:.1} % der Tiefe",
                    "{:.1} % chord",
                    100.0 * load.center[index]
                ),
            );
        });
    ui.add_space(8.0);
    let locked = app.project_locked().is_some();
    let panels = project.aerodynamics.lattice.unwrap_or_default();
    let mut edited = panels;
    ui.add_enabled_ui(!locked, |ui| {
        egui::Grid::new("aero_panels_numbers").show(ui, |ui| {
            let strips = match surface {
                Surface::Wing => &mut edited.wing_strips,
                Surface::Horizontal => &mut edited.horizontal_strips,
                Surface::TipFin | Surface::Fin => &mut edited.tip_fin_strips,
            };
            ui.label(tr("Streifen je Hälfte"));
            ui.add(egui::DragValue::new(strips).range(LatticePanels::STRIPS));
            ui.end_row();
            ui.label(tr("Reihen (alle Flächen)"));
            ui.add(egui::DragValue::new(&mut edited.chord_rows).range(LatticePanels::ROWS));
            ui.end_row();
        });
        if panels != LatticePanels::default() && ui.button(tr("Standard")).clicked() {
            edited = LatticePanels::default();
        }
    });
    if edited != panels {
        app.edit_project(Some("lattice".into()), |p| {
            let default = edited == LatticePanels::default();
            p.aerodynamics.lattice = (!default).then_some(edited);
            true
        });
    }
}

/// Outline of the interference tube with the limits of its elements, dashed.
fn draw_tube(
    painter: &egui::Painter,
    transform: &egui_plot::PlotTransform,
    body: &SlenderBody,
    color: Color32,
) {
    const DASH_PX: f32 = 5.0;
    const GAP_PX: f32 = 4.0;
    let dashed = |from: [f64; 2], to: [f64; 2], width: f32| {
        let ends = [from, to].map(|p| transform.position_from_point(&p.into()));
        painter.extend(egui::Shape::dashed_line(
            &ends,
            Stroke::new(width, color),
            DASH_PX,
            GAP_PX,
        ));
    };
    for e in &body.tube {
        let a = e.half_width_m;
        for side in [a, -a] {
            dashed([e.x0, side], [e.x1, side], 1.3);
        }
        for x in [e.x0, e.x1] {
            dashed([x, -a], [x, a], 0.6);
        }
    }
}

/// Values of the clicked element of the fuselage, its cross section and the
/// numbers of elements.
fn selected_body(app: &mut MulabitApp, ui: &mut egui::Ui, project: &Project, index: usize) {
    let state = &app.aero_panels;
    let Some(drawing) = &state.drawing else {
        return;
    };
    let (Some(body), Some(load)) = (&drawing.body, drawing.loads.get(state.load)) else {
        return;
    };
    let Some(element) = body.slender.get(index) else {
        return;
    };
    let middle = 0.5 * (element.x0 + element.x1);
    let tube = body.tube.iter().find(|e| middle >= e.x0 && middle <= e.x1);
    ui.strong(tr("Rumpf"));
    egui::Grid::new("aero_panels_body")
        .striped(true)
        .show(ui, |ui| {
            let mut row = |name: &str, value: String| {
                ui.label(name);
                ui.monospace(value);
                ui.end_row();
            };
            row(
                tr("Element x"),
                format!("{:.3} – {:.3} m", element.x0, element.x1),
            );
            row(tr("Breite"), format!("{:.3} m", 2.0 * element.radius()));
            let tube = tube.map_or("–".into(), |e| format!("{:.3} m", 2.0 * e.half_width_m));
            row(tr("Breite Interferenzrohr"), tube);
            row(tr("Höhe / Breite"), format!("{:.3}", body.height_to_width));
            row(tr("Achse z"), format!("{:.3} m", body.axis_z_m));
            row(
                tr("Auftrieb / q je Grad"),
                format!("{:+.4} m²", load.body_lift[index]),
            );
        });
    cross_section(ui, body, element, tube.map(|e| (e.half_width_m, e.section)));
    let points = body.skin_angles_rad.first().map_or(0, Vec::len) as u32;
    let (slender_count, tube_count) = (body.slender.len() as u32, body.tube.len() as u32);
    let input = project
        .aerodynamics
        .slender_body
        .clone()
        .unwrap_or_default();
    let mut edited = input.clone();
    let locked = app.project_locked().is_some();
    ui.add_enabled_ui(!locked, |ui| {
        egui::Grid::new("aero_panels_body_numbers").show(ui, |ui| {
            let mut number = |name, entered: bool, value: u32, range| {
                let mut new = value;
                ui.label(name);
                // entered stations or angles have their own number
                ui.add_enabled(!entered, egui::DragValue::new(&mut new).range(range));
                ui.end_row();
                (new != value).then_some(new)
            };
            if let Some(n) = number(
                tr("Rumpfelemente"),
                !input.slender_stations.is_empty(),
                slender_count,
                SlenderBodyInput::SLENDER_ELEMENTS,
            ) {
                edited.slender_elements = n;
            }
            if let Some(n) = number(
                tr("Interferenzelemente"),
                !input.tube_stations.is_empty(),
                tube_count,
                SlenderBodyInput::TUBE_ELEMENTS,
            ) {
                edited.tube_elements = Some(n);
            }
            if let Some(n) = number(
                tr("Punkte am Umfang"),
                !input.skin_angles_deg.is_empty(),
                points,
                SlenderBodyInput::SKIN_POINTS,
            ) {
                edited.skin_points = n;
            }
        });
        if input != SlenderBodyInput::default() && ui.button(tr("Standard")).clicked() {
            edited = SlenderBodyInput::default();
        }
    });
    if edited != input {
        edit_body(app, edited);
    }
}

fn edit_body(app: &mut MulabitApp, body: SlenderBodyInput) {
    app.edit_project(Some("slender_body".into()), |p| {
        let default = body == SlenderBodyInput::default();
        p.aerodynamics.slender_body = (!default).then_some(body);
        true
    });
}

/// Cross section at an element: ellipse of the body, tube (half width and
/// section) with the points at which the flow is asked.
fn cross_section(
    ui: &mut egui::Ui,
    body: &SlenderBody,
    element: &SlenderElement,
    tube: Option<(f64, usize)>,
) {
    const HEIGHT_PX: f32 = 190.0;
    const CORNERS: usize = 72;
    let at = |half_width: f64, angle: f64| {
        [
            half_width * angle.cos(),
            body.axis_z_m + half_width * body.height_to_width * angle.sin(),
        ]
    };
    let ellipse = |half_width: f64| -> Vec<[f64; 2]> {
        (0..=CORNERS)
            .map(|k| {
                at(
                    half_width,
                    k as f64 / CORNERS as f64 * std::f64::consts::TAU,
                )
            })
            .collect()
    };
    let (strong, weak) = (ui.visuals().text_color(), ui.visuals().weak_text_color());
    Plot::new("aero_panels_cross_section")
        .height(HEIGHT_PX)
        .data_aspect(1.0)
        .show_grid(false)
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .x_axis_label("y [m]")
        .y_axis_label("z [m]")
        .show(ui, |plot| {
            plot.line(
                Line::new(tr("Rumpf"), PlotPoints::new(ellipse(element.radius())))
                    .color(strong)
                    .width(2.0),
            );
            if let Some((half_width, section)) = tube {
                plot.line(
                    Line::new(tr("Interferenzrohr"), PlotPoints::new(ellipse(half_width)))
                        .color(weak)
                        .style(egui_plot::LineStyle::dashed_loose()),
                );
                let points = body.skin_angles_rad[section].iter();
                let points = points.map(|a| at(half_width, *a)).collect();
                plot.points(
                    Points::new(tr("Kontrollpunkte"), PlotPoints::new(points))
                        .color(weak)
                        .radius(2.5),
                );
            }
        });
    ui.weak(tr(
        "durchgezogen: Rumpf, gestrichelt: Interferenzrohr mit Kontrollpunkten",
    ));
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.heading(tr("Aero-Panels"));
    let Some(project) = app
        .project
        .as_ref()
        .map(|s| s.built.input_project().clone())
    else {
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    app.aero_panels
        .update(&project, app.background.window.as_ref());
    let dark = ui.visuals().dark_mode;
    if app.aero_panels.running.is_some() {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(tr("Gitter wird gerechnet …"));
        });
    }
    let Some(drawing) = &app.aero_panels.drawing else {
        if app.aero_panels.running.is_none() {
            ui.colored_label(
                super::status_critical(dark),
                tr("Für diese Geometrie gibt es kein Gitter."),
            );
        }
        return;
    };
    let count = drawing.loads.len();
    let mut shown = app.aero_panels.load.min(count - 1);
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("1° von"));
        egui::ComboBox::from_id_salt("aero_panels_load")
            .selected_text(&drawing.loads[shown].label)
            .show_ui(ui, |ui| {
                for (k, load) in drawing.loads.iter().enumerate() {
                    ui.selectable_value(&mut shown, k, &load.label);
                }
            });
        ui.separator();
        colour_bar(ui, colour_limit(&drawing.loads[shown].pressure));
        ui.separator();
        ui.label(trf!(
            "{} Panels je Hälfte",
            "{} panels per half",
            drawing.panels.len()
        ));
        if drawing.strips.iter().any(|s| s.surface == Surface::TipFin) {
            ui.separator();
            ui.weak(tr("Winglets ausgeklappt gezeichnet"));
        }
        if drawing.body.is_some() {
            ui.separator();
            ui.weak(tr("gestrichelt: Interferenzrohr"));
        }
    });
    app.aero_panels.load = shown;
    let index = app.aero_panels.selected.filter(|s| match s {
        Selection::Strip(k) => *k < drawing.strips.len(),
        Selection::Body(k) => drawing.body.as_ref().is_some_and(|b| *k < b.slender.len()),
    });
    let with_body = drawing.body.is_some();
    let coefficients = drawing.coefficients;
    egui::Panel::right("aero_panels_side")
        .resizable(true)
        .default_size(270.0)
        .show(ui, |ui| {
            if let Some(c) = coefficients {
                ui.strong(if with_body {
                    tr("Gitter mit Rumpf")
                } else {
                    tr("Gitter ohne Rumpf")
                });
                egui::Grid::new("aero_panels_coefficients").show(ui, |ui| {
                    let mut row = |name: &str, value: String| {
                        ui.label(name);
                        ui.monospace(value);
                        ui.end_row();
                    };
                    row(
                        tr("dCA/dα Flügel"),
                        format!("{:.3}", c.wing_lift_slope_per_rad),
                    );
                    if let Some(h) = c.horizontal {
                        let name = surface_label(&project, Surface::Horizontal);
                        row(
                            &format!("dCA/dα {name}"),
                            format!("{:.3}", h.lift_slope_per_rad),
                        );
                        row(tr("Ab-/Aufwindfaktor"), format!("{:.3}", h.wash_factor));
                    }
                    row(
                        tr("Neutralpunkt x"),
                        format!("{:.3} m", c.neutral_point_x_m),
                    );
                });
                ui.add_space(8.0);
            }
            if project.components.fuselage.is_some() {
                let mut body = project
                    .aerodynamics
                    .slender_body
                    .clone()
                    .unwrap_or_default();
                let locked = app.project_locked().is_some();
                let switch = egui::Checkbox::new(&mut body.active, tr("Rumpf im Gitter"));
                if ui.add_enabled(!locked, switch).changed() {
                    edit_body(app, body);
                }
                ui.add_space(8.0);
            }
            stall_plot::values(&app.aero_panels.stall, ui, &project);
            match index {
                Some(index) => {
                    match index {
                        Selection::Strip(k) => selected(app, ui, &project, k),
                        Selection::Body(k) => selected_body(app, ui, &project, k),
                    }
                    ui.add_space(8.0);
                    let aerodynamics = &project.aerodynamics;
                    let body = aerodynamics.slender_body.as_ref();
                    let valid = aerodynamics.lattice.is_none_or(|panels| panels.valid())
                        && body.is_none_or(SlenderBodyInput::counts_valid);
                    project_editor::command_bar(app, ui, valid);
                }
                None => {
                    ui.weak(tr(
                        "Auf eine Fläche oder den Rumpf klicken: Werte und Anzahl der Panels",
                    ));
                }
            }
        });
    let Some(drawing) = &app.aero_panels.drawing else {
        return;
    };
    let load = &drawing.loads[shown];
    let limit = colour_limit(&load.pressure);
    let mirror = if load.antisymmetric { -1.0 } else { 1.0 };
    let height = ui.available_height();
    let mut hits: Vec<Hit<Selection>> = drawing
        .panels
        .iter()
        .enumerate()
        .flat_map(|(k, panel)| {
            let strip = &drawing.strips[panel.strip];
            [1.0, -1.0].map(|side: f64| {
                let sign = if side < 0.0 { mirror } else { 1.0 };
                Hit::area(
                    Selection::Strip(panel.strip),
                    panel.corners.iter().map(|c| [c[0], side * c[1]]).collect(),
                    format!(
                        "{}, y = {:.3} m\nΔcp = {:+.4} / °",
                        surface_label(&project, strip.surface),
                        strip.station_m,
                        sign * load.pressure[k]
                    ),
                    None,
                )
            })
        })
        .collect();
    // outline and mean pressure difference of the elements of the body
    let body_elements: Vec<([[f64; 2]; 4], f64)> = drawing
        .body
        .iter()
        .flat_map(|b| &b.slender)
        .zip(&load.body_lift)
        .map(|(e, lift)| {
            let corners = [
                [e.x0, e.start_m],
                [e.x0, -e.start_m],
                [e.x1, -e.end_m],
                [e.x1, e.end_m],
            ];
            (corners, lift / area_from_above_m2(e).max(1e-9))
        })
        .collect();
    hits.extend(
        body_elements
            .iter()
            .enumerate()
            .map(|(k, (corners, value))| {
                Hit::area(
                    Selection::Body(k),
                    corners.to_vec(),
                    format!(
                        "{}, x = {:.3} m\nΔcp = {value:+.4} / °",
                        tr("Rumpf"),
                        0.5 * (corners[0][0] + corners[2][0]),
                    ),
                    None,
                )
            }),
    );
    let mut plot = Plot::new("aero_panels")
        .height(height * (1.0 - SPAN_PLOT_SHARE))
        .data_aspect(1.0)
        .show_grid(false)
        .show_x(false)
        .show_y(false)
        .x_axis_label("x [m]")
        .y_axis_label("y [m]");
    for [x, y] in drawing.panels.iter().flat_map(|p| p.corners) {
        plot = plot.include_x(x).include_y(y).include_y(-y);
    }
    for (corners, _) in &body_elements {
        plot = plot.include_x(corners[0][0]).include_x(corners[2][0]);
    }
    let response = plot.show(ui, |_| {});
    let painter = canvas::plot_painter(ui, &response);
    let grid = Stroke::new(0.5, ui.visuals().weak_text_color().gamma_multiply(0.6));
    let strong = ui.visuals().text_color();
    let select = super::select_color(ui);
    for ([a, b, c, d], value) in &body_elements {
        let fill = colour(value / limit, dark);
        canvas::fill_strip(&painter, &response.transform, &[*a, *d], &[*b, *c], fill);
        canvas::polyline(&painter, &response.transform, &[*a, *b, *c, *d, *a], grid);
    }
    for side in [1.0, -1.0] {
        let sign = if side < 0.0 { mirror } else { 1.0 };
        let at = |c: [f64; 2]| [c[0], side * c[1]];
        for (k, panel) in drawing.panels.iter().enumerate() {
            let [a, b, c, d] = panel.corners.map(at);
            let fill = colour(sign * load.pressure[k] / limit, dark);
            canvas::fill_strip(&painter, &response.transform, &[a, d], &[b, c], fill);
            canvas::polyline(&painter, &response.transform, &[a, b, c, d, a], grid);
        }
        for line in &drawing.hinges {
            let line: Vec<[f64; 2]> = line.iter().map(|c| at(*c)).collect();
            canvas::polyline(
                &painter,
                &response.transform,
                &line,
                Stroke::new(1.8, strong),
            );
        }
        for panel in &drawing.panels {
            if index == Some(Selection::Strip(panel.strip)) {
                let [a, b, c, d] = panel.corners.map(at);
                canvas::polyline(
                    &painter,
                    &response.transform,
                    &[a, b, c, d, a],
                    Stroke::new(1.5, select),
                );
            }
        }
    }
    if let Some(body) = &drawing.body {
        draw_tube(&painter, &response.transform, body, strong);
    }
    let chosen = match index {
        Some(Selection::Body(k)) => body_elements.get(k),
        _ => None,
    };
    if let Some(([a, b, c, d], _)) = chosen {
        canvas::polyline(
            &painter,
            &response.transform,
            &[*a, *b, *c, *d, *a],
            Stroke::new(2.0, select),
        );
    }
    let clicked = canvas::interact(&hits, &response, |_, _| {}).clicked;
    if clicked.is_some() {
        app.aero_panels.selected = clicked;
    }
    // ---- load across the span or lift coefficient at the stall
    let window = app.background.window.clone();
    let stall = &mut app.aero_panels.stall;
    stall_plot::controls(stall, ui, &project, window.as_ref());
    if stall.active {
        stall_plot::plot(stall, ui, &project);
        return;
    }
    let Some(drawing) = &app.aero_panels.drawing else {
        return;
    };
    let load = &drawing.loads[shown];
    let mut surfaces: Vec<Surface> = Vec::new();
    for strip in &drawing.strips {
        if !surfaces.contains(&strip.surface) {
            surfaces.push(strip.surface);
        }
    }
    Plot::new("aero_panels_span")
        .legend(Legend::default())
        .x_axis_label("y [m]")
        .y_axis_label(tr("cl · c je Grad [m]"))
        .include_y(0.0)
        .show(ui, |plot_ui| {
            for (k, &surface) in surfaces.iter().enumerate() {
                let own = || {
                    (0..drawing.strips.len()).filter(move |&i| drawing.strips[i].surface == surface)
                };
                let right = own().map(|i| [drawing.strips[i].drawn_y_m, load.chord_lift[i]]);
                let left =
                    own().map(|i| [-drawing.strips[i].drawn_y_m, mirror * load.chord_lift[i]]);
                let mut points: Vec<[f64; 2]> = right.chain(left).collect();
                points.sort_by(|a, b| a[0].total_cmp(&b[0]));
                // the fins of both tips are not one line, nor are the halves
                // beside a fuselage
                let halves = if surface == Surface::TipFin || drawing.body.is_some() {
                    let middle = points.len() / 2;
                    vec![points[..middle].to_vec(), points[middle..].to_vec()]
                } else {
                    vec![points]
                };
                for points in halves {
                    plot_ui.line(
                        Line::new(surface_label(&project, surface), PlotPoints::new(points))
                            .color(super::case_color(dark, [0, 2, 6][k.min(2)]))
                            .width(2.0),
                    );
                }
            }
        });
}
