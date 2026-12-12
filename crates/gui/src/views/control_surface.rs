//! Control-surface view (project): one surface of the wing, horizontal or
//! vertical tail as a beam on its supports ([`mulabit_core::project::control`]):
//! plan of the surface along its span with supports, actuator and mass
//! balance; shear force Q, bending moment M and torsion T of the selected
//! CS-23 load case; table of the load cases with hinge reactions and hinge
//! moment; control-system load (CS 23.395, 23.397), section stations with
//! their margin, and the point loads fed back to the parent.

use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use crate::units::{axis, to_display, Quantity};
use egui::RichText;
use egui_plot::{Line, LineStyle, MarkerShape, Plot, PlotPoints, Points, Polygon, VLine};
use mulabit_core::project::control::{self, SurfaceCaseResult, SurfaceResult};
use mulabit_core::project::regulation::cs23_controls::{ControlSystemRule, SurfaceKindCode};
use mulabit_core::project::{HorizontalSurfaceRole, ParentComponent, SupportKind};

/// Height of the plan drawing [points] (layout).
const PLAN_HEIGHT: f32 = 150.0;
/// Base of the logarithmic grid of the plots [-]: steps 1, 5, 25, ... give
/// labelled ticks on the short spans and small plot heights here.
const GRID_BASE: i64 = 5;
/// Free space right of the surface in the plan for the legend [fraction
/// of the surface span] (layout).
const PLAN_LEGEND_SPACE: f64 = 0.45;
/// Width of the right panel with the tables [points] (layout).
const PANEL_WIDTH: f32 = 560.0;

/// Surface kind in the display language.
pub fn kind_label(kind: SurfaceKindCode) -> &'static str {
    tr(kind.label())
}

/// Parent component in the display language.
pub fn parent_label(parent: ParentComponent) -> &'static str {
    tr(parent.label())
}

/// Parent label with the role of the horizontal surface: "Canard" for a
/// canard, "V-Leitwerk" for a V-tail (`components.horizontal_tail.role`).
pub fn parent_label_with_role(
    parent: ParentComponent,
    role: HorizontalSurfaceRole,
) -> &'static str {
    match parent {
        ParentComponent::HorizontalTail => tr(role.label()),
        _ => parent_label(parent),
    }
}

/// Navigation label of a surface with the role of the horizontal surface:
/// the elevator of a canard is "Höhenruder am Canard".
pub fn nav_label_with_role(surface: &SurfaceResult, role: HorizontalSurfaceRole) -> String {
    if surface.parent == ParentComponent::HorizontalTail && role.is_canard() {
        let kind = tr(role.control_surface_label());
        if surface.label == surface.kind.label() || surface.label.is_empty() {
            kind.to_string()
        } else {
            format!("{kind} „{}“", surface.label)
        }
    } else {
        nav_label(surface)
    }
}

/// Navigation label of a surface: kind and project label.
pub fn nav_label(surface: &SurfaceResult) -> String {
    if surface.label == surface.kind.label() || surface.label.is_empty() {
        kind_label(surface.kind).to_string()
    } else {
        format!("{} „{}“", kind_label(surface.kind), surface.label)
    }
}

fn rule_label(rule: ControlSystemRule) -> &'static str {
    match rule {
        ControlSystemRule::HingeMoment125 => tr("1,25 × größtes Rudermoment (CS 23.395(a))"),
        ControlSystemRule::PilotMaximum => {
            tr("begrenzt auf die größte Pilotenkraft (CS 23.395(a)(1), 23.397(b))")
        }
        ControlSystemRule::PilotMinimum => {
            tr("angehoben auf die kleinste Pilotenkraft (CS 23.397(b))")
        }
    }
}

/// Q, M, T plot of the selected case with the hinge and actuator lines.
fn diagram_plot(
    ui: &mut egui::Ui,
    surface: &SurfaceResult,
    case: &SurfaceCaseResult,
    title: String,
    value: impl Fn(&control::DiagramPoint) -> f64,
    color: egui::Color32,
    height: f32,
) {
    let weak = ui.visuals().weak_text_color();
    let points: Vec<[f64; 2]> = case.diagram.iter().map(|p| [p.y_m, value(p)]).collect();
    Plot::new(("control_surface_diagram", title.as_str()))
        .link_axis(egui::Id::unique("control_surface_diagrams"), [true, false])
        .link_cursor(egui::Id::unique("control_surface_diagrams"), [true, false])
        .x_grid_spacer(egui_plot::log_grid_spacer(GRID_BASE))
        .y_grid_spacer(egui_plot::log_grid_spacer(GRID_BASE))
        .height(height)
        .x_axis_label(tr("Spannweitenstation y [m]"))
        .y_axis_label(title.clone())
        .include_y(0.0)
        .show(ui, |plot_ui| {
            for &y in &surface.hinge_y_m {
                plot_ui.vline(
                    VLine::new(tr(surface.support.noun()), y)
                        .color(weak)
                        .width(1.0),
                );
            }
            plot_ui.vline(
                VLine::new(tr("Ruderantrieb"), surface.actuator_y_m)
                    .color(weak)
                    .style(LineStyle::dashed_dense())
                    .width(1.0),
            );
            plot_ui.line(
                Line::new(case.case.title.clone(), PlotPoints::new(points))
                    .color(color)
                    .width(1.8),
            );
        });
}

/// Slipstream of the selected flap case (CS 23.345(d)): power, thrust,
/// velocity and dynamic-pressure ratio, overlap.
fn slipstream_block(ui: &mut egui::Ui, surface: &SurfaceResult, selected: usize) {
    if surface.kind != SurfaceKindCode::Flap {
        return;
    }
    ui.add_space(6.0);
    ui.strong(tr("Schraubenstrahl (CS 23.345(d))"));
    if !surface.cases.iter().any(|c| c.case.slipstream.is_some()) {
        ui.weak(tr(
            "Kein Propeller angegeben (engine.propeller): Klappenfälle ohne Schraubenstrahl.",
        ));
        return;
    }
    let Some(region) = surface
        .cases
        .get(selected)
        .and_then(|c| c.case.slipstream.as_ref())
    else {
        ui.weak(tr("Gewählter Lastfall ohne Schraubenstrahl."));
        return;
    };
    ui.label(trf!(
        "P = {:.1} kW, η = {:.3}, T = {:.0} N",
        "P = {:.1} kW, η = {:.3}, T = {:.0} N",
        region.power_kw,
        region.efficiency,
        region.thrust_n
    ));
    ui.label(trf!(
        "V_s/V = {:.3} (Fernfeld {:.3}), q_s/q = {:.3}",
        "V_s/V = {:.3} (far wake {:.3}), q_s/q = {:.3}",
        region.velocity_ratio,
        region.far_wake_velocity_ratio,
        region.dynamic_pressure_ratio
    ));
    ui.label(trf!(
        "Strahlradius {:.3} m, {:.2} m hinter der Propellerebene, Achse z = {:.3} m",
        "Slipstream radius {:.3} m, {:.2} m behind the propeller disc, axis z = {:.3} m",
        region.radius_m,
        region.axial_distance_m,
        region.axis_z_m
    ));
    match region.overlap_m {
        Some([a, b]) => ui.label(trf!(
            "Überdeckung y = {:.3} … {:.3} m ({:.3} m)",
            "Overlap y = {:.3} … {:.3} m ({:.3} m)",
            a,
            b,
            b - a
        )),
        None => ui.label(tr("Überdeckung: keine (n. a.)")),
    };
}

/// Both axes of a ruddervator: deflection limits, combined travel and
/// limit pilot forces (nothing for other surfaces).
fn ruddervator_axes(
    ui: &mut egui::Ui,
    input: &mulabit_core::project::ControlSurface,
    surface: &SurfaceResult,
) {
    let Some(ruddervator) = &input.ruddervator else {
        return;
    };
    let system = surface.control_system.as_ref();
    let pilot = |forces: Option<(f64, f64)>| match forces {
        Some((max, min)) => format!("{max:.0} / {min:.0} N"),
        None => super::NOT_EVALUATED_TEXT.to_string(),
    };
    let elevator = &ruddervator.elevator_limits_deg;
    ui.horizontal_wrapped(|ui| {
        ui.label(trf!(
            "Höhenruderachse: {:.1}° ab / {:.1}° auf, Pilotenkraft {}",
            "elevator axis: {:.1}° down / {:.1}° up, pilot force {}",
            elevator.trailing_edge_down_deg,
            elevator.trailing_edge_up_deg,
            pilot(system.and_then(|s| s.pilot_forces_n))
        ));
        ui.separator();
        ui.label(trf!(
            "Seitenruderachse: ±{:.1}°, Pilotenkraft {}",
            "rudder axis: ±{:.1}°, pilot force {}",
            ruddervator.rudder_limit_deg,
            pilot(system.and_then(|s| s.rudder_pilot_forces_n))
        ));
        ui.separator();
        if let Some(combined) = &input.deflection_limits_deg {
            ui.label(trf!(
                "zusammen höchstens {:.1}° ab / {:.1}° auf",
                "combined at most {:.1}° down / {:.1}° up",
                combined.trailing_edge_down_deg,
                combined.trailing_edge_up_deg
            ));
        }
        ui.weak(tr(
            "Pilotenkräfte max / min nach CS 23.397(b); beide Achsen gleichzeitig und ungemindert (FAA AC 23-9, Abs. 5f)",
        ));
    });
}

/// Name of a station or support of the core ("Scharnier innen",
/// "Schiene 3", "max. Feldmoment") in the display language; the number of a
/// support is kept.
fn station_name(label: &str) -> String {
    match label.rsplit_once(' ') {
        Some((noun, number)) if number.parse::<usize>().is_ok() => {
            format!("{} {number}", tr(noun))
        }
        _ => tr(label).to_string(),
    }
}

/// Feedback location of the core ("hinge 1", ..., "actuator") in the
/// display language.
fn feedback_location(surface: &SurfaceResult, at: &str) -> String {
    let support = at
        .strip_prefix("hinge ")
        .and_then(|k| k.parse::<usize>().ok()?.checked_sub(1));
    match support {
        Some(k) => station_name(&surface.support_label(k)),
        None => tr("Ruderantrieb").to_string(),
    }
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui, index: usize) {
    let Some(state) = app.project.as_ref() else {
        ui.heading(tr("Ruder"));
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    let Some(surface) = state.built.surfaces.get(index) else {
        ui.heading(tr("Ruder"));
        ui.label(tr(
            "Keine Ruderlasten: das Projekt erzeugt keine Lastfälle nach Vorschrift oder das Ruder hat keine Lager.",
        ));
        return;
    };
    let project = &state.built.project;
    let derived = &state.built.derived;
    let dark = ui.visuals().dark_mode;
    let units = app.persistent.units;
    let speed = |v: f64| format!("{:.1}", to_display(units, Quantity::Velocity, v));
    let mut selected = app
        .view_state
        .control_surface_case
        .min(surface.cases.len().saturating_sub(1));
    let input = project
        .components
        .control_surface_lists()
        .into_iter()
        .find(|(parent, _)| *parent == surface.parent)
        .and_then(|(_, list)| list.get(surface.index));
    let frame = control::parent_frame(project, derived, surface.parent);
    let role = project.horizontal_surface_role();
    ui.horizontal_wrapped(|ui| {
        ui.heading(nav_label_with_role(surface, role));
        ui.label(trf!(
            "an {}, {}: y = {} m, Antrieb y = {:.3} m",
            "on {}, {}: y = {} m, actuator y = {:.3} m",
            parent_label_with_role(surface.parent, role),
            tr(surface.support.noun()),
            surface
                .hinge_y_m
                .iter()
                .map(|y| format!("{y:.3}"))
                .collect::<Vec<_>>()
                .join(" / "),
            surface.actuator_y_m
        ));
        if let Some(report) = &state.built.loads.report {
            ui.weak(&report.code);
        }
    });
    if let Some(system) = &surface.indeterminate {
        ui.weak(if system.parent_deformation {
            tr("Statisch unbestimmt gelagert: Biegung und Nachgiebigkeit des Mutterbauteils aus dem Stabmodell")
        } else {
            tr("Statisch unbestimmt gelagert: Mutterbauteil als starr angenommen")
        });
    }
    if let Some(input) = input {
        ruddervator_axes(ui, input, surface);
    }
    let warning = super::status_warning(dark);
    let critical = super::status_critical(dark);
    // ---- right panel: tables
    egui::Panel::right("control_surface_tables")
        .resizable(true)
        .default_size(PANEL_WIDTH)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.strong(trf!(
                    "Lastfälle ({}) – Lagerkräfte auf das Ruder, Rudermoment + = Hinterkante hoch",
                    "Load cases ({}) – hinge reactions on the surface, hinge moment + = trailing edge up",
                    surface.cases.len()
                ));
                egui::Grid::new("control_surface_cases")
                    .striped(true)
                    .show(ui, |ui| {
                        let supports = surface.hinge_y_m.len();
                        let moments = if surface.support == SupportKind::Track {
                            supports
                        } else {
                            0
                        };
                        for header in [
                            tr("Lastfall"),
                            "CS 23",
                            &axis(units, "V", Quantity::Velocity),
                            "δ [°]",
                            "c_n",
                            "N [N]",
                        ] {
                            ui.weak(header);
                        }
                        for k in 1..=supports {
                            ui.weak(format!("R{k} [N]"));
                        }
                        for k in 1..=moments {
                            ui.weak(format!("M{k} [N·m]"));
                        }
                        ui.weak("H [N·m]");
                        ui.end_row();
                        for (i, c) in surface.cases.iter().enumerate() {
                            let response = ui.selectable_label(i == selected, &c.case.title);
                            if app.view_state.scroll_to_selection && i == selected {
                                response.scroll_to_me(Some(egui::Align::Center));
                            }
                            if response.clicked() {
                                selected = i;
                            }
                            ui.monospace(&c.case.paragraph);
                            ui.monospace(if c.case.speed_kmh > 0.0 {
                                speed(c.case.speed_kmh)
                            } else {
                                "-".into()
                            });
                            ui.monospace(format!("{:+.1}", c.case.deflection_deg));
                            ui.monospace(format!("{:+.3}", c.case.normal_force_coefficient));
                            ui.monospace(format!("{:+.0}", c.air_load_n + c.inertia_n));
                            for r in &c.hinge_reactions_n {
                                ui.monospace(format!("{r:+.0}"));
                            }
                            for m in &c.track_moments_n_m {
                                ui.monospace(format!("{m:+.1}"));
                            }
                            ui.monospace(format!("{:+.1}", c.hinge_moment_n_m));
                            ui.end_row();
                        }
                    });
                ui.add_space(6.0);
                ui.strong(tr("Größtwerte"));
                for k in 0..surface.hinge_y_m.len() {
                    if let Some((r, case)) = surface.max_hinge_reaction(k) {
                        ui.label(trf!(
                            "{}: |R| = {:.0} N ({})",
                            "{}: |R| = {:.0} N ({})",
                            station_name(&surface.support_label(k)),
                            r.abs(),
                            case
                        ));
                    }
                }
                if let Some(system) = &surface.control_system {
                    ui.label(trf!(
                        "Rudermoment |H| = {:.1} N·m ({}); Steuerung: H = {:.1} N·m, {}",
                        "Hinge moment |H| = {:.1} N·m ({}); control system: H = {:.1} N·m, {}",
                        system.max_hinge_moment_n_m.abs(),
                        system.max_hinge_moment_case,
                        system.design_hinge_moment_n_m,
                        rule_label(system.rule)
                    ));
                    if let Some((max, min)) =
                        system.pilot_forces_n.filter(|_| surface.kind != SurfaceKindCode::Ruddervator)
                    {
                        ui.label(trf!(
                            "Pilotenkräfte CS 23.397(b): {:.0} / {:.0} N (max / min)",
                            "Pilot forces CS 23.397(b): {:.0} / {:.0} N (max / min)",
                            max,
                            min
                        ));
                    }
                    if let Some(force) = system.actuator_force_n {
                        ui.label(trf!(
                            "Antriebskraft am Ruderhorn: {:.0} N",
                            "Actuator force at the control horn: {:.0} N",
                            force
                        ));
                    }
                    if let Some(dual) = &system.dual_controls {
                        ui.label(trf!(
                            "Doppelsteuerung CS 23.399(a), Piloten gegeneinander: {:.0} N je Pilot ({:.1} N·m)",
                            "Dual controls CS 23.399(a), pilots in opposition: {:.0} N per pilot ({:.1} N·m)",
                            dual.opposing_pilot_force_n,
                            dual.opposing_hinge_moment_n_m
                        ));
                        ui.label(trf!(
                            "Doppelsteuerung CS 23.399(b), gleichsinnig: 2 × {:.0} N, H = {:.1} N·m",
                            "Dual controls CS 23.399(b), same direction: 2 × {:.0} N, H = {:.1} N·m",
                            dual.same_direction_pilot_force_n,
                            dual.same_direction_hinge_moment_n_m
                        ));
                        if let Some(force) = system.dual_actuator_force_n {
                            ui.label(trf!(
                                "Antriebskraft gleichsinnig: {:.0} N",
                                "Actuator force, same direction: {:.0} N",
                                force
                            ));
                        }
                    }
                }
                if let Some(balance) = surface.static_balance_pct {
                    ui.label(trf!(
                        "statischer Massenausgleich: {:.0} %",
                        "Static mass balance: {:.0} %",
                        balance
                    ));
                }
                slipstream_block(ui, surface, selected);
                ui.add_space(6.0);
                ui.strong(tr("Querschnittsnachweis (sichere Lasten, j nur in der Bewertung)"));
                if surface.stations.is_empty() {
                    ui.weak(tr("Keine Struktur angegeben: nur Lasten und Lagerkräfte."));
                } else {
                    let margin_kind = project.strength.margin;
                    let margin_name = match margin_kind {
                        mulabit_core::project::MarginSetting::Rf => "RF",
                        mulabit_core::project::MarginSetting::Mos => "MoS",
                    };
                    egui::Grid::new("control_surface_stations")
                        .striped(true)
                        .show(ui, |ui| {
                            for header in ["y [m]", tr("Stelle"), margin_name, tr("maßgebender Lastfall")] {
                                ui.weak(header);
                            }
                            ui.end_row();
                            for station in &surface.stations {
                                ui.monospace(format!("{:.3}", station.y_m));
                                ui.label(station_name(&station.reason));
                                match (station.margin, station.reserve_factor) {
                                    (Some(m), Some(rf)) => {
                                        let text = RichText::new(format!("{m:.3}")).monospace();
                                        if rf < 1.0 {
                                            ui.colored_label(critical, text);
                                        } else {
                                            ui.label(text);
                                        }
                                    }
                                    _ => {
                                        ui.colored_label(
                                            warning,
                                            station.error.clone().unwrap_or_else(|| "-".into()),
                                        );
                                    }
                                }
                                ui.label(station.governing_case.as_deref().unwrap_or("-"));
                                ui.end_row();
                            }
                        });
                }
                ui.add_space(6.0);
                ui.strong(trf!(
                    "Rückführung an {} (Punktlasten, nur berichtet: das Deck-Format hat keine Punktlastkarte)",
                    "Fed back to {} (point loads, reported only: the deck format has no point-load card)",
                    parent_label_with_role(surface.parent, role)
                ));
                if let Some(case) = surface.cases.get(selected) {
                    egui::Grid::new("control_surface_feedback")
                        .striped(true)
                        .show(ui, |ui| {
                            for header in [tr("Stelle"), "y [m]", "x, y, z [m]", "F [N]", tr("Antrieb"), "T [N·m]"] {
                                ui.weak(header);
                            }
                            ui.end_row();
                            for load in surface.feedback.iter().filter(|l| l.case == case.case.title) {
                                ui.label(feedback_location(surface, &load.at));
                                ui.monospace(format!("{:.3}", load.y_m));
                                ui.monospace(format!(
                                    "{:.3}, {:.3}, {:.3}",
                                    load.global_m[0], load.global_m[1], load.global_m[2]
                                ));
                                ui.monospace(format!("{:+.0}", load.normal_force_n));
                                let moment = load.actuator_moment_n_m.or(load.track_moment_n_m);
                                ui.monospace(match (load.actuator_force_n, moment) {
                                    (Some(f), _) => format!("{f:+.0} N"),
                                    (None, Some(m)) => format!("{m:+.1} N·m"),
                                    _ => "-".into(),
                                });
                                ui.monospace(
                                    load.parent_torsion_n_m.map_or("-".into(), |t| format!("{t:+.1}")),
                                );
                                ui.end_row();
                            }
                        });
                }
            });
        });
    app.view_state.scroll_to_selection = false;
    // ---- plan of the surface along its span
    let Some(case) = surface.cases.get(selected) else {
        ui.label(tr("Keine Lastfälle."));
        return;
    };
    let color = super::case_color(dark, 0);
    let text = ui.visuals().text_color();
    if let (Some(input), Some(frame)) = (input, frame) {
        let samples = 24;
        let ys: Vec<f64> = (0..=samples)
            .map(|i| {
                input.y_start_m + (input.y_end_m - input.y_start_m) * i as f64 / samples as f64
            })
            .collect();
        // chordwise coordinate from the hinge line aft [m]
        let mut ring: Vec<[f64; 2]> = ys.iter().map(|&y| [y, 0.0]).collect();
        ring.extend(ys.iter().rev().map(|&y| {
            [
                y,
                -input.chord_ratio(y, frame.chord_at(y)) * frame.chord_at(y),
            ]
        }));
        let marker = |y: f64| vec![[y, 0.0]];
        Plot::new("control_surface_plan")
            .height(PLAN_HEIGHT)
            .x_grid_spacer(egui_plot::log_grid_spacer(GRID_BASE))
            .y_grid_spacer(egui_plot::log_grid_spacer(GRID_BASE))
            .x_axis_label(tr("Spannweitenstation y [m]"))
            .y_axis_label(tr("ab Drehachse [m]"))
            .legend(egui_plot::Legend::default().position(egui_plot::Corner::RightBottom))
            // free space right of the surface for the legend
            .include_x(input.y_end_m + PLAN_LEGEND_SPACE * (input.y_end_m - input.y_start_m))
            .include_y(0.1 * frame.chord_at(input.y_start_m))
            .show(ui, |plot_ui| {
                plot_ui.polygon(
                    Polygon::new(nav_label_with_role(surface, role), PlotPoints::new(ring))
                        .fill_color(color.gamma_multiply(0.25))
                        .stroke(egui::Stroke::new(1.5, color)),
                );
                plot_ui.points(
                    Points::new(
                        tr(surface.support.noun()),
                        PlotPoints::new(surface.hinge_y_m.iter().map(|&y| [y, 0.0]).collect()),
                    )
                    .shape(MarkerShape::Diamond)
                    .radius(6.0)
                    .color(text),
                );
                plot_ui.points(
                    Points::new(
                        tr("Ruderantrieb"),
                        PlotPoints::new(marker(surface.actuator_y_m)),
                    )
                    .shape(MarkerShape::Square)
                    .radius(5.0)
                    .filled(false)
                    .color(warning),
                );
                if let Some([a, b]) = case.case.slipstream.as_ref().and_then(|s| s.overlap_m) {
                    // flap area inside the slipstream
                    let ys: Vec<f64> = (0..=samples)
                        .map(|i| a + (b - a) * i as f64 / samples as f64)
                        .collect();
                    let mut region: Vec<[f64; 2]> = ys.iter().map(|&y| [y, 0.0]).collect();
                    region.extend(ys.iter().rev().map(|&y| {
                        [
                            y,
                            -input.chord_ratio(y, frame.chord_at(y)) * frame.chord_at(y),
                        ]
                    }));
                    let slip = super::case_color(dark, 4);
                    plot_ui.polygon(
                        Polygon::new(tr("Schraubenstrahl"), PlotPoints::new(region))
                            .fill_color(slip.gamma_multiply(0.35))
                            .stroke(egui::Stroke::new(1.0, slip)),
                    );
                }
                if let Some(balance) = &input.mass_balance {
                    plot_ui.points(
                        Points::new(
                            tr("Massenausgleich"),
                            PlotPoints::new(vec![[balance.y_m, balance.ahead_of_hinge_m]]),
                        )
                        .shape(MarkerShape::Circle)
                        .radius(5.0)
                        .color(super::case_color(dark, 3)),
                    );
                }
            });
    }
    // ---- Q, M, T of the selected case
    ui.strong(trf!(
        "Schnittlasten: {} ({})",
        "Section loads: {} ({})",
        case.case.title,
        case.case.paragraph
    ));
    let height = ((ui.available_height() - 3.0 * 8.0) / 3.0).max(80.0);
    diagram_plot(
        ui,
        surface,
        case,
        "Q [N]".into(),
        |p| p.shear_n,
        super::case_color(dark, 0),
        height,
    );
    diagram_plot(
        ui,
        surface,
        case,
        "M [N·m]".into(),
        |p| p.bending_n_m,
        super::case_color(dark, 1),
        height,
    );
    diagram_plot(
        ui,
        surface,
        case,
        "T [N·m]".into(),
        |p| p.torsion_n_m,
        super::case_color(dark, 2),
        height,
    );
    app.view_state.control_surface_case = selected;
}
