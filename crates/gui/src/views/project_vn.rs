//! Project V-n diagram per mass case: manoeuvring envelope, flap envelope,
//! gust lines and the combined envelope of the regulation generator
//! (CS 23.333, data from the core:
//! [`mulabit_core::project::regulation::envelope`]), the load cases of all
//! components as points coloured by component; points outside the
//! envelope and envelope corners without a load case are listed as hints.
//! Explicit load cases: points only (no regulation input, no envelope).

use super::canvas::{self, Hit};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use crate::units::{axis, to_display, Quantity};
use egui::RichText;
use egui_plot::{
    HLine, Legend, Line, LineStyle, MarkerShape, Plot, PlotPoint, PlotPoints, Points, Text,
};
use mulabit_core::project::build::ComponentKind;
use mulabit_core::project::regulation::envelope::{StallBasis, VnEnvelope};
use mulabit_core::project::table_edit::{self, Table};
use mulabit_core::project::{HorizontalSurfaceRole, LoadSource, Project};

/// Width of the panel with envelope, hints and load cases [px].
const TAB_WIDTH_PX: f32 = 420.0;
/// Least width of the page for the diagram and this panel side by side [px];
/// with the input tables open there is less in a window of 1440 px.
const SIDE_BY_SIDE_WIDTH_PX: f32 = 2.0 * TAB_WIDTH_PX;
/// Share of the page height for the panel below the diagram [-].
const TAB_HEIGHT_SHARE: f32 = 0.45;

/// Component labels of the generator report (German, as in the core) with
/// their color index of [`super::case_color`] (the colors of the
/// three-view: wing, horizontal tail, vertical tail, fuselage).
fn component_color_index(component: &str) -> usize {
    if component == ComponentKind::Wing.label() {
        0
    } else if [
        HorizontalSurfaceRole::Tail,
        HorizontalSurfaceRole::Canard,
        HorizontalSurfaceRole::VTail,
    ]
    .iter()
    .any(|role| role.label() == component)
    {
        2
    } else if component.starts_with(ComponentKind::FuselageSegment.label()) {
        1
    } else {
        6
    }
}

/// Component label in the display language ("Rumpf <segment>" keeps the
/// segment name).
fn component_label(component: &str) -> String {
    let fuselage = ComponentKind::FuselageSegment.label();
    match component.strip_prefix(fuselage) {
        Some(segment) if !segment.is_empty() => format!("{}{segment}", tr(fuselage)),
        _ => tr(component).to_string(),
    }
}

/// Envelope lines in display units.
fn display_line(points: &[[f64; 2]], speed: impl Fn(f64) -> f64) -> Vec<[f64; 2]> {
    points.iter().map(|p| [speed(p[0]), p[1]]).collect()
}

/// Envelope data and hints (right panel).
fn envelope_table(ui: &mut egui::Ui, envelope: &VnEnvelope, speed: &dyn Fn(f64) -> String) {
    ui.strong(tr("Hüllkurve (CS 23.333)"));
    egui::Grid::new("project_vn_envelope")
        .striped(true)
        .show(ui, |ui| {
            let mut row = |name: &str, value: String| {
                ui.label(name);
                ui.monospace(value);
                ui.end_row();
            };
            let assumed = |basis: StallBasis| basis == StallBasis::AssumedFromVa;
            row(
                "VS",
                if assumed(envelope.stall_basis) {
                    trf!(
                        "{} (= VA/√n_max angenommen)",
                        "{} (= VA/√n_max assumed)",
                        speed(envelope.stall_speed_kmh)
                    )
                } else {
                    trf!(
                        "{} (aus CA_max)",
                        "{} (from CL_max)",
                        speed(envelope.stall_speed_kmh)
                    )
                },
            );
            row(
                "VS_neg",
                if assumed(envelope.negative_stall_basis) {
                    trf!(
                        "{} (= VS angenommen)",
                        "{} (= VS assumed)",
                        speed(envelope.negative_stall_speed_kmh)
                    )
                } else {
                    trf!(
                        "{} (aus CA_min)",
                        "{} (from CL_min)",
                        speed(envelope.negative_stall_speed_kmh)
                    )
                },
            );
            if envelope.vf_kmh.is_some() {
                row(
                    "VSF",
                    if assumed(envelope.flaps_stall_basis) {
                        trf!(
                            "{} (= VS angenommen)",
                            "{} (= VS assumed)",
                            speed(envelope.stall_speed_flaps_kmh)
                        )
                    } else {
                        trf!(
                            "{} (aus CA_max Klappen)",
                            "{} (from CL_max flaps)",
                            speed(envelope.stall_speed_flaps_kmh)
                        )
                    },
                );
            }
            row("VA", speed(envelope.va_kmh));
            row("VC", speed(envelope.vc_kmh));
            row("VD", speed(envelope.vd_kmh));
            row("VG", speed(envelope.vg_kmh));
            if let (Some(vf), Some(nf)) = (envelope.vf_kmh, envelope.n_flaps) {
                row("VF", format!("{}  n = {nf:+.2}", speed(vf)));
            }
            row(
                "n",
                format!("{:+.2} / {:+.2}", envelope.n_positive, envelope.n_negative),
            );
            for gust in &envelope.gusts {
                row(
                    &trf!("Böe {}", "Gust {}", gust.speed_name),
                    format!(
                        "U = {:.2} m/s  Δn = ±{:.3}",
                        gust.gust_m_per_s, gust.increment
                    ),
                );
            }
        });
}

/// The input tables of the page. The entered load cases stand only where they
/// are read or still there, the input of the load generator only where it is
/// used or already entered: changing the source creates it.
fn tables(project: &Project) -> Vec<Table> {
    let load_cases = &project.load_cases;
    let generated = load_cases.source == LoadSource::Regulation;
    let mut tables = vec![Table::LoadSource, Table::Speeds, Table::LoadFactors];
    if generated || load_cases.regulation.is_some() {
        tables.extend([
            Table::Regulation,
            Table::Engine,
            Table::Propeller,
            Table::NoseGear,
            Table::ConcentratedMasses,
        ]);
    }
    let cases = [Table::WingCases, Table::TailCases, Table::FuselageCases];
    let shown = |table: &Table| !generated || !table_edit::rows(project, *table).is_empty();
    tables.extend(cases.into_iter().filter(shown));
    tables
}

/// The page: with "Bearbeiten" the input tables beside the diagram.
pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(state) = app.project.as_ref() else {
        ui.heading(tr("V-n-Diagramm"));
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    let view = &mut app.view_state;
    view.project_vn_mass = view.project_vn_mass.min(state.vn.len().saturating_sub(1));
    ui.horizontal_wrapped(|ui| {
        ui.heading(tr("V-n-Diagramm"));
        ui.toggle_value(&mut view.project_vn_edit, tr("Bearbeiten"));
        if !state.vn.is_empty() {
            ui.label(tr("Massenfall:"));
        }
        for (i, diagram) in state.vn.iter().enumerate() {
            let own = i == view.project_vn_mass;
            if ui.selectable_label(own, &diagram.mass_case).clicked() && !own {
                view.project_vn_mass = i;
                view.project_vn_selection = None;
            }
        }
        if let Some(report) = &state.built.loads.report {
            ui.weak(&report.code);
        }
    });
    if view.project_vn_edit {
        let tables = tables(state.built.input_project());
        super::record_table::show_beside(app, ui, "project_vn_editor", &tables, results);
    } else {
        results(app, ui);
    }
}

fn results(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(state) = app.project.as_ref() else {
        return;
    };
    let dark = ui.visuals().dark_mode;
    let units = app.persistent.units;
    let mut selection = app.view_state.project_vn_selection;
    let Some(diagram) = state.vn.get(app.view_state.project_vn_mass) else {
        ui.label(tr("Keine Massenfälle im Projekt."));
        return;
    };
    let speed_value = |v: f64| to_display(units, Quantity::Velocity, v);
    let speed_text = |v: f64| {
        format!(
            "{:.1} {}",
            speed_value(v),
            crate::units::label(units, Quantity::Velocity)
        )
    };
    let warning = super::status_warning(dark);
    // ---- right panel: envelope, hints, load cases
    // below the diagram if there is no room beside it
    let size = ui.available_size();
    let below = size.x < SIDE_BY_SIDE_WIDTH_PX;
    let panel = if below {
        egui::Panel::bottom("project_vn_tab_below").default_size(TAB_HEIGHT_SHARE * size.y)
    } else {
        egui::Panel::right("project_vn_tab").default_size(TAB_WIDTH_PX)
    };
    panel.resizable(true).show(ui, |ui| {
        egui::ScrollArea::vertical().show(ui, |ui| {
            match &diagram.envelope {
                Some(envelope) => envelope_table(ui, envelope, &speed_text),
                None => {
                    ui.weak(tr(
                        "Explizite Lastfälle: keine Vorschrift angegeben, keine Hüllkurve.",
                    ));
                }
            }
            let outside: Vec<_> = diagram.points.iter().filter(|p| p.outside).collect();
            if diagram.envelope.is_some() {
                ui.add_space(6.0);
                ui.strong(tr("Hinweise"));
                if outside.is_empty() && diagram.uncovered_corners.is_empty() {
                    ui.label(tr("Alle Lastfälle in der Hüllkurve, alle Ecken belegt."));
                }
                for point in &outside {
                    ui.colored_label(
                        warning,
                        trf!(
                            "außerhalb: {} {} (V = {}, n = {:+.2})",
                            "outside: {} {} (V = {}, n = {:+.2})",
                            component_label(&point.component),
                            point.title,
                            speed_text(point.speed_kmh),
                            point.load_factor
                        ),
                    );
                }
                for corner in &diagram.uncovered_corners {
                    ui.colored_label(
                        warning,
                        trf!(
                            "Ecke {} ohne Lastfall (V = {}, n = {:+.2})",
                            "corner {} without a load case (V = {}, n = {:+.2})",
                            corner.label,
                            speed_text(corner.speed_kmh),
                            corner.load_factor
                        ),
                    );
                }
            }
            ui.add_space(6.0);
            ui.strong(trf!(
                "Lastfälle ({})",
                "Load cases ({})",
                diagram.points.len()
            ));
            egui::Grid::new("project_vn_cases")
                .striped(true)
                .show(ui, |ui| {
                    for header in [
                        tr("Bauteil"),
                        tr("Lastfall"),
                        "n",
                        &axis(units, "V", Quantity::Velocity),
                    ] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (i, point) in diagram.points.iter().enumerate() {
                        let color =
                            super::case_color(dark, component_color_index(&point.component));
                        ui.colored_label(color, component_label(&point.component));
                        let mut title = RichText::new(&point.title);
                        if point.outside {
                            title = title.color(warning);
                        }
                        let response = ui.selectable_label(selection == Some(i), title);
                        if app.view_state.scroll_to_selection && selection == Some(i) {
                            response.scroll_to_me(Some(egui::Align::Center));
                        }
                        if response.clicked() {
                            selection = Some(i);
                        }
                        ui.monospace(format!("{:+.2}", point.load_factor));
                        ui.monospace(format!("{:.1}", speed_value(point.speed_kmh)));
                        ui.end_row();
                    }
                });
        });
    });
    app.view_state.scroll_to_selection = false;
    // ---- plot
    let hits: Vec<Hit<usize>> = diagram
        .points
        .iter()
        .enumerate()
        .map(|(i, point)| {
            Hit::line(
                i,
                vec![[speed_value(point.speed_kmh), point.load_factor]],
                format!(
                    "{}: {}\nn = {:+.3}, V = {}{}",
                    component_label(&point.component),
                    point.title,
                    point.load_factor,
                    speed_text(point.speed_kmh),
                    if point.outside {
                        tr("\naußerhalb der Hüllkurve")
                    } else {
                        ""
                    }
                ),
                None,
            )
        })
        .collect();
    let text_color = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let color_maneuver = super::case_color(dark, 0);
    let color_gust = super::case_color(dark, 3);
    let color_flaps = super::case_color(dark, 4);
    // the smaller diagram has less room for the legend
    let legend_text = match below {
        true => egui::TextStyle::Small,
        false => egui::TextStyle::Body,
    };
    let legend = Legend::default().text_style(legend_text);
    let response = Plot::new("project_vn")
        .legend(legend.position(egui_plot::Corner::LeftBottom))
        .show_x(false)
        .show_y(false)
        .x_axis_label(axis(units, "V", Quantity::Velocity))
        .y_axis_label("n")
        .include_x(0.0)
        .include_y(0.0)
        .show(ui, |plot_ui| {
            plot_ui.hline(HLine::new("n = 0", 0.0).color(weak).width(1.0));
            if let Some(envelope) = &diagram.envelope {
                plot_ui.line(
                    Line::new(
                        tr("Hüllkurve kombiniert"),
                        PlotPoints::new(display_line(&envelope.combined, speed_value)),
                    )
                    // broad band under the thin envelope lines
                    .color(text_color.gamma_multiply(0.3))
                    .width(6.0),
                );
                plot_ui.line(
                    Line::new(
                        tr("Manöver (CS 23.333(b))"),
                        PlotPoints::new(display_line(&envelope.maneuver, speed_value)),
                    )
                    .color(color_maneuver)
                    .width(1.5),
                );
                if !envelope.flaps.is_empty() {
                    plot_ui.line(
                        Line::new(
                            tr("Klappen (CS 23.345)"),
                            PlotPoints::new(display_line(&envelope.flaps, speed_value)),
                        )
                        .color(color_flaps)
                        .style(LineStyle::dashed_dense())
                        .width(1.5),
                    );
                }
                for gust in &envelope.gusts {
                    for sign in [1.0, -1.0] {
                        let end = [gust.speed_kmh, 1.0 + sign * gust.increment];
                        plot_ui.line(
                            Line::new(
                                tr("Böenlinien (CS 23.333(c))"),
                                PlotPoints::new(display_line(&[[0.0, 1.0], end], speed_value)),
                            )
                            .color(color_gust)
                            .style(LineStyle::dotted_dense())
                            .width(1.2),
                        );
                        plot_ui.text(
                            Text::new(
                                "",
                                PlotPoint::new(speed_value(end[0]), end[1]),
                                RichText::new(format!(
                                    " {}{}",
                                    gust.speed_name,
                                    if sign > 0.0 { "+" } else { "−" }
                                ))
                                .small(),
                            )
                            .color(color_gust)
                            .anchor(egui::Align2::LEFT_CENTER),
                        );
                    }
                }
                for corner in &envelope.corners {
                    let uncovered = diagram.uncovered_corners.contains(corner);
                    let at = PlotPoint::new(speed_value(corner.speed_kmh), corner.load_factor);
                    plot_ui.points(
                        Points::new(
                            if uncovered {
                                tr("Ecke ohne Lastfall")
                            } else {
                                tr("Ecke")
                            },
                            PlotPoints::new(vec![[at.x, at.y]]),
                        )
                        .shape(MarkerShape::Square)
                        .radius(if uncovered { 6.0 } else { 3.0 })
                        .filled(!uncovered)
                        .color(if uncovered { warning } else { weak })
                        .allow_hover(false),
                    );
                    plot_ui.text(
                        Text::new("", at, RichText::new(format!("{} ", corner.label)).small())
                            .color(if uncovered { warning } else { weak })
                            .anchor(egui::Align2::RIGHT_BOTTOM),
                    );
                }
            }
            for (i, point) in diagram.points.iter().enumerate() {
                let color = super::case_color(dark, component_color_index(&point.component));
                plot_ui.points(
                    Points::new(
                        if point.outside {
                            tr("außerhalb der Hüllkurve").to_string()
                        } else {
                            component_label(&point.component)
                        },
                        PlotPoints::new(vec![[speed_value(point.speed_kmh), point.load_factor]]),
                    )
                    .shape(if point.outside {
                        MarkerShape::Cross
                    } else {
                        MarkerShape::Circle
                    })
                    .radius(if selection == Some(i) { 7.0 } else { 4.5 })
                    .filled(true)
                    .color(if point.outside { warning } else { color })
                    .allow_hover(false),
                );
            }
        });
    if let Some(point) = selection.and_then(|i| diagram.points.get(i)) {
        let screen_pos = response.transform.position_from_point(&PlotPoint::new(
            speed_value(point.speed_kmh),
            point.load_factor,
        ));
        canvas::plot_painter(ui, &response).circle_stroke(
            screen_pos,
            10.0,
            egui::Stroke::new(2.0, super::select_color(ui)),
        );
    }
    let interaction = canvas::interact(&hits, &response, |_, _| {});
    if let Some(key) = interaction.clicked {
        selection = Some(key);
        app.view_state.scroll_to_selection = true;
    }
    app.view_state.project_vn_selection = selection;
}
