//! Load cases (V-n): every computed load case as a point (V, n); with an
//! LFS card the characteristic speeds of the envelope (VS, VA, VF, VD) as
//! vertical lines, otherwise only the load factors of the cases as a frame.
//! Case list next to it (click synchronized, double click -> LAST line).

use super::canvas::{self, Hit};
use crate::app::MulabitApp;
use crate::compute::CaseView;
use crate::i18n::tr;
use crate::trf;
use crate::units::{axis, to_display, Quantity};
use egui_plot::{HLine, Legend, LineStyle, MarkerShape, Plot, PlotPoints, Points, VLine};

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let dark = ui.visuals().dark_mode;
    let units = app.persistent.units;
    let cases: Vec<_> = app
        .cases
        .iter()
        .filter(|c| c.speed_kmh > 0.0)
        .cloned()
        .collect();
    if cases.is_empty() {
        ui.heading(tr("Lastfälle (V-n)"));
        ui.label(tr(
            "Keine gerechneten Lastfälle mit V > 0 (LAST-Karten, Rechnung).",
        ));
        return;
    }
    let mut jump = None;
    egui::Panel::right("vn_tab")
        .resizable(true)
        .default_size(420.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                egui::Grid::new("vn_grid").striped(true).show(ui, |ui| {
                    for header in [
                        tr("Nr"),
                        tr("Titel"),
                        "n",
                        &axis(units, "V", Quantity::Velocity),
                        "CA",
                        "m kg",
                        tr("Ball."),
                    ] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for case in &cases {
                        let color_index = case.number - 1;
                        let selected = app.view_state.vn_selection == Some(case.number);
                        let response = ui.selectable_label(
                            selected,
                            egui::RichText::new(format!("{:2}", case.number))
                                .color(super::case_color(dark, color_index)),
                        );
                        if selected && app.view_state.scroll_to_selection {
                            response.scroll_to_me(Some(egui::Align::Center));
                        }
                        if response.clicked() {
                            app.view_state.vn_selection = Some(case.number);
                        }
                        if response.double_clicked() && case.line > 0 {
                            jump = Some(case.line - 1);
                        }
                        ui.label(&case.title);
                        ui.monospace(format!("{:6.2}", case.load_factor));
                        ui.monospace(format!(
                            "{:7.1}",
                            to_display(units, Quantity::Velocity, case.speed_kmh)
                        ));
                        ui.monospace(format!("{:.3}", case.lift_coefficient));
                        ui.monospace(format!("{:.0}", case.mass_kg));
                        ui.monospace(if case.ballast_kg > 0.0 {
                            format!("{:.0}", case.ballast_kg)
                        } else {
                            String::new()
                        });
                        ui.end_row();
                    }
                });
                if let Some((line, envelope)) = app.lfs_envelopes.last() {
                    ui.add_space(6.0);
                    ui.strong(trf!("LFS-Hüllkurve (Zeile {line})", "LFS envelope (line {line})"));
                    let speed =
                        |v_kmh: f64| format!("{:.1}", to_display(units, Quantity::Velocity, v_kmh));
                    ui.label(format!(
                        "VS {}  VA {}  VF {}  VD {}",
                        speed(envelope.v_s_kmh),
                        speed(envelope.v_a_kmh),
                        speed(envelope.v_f_kmh),
                        speed(envelope.v_d_kmh)
                    ));
                    ui.label(trf!(
                        "Böen-n: {}",
                        "Gust n: {}",
                        envelope.gust_load_factors[1..]
                            .iter()
                            .map(|x| format!("{x:.2}"))
                            .collect::<Vec<_>>()
                            .join("  ")
                    ));
                } else {
                    ui.add_space(6.0);
                    ui.weak(tr("Keine LFS-Karte: Hüllkurve nicht verfügbar, Rahmen aus n_max/n_min der Fälle."));
                }
            });
        });
    app.view_state.scroll_to_selection = false;
    let vn_point = |case: &CaseView| {
        [
            to_display(units, Quantity::Velocity, case.speed_kmh),
            case.load_factor,
        ]
    };
    let hits: Vec<Hit<usize>> = cases
        .iter()
        .map(|case| {
            Hit::line(
                case.number,
                vec![vn_point(case)],
                format!(
                    "{}. {}\nn = {:.3}, V = {:.1} {}, CA = {:.3}, m = {:.0} kg",
                    case.number,
                    case.title,
                    case.load_factor,
                    to_display(units, Quantity::Velocity, case.speed_kmh),
                    crate::units::label(units, Quantity::Velocity),
                    case.lift_coefficient,
                    case.mass_kg
                ),
                (case.line > 0).then(|| case.line - 1),
            )
        })
        .collect();
    let n_max = cases
        .iter()
        .map(|c| c.load_factor)
        .fold(f64::NEG_INFINITY, f64::max);
    let n_min = cases
        .iter()
        .map(|c| c.load_factor)
        .fold(f64::INFINITY, f64::min);
    let weak = ui.visuals().weak_text_color();
    let response = Plot::new("vn")
        .legend(Legend::default().position(egui_plot::Corner::LeftBottom))
        .show_x(false)
        .show_y(false)
        .x_axis_label(axis(units, "V", Quantity::Velocity))
        .y_axis_label("n")
        .include_x(0.0)
        .include_y(0.0)
        .show(ui, |plot_ui| {
            plot_ui.hline(HLine::new("n = 0", 0.0).color(weak).width(1.0));
            if let Some((_, envelope)) = app.lfs_envelopes.last() {
                for (name, speed_kmh, color_index) in [
                    ("VS", envelope.v_s_kmh, 0),
                    ("VA", envelope.v_a_kmh, 1),
                    ("VF", envelope.v_f_kmh, 2),
                    ("VD", envelope.v_d_kmh, 3),
                ] {
                    if speed_kmh > 0.0 {
                        plot_ui.vline(
                            VLine::new(name, to_display(units, Quantity::Velocity, speed_kmh))
                                .color(super::case_color(dark, color_index))
                                .style(LineStyle::dashed_dense())
                                .width(1.5),
                        );
                    }
                }
            } else {
                plot_ui.hline(
                    HLine::new(tr("n_max (Fälle)"), n_max)
                        .color(weak)
                        .style(LineStyle::dotted_dense()),
                );
                plot_ui.hline(
                    HLine::new(tr("n_min (Fälle)"), n_min)
                        .color(weak)
                        .style(LineStyle::dotted_dense()),
                );
            }
            for case in &cases {
                let color_index = case.number - 1;
                let selected = app.view_state.vn_selection == Some(case.number);
                plot_ui.points(
                    Points::new("", PlotPoints::new(vec![vn_point(case)]))
                        .color(super::case_color(dark, color_index))
                        .radius(if selected { 8.0 } else { 5.0 })
                        .shape(if super::case_dashed(color_index) {
                            MarkerShape::Diamond
                        } else {
                            MarkerShape::Circle
                        })
                        .filled(true)
                        .allow_hover(false),
                );
            }
        });
    if let Some(number) = app.view_state.vn_selection {
        if let Some(case) = cases.iter().find(|c| c.number == number) {
            let screen_pos = response
                .transform
                .position_from_point(&egui_plot::PlotPoint::new(
                    vn_point(case)[0],
                    vn_point(case)[1],
                ));
            canvas::plot_painter(ui, &response).circle_stroke(
                screen_pos,
                10.0,
                egui::Stroke::new(2.0, super::select_color(ui)),
            );
        }
    }
    let interaction = canvas::interact(&hits, &response, |_, _| {});
    if let Some(key) = interaction.clicked {
        app.view_state.vn_selection = Some(key);
        app.view_state.scroll_to_selection = true;
    }
    if let Some(line) = interaction.jump_line.or(jump) {
        app.jump_to_line(line);
    }
}
