//! Masses: LADA cards (mass cases: total/non-lifting mass, station
//! spacing, shear-centre line) and BALL cards (ballast mass distribution
//! m'(y) as bars per interval, ballast position x(y)). The original program has no mass
//! distribution of the wing itself -- the wing mass only enters via
//! G_total/G_non-lifting.

use super::canvas::{self, Hit};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::model::Planform;
use crate::trf;
use egui_plot::{Bar, BarChart, Legend, Line, LineStyle, Plot, PlotPoints, Points};
use mulabit_core::aero::wing_loads::Polyline;
use mulabit_core::input::aero_input::BallCard;
use mulabit_core::input::SpanPoint;
use mulabit_core::tolerance::DERIVED_POSITION_M;

/// Upper limit of generated stations [-] (protects the drawing against tiny
/// or zero spacings; real decks have well below 100).
const MAX_STATIONS: usize = 2000;

/// Bar width relative to the interval width [-] (small gap between bars;
/// layout).
const BAR_WIDTH_FRACTION: f64 = 0.96;

/// One bar of the ballast mass distribution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BallastBar {
    /// interval centre [m]
    pub center_y_m: f64,
    /// interval width [m]
    pub width_m: f64,
    /// mean mass per length over the interval [kg/m]
    pub mean_kg_per_m: f64,
}

/// Bars per interval of a piecewise linear m'(y): centre, width, mean
/// distribution (jumps with dy = 0 are skipped).
pub fn ballast_bars(ball: &BallCard) -> Vec<BallastBar> {
    ball.mass_per_length_kg_per_m
        .windows(2)
        .filter(|w| w[1].y_m > w[0].y_m)
        .map(|w| BallastBar {
            center_y_m: 0.5 * (w[0].y_m + w[1].y_m),
            width_m: w[1].y_m - w[0].y_m,
            mean_kg_per_m: 0.5 * (w[0].value + w[1].value),
        })
        .collect()
}

/// Stations from the LADA spacing (y_i, dy_i) up to the half span (like the
/// generator, without the rounding epsilon; display only).
pub fn spacing_stations(spacing: &[SpanPoint], half_span_m: f64) -> Vec<f64> {
    let mut out = Vec::new();
    for (i, point) in spacing.iter().enumerate() {
        let (y, dy) = (point.y_m, point.value);
        let end = spacing.get(i + 1).map_or(half_span_m, |next| next.y_m);
        out.push(y);
        if dy <= 0.0 {
            continue;
        }
        let mut station = y + dy;
        while station < end - DERIVED_POSITION_M && out.len() < MAX_STATIONS {
            out.push(station);
            station += dy;
        }
    }
    if out
        .last()
        .is_some_and(|&last| last < half_span_m - DERIVED_POSITION_M)
    {
        out.push(half_span_m);
    }
    out
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let lada = app.input.lada_cards.clone();
    let ballast = app.input.ball_cards.clone();
    if lada.is_empty() && ballast.is_empty() {
        ui.heading(tr("Massen"));
        ui.label(tr("Keine LADA/BALL-Karten."));
        return;
    }
    let dark = ui.visuals().dark_mode;
    let planform: Option<Planform> = app.planform();
    let half_span_m = planform.as_ref().map_or(1.0, |p| p.half_span_m);
    if app.view_state.lada_selection >= lada.len() {
        app.view_state.lada_selection = 0;
    }
    // without a selection: last BALL card (the one used by the computation
    // at the end of the file)
    if app
        .view_state
        .ball_selection
        .is_none_or(|s| s >= ballast.len())
        && !ballast.is_empty()
    {
        app.view_state.ball_selection = Some(ballast.len() - 1);
    }
    let mut jump = None;
    egui::Panel::left("massen_tab")
        .resizable(true)
        .default_size(380.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.strong(tr("Massenfälle (LADA)"));
                egui::Grid::new("lada_grid").striped(true).show(ui, |ui| {
                    for header in [tr("Zeile"), "G_ges kg", "G_ntr kg", tr("Flügel kg"), tr("Kommentar")] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (i, card) in lada.iter().enumerate() {
                        let response = ui.selectable_label(
                            app.view_state.lada_selection == i,
                            format!("{}", card.line + 1),
                        );
                        if response.clicked() {
                            app.view_state.lada_selection = i;
                        }
                        if response.double_clicked() {
                            jump = Some(card.line);
                        }
                        ui.monospace(format!("{:.1}", card.total_mass_kg));
                        ui.monospace(format!("{:.1}", card.non_lifting_mass_kg));
                        ui.monospace(format!(
                            "{:.1}",
                            card.total_mass_kg - card.non_lifting_mass_kg
                        ));
                        ui.label(egui::RichText::new(&card.comment).small());
                        ui.end_row();
                    }
                });
                ui.add_space(6.0);
                ui.strong(tr("Ballast (BALL)"));
                egui::Grid::new("ball_grid").striped(true).show(ui, |ui| {
                    for header in ["", tr("Zeile"), tr("Masse kg"), tr("Kommentar")] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (i, ball) in ballast.iter().enumerate() {
                        let (swatch, painter) =
                            ui.allocate_painter(egui::vec2(10.0, 10.0), egui::Sense::hover());
                        painter.rect_filled(swatch.rect, 1.0, super::case_color(dark, i));
                        let selected = app.view_state.ball_selection == Some(i);
                        let response = ui.selectable_label(selected, format!("{}", ball.line + 1));
                        if selected && app.view_state.scroll_to_selection {
                            response.scroll_to_me(Some(egui::Align::Center));
                        }
                        if response.clicked() {
                            app.view_state.ball_selection = Some(i);
                        }
                        if response.double_clicked() {
                            jump = Some(ball.line);
                        }
                        ui.monospace(format!("{:.1}", ball.total_mass_kg()));
                        ui.label(egui::RichText::new(&ball.comment).small());
                        ui.end_row();
                    }
                });
                if let Some(g) = &app.geometry {
                    ui.add_space(6.0);
                    ui.label(trf!(
                        "Letzter Lauf: Ballast {:.1} kg{}",
                        "Last run: ballast {:.1} kg{}",
                        g.ballast_mass_kg,
                        g.ballast_cg_x_m
                            .map_or(String::new(), |x| trf!(", Schwerpunkt x = {x:.3} m", ", CG x = {x:.3} m"))
                    ));
                }
                ui.weak(tr("Das Originalprogramm kennt keine Massenbelegung des Flügels selbst; die Flügelmasse wirkt über G_ges − G_ntr."));
            });
        });
    app.view_state.scroll_to_selection = false;
    let gap = ui.spacing().item_spacing.y;
    let plot_height = ((ui.available_height() - gap) / 2.0).max(120.0);
    let link = egui::Id::unique("massen_link");
    // ---- ballast m'(y) ----
    let ballast_response = Plot::new("ball_m")
        .height(plot_height)
        .legend(Legend::default())
        .link_axis(link, [true, false])
        .link_cursor(link, [true, false])
        .x_axis_label("y [m]")
        .y_axis_label(tr("Ballast m' [kg/m]"))
        .include_x(0.0)
        .include_x(half_span_m)
        .show(ui, |plot_ui| {
            for (i, ball) in ballast.iter().enumerate() {
                let selection = app.view_state.ball_selection;
                if selection.is_some_and(|s| s != i) {
                    continue;
                }
                let color = super::case_color(dark, i);
                let bars: Vec<Bar> = ballast_bars(ball)
                    .into_iter()
                    .map(|bar| {
                        Bar::new(bar.center_y_m, bar.mean_kg_per_m)
                            .width(bar.width_m * BAR_WIDTH_FRACTION)
                            .fill(color.gamma_multiply(0.35))
                            .stroke(egui::Stroke::new(0.5, color))
                    })
                    .collect();
                let name = trf!(
                    "BALL Z. {} ({:.1} kg)",
                    "BALL l. {} ({:.1} kg)",
                    ball.line + 1,
                    ball.total_mass_kg()
                );
                plot_ui.bar_chart(
                    BarChart::new(name.clone(), bars).element_formatter(Box::new(|bar, _| {
                        trf!(
                            "y = {:.3} m\nm' = {:.2} kg/m (Mittel)",
                            "y = {:.3} m\nm' = {:.2} kg/m (mean)",
                            bar.argument,
                            bar.value
                        )
                    })),
                );
                let points: Vec<[f64; 2]> = ball
                    .mass_per_length_kg_per_m
                    .iter()
                    .map(|q| [q.y_m, q.value])
                    .collect();
                plot_ui.line(
                    Line::new(name, PlotPoints::new(points))
                        .allow_band(false)
                        .color(color)
                        .width(1.5)
                        .allow_hover(false),
                );
            }
        });
    if ballast_response.response.clicked() {
        if let Some(pos) = ballast_response.response.hover_pos() {
            let value = ballast_response.transform.value_from_position(pos);
            // choose the ballast card with the largest distribution at y
            let best = ballast
                .iter()
                .enumerate()
                .map(|(i, ball)| {
                    let mass_per_length = Polyline::from_pairs(
                        &ball
                            .mass_per_length_kg_per_m
                            .iter()
                            .flat_map(|q| [q.y_m, q.value])
                            .collect::<Vec<_>>(),
                    );
                    (
                        i,
                        if mass_per_length.is_empty()
                            || value.x < mass_per_length.x[0]
                            || value.x > mass_per_length.x[mass_per_length.len() - 1]
                        {
                            0.0
                        } else {
                            mass_per_length.at(value.x)
                        },
                    )
                })
                .filter(|x| x.1 > 0.0)
                .max_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((i, _)) = best {
                app.view_state.ball_selection = Some(i);
                app.view_state.scroll_to_selection = true;
            }
        }
    }
    // ---- positions in x: shear-centre line, ballast x(y), edges, stations ----
    let lada_card = lada.get(app.view_state.lada_selection);
    let mut position_hits: Vec<Hit<u8>> = Vec::new();
    if let Some(card) = lada_card {
        let shear_center: Vec<[f64; 2]> = card
            .shear_center_x_m
            .iter()
            .map(|q| [q.y_m, -q.value])
            .collect();
        position_hits.push(Hit::line(
            0,
            shear_center,
            trf!(
                "SMP-Linie (LADA Z. {}, roh)",
                "Shear-centre line (LADA l. {}, raw)",
                card.line + 1
            ),
            Some(card.line),
        ));
    }
    let text_color = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let position_response = Plot::new("massen_x")
        .height(plot_height)
        .legend(Legend::default())
        .link_axis(link, [true, false])
        .link_cursor(link, [true, false])
        .x_axis_label("y [m]")
        .y_axis_label("−x [m]")
        .show(ui, |plot_ui| {
            if let Some(planform) = &planform {
                plot_ui.line(
                    Line::new(
                        tr("Umriss"),
                        PlotPoints::new(super::planform::outline(planform)),
                    )
                    .allow_band(false)
                    .color(text_color)
                    .width(1.5)
                    .allow_hover(false),
                );
            }
            if let Some(card) = lada_card {
                let shear_center: Vec<[f64; 2]> = card
                    .shear_center_x_m
                    .iter()
                    .map(|q| [q.y_m, -q.value])
                    .collect();
                plot_ui.line(
                    Line::new(tr("SMP-Linie (LADA)"), PlotPoints::new(shear_center))
                        .allow_band(false)
                        .color(super::case_color(dark, 1))
                        .style(LineStyle::dashed_loose())
                        .width(2.0),
                );
                if let Some(planform) = &planform {
                    let stations = spacing_stations(&card.station_spacing_m, half_span_m);
                    let points: Vec<[f64; 2]> = stations
                        .iter()
                        .map(|&y| [y, -planform.trailing_edge_x_m(y)])
                        .collect();
                    plot_ui.points(
                        Points::new(tr("Stationen (LADA-Teilung)"), PlotPoints::new(points))
                            .color(weak)
                            .radius(2.0)
                            .shape(egui_plot::MarkerShape::Up),
                    );
                }
            }
            for (i, ball) in ballast.iter().enumerate() {
                if ball.x_m.is_empty() || app.view_state.ball_selection.is_some_and(|s| s != i) {
                    continue;
                }
                let points: Vec<[f64; 2]> = ball
                    .x_m
                    .iter()
                    .zip(&ball.mass_per_length_kg_per_m)
                    .filter(|(_, m)| m.value > 0.0)
                    .map(|(x, _)| [x.y_m, -x.value])
                    .collect();
                plot_ui.points(
                    Points::new(
                        trf!("Ballast x(y) Z. {}", "Ballast x(y) l. {}", ball.line + 1),
                        PlotPoints::new(points),
                    )
                    .color(super::case_color(dark, i))
                    .radius(3.0),
                );
            }
        });
    let interaction = canvas::interact(&position_hits, &position_response, |_, _| {});
    if let Some(line) = jump.or(interaction.jump_line) {
        app.jump_to_line(line);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bars_skip_jumps() {
        let ball = BallCard {
            line: 0,
            mass_per_length_kg_per_m: mulabit_core::input::span_points(&[
                0.0, 0.0, 1.0, 0.0, 1.0, 10.0, 2.0, 20.0,
            ]),
            x_m: vec![],
            comment: String::new(),
        };
        let bars = ballast_bars(&ball);
        assert_eq!(bars.len(), 2);
        assert_eq!(
            bars[1],
            BallastBar {
                center_y_m: 1.5,
                width_m: 1.0,
                mean_kg_per_m: 15.0
            }
        );
    }

    #[test]
    fn stations_from_spacing() {
        let stations = spacing_stations(
            &mulabit_core::input::span_points(&[0.0, 0.5, 1.0, 0.25]),
            1.5,
        );
        assert_eq!(stations, vec![0.0, 0.5, 1.0, 1.25, 1.5]);
    }
}
