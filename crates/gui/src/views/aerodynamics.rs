//! Aerodynamics: alpha(y) per distribution (ALS/ALA polygons as entered),
//! after the computation gamma(y) and cl_local(y) below (shared y axis).
//! List of the distributions with kind, extra word and CA.

use super::canvas::{self, Hit};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui_plot::{Legend, Line, Plot, PlotPoints, Points};
use mulabit_core::aero::cards::Distribution;
use mulabit_core::input::aero_input::AlphaDistribution;
use mulabit_core::tolerance::SAME_POSITION_M;

/// Polygon as a polyline (y, alpha); antisymmetric distributions mirrored
/// onto -y so that the antisymmetry is visible.
pub fn alpha_line(distribution: &AlphaDistribution, mirror: bool) -> Vec<[f64; 2]> {
    let mut points: Vec<[f64; 2]> = Vec::new();
    if mirror {
        let sign = if distribution.symmetry < 0 { -1.0 } else { 1.0 };
        points.extend(
            distribution
                .alpha_deg
                .iter()
                .rev()
                .map(|q| [-q.y_m, sign * q.value]),
        );
    }
    points.extend(distribution.alpha_deg.iter().map(|q| [q.y_m, q.value]));
    points
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let polygons = app.input.alpha_distributions.clone();
    if polygons.len() <= 1 && app.distributions.is_empty() {
        ui.heading(tr("Aerodynamik"));
        ui.label(tr("Keine ALS/ALA-Karten."));
        return;
    }
    let dark = ui.visuals().dark_mode;
    if app.view_state.aero_visible.len() != polygons.len() {
        app.view_state.aero_visible = polygons.iter().map(|p| p.line.is_some()).collect();
    }
    let mut jump = None;
    egui::Panel::left("aero_tab")
        .resizable(true)
        .default_size(330.0)
        .show(ui, |ui| {
            ui.strong(tr("Verteilungen der letzten MLTH-Karte"));
            ui.horizontal(|ui| {
                if ui.small_button(tr("alle")).clicked() {
                    app.view_state
                        .aero_visible
                        .iter_mut()
                        .for_each(|x| *x = true);
                }
                if ui.small_button(tr("keine")).clicked() {
                    app.view_state
                        .aero_visible
                        .iter_mut()
                        .for_each(|x| *x = false);
                }
                ui.checkbox(&mut app.view_state.aero_mirrored, tr("Gesamtspannweite"));
            });
            egui::ScrollArea::vertical().show(ui, |ui| {
                egui::Grid::new("aero_grid").striped(true).show(ui, |ui| {
                    for header in ["", tr("Nr"), tr("Art"), "−dcm/dα", "CA", tr("Zeile")] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (i, polygon) in polygons.iter().enumerate() {
                        ui.checkbox(&mut app.view_state.aero_visible[i], "");
                        let selected = app.view_state.aero_selection == Some(i);
                        let response = ui.selectable_label(
                            selected,
                            egui::RichText::new(format!("{:2}", polygon.number))
                                .color(super::case_color(dark, i)),
                        );
                        if selected && app.view_state.scroll_to_selection {
                            response.scroll_to_me(Some(egui::Align::Center));
                        }
                        if response.clicked() {
                            app.view_state.aero_selection = Some(i);
                            app.view_state.aero_visible[i] = true;
                        }
                        let kind = match (polygon.symmetry, polygon.line) {
                            (_, None) if polygon.number == 1 => tr("Grund (α=1 rad)"),
                            (_, None) => tr("Roll (implizit)"),
                            (symmetry, _) if symmetry > 0 => tr("ALS symm."),
                            _ => tr("ALA antim."),
                        };
                        ui.label(kind);
                        ui.monospace(
                            polygon
                                .minus_dcm_dalpha
                                .map_or(String::new(), |c| format!("{c}")),
                        );
                        let lift_coefficient = app
                            .distributions
                            .iter()
                            .find(|d| d.number == polygon.number)
                            .map(|d| format!("{:.5}", d.lift_coefficient));
                        ui.monospace(lift_coefficient.unwrap_or_default());
                        if let Some(line) = polygon.line {
                            if ui.link(format!("{}", line + 1)).clicked() {
                                jump = Some(line);
                            }
                        } else {
                            ui.label("");
                        }
                        ui.end_row();
                    }
                });
                if app.distributions.is_empty() {
                    ui.weak(tr("γ/cl erst nach der Rechnung (MLTH)."));
                }
            });
        });
    app.view_state.scroll_to_selection = false;
    let link = egui::Id::unique("aero_link");
    let gap = ui.spacing().item_spacing.y;
    let plot_count = if app.distributions.is_empty() {
        1.0
    } else {
        3.0
    };
    let plot_height = ((ui.available_height() - (plot_count - 1.0) * gap) / plot_count).max(90.0);
    let mirror = app.view_state.aero_mirrored;
    let mut hits: Vec<Hit<usize>> = Vec::new();
    for (i, polygon) in polygons.iter().enumerate() {
        if !app.view_state.aero_visible[i] {
            continue;
        }
        let polygon_points: Vec<String> = polygon
            .alpha_deg
            .iter()
            .map(|q| format!("({:.3}, {:.3})", q.y_m, q.value))
            .collect();
        hits.push(Hit::line(
            i,
            alpha_line(polygon, mirror),
            trf!(
                "Verteilung {} ({})\nα-Polygon y/°: {}",
                "Distribution {} ({})\nα polygon y/°: {}",
                polygon.number,
                if polygon.symmetry > 0 {
                    tr("symm.")
                } else {
                    tr("antim.")
                },
                polygon_points.join(" ")
            ),
            polygon.line,
        ));
    }
    let selection = app.view_state.aero_selection;
    let response = Plot::new("aero_alpha")
        .height(plot_height)
        .legend(Legend::default())
        .link_axis(link, [true, false])
        .link_cursor(link, [true, false])
        .x_axis_label("y [m]")
        .y_axis_label(tr("α [°] (Eingabe)"))
        .show(ui, |plot_ui| {
            for (i, polygon) in polygons.iter().enumerate() {
                if !app.view_state.aero_visible[i] {
                    continue;
                }
                let width = if selection == Some(i) { 3.5 } else { 2.0 };
                let points = alpha_line(polygon, mirror);
                plot_ui.line(
                    Line::new(
                        trf!("Vert. {}", "Distr. {}", polygon.number),
                        PlotPoints::new(points.clone()),
                    )
                    .allow_band(false)
                    .color(super::case_color(dark, i))
                    .width(width),
                );
                plot_ui.points(
                    Points::new(
                        trf!("Vert. {}", "Distr. {}", polygon.number),
                        PlotPoints::new(points),
                    )
                    .color(super::case_color(dark, i))
                    .radius(2.5),
                );
            }
        });
    let interaction = canvas::interact(&hits, &response, |_, _| {});
    if let Some(key) = interaction.clicked {
        app.view_state.aero_selection = Some(key);
        app.view_state.scroll_to_selection = true;
    }
    if let Some(line) = interaction.jump_line.or(jump) {
        app.jump_to_line(line);
    }
    if app.distributions.is_empty() {
        return;
    }
    /// Value of a distribution at Multhopp station `k`.
    type Getter = fn(&Distribution, usize) -> f64;
    let quantities: [(&str, Getter); 2] = [
        ("γ = Γ/(b·V)", |d, k| d.gamma[k]),
        ("cl lokal", |d, k| d.local_lift_coefficient[k]),
    ];
    for (name, get) in quantities {
        Plot::new(("aero", name))
            .height(plot_height)
            .legend(Legend::default())
            .link_axis(link, [true, false])
            .link_cursor(link, [true, false])
            .x_axis_label("y [m]")
            .y_axis_label(tr(name))
            .show(ui, |plot_ui| {
                for (i, polygon) in polygons.iter().enumerate() {
                    if !app.view_state.aero_visible[i] {
                        continue;
                    }
                    let Some(distribution) = app
                        .distributions
                        .iter()
                        .find(|d| d.number == polygon.number)
                    else {
                        continue;
                    };
                    let mut points: Vec<[f64; 2]> = (0..distribution.y_m.len())
                        .map(|k| [distribution.y_m[k], get(distribution, k)])
                        .filter(|q| mirror || q[0] >= -SAME_POSITION_M)
                        .collect();
                    points.sort_by(|a, b| a[0].total_cmp(&b[0]));
                    let width = if selection == Some(i) { 3.5 } else { 2.0 };
                    plot_ui.line(
                        Line::new(
                            trf!("Vert. {}", "Distr. {}", polygon.number),
                            PlotPoints::new(points.clone()),
                        )
                        .allow_band(false)
                        .color(super::case_color(dark, i))
                        .width(width),
                    );
                    plot_ui.points(
                        Points::new(
                            trf!("Vert. {}", "Distr. {}", polygon.number),
                            PlotPoints::new(points),
                        )
                        .color(super::case_color(dark, i))
                        .radius(2.0),
                    );
                }
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mirrored_antimetric() {
        let distribution = AlphaDistribution {
            number: 3,
            symmetry: -1,
            alpha_deg: mulabit_core::input::span_points(&[0.0, 0.0, 2.0, 4.0]),
            minus_dcm_dalpha: None,
            line: Some(0),
        };
        let line = alpha_line(&distribution, true);
        assert_eq!(
            line,
            vec![[-2.0, -4.0], [-0.0, -0.0], [0.0, 0.0], [2.0, 4.0]]
        );
        assert_eq!(alpha_line(&distribution, false).len(), 2);
    }
}
