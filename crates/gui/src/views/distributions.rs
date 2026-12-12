//! Lift distributions of the last MLTH card: gamma, cl_local and alpha_i
//! over y (Multhopp stations), plus the characteristic values per
//! distribution.

use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui_plot::{Legend, Line, Plot, PlotPoints, Points};
use mulabit_core::aero::cards::Distribution;

/// Value of a distribution at Multhopp station `k`.
type DistributionGetter = fn(&Distribution, usize) -> f64;

/// Plotted quantities (axis label, value).
const QUANTITIES: [(&str, DistributionGetter); 3] = [
    ("γ = Γ/(B·V)", |d, k| d.gamma[k]),
    ("cl lokal", |d, k| d.local_lift_coefficient[k]),
    ("α_i [°]", |d, k| d.induced_alpha_rad[k].to_degrees()),
];

/// Points (y, value) in ascending y over all Multhopp stations.
pub fn points(distribution: &Distribution, get: DistributionGetter) -> Vec<[f64; 2]> {
    let mut points: Vec<[f64; 2]> = (0..distribution.y_m.len())
        .map(|k| [distribution.y_m[k], get(distribution, k)])
        .collect();
    points.sort_by(|a, b| a[0].total_cmp(&b[0]));
    points
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    if app.distributions.is_empty() {
        ui.label(tr(
            "Keine Verteilungen (MLTH-Karte fehlt oder Rechnung läuft).",
        ));
        return;
    }
    let dark = ui.visuals().dark_mode;
    if app.distribution_selected.len() != app.distributions.len() {
        app.distribution_selected = (0..app.distributions.len()).map(|i| i == 0).collect();
    }
    egui::Panel::left("vert_sel")
        .resizable(true)
        .default_size(250.0)
        .show(ui, |ui| {
            ui.strong(tr("Verteilungen"));
            egui::Grid::new("vert_tab").striped(true).show(ui, |ui| {
                for header in ["", "Nr", "Art", "CA"] {
                    ui.strong(tr(header));
                }
                ui.end_row();
                for (i, distribution) in app.distributions.iter().enumerate() {
                    ui.checkbox(&mut app.distribution_selected[i], "");
                    ui.colored_label(super::case_color(dark, i), distribution.number.to_string());
                    ui.label(if distribution.symmetry < 0 {
                        tr("antim.")
                    } else {
                        tr("symm.")
                    });
                    ui.monospace(format!("{:.5}", distribution.lift_coefficient));
                    ui.end_row();
                }
            });
        });
    let link = egui::Id::unique("vert_link");
    let gap = ui.spacing().item_spacing.y;
    let plot_height = ((ui.available_height() - 2.0 * gap) / 3.0).max(80.0);
    for (name, get) in QUANTITIES {
        Plot::new(("vert", name))
            .height(plot_height)
            .link_axis(link, [true, false])
            .link_cursor(link, [true, false])
            .legend(Legend::default())
            .x_axis_label("y [m]")
            .y_axis_label(tr(name))
            .show(ui, |plot_ui| {
                for (i, distribution) in app.distributions.iter().enumerate() {
                    if !app.distribution_selected.get(i).copied().unwrap_or(false) {
                        continue;
                    }
                    let color = super::case_color(dark, i);
                    let curve = points(distribution, get);
                    let label = trf!("Vert. {}", "Distr. {}", distribution.number);
                    plot_ui.line(
                        Line::new(label.clone(), PlotPoints::new(curve.clone()))
                            .color(color)
                            .width(2.0),
                    );
                    plot_ui.points(
                        Points::new(label, PlotPoints::new(curve))
                            .color(color)
                            .radius(2.0),
                    );
                }
            });
    }
}
