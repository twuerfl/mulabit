//! Distributions of the stick-model sections per component (page
//! *Eigenformen*, view "Verteilungen"): EI₁, EI₂, GJ, EA and m' over the
//! span (right half) or the fuselage length, with the computed sections
//! marked and the ranges continued constantly shaded.

use super::stick_view::{component_name, Quantity};
use crate::i18n::tr;
use egui::Color32;
use egui_plot::{Legend, Line, Plot, PlotPoints, Points, Polygon};
use mulabit_core::project::modes::{ModesReport, SectionSourceKind, StickComponent};

/// Display scale and unit of a quantity in the plots: (factor, unit).
fn plot_unit(quantity: Quantity) -> (f64, &'static str) {
    match quantity {
        Quantity::EiVertical | Quantity::EiInPlane | Quantity::Gj => (1e-3, "kN·m²"),
        Quantity::Ea => (1e-6, "MN"),
        Quantity::MassPerLength => (1.0, "kg/m"),
    }
}

/// One plotted point: station [m], section of the beam end, source kind
/// of the node.
struct Sample {
    station_m: f64,
    beam: usize,
    end: usize,
    kind: Option<SectionSourceKind>,
}

/// Samples of a component in ascending station (lifting surfaces: right
/// half, y ≥ 0), two per beam (both ends).
fn samples(report: &ModesReport, component: StickComponent) -> Vec<Sample> {
    let mut out = Vec::new();
    for (b, beam) in report.beam_sections.iter().enumerate() {
        let nodes = beam.nodes.map(|n| &report.nodes[n]);
        if nodes[0].component != component || nodes[1].component != component {
            continue;
        }
        if component != StickComponent::Fuselage
            && (nodes[0].position_m[1] < 0.0 || nodes[1].position_m[1] < 0.0)
        {
            continue;
        }
        for (end, node) in nodes.iter().enumerate() {
            out.push(Sample {
                station_m: node.station_m,
                beam: b,
                end,
                kind: node.source.as_ref().map(|s| s.kind),
            });
        }
    }
    out.sort_by(|a, b| a.station_m.total_cmp(&b.station_m));
    out
}

/// Components present in the model.
pub fn components(report: &ModesReport) -> Vec<StickComponent> {
    [
        StickComponent::Wing,
        StickComponent::HorizontalTail,
        StickComponent::VerticalTail,
        StickComponent::Fuselage,
    ]
    .into_iter()
    .filter(|c| report.nodes.iter().any(|n| n.component == *c))
    .collect()
}

/// The five plots of a component, stacked, x axes linked.
pub fn show(ui: &mut egui::Ui, report: &ModesReport, component: StickComponent) {
    let dark = ui.visuals().dark_mode;
    let samples = samples(report, component);
    if samples.is_empty() {
        ui.label(super::NOT_EVALUATED_TEXT);
        return;
    }
    let line_color = super::stick_view::component_color(component, dark);
    let shade = if dark {
        Color32::from_rgba_unmultiplied(160, 160, 160, 40)
    } else {
        Color32::from_rgba_unmultiplied(120, 120, 120, 40)
    };
    let x_label = match component {
        StickComponent::Fuselage => tr("x [m] (Rumpflänge)"),
        StickComponent::VerticalTail => tr("h [m] (Höhe über der Wurzel)"),
        StickComponent::HorizontalTail if report.horizontal_surface_role.is_v_tail() => {
            tr("y [m] (in der Flächenebene)")
        }
        _ => tr("y [m] (Halbspannweite)"),
    };
    // ranges continued constantly beyond the computed sections
    let mut extrapolated: Vec<(f64, f64)> = Vec::new();
    for w in samples.windows(2) {
        let outside = |k: Option<SectionSourceKind>| k == Some(SectionSourceKind::Extrapolated);
        if (outside(w[0].kind) || outside(w[1].kind)) && w[1].station_m > w[0].station_m {
            match extrapolated.last_mut() {
                Some(last) if (last.1 - w[0].station_m).abs() < 1e-9 => last.1 = w[1].station_m,
                _ => extrapolated.push((w[0].station_m, w[1].station_m)),
            }
        }
    }
    ui.label(
        egui::RichText::new(component_name(component, report.horizontal_surface_role)).strong(),
    );
    let link = egui::Id::unique(("stick_plots_link", component as usize));
    let gap = ui.spacing().item_spacing.y;
    let height = ((ui.available_height() - 4.0 * gap - 20.0) / 5.0).max(70.0);
    for (index, quantity) in Quantity::ALL.into_iter().enumerate() {
        let (scale, unit) = plot_unit(quantity);
        let points: Vec<[f64; 2]> = samples
            .iter()
            .map(|s| {
                let section = &report.beam_sections[s.beam].sections[s.end];
                [s.station_m, scale * quantity.value(section)]
            })
            .collect();
        let max = points.iter().map(|p| p[1]).fold(0.0_f64, f64::max);
        let computed: Vec<[f64; 2]> = samples
            .iter()
            .zip(&points)
            .filter(|(s, _)| s.kind == Some(SectionSourceKind::Computed))
            .map(|(_, p)| *p)
            .collect();
        let mut plot = Plot::new(("stick_plot", component as usize, quantity as usize));
        if index == 0 {
            // one legend for the five plots
            plot = plot.legend(Legend::default());
        }
        plot.height(height)
            .link_axis(link, [true, false])
            .link_cursor(link, [true, false])
            .x_axis_label(x_label)
            .y_axis_label(format!("{} [{unit}]", quantity.symbol()))
            .include_y(0.0)
            .allow_scroll(false)
            .show(ui, |plot_ui| {
                for (k, (a, b)) in extrapolated.iter().enumerate() {
                    let top = if max > 0.0 { 1.05 * max } else { 1.0 };
                    let name = if k == 0 {
                        tr("konstant fortgesetzt")
                    } else {
                        ""
                    };
                    plot_ui.polygon(
                        Polygon::new(
                            name,
                            PlotPoints::new(vec![[*a, 0.0], [*b, 0.0], [*b, top], [*a, top]]),
                        )
                        .fill_color(shade)
                        .stroke(egui::Stroke::new(0.0, shade.to_opaque())),
                    );
                }
                // one line per run between jumps (both beam ends at a node
                // with different values): the joins of a short vertical
                // step are drawn as a filled wedge
                let mut points = points.clone();
                points.dedup();
                for run in points.chunk_by(|a, b| a[0] != b[0]) {
                    plot_ui.line(
                        Line::new(tr("linear interpoliert"), PlotPoints::new(run.to_vec()))
                            .color(line_color)
                            .width(2.0),
                    );
                }
                plot_ui.points(
                    Points::new(tr("gerechneter Querschnitt"), PlotPoints::new(computed))
                        .color(line_color)
                        .filled(true)
                        .radius(4.0),
                );
            });
    }
}
