//! Section loads: Q(y), MB(y), MD(y) one below the other, linked y axis and
//! crosshair; load cases via checkbox; stations as markers.

use crate::app::MulabitApp;
use crate::compute::{CaseView, Station};
use crate::i18n::tr;
use crate::trf;
use crate::units::{axis, to_display, Quantity, UnitSystem};
use egui_plot::{FilledArea, Legend, Line, LineStyle, Plot, PlotPoints, Points};
use mulabit_core::section::deflection::DeflectionRow;
use mulabit_core::strength::{ReserveFactors, StationMargin, StrengthParams};
use mulabit_core::tolerance::DERIVED_POSITION_M;

/// Up to this many selected cases the plots show a legend (beyond it the
/// legend would cover the curves; the colors are in the case list).
const MAX_CASES_WITH_LEGEND: usize = 8;

/// Envelope at a station: maximum/minimum over the selected cases and the
/// governing case (number) for each.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnvelopeRow {
    pub y_m: f64,
    pub max: f64,
    pub max_case: usize,
    pub min: f64,
    pub min_case: usize,
}

/// Envelope over the cases with `selected[i] == true` (stations matched by
/// y, tolerance 1e-6 m), ascending in y.
pub fn envelope(cases: &[CaseView], selected: &[bool], get: StationGetter) -> Vec<EnvelopeRow> {
    let mut rows: Vec<EnvelopeRow> = Vec::new();
    for (i, case) in cases.iter().enumerate() {
        if !selected.get(i).copied().unwrap_or(false) {
            continue;
        }
        for station in &case.stations {
            let value = get(station);
            match rows
                .iter_mut()
                .find(|r| (r.y_m - station.y_m).abs() < DERIVED_POSITION_M)
            {
                Some(row) => {
                    if value > row.max {
                        row.max = value;
                        row.max_case = case.number;
                    }
                    if value < row.min {
                        row.min = value;
                        row.min_case = case.number;
                    }
                }
                None => rows.push(EnvelopeRow {
                    y_m: station.y_m,
                    max: value,
                    max_case: case.number,
                    min: value,
                    min_case: case.number,
                }),
            }
        }
    }
    rows.sort_by(|a, b| a.y_m.total_cmp(&b.y_m));
    rows
}

/// Value of a station (SI).
pub type StationGetter = fn(&Station) -> f64;

/// One plotted section-load quantity.
#[derive(Clone, Copy)]
pub struct SectionQuantity {
    /// axis/button label
    pub name: &'static str,
    /// physical quantity (unit conversion)
    pub quantity: Quantity,
    pub get: StationGetter,
}

/// The section loads Q, MB, MD.
pub const QUANTITIES: [SectionQuantity; 3] = [
    SectionQuantity {
        name: "Q",
        quantity: Quantity::Force,
        get: |s| s.shear_force_n,
    },
    SectionQuantity {
        name: "MB",
        quantity: Quantity::Moment,
        get: |s| s.bending_moment_n_m,
    },
    SectionQuantity {
        name: "MD",
        quantity: Quantity::Moment,
        get: |s| s.torsion_moment_n_m,
    },
];

/// Case list with checkboxes ("alle"/"keine").
pub fn case_selector(ui: &mut egui::Ui, cases: &[CaseView], selected: &mut [bool]) {
    ui.strong(tr("Lastfälle"));
    ui.horizontal(|ui| {
        if ui.small_button(tr("alle")).clicked() {
            selected.iter_mut().for_each(|s| *s = true);
        }
        if ui.small_button(tr("keine")).clicked() {
            selected.iter_mut().for_each(|s| *s = false);
        }
    });
    egui::ScrollArea::vertical().show(ui, |ui| {
        for (i, case) in cases.iter().enumerate() {
            if i >= selected.len() {
                break;
            }
            ui.horizontal(|ui| {
                let color = MulabitApp::case_color(ui, i);
                let (swatch, painter) =
                    ui.allocate_painter(egui::vec2(14.0, 14.0), egui::Sense::hover());
                painter.rect_filled(swatch.rect.shrink(2.0), 2.0, color);
                ui.checkbox(&mut selected[i], super::case_label(case));
            });
        }
    });
}

/// Station values as plot points (y, value) in display units.
pub fn station_points(
    stations: &[Station],
    units: UnitSystem,
    quantity: Quantity,
    get: StationGetter,
) -> Vec<[f64; 2]> {
    stations
        .iter()
        .map(|s| {
            [
                to_display(units, Quantity::Length, s.y_m),
                to_display(units, quantity, get(s)),
            ]
        })
        .collect()
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let has_wing = !app.cases.is_empty();
    let has_fuselage = !app.fuselage_cases.is_empty();
    if !has_wing && !has_fuselage {
        ui.label(tr(
            "Keine Ergebnisse (Datei öffnen; Rechnung startet automatisch).",
        ));
        return;
    }
    if has_wing && has_fuselage {
        ui.horizontal(|ui| {
            ui.selectable_value(
                &mut app.view_state.section_loads_fuselage,
                false,
                tr("Flügel (LAST/LFS)"),
            );
            ui.selectable_value(
                &mut app.view_state.section_loads_fuselage,
                true,
                tr("Rumpf-Lasten (RULA)"),
            );
        });
    }
    let fuselage = has_fuselage && (!has_wing || app.view_state.section_loads_fuselage);
    // the plots borrow the cases while the app stays mutable
    let (cases, mut selected) = if fuselage {
        (
            std::mem::take(&mut app.fuselage_cases),
            std::mem::take(&mut app.fuselage_case_selected),
        )
    } else {
        (
            std::mem::take(&mut app.cases),
            std::mem::take(&mut app.case_selected),
        )
    };
    show_set(app, ui, &cases, &mut selected, fuselage);
    if fuselage {
        app.fuselage_cases = cases;
        app.fuselage_case_selected = selected;
    } else {
        app.cases = cases;
        app.case_selected = selected;
    }
}

/// Plots and side panel for one set of cases: wing (LAST/LFS, axis y, BIEG
/// curves) or fuselage (RULA, axis x, RF/MoS per RUMP station).
fn show_set(
    app: &mut MulabitApp,
    ui: &mut egui::Ui,
    cases: &[CaseView],
    selected: &mut [bool],
    fuselage: bool,
) {
    let axis_letter = if fuselage { "x" } else { "y" };
    let salt = if fuselage { "rumpf" } else { "schnitt" };
    let margins = if fuselage {
        super::fuselage::fuselage_margins(app)
    } else {
        Vec::new()
    };
    let strength_params = app.run_options.params.strength.clone();
    let factors: Vec<Option<ReserveFactors>> = margins
        .iter()
        .map(|m| super::station_factors(&app.sections, m, &strength_params))
        .collect();
    egui::Panel::left(("schnitt_sel", salt))
        .resizable(true)
        .default_size(310.0)
        .show(ui, |ui| {
            ui.weak(tr("Q, MB, MD: sichere Lasten (limit loads)"))
                .on_hover_text(if fuselage {
                    tr("RULA-Kräfte sind sichere Lasten: Q = F, MB = ±(x_F − x_i)·F, MD = M_D je Schnitt x_i; der Sicherheitsfaktor j ([strength]) wirkt nur in der Festigkeitsauswertung (RF/MoS).")
                } else {
                    tr("Lastvielfache der LAST/LFS/LAKO-Fälle sind sichere Lasten; der Sicherheitsfaktor j ([strength]) wirkt nur in der Festigkeitsauswertung (RF/MoS).")
                });
            ui.checkbox(
                &mut app.view_state.envelope_visible,
                tr("Einhüllende (max/min der gewählten Fälle)"),
            );
            ui.separator();
            egui::Panel::bottom(("schnitt_env_tab", salt))
                .resizable(true)
                .default_size(if fuselage { 400.0 } else { 260.0 })
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.strong(tr("Maßgebend:"));
                        for (k, quantity) in QUANTITIES.iter().enumerate() {
                            ui.selectable_value(
                                &mut app.view_state.envelope_quantity,
                                k,
                                quantity.name,
                            );
                        }
                    });
                    let governing = QUANTITIES[app.view_state.envelope_quantity.min(2)];
                    let quantity = governing.quantity;
                    let units = app.persistent.units;
                    let rows = envelope(cases, selected, governing.get);
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        egui::Grid::new(("env_grid", salt)).striped(true).show(ui, |ui| {
                            ui.weak(format!("{axis_letter} [m]"));
                            ui.weak(format!("max [{}]", crate::units::label(units, quantity)));
                            ui.weak(tr("Fall"));
                            ui.weak("min");
                            ui.weak(tr("Fall"));
                            ui.end_row();
                            for row in rows {
                                ui.monospace(format!("{:.3}", row.y_m));
                                ui.monospace(format!(
                                    "{:.1}",
                                    to_display(units, quantity, row.max)
                                ));
                                ui.label(row.max_case.to_string()).on_hover_text(
                                    case_title(cases, row.max_case),
                                );
                                ui.monospace(format!(
                                    "{:.1}",
                                    to_display(units, quantity, row.min)
                                ));
                                ui.label(row.min_case.to_string()).on_hover_text(
                                    case_title(cases, row.min_case),
                                );
                                ui.end_row();
                            }
                        });
                        if fuselage {
                            strength_table(ui, &margins, &factors, &strength_params);
                        }
                    });
                });
            case_selector(ui, cases, selected)
        });
    let units = app.persistent.units;
    let dark = ui.visuals().dark_mode;
    let link = egui::Id::unique(("schnitt_link", salt));
    let gap = ui.spacing().item_spacing.y;
    // BIEG: two more plots (deflection, twist) for the selected cases
    // computed by a BIEG card
    let deflection_curves = if fuselage {
        Vec::new()
    } else {
        deflection_curves(app, cases, selected)
    };
    let show_strength = fuselage && !margins.is_empty();
    let plot_count = if !deflection_curves.is_empty() {
        5.0
    } else if show_strength {
        4.0
    } else {
        3.0
    };
    let plot_height = ((ui.available_height() - (plot_count - 1.0) * gap) / plot_count).max(80.0);
    // fuselage: long case titles would cover the plots (colors in the list)
    let show_legend = !fuselage && selected.iter().filter(|&&s| s).count() <= MAX_CASES_WITH_LEGEND;
    for SectionQuantity {
        name,
        quantity,
        get,
    } in QUANTITIES
    {
        let plot = Plot::new((salt, name));
        let plot = if show_legend {
            plot.legend(Legend::default())
        } else {
            plot
        };
        plot.height(plot_height)
            .link_axis(link, [true, false])
            .link_cursor(link, [true, false])
            .x_axis_label(axis(units, axis_letter, Quantity::Length))
            .y_axis_label(axis(units, name, quantity))
            .show(ui, |plot_ui| {
                if app.view_state.envelope_visible {
                    let rows = envelope(cases, selected, get);
                    if rows.len() >= 2 {
                        let xs: Vec<f64> = rows
                            .iter()
                            .map(|r| to_display(units, Quantity::Length, r.y_m))
                            .collect();
                        let lows: Vec<f64> = rows
                            .iter()
                            .map(|r| to_display(units, quantity, r.min))
                            .collect();
                        let highs: Vec<f64> = rows
                            .iter()
                            .map(|r| to_display(units, quantity, r.max))
                            .collect();
                        let gray = if dark {
                            egui::Color32::from_gray(200)
                        } else {
                            egui::Color32::from_gray(60)
                        };
                        plot_ui.add(
                            FilledArea::new(tr("Einhüllende"), &xs, &lows, &highs)
                                .fill_color(gray.gamma_multiply(0.12))
                                .allow_hover(false),
                        );
                        let to_points = |values: &[f64]| {
                            PlotPoints::new(
                                xs.iter()
                                    .zip(values)
                                    .map(|(&x, &y)| [x, y])
                                    .collect::<Vec<_>>(),
                            )
                        };
                        plot_ui.line(
                            Line::new(tr("Einhüllende"), to_points(&highs))
                                .allow_band(false)
                                .color(gray)
                                .width(1.0)
                                .style(LineStyle::dashed_dense()),
                        );
                        plot_ui.line(
                            Line::new(tr("Einhüllende"), to_points(&lows))
                                .allow_band(false)
                                .color(gray)
                                .width(1.0)
                                .style(LineStyle::dashed_dense()),
                        );
                    }
                }
                for (i, case) in cases.iter().enumerate() {
                    if !selected.get(i).copied().unwrap_or(false) {
                        continue;
                    }
                    let color = super::case_color(dark, i);
                    let points = station_points(&case.stations, units, quantity, get);
                    let label = super::case_label(case);
                    let style = if super::case_dashed(i) {
                        LineStyle::dashed_dense()
                    } else {
                        LineStyle::Solid
                    };
                    plot_ui.line(
                        Line::new(label.clone(), PlotPoints::new(points.clone()))
                            .allow_band(false)
                            .color(color)
                            .width(2.0)
                            .style(style),
                    );
                    plot_ui.points(
                        Points::new(label, PlotPoints::new(points))
                            .color(color)
                            .radius(2.5),
                    );
                }
            });
    }
    if show_strength {
        strength_plots(
            ui,
            &margins,
            &factors,
            &strength_params,
            plot_height,
            link,
            units,
        );
    }
    if deflection_curves.is_empty() {
        return;
    }
    for (k, (name, unit)) in [("w", "cm"), ("phi", tr("Grad"))].into_iter().enumerate() {
        let plot = Plot::new(("bieg", name));
        let plot = if show_legend {
            plot.legend(Legend::default())
        } else {
            plot
        };
        plot.height(plot_height)
            .link_axis(link, [true, false])
            .link_cursor(link, [true, false])
            .x_axis_label(axis(units, axis_letter, Quantity::Length))
            .y_axis_label(format!("BIEG {name} [{unit}]"))
            .show(ui, |plot_ui| {
                for curve in &deflection_curves {
                    let points: Vec<[f64; 2]> = curve
                        .rows
                        .iter()
                        .map(|r| {
                            [
                                to_display(units, Quantity::Length, r.y_m),
                                if k == 0 { r.deflection_cm } else { r.twist_deg },
                            ]
                        })
                        .collect();
                    plot_ui.line(
                        Line::new(curve.label.clone(), PlotPoints::new(points))
                            .allow_band(false)
                            .color(super::case_color(dark, curve.case_index))
                            .width(2.0),
                    );
                }
            });
    }
}

/// Title of case `number` (1-based numbering as in the case list).
fn case_title(cases: &[CaseView], number: usize) -> String {
    cases
        .iter()
        .find(|c| c.number == number)
        .map_or(String::new(), |c| c.title.clone())
}

/// Table governing case / RF_σ / RF_τ / RF (or MoS) per RUMP station.
fn strength_table(
    ui: &mut egui::Ui,
    margins: &[StationMargin],
    factors: &[Option<ReserveFactors>],
    params: &StrengthParams,
) {
    if margins.is_empty() {
        return;
    }
    let dark = ui.visuals().dark_mode;
    let kind = params.margin;
    ui.add_space(6.0);
    ui.strong(trf!(
        "Festigkeit je RUMP-Station (j = {})",
        "Strength per RUMP station (j = {})",
        params.safety_factor
    ))
    .on_hover_text(super::margin_hover(params));
    egui::Grid::new("rumpf_strength")
        .striped(true)
        .show(ui, |ui| {
            for header in [
                tr("Zeile"),
                "x [m]",
                tr("Fall"),
                kind.label_sigma(),
                kind.label_tau(),
                kind.label(),
            ] {
                ui.weak(header);
            }
            ui.end_row();
            for (m, f) in margins.iter().zip(factors) {
                ui.label(m.card_line.to_string());
                ui.monospace(format!("{:.3}", m.position_m));
                ui.label(if f.is_some_and(|f| f.combined.is_finite()) {
                    m.governing_load_case.to_string()
                } else {
                    super::NOT_EVALUATED_TEXT.into()
                });
                ui.monospace(super::margin_value_text(params, f.map(|f| f.sigma)));
                ui.monospace(super::margin_value_text(params, f.map(|f| f.tau)));
                let color = if f.is_none_or(|f| f.combined >= 1.0) {
                    ui.visuals().text_color()
                } else {
                    super::status_critical(dark)
                };
                ui.label(
                    egui::RichText::new(super::margin_value_text(params, f.map(|f| f.combined)))
                        .monospace()
                        .color(color),
                );
                ui.end_row();
            }
        });
}

/// Values above this reserve factor are drawn at it in the margin plot [-]
/// (display cap only, keeps lightly loaded stations from compressing the
/// interesting range around RF = 1; not a strength criterion).
const PLOT_RF_CAP: f64 = 5.0;

/// The configured margin (RF or MoS) per RUMP station: combined and per
/// failure mode (σ, τ), with the limit RF = 1 (MoS = 0). Values above
/// RF = 5 (MoS = 4) are drawn at the cap.
fn strength_plots(
    ui: &mut egui::Ui,
    margins: &[StationMargin],
    factors: &[Option<ReserveFactors>],
    params: &StrengthParams,
    plot_height: f32,
    link: egui::Id,
    units: UnitSystem,
) {
    let dark = ui.visuals().dark_mode;
    let limit_color = super::status_critical(dark);
    let kind = params.margin;
    let cap = params.margin_from_rf(PLOT_RF_CAP);
    let series = |get: fn(&ReserveFactors) -> f64| -> Vec<[f64; 2]> {
        margins
            .iter()
            .zip(factors)
            .filter_map(|(m, f)| Some((m, get(f.as_ref()?))))
            .filter(|(_, rf)| rf.is_finite())
            .map(|(m, rf)| {
                [
                    to_display(units, Quantity::Length, m.position_m),
                    params.margin_from_rf(rf).min(cap),
                ]
            })
            .collect()
    };
    let lines = [
        (
            kind.label(),
            series(|f| f.combined),
            super::case_color(dark, 0),
            2.0,
            LineStyle::Solid,
        ),
        (
            kind.label_sigma(),
            series(|f| f.sigma),
            super::case_color(dark, 1),
            1.2,
            LineStyle::dashed_dense(),
        ),
        (
            kind.label_tau(),
            series(|f| f.tau),
            super::case_color(dark, 2),
            1.2,
            LineStyle::dotted_dense(),
        ),
    ];
    let limit = kind.threshold();
    Plot::new("rumpf_strength_margin")
        .legend(Legend::default())
        .height(plot_height)
        .link_axis(link, [true, false])
        .link_cursor(link, [true, false])
        .x_axis_label(axis(units, "x", Quantity::Length))
        .y_axis_label(trf!(
            "{} (j = {}, > {cap} bei {cap} abgeschnitten)",
            "{} (j = {}, > {cap} clipped at {cap})",
            kind.label(),
            params.safety_factor
        ))
        .include_y(limit.min(0.0))
        .include_y(cap)
        .show(ui, |plot_ui| {
            plot_ui.hline(
                egui_plot::HLine::new(format!("{} = {limit}", kind.label()), limit)
                    .color(limit_color)
                    .style(LineStyle::dashed_dense())
                    .width(1.0),
            );
            for (name, points, color, width, style) in lines {
                plot_ui.line(
                    Line::new(name, PlotPoints::new(points.clone()))
                        .allow_band(false)
                        .color(color)
                        .width(width)
                        .style(style),
                );
                plot_ui.points(
                    Points::new(name, PlotPoints::new(points))
                        .color(color)
                        .radius(if width > 1.5 { 4.0 } else { 2.5 }),
                );
            }
        });
}

/// Deflection/twist curve of one load case from a BIEG card.
struct DeflectionCurve {
    /// index into `MulabitApp::cases`
    case_index: usize,
    /// legend label
    label: String,
    rows: Vec<DeflectionRow>,
}

/// Deformations of the selected cases from the BIEG cards; the last card
/// wins.
fn deflection_curves(
    app: &MulabitApp,
    cases: &[CaseView],
    selected: &[bool],
) -> Vec<DeflectionCurve> {
    let mut out: Vec<DeflectionCurve> = Vec::new();
    for bieg in &app.deflections {
        for bieg_case in &bieg.cases {
            let Some(i) = cases
                .iter()
                .position(|case| case.number == bieg_case.load_case)
            else {
                continue;
            };
            if !selected.get(i).copied().unwrap_or(false) {
                continue;
            }
            let label = super::case_label(&cases[i]);
            out.retain(|curve| curve.case_index != i);
            out.push(DeflectionCurve {
                case_index: i,
                label,
                rows: bieg_case.rows.clone(),
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn case(number: usize, shear_forces: &[(f64, f64)]) -> CaseView {
        CaseView {
            number,
            title: format!("F{number}"),
            load_factor: 1.0,
            card_load_factor: 1.0,
            mass_kg: 0.0,
            dynamic_pressure_pa: 0.0,
            speed_kmh: 0.0,
            lift_coefficient: 0.0,
            non_lifting_mass_kg: 0.0,
            ballast_kg: 0.0,
            distribution_numbers: vec![],
            line: 0,
            stations: shear_forces
                .iter()
                .map(|&(y, shear_force)| Station {
                    y_m: y,
                    chord_m: 1.0,
                    shear_force_n: shear_force,
                    bending_moment_n_m: 0.0,
                    torsion_moment_n_m: 0.0,
                    cm: 0.0,
                    cg_percent_chord: 0.0,
                    lift_coefficient_local: 0.0,
                })
                .collect(),
        }
    }

    #[test]
    fn envelope_and_governing_case() {
        let cases = vec![
            case(1, &[(0.0, 5.0), (1.0, 1.0)]),
            case(2, &[(0.0, -3.0), (1.0, 2.0)]),
            case(3, &[(0.0, 100.0)]),
        ];
        let rows = envelope(&cases, &[true, true, false], |s| s.shear_force_n);
        assert_eq!(rows.len(), 2);
        assert_eq!(
            (rows[0].max, rows[0].max_case, rows[0].min, rows[0].min_case),
            (5.0, 1, -3.0, 2)
        );
        assert_eq!((rows[1].max_case, rows[1].min_case), (2, 1));
    }
}
